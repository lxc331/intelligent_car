"""PC adapter for the car's installed Nav2, with session-scoped temporary files.

SSH transport is shared with mapping. Navigation never edits vendor files or
starts robot hardware again; one car runtime owns actions and the velocity gate.
"""
import base64
import hashlib
import json
import math
from pathlib import Path
import shlex
import threading
import time
import uuid

from carapp.core.drive_speed import MAX_DRIVE_SPEED, navigation_speed
from carapp.core.mapping_remote import MappingRemote, MappingRemoteError
from carapp.core.navigation_remote_scripts import HEARTBEAT_SCRIPT, REMOTE_SCRIPT
from carapp.core.navigation_config import LAUNCH_SOURCE


class NavigationRemoteError(MappingRemoteError):
    pass


# 弱网下 sshd 偶发拒绝一条新通道（MaxSessions 排队、丢包重传）并不代表
# 整条连接已死。单次失败就退役适配器，会把「一次抖动」放大成「整页导航
# 失效，只能重启」。连续失败到上限才判定断开；中间成功一次即清零。
TRANSPORT_LOST_LIMIT = 3


def remote_command(operation, **values):
    payload = dict(values, op=operation)
    if operation in ('preflight', 'start'):
        payload['_script'] = REMOTE_SCRIPT
    # 心跳/吊销只写租约：用专用小脚本，避免每 0.3 s 上行 12 KB 的完整 RPC。
    script = HEARTBEAT_SCRIPT if operation in ('heartbeat', 'revoke') else REMOTE_SCRIPT
    return shlex.join(['sudo','-n','docker','exec','-u','ubuntu','ClawPi',
                       'python3','-c',script,json.dumps(payload,ensure_ascii=True)])


def validate_bundle(bundle):
    import yaml
    yaml_text = bundle['yaml_text']
    image = bundle['image_bytes']
    if not isinstance(yaml_text,str) or len(yaml_text.encode('utf8')) > 65536:
        raise ValueError('地图描述文件过大或格式错误')
    if not isinstance(image,bytes) or not 10 <= len(image) <= 4000256:
        raise ValueError('地图图像为空或超过 400 万格限制')
    description = yaml.safe_load(yaml_text)
    if not isinstance(description,dict) or description.get('image') != 'map.pgm':
        raise ValueError('导航地图须由本地导入器规范化为 map.pgm')
    resolution = float(description.get('resolution',0.))
    origin = description.get('origin')
    if not math.isfinite(resolution) or not .001 <= resolution <= 2.:
        raise ValueError('地图分辨率无效')
    if not isinstance(origin,(list,tuple)) or len(origin) != 3 or not all(math.isfinite(float(x)) for x in origin):
        raise ValueError('地图原点无效')
    yaw = float(origin[2])
    if abs(math.atan2(math.sin(yaw),math.cos(yaw))) > 1e-8:
        raise ValueError('当前车端 Nav2 不支持带旋转原点的地图，请使用轴向地图')
    if description.get('mode','trinary') != 'trinary' or description.get('negate',0) != 0:
        raise ValueError('导航地图须使用规范化的三值灰度格式')
    if not image.startswith(b'P5\n'):
        raise ValueError('导航图像应是规范化的 P5 PGM')
    return {'map.yaml':yaml_text.encode('utf8'),'map.pgm':image}


def target_values(x, y, yaw):
    values = dict(x=float(x),y=float(y),yaw=float(yaw))
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError('导航坐标必须是有限数值')
    return values


def avoid_values(values=None):
    """Compatibility wire value after removing the generic corridor guard."""
    return {'enabled': False}


class NavigationRemote(MappingRemote):
    """Synchronous foreground methods plus independent leased motion intent.

    request_cancel() is intentionally nonblocking and bypasses the foreground
    SSH lock. A failed revoke channel is backed by the 2-second motion lease.
    A lease timeout pauses the car without revoking its goal. A later heartbeat
    for the same unrevoked epoch may renew motion; stop still increments the
    epoch and permanently invalidates that goal.
    """
    def __init__(self, *args, **kwargs):
        self._motion_interlock = kwargs.pop('motion_interlock', None)
        # 非交通原因的暂停（巡航被夹取/会车打断）：和红绿灯共用同一条租约暂停，
        # 车端会保留目标、停发速度，恢复时从当前位姿接上剩余路径。
        self._motion_hold = kwargs.pop('motion_hold', None)
        super().__init__(*args, **kwargs)
        self._intent_lock = threading.RLock()
        self._intent_epoch = 0
        self._motion_allowed = False
        self._navigation_speed = None
        self._lease_exists = False
        self._heartbeat_done = threading.Event()
        self._heartbeat_thread = None
        self._heartbeat_misses = 0
        self._prepared = False
        self._clock_offset = None
        self._transport_lost_streak = 0

    def _execute(self, command, *args, **kwargs):
        try:
            result = super()._execute(command, *args, **kwargs)
        except Exception as exc:
            # 通道反复开不出来说明这条 SSH 连接已经不可用：继续复用它，每个
            # stop/cancel 都要再等一个完整超时，并反复报同一句 Connect failed。
            # 标记断开后 cleanup 走「2 秒租约到期自停」的离线路径即可。
            # 但弱网下偶发一次不算：连续失败到上限才退役。
            if self._transport_lost(exc):
                self._transport_lost_streak += 1
                if self._transport_lost_streak >= TRANSPORT_LOST_LIMIT:
                    self._closed.set()
            raise
        self._transport_lost_streak = 0
        return result

    @staticmethod
    def _transport_lost(exc):
        return (type(exc).__name__ in ("ChannelException", "SSHException",
                                       "NoValidConnectionsError")
                or "Connect failed" in str(exc)
                or "opening channel" in str(exc))

    def _remote(self, operation, scope='container', timeout=20, **values):
        if scope != 'container':
            raise ValueError('导航操作只在 ClawPi 容器中执行')
        values.setdefault('token',self.token)
        raw = self._execute(remote_command(operation,**values),timeout=timeout,limit=1048576)
        try:
            value = json.loads(raw.decode('utf8'))
            if not isinstance(value,dict):
                raise ValueError('not an object')
            return value
        except (ValueError,UnicodeError) as exc:
            raise NavigationRemoteError('车端返回无法解析的导航结果') from exc

    def connect(self):
        # MappingRemote.connect calls this overridden _remote('preflight'), so
        # the common host key/authentication code never starts or probes SLAM.
        # 新建连接重新计数：上一次会话残留的失败次数不能算到这条连接头上。
        self._transport_lost_streak = 0
        return super().connect()

    def capture_intent(self):
        with self._intent_lock:
            return self._intent_epoch

    def _intent(self):
        with self._intent_lock:
            result = dict(epoch=self._intent_epoch,allow=self._motion_allowed)
            if self._navigation_speed is not None:
                result['navigation_speed'] = self._navigation_speed
            if self._motion_interlock is not None:
                try:
                    interlock = self._motion_interlock()
                    result['paused'] = bool(interlock.get('enabled') and interlock.get('blocked'))
                    result['pause_reason'] = str(interlock.get('reason', '红绿灯功能等待通行'))[:200]
                    enabled = bool(interlock.get('enabled'))
                    limit = interlock.get('speed_limit') if enabled else None
                    if limit is not None:
                        limit = float(limit)
                        # This field also carries the approach ramp before a cone.
                        if not math.isfinite(limit) or not 0. < limit <= MAX_DRIVE_SPEED:
                            raise ValueError('交通场景速度限制无效')
                    result.update(traffic_enabled=enabled, traffic_speed_limit=limit)
                    # Vision is a short-lived permission, not a motion request.
                    # The owner's scan decides both distance thresholds locally.
                    cone = interlock.get('joint_cone')
                    if cone and self._motion_allowed and self._clock_offset is not None:
                        result['joint_cone'] = dict(cone, until=cone['until'] + self._clock_offset)
                except Exception:
                    # An enabled interlock must not fail open because its
                    # camera worker or state provider is temporarily unavailable.
                    result.update(paused=True, pause_reason='红绿灯控制状态读取失败',
                                  traffic_enabled=True, traffic_speed_limit=None)
            self._apply_motion_hold(result)
            if self._clock_offset is not None:
                result['expires'] = time.monotonic()+self._clock_offset+2.
            return result

    def _apply_motion_hold(self, result):
        """把非交通占位（巡航被夹取/会车打断）并进同一条暂停租约。

        车端的租约脚本按「paused 且交通联锁启用」判暂停，所以这里必须把
        traffic_enabled 报成真；限速明确置空，不能因为这次暂停顺带限速。
        """
        if result.get('paused') or self._motion_hold is None:
            return
        try:
            hold = self._motion_hold() or {}
            if not hold.get('blocked'):
                return
            reason = str(hold.get('reason') or '巡航暂停，等待其他操作完成')[:200]
        except Exception:
            reason = '巡航暂停状态读取失败'
        result.update(paused=True, pause_reason=reason,
                      traffic_enabled=True, traffic_speed_limit=None)

    def _disallow(self):
        with self._intent_lock:
            self._intent_epoch += 1
            self._motion_allowed = False
            return self._intent_epoch

    def _heartbeat_interval(self):
        """授权中每 0.3 s 续租；目标结束/尚未授权时降到 1 s。

        撤销许可仍要靠心跳把 ``allow=False`` 送到车端，所以不能停发；但一台车
        跑完全程后继续每秒三次 ``docker exec`` 纯属浪费，会拖慢另一台车启动
        Nav2 时的 SSH 与它自己的心跳。连续失败时立刻 0.1 s 重试补租。
        """
        if getattr(self, '_heartbeat_misses', 0):
            return .1
        with self._intent_lock:
            return .3 if self._motion_allowed else 1.

    def _heartbeat_round(self):
        """Renew the motion lease once; tolerate short Wi-Fi hiccups.

        Dropped renewals must not revoke a running navigation. The vehicle
        zeroes motion when the two-second lease expires, but retains the route;
        the next successful heartbeat with this still-authorized epoch revives
        it. Only an explicit stop increments the epoch and disallows motion.
        """
        try:
            # 单次心跳必须明显短于 2 s 租约：超时值再大也只是让「失败」
            # 晚一点被发现，并不会让晚到的心跳重新生效（车端按发出时刻
            # 判过期）。弱网的容忍靠下面 3 次重试 + 2 s 租约兜底。
            # 每次成功都用这一次往返重估时钟偏差：车端 `docker exec` 的耗时
            # 随负载变化（空闲 0.3 s、导航中 1 s 以上），只在 prepare 时测一次
            # 会把那次的开销永久算进偏差，之后每次心跳少续 0.5–0.8 s，租约被
            # 削到 1.1–1.4 s —— 现场「控制心跳中断约 1.2 秒」就是这个。
            sent_at = time.monotonic()
            result = self._remote('heartbeat',timeout=1.2,**self._intent())
            stamp = result.get('server_monotonic') if isinstance(result,dict) else None
            if stamp is not None:
                self._clock_offset = float(stamp)-sent_at
            self._heartbeat_misses = 0
            return True
        except Exception:
            self._heartbeat_misses = getattr(self,'_heartbeat_misses',0)+1
            if not self.connected:
                # 通道已经不可用，继续续租只是每 0.1 s 空转一次；2 秒租约
                # 到期车端会自行停车，重新连接时会创建新的适配器。
                self._heartbeat_misses = 0
                self._heartbeat_done.set()
                return False
            return False

    def _start_heartbeat(self):
        self._heartbeat_done.clear()
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            return
        def run():
            while not self._heartbeat_done.wait(self._heartbeat_interval()):
                if not self._lease_exists:
                    continue
                self._heartbeat_round()
        self._heartbeat_thread = threading.Thread(target=run,name='navigation-lease',daemon=True)
        self._heartbeat_thread.start()

    def start(self, map_bundle, speed=.06, avoid=None):
        speed = navigation_speed(speed)
        avoid = avoid_values(avoid)
        files = validate_bundle(map_bundle)
        folder = Path(__file__).parent
        files['runtime.py'] = (folder/'navigation_runtime.py').read_bytes()
        files['drive_speed.py'] = (folder/'drive_speed.py').read_bytes()
        files['route_speed.py'] = (folder/'route_speed.py').read_bytes()
        files['loop_route.py'] = (folder/'loop_route.py').read_bytes()
        files['loop_runtime.py'] = (folder/'loop_runtime.py').read_bytes()
        files['road_runtime.py'] = (folder/'sandbox_runtime.py').read_bytes()
        files['joint_avoidance.py'] = (folder/'joint_avoidance.py').read_bytes()
        files['joint_curve.py'] = (folder/'joint_curve.py').read_bytes()
        files['joint_runtime.py'] = (folder/'joint_runtime.py').read_bytes()
        files['path_rules.py'] = (folder/'navigation_path.py').read_bytes()
        files['config_builder.py'] = (folder/'navigation_config.py').read_bytes()
        files['navigation.launch.py'] = LAUNCH_SOURCE.encode('utf8')
        if 'project_id' in map_bundle:
            files['keepout.yaml']=map_bundle['keepout_yaml'].encode('utf8')
            files['keepout.pgm']=map_bundle['keepout_bytes']
            files['project.json']=json.dumps({'id':map_bundle['project_id']}).encode()
            files['road_config.py'] = (folder/'sandbox_navconfig.py').read_bytes()
            files['road_steering.py'] = (folder/'road_steering.py').read_bytes()
            files['road_tracking.py'] = (folder/'road_tracking.py').read_bytes()
            files['road_trace.py'] = (folder/'road_trace.py').read_bytes()
        with self._lock:
            if self._lease_exists:
                raise NavigationRemoteError('导航服务已启动，请先结束再重新载入地图')
            with self._intent_lock:
                self._navigation_speed = speed
            if self._prepared:
                self.token = uuid.uuid4().hex
            self._disallow()
            # A remote instance represents one stack lifetime. Reconnect/create
            # a new instance after stop instead of reusing an uploaded map.
            intent = self._intent()
            # 对齐车端 monotonic 必须用「发出 prepare 之前」的 PC 时刻。原实现
            # 减去的是「收到响应」的时刻，SSH 回程延迟被当成时钟偏差，之后每次
            # 心跳的 expires 都偏早 RTT；车端 lease() 的 min(now+2, expires)
            # 于是把 2 s 租约削成 2-RTT。第二台车启动 Nav2 时车端忙、回程更大，
            # 实测只剩 1.4 s，一次心跳抖动就报「控制心跳中断」。
            # 用发出时刻算仍保留「延迟到达的心跳按发出时刻过期」的保护：心跳
            # 晚到 3 s 时 expires 早已小于车端 now，车端不会重新授予 2 s 租约。
            sent_at = time.monotonic()
            prepared = self._remote('prepare',**intent)
            if 'server_monotonic' not in prepared:
                raise NavigationRemoteError('车端未返回导航租约时钟')
            self._clock_offset = float(prepared['server_monotonic'])-sent_at
            self._prepared = True
            self._lease_exists = True
            self._start_heartbeat()
            descriptors = {}
            try:
                for name,raw in files.items():
                    for offset in range(0,len(raw),32768):
                        chunk = raw[offset:offset+32768]
                        answer = self._remote('upload',name=name,offset=offset,
                                              chunk=base64.b64encode(chunk).decode('ascii'))
                        if answer.get('written') != len(chunk):
                            raise NavigationRemoteError('导航文件上传未完成：'+name)
                    descriptors[name] = dict(size=len(raw),sha256=hashlib.sha256(raw).hexdigest())
                return self._remote('start',timeout=55,files=descriptors,speed=speed,avoid=avoid)
            except Exception:
                self._disallow()
                try:
                    self._remote('stop',timeout=20,**self._intent())
                except Exception:
                    pass
                self._lease_exists = False
                raise

    def set_speed(self, speed):
        """Update the live cruise cap without replacing the Nav2 goal."""
        speed = navigation_speed(speed)
        with self._intent_lock:
            self._navigation_speed = speed
        return True

    def status(self):
        with self._lock:
            if not self.connected:
                self._disallow()
                return dict(connected=False,running=False,owned=False,ready=False,goal_state='canceled',
                            motion_stopped=False,motion_lease_seconds=2.,
                            detail='SSH 已断开；车端控制租约到期后停车')
            began = time.monotonic()
            result = self._remote('status')
            if 'pose' in result:
                result['pose_age'] = float(result.get('pose_age', 0.)) + time.monotonic() - began
            if result.get('goal_state') in ('succeeded','canceled','aborted','error','blocked'):
                with self._intent_lock:
                    self._motion_allowed = False
            return result

    def initial_pose(self, x, y, yaw):
        with self._lock:
            self._disallow()
            return self._remote('initial_pose',values=target_values(x,y,yaw),
                                epoch=self.capture_intent(),request_timeout=8,timeout=14)

    def plan(self, x, y, yaw, *, start=None):
        """Preview the planner's path; ``start`` previews from a chosen node.

        Only the path is computed: no motion intent is granted, so a route
        study can run without driving the car.
        """
        values = target_values(x,y,yaw)
        if start is not None:
            try:
                start = tuple(start)
            except TypeError:
                raise ValueError('起点需要 x/y/yaw 三个数值') from None
            if len(start) != 3:
                raise ValueError('起点需要 x/y/yaw 三个数值')
            # The car reads the start pose as an ordered [x, y, yaw] array. A JSON
            # object would reach it as keys and fail the numeric check.
            origin = target_values(*start)
            values['start'] = [origin['x'],origin['y'],origin['yaw']]
        with self._lock:
            return self._remote('plan',values=values,epoch=self.capture_intent(),
                                request_timeout=25,timeout=30)

    def follow_path(self, points, *, project_id, intent_epoch=None, pass_cost=253,
                    verify_path=False, turn_profile=None, laps=None, loop_start=0):
        from carapp.core.navigation_path import checked_path
        from carapp.core.route_speed import checked_turn_profile
        points=checked_path(points)
        pass_cost=max(253,min(254,int(pass_cost)))
        payload = dict(points=points, project_id=project_id, pass_cost=pass_cost, verify_path=bool(verify_path))
        if turn_profile is not None:
            payload['turn_profile'] = checked_turn_profile(turn_profile, points)
        if laps is not None:
            from carapp.core.loop_route import LoopRoute
            LoopRoute(points, turn_profile, laps, loop_start)
            payload.update(laps=laps, loop_start=loop_start)
        raw=json.dumps(payload, allow_nan=False).encode()
        with self._lock:
            ticket=self.capture_intent() if intent_epoch is None else intent_epoch
            name='route_'+uuid.uuid4().hex+'.json'
            for offset in range(0,len(raw),32768):
                if ticket!=self.capture_intent():raise NavigationRemoteError('路径上传已取消')
                chunk=raw[offset:offset+32768]
                answer=self._remote('upload',name=name,offset=offset,chunk=base64.b64encode(chunk).decode())
                if answer.get('written')!=len(chunk):raise NavigationRemoteError('路径上传不完整')
            return self.navigate(*points[-1],intent_epoch=ticket,
                _route=dict(path_file=name,sha256=hashlib.sha256(raw).hexdigest(),project_id=project_id))

    def navigate(self, x, y, yaw, *, intent_epoch=None, _route=None):
        values = target_values(x,y,yaw)
        with self._lock:
            if not self._lease_exists or self._clock_offset is None:
                raise NavigationRemoteError('请先启动导航服务并确认定位')
            with self._intent_lock:
                if intent_epoch is not None and intent_epoch != self._intent_epoch:
                    raise NavigationRemoteError('该导航请求已被停止操作作废')
                self._intent_epoch += 1
                epoch = self._intent_epoch
                self._motion_allowed = True
            try:
                # Commit the new grant before submitting the action; the car
                # must not observe the preceding idle lease as a cancellation.
                self._remote('heartbeat',timeout=5,**self._intent())
                with self._intent_lock:
                    if epoch != self._intent_epoch or not self._motion_allowed:
                        raise NavigationRemoteError('导航授权提交期间已取消')
                result = self._remote('follow_path' if _route else 'navigate',values=_route or values,epoch=epoch,request_timeout=12,timeout=18)
                with self._intent_lock:
                    if epoch != self._intent_epoch:
                        raise NavigationRemoteError('导航请求提交期间已取消')
                return result
            except Exception:
                with self._intent_lock:
                    if self._intent_epoch == epoch:
                        self._intent_epoch += 1
                        self._motion_allowed = False
                self.request_cancel()
                raise

    def joint_avoid(self, *, speed=.10, angular_speed=.55, intent_epoch=None):
        """Ask the car runtime to take over the retained route and avoid once."""
        speed = float(speed)
        angular_speed = float(angular_speed)
        if not math.isfinite(speed) or not .02 <= speed <= .15:
            raise ValueError("联合避障线速度需在 0.02–0.15 m/s")
        if not math.isfinite(angular_speed) or not .10 <= angular_speed <= 1.0:
            raise ValueError("联合避障角速度需在 0.10–1.0 rad/s")
        with self._lock:
            if not self._lease_exists or self._clock_offset is None:
                raise NavigationRemoteError("请先启动导航服务并确认定位")
            with self._intent_lock:
                if not self._motion_allowed or (intent_epoch is not None and intent_epoch != self._intent_epoch):
                    raise NavigationRemoteError('原路线已取消，不能重新授予避障运动许可')
                epoch = self._intent_epoch
            try:
                self._remote("heartbeat", timeout=5, **self._intent())
                if self.capture_intent() != epoch:
                    raise NavigationRemoteError('联合避障请求已取消')
                result = self._remote(
                    "joint_avoid",
                    values=dict(speed=speed, angular_speed=angular_speed),
                    epoch=epoch, request_timeout=12, timeout=18)
                if self.capture_intent() != epoch:
                    raise NavigationRemoteError('联合避障请求已取消')
                return result
            except Exception:
                with self._intent_lock:
                    if self._intent_epoch == epoch:
                        self._intent_epoch += 1
                        self._motion_allowed = False
                self.request_cancel()
                raise

    def request_cancel(self):
        epoch = self._disallow()
        token = self.token
        if not self._lease_exists or not self.connected:
            return False
        def revoke():
            try:
                self._remote('revoke',timeout=6,token=token,epoch=epoch,allow=False)
            except Exception:
                pass
        threading.Thread(target=revoke,name='navigation-emergency-revoke',daemon=True).start()
        return True

    def cancel(self):
        epoch = self._disallow()
        with self._lock:
            if not self.connected:
                return dict(connected=False,running=False,goal_state='canceled',canceled=False,
                            motion_stopped=False,motion_lease_seconds=2.)
            if self._lease_exists:
                self._remote('revoke',timeout=6,epoch=epoch,allow=False)
            return self._remote('cancel',epoch=epoch,request_timeout=12,timeout=18)

    def stop(self):
        self.request_cancel()
        with self._lock:
            if not self.connected:
                self._lease_exists = False
                time.sleep(2.2)
                return dict(connected=False,running=False,owned=False,ready=False,
                            motion_stopped=True,motion_lease_seconds=0.,
                            detail='SSH 未连接；车端运动租约最多 2 秒后失效，进程将在会话租约到期后结束')
            try:
                return self._remote('stop',timeout=20,**self._intent())
            finally:
                self._lease_exists = False

    def close(self):
        self.request_cancel()
        self._heartbeat_done.set()
        self._lease_exists = False
        super().close()
