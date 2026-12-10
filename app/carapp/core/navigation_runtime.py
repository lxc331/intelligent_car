"""Owner-scoped car runtime: Nav2 actions, live pose and a leased velocity relay.

Uploaded as runtime.py into /tmp/carapp_nav_TOKEN, never installed in ROS source.
All ROS imports are local to main/runtime construction so the PC app can import
its navigation adapter even when no ROS Python modules are installed.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid


PATH_DEVIATION_LIMIT = .10
PATH_DEVIATION_HARD_LIMIT = .16
PATH_DEVIATION_HOLD_SECONDS = .45


def atomic(path, value):
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    with temporary.open('x') as stream:
        json.dump(value, stream, allow_nan=False)
    os.replace(temporary, path)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def start_pose(values):
    """Read an optional planner start pose: ordered [x, y, yaw] or legacy object.

    The desktop sends an array; an older build sent {"x", "y", "yaw"}. Both are
    accepted so a mismatched pair still previews a route instead of failing.
    """
    start = values.get('start')
    if start is None:
        return None
    if isinstance(start, dict):
        start = [start.get(name) for name in ('x', 'y', 'yaw')]
    if not isinstance(start, (list, tuple)) or len(start) != 3:
        raise ValueError('起点需要 x/y/yaw 三个数值')
    try:
        start = tuple(float(value) for value in start)
    except (TypeError, ValueError):
        raise ValueError('起点需要 x/y/yaw 三个数值') from None
    if not all(math.isfinite(value) for value in start):
        raise ValueError('起点坐标必须是有限数值')
    return start


try:
    from road_runtime import RoadRuntime, ForwardGuard, AVOID_DEFAULTS
except ModuleNotFoundError:
    from carapp.core.sandbox_runtime import RoadRuntime, ForwardGuard, AVOID_DEFAULTS


class NavigationRuntime(RoadRuntime):
    def __init__(self, root, token, speed, vendor_dir, avoid=None):
        import rclpy
        from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry, Path as RosPath
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import ComputePathToPose, NavigateToPose, FollowPath
        from nav2_msgs.srv import GetCostmap
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        self.root, self.token, self.speed = root, token, speed
        self.rclpy = rclpy
        self.node = rclpy.create_node('carapp_navigation_owner_' + token)
        self.base = self.node.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.pose_publisher = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node)
        self.node.create_subscription(Twist, '/carapp_nav_' + token + '/smoothed_cmd_vel', self._velocity, 10)
        self.node.create_subscription(LaserScan, '/scan_raw', self._scan, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, '/odom', self._odom, 10)
        self.node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl, 10)
        self.node.create_subscription(RosPath, '/plan', self._path, 10)
        self.planner = ActionClient(self.node, ComputePathToPose, '/compute_path_to_pose')
        self.navigator = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')
        self.follower = ActionClient(self.node, FollowPath, '/follow_path')
        self.costmap_client = self.node.create_client(GetCostmap, '/global_costmap/get_costmap')
        self._resume_path = None
        self.route_id=None;self.blocked_at=None
        self.lifecycle_names = ('map_server', 'amcl', 'controller_server', 'planner_server',
                                'smoother_server', 'behavior_server', 'bt_navigator', 'velocity_smoother')
        if (root/'keepout.yaml').exists():
            self.lifecycle_names += ('sandbox_mask_server','sandbox_filter_info_server')
        self.lifecycle = {name: self.node.create_client(GetState, '/' + name + '/get_state')
                          for name in self.lifecycle_names}
        self.lifecycle_state, self.lifecycle_futures = {}, {}
        self.scan_at = self.odom_at = self.amcl_at = 0.
        self.laser_frame = ''
        self.pose_requested_at = 0.
        self.pose_covariance_ok = False
        self._pending_initial = None
        self.goal_state = 'idle'
        self.goal_handle = None
        self.cancel_future = None
        self.goal_epoch = -1
        self.revoked_epoch = -1
        self.intent_epoch = 0
        self.lease = dict(at=0., expires=0., allow=False, epoch=0)
        self.path = []
        self.distance_remaining = None
        self.revoke_reason = ''
        self.command = None
        self.command_at = 0.
        self.last_sent = False
        self._traffic_paused = False
        self._pause_source = ''
        self._resume_target = None
        self._explicitly_stopped = False
        self._deviation_since = 0.
        self._scan_data = None
        self._scan_points_at = 0.
        requested = dict(AVOID_DEFAULTS)
        requested.update({name: value for name, value in (avoid or {}).items() if name in requested})
        self.avoid_enabled = bool((avoid or {}).get('enabled', True))
        self._guard = ForwardGuard(**requested) if self.avoid_enabled else None
        self._avoid_view = dict(blocked=False, distance=None, since=0.)
        self._joint = None
        self._joint_request = None
        self._joint_cancel_done = True
        self._joint_start_at = 0.
        self._joint_pose_wait_at = 0.
        self._joint_view = dict(done=False, failed="", phase="idle", index=-1,
                                count=7, step="", command=None, progress=0.)
        self._navigation_accept_pending = False
        self.detail = '导航服务启动中；请标记小车初始位置与朝向'
        self.pending = {}
        self.quitting = False
        self.launch = None
        self.launch_log = None
        self._prepare(vendor_dir)
        self.node.create_timer(.05, self._maintain)
        self.node.create_timer(.10, self._drive)
        self.node.create_timer(.50, self._lifecycle_check)
        self.node.create_timer(.20, self._write_state)

    def _prepare(self, vendor_dir):
        import yaml
        from config_builder import navigation_parameters
        vendor = yaml.safe_load(Path(vendor_dir, 'nav2_params.yaml').read_text())
        controller = yaml.safe_load(Path(vendor_dir, 'nav2_controller_dwb.yaml').read_text())
        params = navigation_parameters(vendor, controller, str(self.root / 'map.yaml'), self.speed)
        if (self.root/'keepout.yaml').exists():
            from road_config import road_parameters
            road_parameters(params,str(self.root),self.speed)
        # The dimensions were measured at the laser, while Nav2 expects a base
        # frame footprint. Transform all four corners using the actual car TF.
        until = time.monotonic() + 6.
        transform = None
        while time.monotonic() < until:
            self.rclpy.spin_once(self.node, timeout_sec=.1)
            if self.laser_frame:
                try:
                    transform = self.tf.lookup_transform('base_footprint', self.laser_frame, self.rclpy.time.Time())
                    break
                except Exception:
                    pass
        if transform is None:
            raise RuntimeError('无法读取雷达到车体的 TF，暂不启动导航')
        angle = yaw_of(transform.transform.rotation)
        c, s = math.cos(angle), math.sin(angle)
        translation = transform.transform.translation
        corners = [(translation.x + c * x - s * y, translation.y + s * x + c * y)
                   for x, y in ((.24,.105),(.24,-.105),(-.11,-.105),(-.11,.105))]
        for name in ('local_costmap', 'global_costmap'):
            params[name][name]['ros__parameters']['footprint'] = str([list(p) for p in corners])
        self.path_footprint=(max(x for x,y in corners)+.01,-min(x for x,y in corners)+.01,max(abs(y) for x,y in corners)+.01)
        (self.root / 'nav2.yaml').write_text(yaml.safe_dump(params, sort_keys=False))
        (self.root / 'ros_logs').mkdir(exist_ok=True)
        self.launch_log = (self.root / 'nav2.log').open('w+b', buffering=0)
        # PYTHONUNBUFFERED：ros2 launch 崩溃时 traceback 常被缓冲吞掉，只剩
        # 一行 "Traceback (most recent call last):"，车端现场无法定位。
        launch_env = dict(os.environ, PYTHONUNBUFFERED='1')
        self.launch = subprocess.Popen(['ros2', 'launch', str(self.root / 'navigation.launch.py')],
                                       stdin=subprocess.DEVNULL, stdout=self.launch_log,
                                       stderr=subprocess.STDOUT, env=launch_env)

    def _scan(self, message):
        self.scan_at = time.monotonic()
        self.laser_frame = message.header.frame_id.lstrip('/')
        self._scan_data = (message.ranges, float(message.angle_min), float(message.angle_increment),
                           float(message.range_min), float(message.range_max))

    def _odom(self, message):
        self.odom_at = time.monotonic()

    def _amcl(self, message):
        covariance = list(message.pose.covariance)
        self.pose_covariance_ok = (len(covariance) == 36 and
                                   all(math.isfinite(x) for x in covariance) and
                                   0 <= covariance[0] <= .50 and 0 <= covariance[7] <= .50 and
                                   0 <= covariance[35] <= 1.)
        self.amcl_at = time.monotonic()

    def _path(self, message):
        if getattr(self,'_resume_path',None):return
        if message.header.frame_id != 'map':
            return
        points = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in message.poses]
        if len(points) <= 20000 and all(all(math.isfinite(v) for v in point) for point in points):
            self.path = points

    def _velocity(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            self._revoke('导航速度包含非法数值')
            return
        self.command = (max(0., min(self.speed, message.linear.x)), 0.,
                        max(-.35, min(.35, message.angular.z)))
        self.command_at = time.monotonic()

    def _pose(self):
        try:
            transform = self.tf.lookup_transform('map', 'base_footprint', self.rclpy.time.Time())
            age = (self.node.get_clock().now().nanoseconds -
                   (transform.header.stamp.sec * 1000000000 + transform.header.stamp.nanosec)) / 1e9
            if not -.2 <= age <= 1.5:
                return None
            position = transform.transform.translation
            pose = (position.x, position.y, yaw_of(transform.transform.rotation))
            return pose if all(math.isfinite(value) for value in pose) else None
        except Exception:
            return None

    def _localized(self):
        # AMCL republishes map->odom while stationary, but does not necessarily
        # emit a new PoseWithCovariance. Keep the post-seed confirmation latch;
        # freshness is established by live TF, sensors and lifecycle instead.
        return bool(self.pose_requested_at and self.amcl_at > self.pose_requested_at and
                    self.pose_covariance_ok and self._pose())

    def _ready(self):
        now = time.monotonic()
        return bool(self.launch and self.launch.poll() is None and self._localized() and
                    now - self.scan_at < .7 and now - self.odom_at < 1. and
                    all(self.lifecycle_state.get(name, (0,0))[0] == 3 and
                        now - self.lifecycle_state[name][1] < 3. for name in self.lifecycle_names) and
                    self.planner.server_is_ready() and self.navigator.server_is_ready())

    def _lifecycle_check(self):
        """Poll node lifecycle states, retrying calls that never answer.

        A GetState request sent while a node is still starting can be lost, and
        a lost request never completes.  Without a deadline that single hung
        call would leave the old (stale) state in place forever and the owner
        would report ready=False for the rest of the session.
        """
        from lifecycle_msgs.srv import GetState
        now = time.monotonic()
        for name, client in self.lifecycle.items():
            entry = self.lifecycle_futures.get(name)
            if entry and not entry[0].done() and now - entry[1] < 2.0:
                continue
            if not client.service_is_ready():
                self.lifecycle_state[name] = (0, now)
                continue
            future = client.call_async(GetState.Request())
            self.lifecycle_futures[name] = (future, now)

            def receive(done, name=name):
                try:
                    self.lifecycle_state[name] = (done.result().current_state.id, time.monotonic())
                except Exception:
                    self.lifecycle_state[name] = (0, time.monotonic())

            future.add_done_callback(receive)

    def _ready_reasons(self):
        now = time.monotonic()
        reasons = []
        if not (self.launch and self.launch.poll() is None):
            reasons.append('launch')
        if not self._localized():
            reasons.append('localized')
        if now - self.scan_at >= .7:
            reasons.append('scan')
        if now - self.odom_at >= 1.:
            reasons.append('odom')
        for name in self.lifecycle_names:
            state, seen_at = self.lifecycle_state.get(name, (0, 0))
            if state != 3 or now - seen_at >= 3.:
                reasons.append('lifecycle:' + name)
        if not self.planner.server_is_ready():
            reasons.append('planner')
        if not self.navigator.server_is_ready():
            reasons.append('navigator')
        return reasons

    def _drive_blockers(self, now):
        """Concrete reasons the leased goal is not currently allowed to drive."""
        reasons = []
        if self.goal_epoch <= self.revoked_epoch:
            reasons.append('goal_epoch')
        if not self.lease.get('allow'):
            reasons.append('lease_disallow')
        if int(self.lease.get('epoch', -1)) != self.goal_epoch:
            reasons.append('lease_epoch')
        if now > self.lease.get('expires', 0.):
            reasons.append('lease_expired')
        for reason in self._ready_reasons():
            if reason not in reasons:
                reasons.append(reason)
        return reasons

    def _drive_failure_detail(self, now):
        reasons = self._drive_blockers(now)
        suffix = "（%s）" % "、".join(reasons) if reasons else ""
        return "控制租约、定位或传感器失效%s，导航已停止；需重新点击开始" % suffix

    def _pause_for_recovery(self, now):
        """Keep a leased goal while a transient health or heartbeat fault clears.

        Safety still wins: the relay is zeroed and Nav2 is cancelled.  Unlike an
        explicit stop, the goal target, remaining path and epoch stay retained so
        a fresh heartbeat for the same unrevoked epoch can resume them.
        """
        reasons = self._drive_blockers(now)
        terminal = {
            'goal_epoch', 'lease_disallow', 'lease_epoch', 'launch',
        }
        if any(reason in terminal for reason in reasons) or not self.goal_handle:
            return False
        suffix = "（%s）" % "、".join(reasons) if reasons else ""
        self._pause_motion(
            "控制租约、定位或传感器暂时失效%s，已停车；恢复后沿剩余路线继续" % suffix,
            'recovery')
        return True

    def _road_check_failed(self, request, error):
        text = str(error)
        same_epoch = int(self.lease.get('epoch', -1)) == self.goal_epoch
        if (request.get('internal_resume')
                and text == '路径验证期间控制许可失效'
                and self.goal_epoch > self.revoked_epoch
                and self.lease.get('allow') and same_epoch):
            self._pause_motion(
                '路径校验期间控制租约、定位或传感器暂时失效，已停车；恢复后沿剩余路线继续',
                'recovery')
            return
        super()._road_check_failed(request, error)

    def _corridor_distance(self):
        """Return ``(measured, distance)`` for the corridor in front of the car.

        ``measured`` is False when the scan, pose, TF or path is not available:
        an unmeasurable corridor must never be reported as clear, otherwise the
        stop latch would release on a dropped TF lookup.
        """
        try:
            from path_rules import corridor_obstacle, project_polyline
        except ImportError:
            from carapp.core.navigation_path import corridor_obstacle, project_polyline
        guard = getattr(self, '_guard', None)
        data, path = getattr(self, '_scan_data', None), self.path
        if not guard or not data or len(path) < 2 or not self.laser_frame:
            return False, None
        pose = self._pose()
        if not pose:
            return False, None
        try:
            transform = self.tf.lookup_transform('map', self.laser_frame, self.rclpy.time.Time())
        except Exception:
            return False, None
        translation, rotation = transform.transform.translation, transform.transform.rotation
        yaw = yaw_of(rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        ranges, angle_min, increment, range_min, range_max = data
        points = []
        try:
            for index, value in enumerate(ranges):
                if isinstance(value, bool) or not isinstance(value, float):
                    continue
                if not math.isfinite(value) or not range_min <= value <= range_max:
                    continue
                angle = angle_min + index * increment
                px, py = value * math.cos(angle), value * math.sin(angle)
                points.append((translation.x + c * px - s * py, translation.y + s * px + c * py))
        except (TypeError, ValueError):
            return False, None
        start_s, _ = project_polyline(path, pose[0], pose[1])
        distance, _ = corridor_obstacle(points, path, start_s,
                                        half_width=guard.half_width, lookahead=guard.lookahead)
        return True, distance

    def _drive_avoidance(self, now):
        """Latch the corridor verdict and pause/resume the retained goal."""
        guard = getattr(self, '_guard', None)
        if not guard:
            return
        if self.goal_state in ('joint_stopping', 'joint_avoid', 'joint_resuming'):
            return
        if self.goal_state not in ('navigating', 'paused'):
            guard.reset()
            self._avoid_view = dict(blocked=False, distance=None, since=0.)
            return
        if now - self.scan_at >= .7 or not self.path:
            guard.reset()
            self._avoid_view = dict(blocked=False, distance=None, since=0.)
            return
        measured, distance = self._corridor_distance()
        if not measured:
            return
        guard.update(distance, now)
        self._avoid_view = guard.view()
        if guard.blocked and self.goal_state == 'navigating':
            self._pause_motion('前方 %.2f 米有障碍，已停车等待让行' % (guard.distance or 0.), 'obstacle')
        elif not guard.blocked and self.goal_state == 'paused' and getattr(self, '_pause_source', '') == 'obstacle':
            self._resume_motion(now)

    def _start_joint_avoid(self, request):
        if self._joint is not None:
            raise RuntimeError('联合避障已经在执行')
        retained_path = list(self._resume_path or self.path or ())
        retained_target = self._resume_target or (retained_path[-1] if retained_path else None)
        if self._explicitly_stopped or not retained_path or retained_target is None:
            raise RuntimeError('当前没有可恢复的剩余路线')
        if self.goal_state not in ('accepted', 'navigating', 'paused',
                                   'checking_blockage', 'canceling', 'canceled'):
            raise RuntimeError('当前导航状态不能启动联合避障：' + str(self.goal_state))
        self._resume_path = retained_path
        self._resume_target = retained_target
        values = request.get('values') or {}
        try:
            from joint_avoidance import JointAvoidSequence, JointAvoidSettings
        except ImportError:
            from carapp.core.joint_avoidance import JointAvoidSequence, JointAvoidSettings
        settings = JointAvoidSettings(
            linear_speed=float(values.get('speed', .06)),
            angular_speed=float(values.get('angular_speed', .35)))
        now = time.monotonic()
        self._joint = JointAvoidSequence(settings)
        self._joint_request = request
        self._joint_cancel_done = self.goal_handle is None
        self._joint_start_at = now + .35
        self._joint_pose_wait_at = 0.
        self._joint_view = self._joint.snapshot()
        self.goal_epoch = int(request.get('epoch', self.goal_epoch))
        self.goal_state = 'joint_stopping'
        self._traffic_paused = False
        self._pause_source = 'joint_avoid'
        self.command = None
        self._zero()
        self.detail = '视觉+雷达联合避障：停车并取消当前 Nav2 目标'
        if self.goal_handle and self.cancel_future is None:
            try:
                self.cancel_future = self.goal_handle.cancel_goal_async()
            except Exception:
                self._joint_cancel_done = True
        self._reply(request, dict(running=True, accepted=True,
                                  goal_state='joint_stopping', motion_active=True))

    def _step_joint_avoid(self, now):
        joint = getattr(self, '_joint', None)
        if joint is None:
            return
        if self.goal_state == 'joint_stopping':
            self._zero()
            if not self._joint_cancel_done or now < self._joint_start_at:
                return
            pose = self._pose()
            if pose is None:
                self._joint_view = dict(joint.snapshot(), failed='避障开始时定位不可用')
                self._revoke('联合避障失败：定位不可用')
                return
            self._joint_view = joint.begin(pose, now)
            self.goal_state = 'joint_avoid'
        if self.goal_state != 'joint_avoid':
            return
        if int(self.lease.get('epoch', -1)) > self.goal_epoch:
            self._revoke('联合避障被新的控制操作取消')
            return
        if not self.lease.get('allow') or now > self.lease.get('expires', 0.):
            self._zero()
            self.detail = '联合避障暂停：等待控制租约恢复'
            return
        if self._traffic_holds():
            joint.extend_deadline(now)
            self._zero()
            self.detail = '联合避障暂停：等待红绿灯或其他交通联锁放行'
            return
        pose = self._pose()
        if pose is None:
            self._zero()
            if not self._joint_pose_wait_at:
                self._joint_pose_wait_at = now
            joint.extend_deadline(now)
            self.detail = '联合避障暂停：等待定位数据恢复'
            if now - self._joint_pose_wait_at > 5.:
                self._revoke('联合避障失败：定位数据中断超过 5 秒')
            return
        self._joint_pose_wait_at = 0.
        self._joint_view = joint.update(pose, now)
        view = self._joint_view
        if view.get('failed'):
            self._zero()
            self._revoke('联合避障失败：' + str(view['failed']))
            return
        command = view.get('command') or (0., 0., 0.)
        from geometry_msgs.msg import Twist
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = command
        self.base.publish(message)
        self.last_sent = any(command)
        self.detail = '视觉+雷达联合避障 %d/%d：%s' % (
            int(view.get('index', 0)) + 1, int(view.get('count', 7)),
            view.get('step') or '准备')
        if view.get('done'):
            self._zero()
            self._joint = None
            self.goal_state = 'joint_resuming'
            self._resume_after_joint_avoid(now)

    def _resume_after_joint_avoid(self, now):
        pose = self._pose()
        path = list(self._resume_path or self.path)
        target = self._resume_target
        if pose is None or not path or target is None:
            self._revoke('联合避障完成，但当前定位或剩余路线不可用')
            return
        index = min(range(len(path)), key=lambda i: math.dist(pose[:2], path[i][:2]))
        remaining = path[index:]
        while len(remaining) > 1 and not self._ahead(pose, remaining[0]):
            remaining.pop(0)
        self.goal_state = 'joint_resuming'
        self.detail = '联合避障完成，正在从当前位置接回剩余路线'
        self._check_road(dict(
            epoch=self.goal_epoch, internal_resume=True,
            request_id=uuid.uuid4().hex, pass_cost=254,
            verify_path=False), [pose] + remaining)

    def _write_state(self):
        pose = self._pose()
        ready = self._ready()
        running = bool(self.launch and self.launch.poll() is None and not self.quitting)
        atomic(self.root / 'state.json', dict(connected=True, running=running, owned=running,
               ready=ready, localized=self._localized(), pose=pose, goal_state=self.goal_state,
               ready_reasons=self._ready_reasons(),
               motion_stopped=not (self.goal_handle or self.last_sent or
                                   self.goal_state in ('accepted','navigating','canceling','paused',
                                                       'joint_stopping','joint_avoid','joint_resuming')),
               motion_active=self.goal_state in ('accepted','navigating','canceling','paused',
                                                 'joint_stopping','joint_avoid','joint_resuming'),
               path=self.path, distance_remaining=self.distance_remaining,
               avoid=dict(enabled=bool(getattr(self, '_guard', None)),
                          **getattr(self, '_avoid_view', dict(blocked=False, distance=None, since=0.))),
               joint_avoid=dict(self._joint_view),
               route_id=getattr(self,'route_id',None),blocked_at=getattr(self,'blocked_at',None),
               detail=self.detail, temporary_paths=[str(self.root / name) for name in
                 ('owner.json','lease.json','intent.lock','runtime.py','config_builder.py',
                  'navigation.launch.py','joint_avoidance.py','map.yaml','map.pgm','nav2.yaml','state.json',
                  'supervisor.log','nav2.log')]))

    def _zero(self):
        from geometry_msgs.msg import Twist
        self.base.publish(Twist())
        self.last_sent = False

    def _revoke(self, reason='导航已取消'):
        active = self.goal_state in ('accepted','navigating','planning','paused',
                                     'checking_blockage','canceling',
                                     'joint_stopping','joint_avoid','joint_resuming')
        if active and reason:
            # Keep the real cause: Nav2 reports the cancel itself as a plain
            # cancelled goal, which would otherwise hide a lease/health failure.
            self.revoke_reason = reason
        self._resume_path = None
        self._resume_target = None
        self._traffic_paused = False
        self._pause_source = ''
        self._joint = None
        self._joint_request = None
        self._joint_cancel_done = True
        self._joint_pose_wait_at = 0.
        self._joint_view = dict(done=False, failed="", phase="idle", index=-1,
                                count=7, step="", command=None, progress=0.)
        self.revoked_epoch = max(self.revoked_epoch, self.goal_epoch)
        if self.goal_handle:
            try:
                if self.cancel_future is None:
                    self.cancel_future = self.goal_handle.cancel_goal_async()
            except Exception:
                pass
        if self.goal_state in ('accepted','navigating','planning','paused',
                               'checking_blockage','joint_stopping',
                               'joint_avoid','joint_resuming'):
            self.goal_state = 'canceling' if self.goal_handle else 'canceled'
        self.command = None
        if self.last_sent or self.goal_handle:
            self._zero()
        self.detail = reason

    def _lease_grants_goal(self, now):
        return bool(self.goal_epoch > self.revoked_epoch and self.lease.get('allow') and
                    int(self.lease.get('epoch', -1)) == self.goal_epoch and
                    now <= self.lease.get('expires', 0.))

    def _traffic_holds(self):
        return bool(self.lease.get('paused') and self.lease.get('traffic_enabled', True))

    def _pause_motion(self, reason, source):
        """Stop the relay and suspend Nav2 so its progress timer cannot expire.

        Retain this goal's target and authorization epoch. Explicit stop, a new
        control epoch or shutdown clears the retained target. A heartbeat
        timeout, failed localization or missing sensor is recoverable.
        ``source`` identifies the current hold.
        """
        if self.goal_state == 'paused' and getattr(self, '_pause_source', '') == source:
            self.command = None
            self._zero()
            self.detail = reason
            return
        self._traffic_paused = True
        self._pause_source = source
        self.goal_state = 'paused'
        self.command = None
        self._zero()
        self.detail = reason
        if self.goal_handle and self.cancel_future is None:
            try:
                self.cancel_future = self.goal_handle.cancel_goal_async()
            except Exception:
                self._revoke('暂停导航失败，已取消；需重新点击开始')

    def _pause_for_traffic(self):
        self._pause_motion(self.lease.get('pause_reason') or '正前方红灯，导航等待通行', 'traffic')

    def _resume_motion(self, now):
        if not getattr(self, '_traffic_paused', False):
            return
        if getattr(self, 'quitting', False) or self.goal_epoch <= self.revoked_epoch:
            self._revoke('等待期间' + self._drive_failure_detail(now))
            return
        lease_epoch = int(self.lease.get('epoch', -1))
        if lease_epoch > self.goal_epoch or not self.lease.get('allow'):
            self._revoke('等待期间' + self._drive_failure_detail(now))
            return
        if not self._lease_grants_goal(now):
            # The car is already stopped. Keep the route while a weak link
            # renews the same, still-authorized epoch; no expired grant is used.
            self._zero()
            self.detail = '导航保持暂停：控制租约暂不可用，恢复后沿剩余路线自动继续'
            return
        if not self._ready():
            # The car is already safely paused. A transient scan/pose/odom gap
            # must not discard the retained goal; keep zero velocity and retry
            # when the sensor health recovers.
            self._zero()
            self.detail = '导航保持暂停：定位或传感器暂不可用，恢复后自动继续'
            return
        if self._traffic_holds():
            return
        guard = getattr(self, '_guard', None)
        if getattr(self, '_pause_source', '') == 'obstacle' and guard and guard.blocked:
            return
        if self.goal_handle or getattr(self, '_navigation_accept_pending', False):
            return
        target = self._resume_target
        if target is None:
            self._revoke('暂停目标已失效，请重新点击开始导航')
            return
        self._traffic_paused = False
        self._pause_source = ''
        try:
            path=getattr(self,'_resume_path',None)
            if path:
                pose=self._pose(); index=min(range(len(path)),key=lambda i:math.dist(pose[:2],path[i][:2]))
                remaining=list(path[index:])
                # The nearest point can sit behind the body; keeping it would make
                # _check_road read the resume as a backwards start and kill the
                # retained goal exactly when the road has just cleared.
                while len(remaining)>1 and not self._ahead(pose,remaining[0]):
                    remaining.pop(0)
                self._check_road(dict(epoch=self.goal_epoch,internal_resume=True),[pose]+remaining)
            else:self._navigate(dict(epoch=self.goal_epoch, internal_resume=True), target)
        except Exception:
            self._revoke('恢复导航失败，已取消；需重新点击开始')

    @staticmethod
    def _ahead(pose, point):
        """True when ``point`` is not behind the car's current heading."""
        dx, dy = point[0]-pose[0], point[1]-pose[1]
        if math.hypot(dx, dy) < .01:
            return True
        angle = math.atan2(math.sin(math.atan2(dy, dx)-pose[2]), math.cos(math.atan2(dy, dx)-pose[2]))
        return abs(angle) <= math.pi/2

    def _path_deviation(self):
        """Return the current lateral distance from the submitted route."""
        pose = self._pose()
        path = getattr(self, 'path', ())
        if not pose or len(path) < 2:
            return None
        try:
            from path_rules import project_polyline
        except ImportError:
            from carapp.core.navigation_path import project_polyline
        try:
            _arc_length, gap = project_polyline(path, pose[0], pose[1])
        except Exception:
            return None
        return float(gap) if math.isfinite(float(gap)) else None

    def _hold_if_off_path(self, now):
        """Pause and reattach to the retained route after sustained deviation."""
        gap = self._path_deviation()
        if gap is None or gap <= PATH_DEVIATION_LIMIT:
            self._deviation_since = 0.
            return False
        if not self._deviation_since:
            self._deviation_since = now
        if (gap < PATH_DEVIATION_HARD_LIMIT
                and now - self._deviation_since < PATH_DEVIATION_HOLD_SECONDS):
            return False
        self._deviation_since = 0.
        self._pause_motion(
            "车辆偏离既定路线 %.2f m，已停车并准备从当前位置重新接入剩余路线" % gap,
            'deviation')
        return True

    def _resume_after_traffic(self, now):
        self._resume_motion(now)

    def _drive(self):
        from geometry_msgs.msg import Twist
        now = time.monotonic()
        if self.goal_state in ('joint_stopping', 'joint_avoid', 'joint_resuming'):
            return
        if self.goal_state == 'navigating' and self._hold_if_off_path(now):
            return
        if self.goal_state in ('accepted','navigating','paused') and self._traffic_holds():
            if not self._lease_grants_goal(now):
                if (self.goal_epoch <= self.revoked_epoch
                        or int(self.lease.get('epoch', -1)) > self.goal_epoch
                        or not self.lease.get('allow')):
                    self._revoke(self._drive_failure_detail(now))
                elif self.goal_state == 'navigating':
                    self._pause_for_recovery(now)
                else:
                    self._zero()
                    self.detail = '红绿灯等待中：控制租约暂不可用，恢复后自动继续'
            elif self._ready():
                self._pause_for_traffic()
            else:
                # Traffic already requires a stop. Preserve the goal while the
                # sensor is temporarily stale, then resume the normal red-light
                # state machine once readiness returns.
                self._zero()
                self.detail = '红绿灯等待中：定位或传感器暂不可用，恢复后自动继续'
            return
        allowed = (self.goal_state == 'navigating' and self.goal_handle and
                   self.goal_epoch > self.revoked_epoch and self.lease.get('allow') and
                   int(self.lease.get('epoch',-1)) == self.goal_epoch and
                   now <= self.lease.get('expires',0.) and self._ready())
        if self.goal_state == 'navigating' and not allowed:
            if not self._pause_for_recovery(now):
                self._revoke(self._drive_failure_detail(now))
        if allowed and self.command is not None and now - self.command_at < .35:
            command = self.command
            limit = self.lease.get('traffic_speed_limit') if self.lease.get('traffic_enabled') else None
            if limit is not None:
                try:
                    limit = float(limit)
                    if not math.isfinite(limit) or not 0. < limit <= .15:
                        raise ValueError('交通场景速度限制无效')
                except (ValueError, TypeError):
                    self._revoke('交通场景速度限制无效，导航已停止')
                    return
                speed = math.hypot(command[0], command[1])
                ratio = min(1., limit / speed) if speed else 1.
                command = tuple(value * ratio for value in command)
            guard = getattr(self, '_guard', None)
            if guard:
                # Approach ramp: never arrive at the stop distance at full speed,
                # and never rotate in place while the corridor is blocked.
                scale = guard.speed_scale
                if scale < 1.:
                    command = tuple(value * scale for value in command)
            message = Twist()
            message.linear.x, message.linear.y, message.angular.z = command
            self.base.publish(message)
            self.last_sent = any(command)
        elif self.last_sent:
            self._zero()

    def _maintain(self):
        now = time.monotonic()
        if self.goal_state=='checking_blockage' and now>getattr(self,'_blockage_deadline',0.):
            self._pause_blocked('道路受阻检查超时，已停车；净空恢复后自动继续')
        try:
            lease = json.loads((self.root / 'lease.json').read_text())
            if int(lease['epoch']) >= int(self.lease['epoch']):
                self.lease = lease
        except (OSError, ValueError, KeyError):
            self._revoke('导航控制租约无效')
        if self.goal_state in ('accepted','navigating','paused') and (
                int(self.lease.get('epoch',-1)) > self.goal_epoch or
                not self.lease.get('allow')):
            if int(self.lease.get('epoch',-1)) > self.goal_epoch:
                reason='控制租约已被新的操作取代，导航已停止；请重新点击开始导航'
            else:
                reason='控制许可已撤销（如点了停止或切换到别的功能），导航已停止'
            self._revoke(reason)
        elif (self.goal_state in ('accepted','navigating')
              and now > self.lease.get('expires',0.)):
            self._pause_for_recovery(now)
        if now - self.lease.get('at',0.) > 90.:
            self.quitting = True
        if self.launch and self.launch.poll() is not None:
            self._revoke('Nav2 进程已退出')
            self.quitting = True
        self._drive_avoidance(now)
        self._step_joint_avoid(now)
        self._resume_after_traffic(now)
        self._flush_pending_initial(now)
        for path in sorted(self.root.glob('*.request.json'))[:8]:
            try:
                request = json.loads(path.read_text())
                path.unlink()
                self._request(request)
            except Exception as exc:
                try:
                    self._reply(dict(request_id=path.name.split('.')[0]), error=str(exc))
                except Exception:
                    pass
        for key, pending in list(self.pending.items()):
            if pending['deadline'] < now:
                if pending.get('handle'):
                    pending['handle'].cancel_goal_async()
                self._reply(pending['request'], error='导航计算超时；请重新发起')
                self.pending.pop(key, None)
        if self.launch_log and self.launch_log.tell() > 2097152:
            self.launch_log.seek(0)
            self.launch_log.truncate()

    def _reply(self, request, result=None, error=None):
        if request.get('internal_resume'):
            return
        atomic(self.root / (request['request_id'] + '.reply.json'),
               dict(result=result or {}, error=error))

    def _stamped(self, x, y, yaw):
        from geometry_msgs.msg import PoseStamped
        message = PoseStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y = x, y
        message.pose.orientation.z, message.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return message

    def _initial_active(self):
        return all(self.lifecycle_state.get(name, (0, 0))[0] == 3 for name in ('amcl', 'map_server'))

    def _publish_initial(self, target):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        message = PoseWithCovarianceStamped()
        stamped = self._stamped(*target)
        message.header = stamped.header
        message.pose.pose = stamped.pose
        message.pose.covariance[0] = message.pose.covariance[7] = .04
        message.pose.covariance[35] = .07
        self.pose_requested_at = time.monotonic()
        self.pose_covariance_ok = False
        self.pose_publisher.publish(message)
        self.path = []
        self.detail = '初始位置已提交，等待 AMCL 确认；可低速遥控辅助定位'

    def _flush_pending_initial(self, now):
        pending = getattr(self, '_pending_initial', None)
        if not pending:
            return
        target, queued_at = pending
        if self._initial_active():
            self._pending_initial = None
            self._publish_initial(target)
        elif now - queued_at > 30.:
            self._pending_initial = None
            self.detail = '地图与定位服务仍未激活；请稍后重新标定当前位置'

    def _request(self, request):
        operation = request['op']
        values = request.get('values', {})
        epoch = int(request['epoch'])
        if operation == 'cancel':
            self._explicitly_stopped = True
            self._revoke()
            # Relay is disabled immediately; the future result confirms Nav2's
            # cancellation separately. Until then goal_state remains canceling.
            if self.goal_handle:
                future = self.cancel_future or self.goal_handle.cancel_goal_async()
                self.goal_state = 'canceling'
                def canceled(done):
                    try:
                        if done.result().return_code != 0:
                            raise RuntimeError('Nav2尚未确认取消；车轮输出已关闭')
                        self.goal_handle = None
                        self.cancel_future = None
                        self.goal_state = 'canceled'
                        self._reply(request, dict(running=True, canceled=True, goal_state='canceled'))
                    except Exception as exc:
                        self._reply(request, error=str(exc))
                future.add_done_callback(canceled)
            else:
                self._reply(request, dict(running=True, canceled=True, goal_state='canceled'))
            return
        if operation in ('plan','navigate') and self.goal_handle:
            raise RuntimeError('请先等待当前导航结束或取消')
        if operation=='follow_path':
            import hashlib,re
            if self.goal_handle or self._navigation_accept_pending:raise RuntimeError('当前导航尚未结束')
            name=values['path_file']
            if not re.fullmatch(r'route_[a-f0-9]{32}\.json',name):raise ValueError('路径文件名无效')
            path=self.root/name
            if path.is_symlink() or path.stat().st_size>1048576:raise ValueError('路径文件无效')
            raw=path.read_bytes();path.unlink()
            if hashlib.sha256(raw).hexdigest()!=values['sha256']:raise ValueError('路径校验失败')
            payload=json.loads(raw)
            if payload['project_id']!=json.loads((self.root/'project.json').read_text())['id']:raise ValueError('路径与工程不匹配')
            self._check_road(dict(request,pass_cost=payload.get('pass_cost',253)),payload['points']);return
        if operation == 'joint_avoid':
            self._start_joint_avoid(request)
            return
        target = tuple(float(values[name]) for name in ('x','y','yaw'))
        if not all(math.isfinite(value) for value in target):
            raise ValueError('目标坐标必须是有限数值')
        start = start_pose(values)
        if operation == 'initial_pose':
            if self.goal_handle:
                raise RuntimeError('导航期间不能重设定位')
            if self._initial_active():
                self._publish_initial(target)
                self._reply(request, dict(running=True, localized=False, ready=False))
            else:
                # AMCL and the map server activate a few seconds after the launch
                # starts; queue the seed instead of failing the whole session.
                self._pending_initial = (target, time.monotonic())
                self.detail = '地图与定位服务正在激活；初始位置已排队，激活后自动提交'
                self._reply(request, dict(running=True, localized=False, ready=False, queued=True))
            return
        if not self._ready():
            raise RuntimeError('导航尚未就绪：请确认初始位置、定位、雷达与 Nav2 生命周期')
        if epoch < int(self.lease.get('epoch',0)) or epoch <= self.revoked_epoch:
            raise RuntimeError('该导航请求已被停止操作作废')
        if operation == 'plan':
            self._plan(request, target, start)
        elif operation == 'navigate':
            self._navigate(request, target)
        else:
            raise ValueError('Unknown runtime operation')

    def _plan(self, request, target, start=None):
        # plan only computes a path. With an explicit start the planner previews
        # a route from a chosen road-network node while the car stays still.
        from nav2_msgs.action import ComputePathToPose
        goal = ComputePathToPose.Goal()
        goal.goal = self._stamped(*target)
        goal.planner_id = 'GridBased'
        goal.use_start = start is not None
        if start is not None:
            goal.start = self._stamped(*start)
        key = request['request_id']
        self.pending[key] = dict(request=request, deadline=time.monotonic()+16., handle=None)
        future = self.planner.send_goal_async(goal)
        def accepted(done):
            handle = done.result()
            if key not in self.pending:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.pending.pop(key, None)
                self._reply(request, error='规划器拒绝目标点')
                return
            self.pending[key]['handle'] = handle
            def complete(result):
                if key not in self.pending:
                    return
                self.pending.pop(key, None)
                try:
                    answer = result.result()
                    if answer.status != 4:
                        raise RuntimeError('没有找到可通行路径，请调整目标或地图')
                    self._path(answer.result.path)
                    if len(self.path) < 2:
                        raise RuntimeError('规划路径为空或过短')
                    length = sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(self.path,self.path[1:]))
                    self._reply(request, dict(path=self.path, length=length, running=True, ready=self._ready()))
                except Exception as exc:
                    self._reply(request, error=str(exc))
            handle.get_result_async().add_done_callback(complete)
        future.add_done_callback(accepted)

    def _navigate(self, request, target, path=None):
        from nav2_msgs.action import NavigateToPose
        if path:
            self._explicitly_stopped = False
            from nav2_msgs.action import FollowPath
            from nav_msgs.msg import Path as RosPath
            goal=FollowPath.Goal();goal.path=RosPath();goal.path.header=self._stamped(*path[0]).header
            goal.path.poses=[self._stamped(*point) for point in path]
            goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
            self.path=list(path)
        else:
            goal = NavigateToPose.Goal()
            goal.pose = self._stamped(*target)
        self._resume_path=path
        self.route_id=uuid.uuid4().hex if path else None;self.blocked_at=None
        epoch = int(request['epoch'])
        self.goal_epoch = epoch
        self._resume_target = target
        self._deviation_since = 0.
        if getattr(self, '_pause_source', '') == 'obstacle':
            # A fresh route supersedes an obstacle stop; the guard re-evaluates
            # the new corridor on its next tick and pauses again if it is blocked.
            self._traffic_paused = False
            self._pause_source = ''
        self._navigation_accept_pending = True
        self.goal_state = 'accepted'
        self.command = None
        future = (self.follower if path else self.navigator).send_goal_async(goal, feedback_callback=self._feedback)
        def accepted(done):
            try:
                handle = done.result()
                self._navigation_accept_pending = False
                if not handle.accepted:
                    raise RuntimeError('Nav2拒绝导航目标')
                self.goal_handle = handle
                self.cancel_future = None
                if epoch <= self.revoked_epoch or int(self.lease.get('epoch',-1)) > epoch:
                    self._revoke()
                    self._reply(request, error='导航已取消，未开始行驶')
                else:
                    self.revoke_reason = ''
                    self.goal_state = 'navigating'
                    self.detail = '正在沿已验证道路路径行驶；遇阻停车' if path else '正在导航；动态障碍出现时 Nav2 将重新规划'
                    if self._traffic_holds() or self._traffic_paused:
                        self._pause_for_traffic()
                    self._reply(request, dict(running=True, accepted=True, goal_state=self.goal_state))
                def finished(result):
                    if self.goal_handle is not handle:
                        return
                    if (getattr(self, '_joint', None) is not None
                            and self.goal_state in ('joint_stopping', 'joint_avoid')):
                        self.goal_handle = None
                        self.cancel_future = None
                        self.command = None
                        self._joint_cancel_done = True
                        self._zero()
                        return
                    if self.goal_epoch != epoch:
                        return
                    try:
                        code = result.result().status
                    except Exception:
                        code = None
                    if (code == 5 and getattr(self, '_traffic_paused', False)
                            and self._resume_target is not None):
                        # This was our deliberate pause (traffic, obstacle or
                        # health), not completion of the user's goal. In
                        # particular, an expired heartbeat must not turn the
                        # cancellation acknowledgement into a permanent abort.
                        self.goal_handle = None
                        self.cancel_future = None
                        self.command = None
                        self.goal_state = 'paused'
                        self._zero()
                        return
                    try:
                        if code is None:
                            raise RuntimeError('导航结果读取失败')
                        self.goal_state = {4:'succeeded',5:'canceled',6:'aborted'}.get(code,'error')
                        self.detail = {'succeeded':'已到达目标点',
                                       'canceled':self.revoke_reason or '导航已取消',
                                       'aborted':'导航失败，请检查通路或定位'}.get(self.goal_state,'导航异常结束')
                    except Exception:
                        self.goal_state, self.detail = 'error', '导航结果读取失败'
                    # A path goal that Nav2 aborts on its own is usually "the
                    # road is blocked", not a finished intent: keep the target,
                    # the remaining path and the motion grant so the corridor
                    # guard can resume once the way is clear again.
                    blocked_abort = bool(code == 6 and path and getattr(self, 'avoid_enabled', False))
                    if not blocked_abort:
                        if code == 4:
                            self._explicitly_stopped = True
                        self.revoked_epoch = max(self.revoked_epoch,epoch)
                        self._resume_target = None
                        self._resume_path = None
                    self._traffic_paused = False
                    self._pause_source = ''
                    self.goal_handle = None
                    self.cancel_future = None
                    self.command = None
                    if self.last_sent:
                        self._zero()
                    if blocked_abort:
                        self._inspect_blockage(epoch,path)
                handle.get_result_async().add_done_callback(finished)
            except Exception as exc:
                self._navigation_accept_pending = False
                self.goal_state = 'error'
                self._revoke(str(exc))
                self._reply(request,error=str(exc))
        future.add_done_callback(accepted)

    def _feedback(self, message):
        distance = float(getattr(message.feedback,'distance_remaining',getattr(message.feedback,'distance_to_goal',float('nan'))))
        if math.isfinite(distance):
            self.distance_remaining = distance

    def close(self):
        self.quitting = True
        self._revoke('导航服务已结束')
        if self.launch:
            # launch shares our owner process group. SIGINT sent by the owner
            # RPC reaches every child; lease expiry explicitly signals it too.
            try:
                self.launch.send_signal(signal.SIGINT)
                self.launch.wait(timeout=5)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    self.launch.terminate()
                    self.launch.wait(timeout=2)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
        self._write_state()
        self.node.destroy_node()
        if self.launch_log:
            self.launch_log.close()


def main():
    import rclpy
    root, token, speed, vendor = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), sys.argv[4]
    avoid = json.loads(sys.argv[5]) if len(sys.argv) > 5 and sys.argv[5].strip() else {}
    runtime = None
    rclpy.init(args=['--ros-args','--disable-external-lib-logs'])
    try:
        runtime = NavigationRuntime(root, token, speed, vendor, avoid)
        runtime._write_state()
        while rclpy.ok() and not runtime.quitting:
            rclpy.spin_once(runtime.node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        atomic(root/'state.json', dict(running=False, ready=False, startup_error=str(exc), detail=str(exc)))
        raise
    finally:
        try:
            if runtime:
                runtime.close()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            # Every launched ROS child stays in this private process group.
            # Collect descendants even if ros2 launch has already exited. This
            # check prevents use outside the specifically owned session process.
            if os.getpgid(os.getpid()) == os.getpid() and os.environ.get('CARAPP_NAV_OWNER') == token:
                signal.signal(signal.SIGTERM,signal.SIG_DFL)
                os.killpg(os.getpid(),signal.SIGTERM)


if __name__ == '__main__':
    main()
