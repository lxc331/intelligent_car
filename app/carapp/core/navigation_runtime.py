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
OWNER_IDLE_GOAL_STATES = frozenset((
    'idle', 'succeeded', 'canceled', 'aborted', 'failed',
    'rejected', 'stopped', 'error', 'blocked',
))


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
    from drive_speed import MAX_DRIVE_SPEED, navigation_speed
    from route_speed import BEND_SPEED, RouteBends, SpeedRamp, checked_turn_profile
    from road_runtime import RoadRuntime
    from loop_runtime import LoopRuntime
    from joint_runtime import JointRuntime, front_range
    from joint_curve import LASER_TO_CENTRE, advance_route
except ModuleNotFoundError:
    from carapp.core.drive_speed import MAX_DRIVE_SPEED, navigation_speed
    from carapp.core.route_speed import BEND_SPEED, RouteBends, SpeedRamp, checked_turn_profile
    from carapp.core.sandbox_runtime import RoadRuntime
    from carapp.core.loop_runtime import LoopRuntime
    from carapp.core.joint_runtime import JointRuntime, front_range
    from carapp.core.joint_curve import LASER_TO_CENTRE, advance_route


class NavigationRuntime(RoadRuntime, JointRuntime, LoopRuntime):
    _road_trace = None

    def __init__(self, root, token, speed, vendor_dir, avoid=None):
        import rclpy
        from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry, Path as RosPath
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import ComputePathToPose, NavigateToPose, FollowPath
        from nav2_msgs.srv import GetCostmap
        from rcl_interfaces.srv import SetParameters
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        self.root, self.token, self.speed = root, token, speed
        self.rclpy = rclpy
        self.node = rclpy.create_node('carapp_navigation_owner_' + token)
        self.base = self.node.create_publisher(Twist, '/controller/cmd_vel', 10)
        self._speed_clients = {
            'controller': self.node.create_client(
                SetParameters, '/controller_server/set_parameters'),
            'smoother': self.node.create_client(
                SetParameters, '/velocity_smoother/set_parameters'),
        }
        self._parameter_speed = float(speed)
        self._speed_update = None
        self._speed_retry_at = 0.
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
        self._road_tracking = None
        if (root/'keepout.yaml').exists():
            if __package__:
                from .road_tracking import RoadTracking
                from .road_trace import RoadTrace
            else:
                from road_tracking import RoadTracking
                from road_trace import RoadTrace
            self._road_tracking = RoadTracking()
            self._road_trace = RoadTrace(root)
            prefix = '/carapp_nav_' + token
            self._smoother_input = self.node.create_publisher(Twist, prefix + '/raw_cmd_vel', 1)
            self.node.create_subscription(Twist, prefix + '/pursuit_cmd_vel', self._pursuit, 1)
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
        self._route_bends = None
        self._bend_distance = None
        self._bend_approach = None
        self._speed_ramp = SpeedRamp()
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
        # Compatible with older desktop clients, but the generic corridor
        # guard is removed; joint vision+radar avoidance owns obstacle maneuvers.
        self._avoid_view = dict(blocked=False, distance=None, since=0.)
        self._load_joint_base_grid()
        self._reset_joint()
        self._navigation_accept_pending = False
        self.detail = '导航服务启动中；请标记小车初始位置与朝向'
        self.pending = {}
        self.quitting = False
        self.launch = None
        self.launch_log = None
        self._prepare(vendor_dir)
        self.node.create_timer(.05, self._maintain)
        self.node.create_timer(self._road_tracking.period if self._road_tracking else .10, self._drive)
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
        # Joint tracking uses base_footprint, not the laser or rectangle centre.
        self._joint_centre = translation.x + c * LASER_TO_CENTRE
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
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == getattr(self, '_scan_stamp', None):
            return
        self._scan_stamp = stamp
        self.scan_at = time.monotonic()
        self.laser_frame = message.header.frame_id.lstrip('/')
        self._joint_range = front_range(message) if self.laser_frame == 'lidar_frame' else None

    def _odom(self, message):
        self.odom_at = time.monotonic()
        road = getattr(self, '_road_tracking', None)
        if road:
            road.odometry = None
            try:
                stamp = message.header.stamp
                age = (self.node.get_clock().now().nanoseconds -
                       (stamp.sec * 1000000000 + stamp.nanosec)) / 1e9
                twist = message.twist.twist
                if age >= -.02 and math.isfinite(twist.linear.x) and math.isfinite(twist.angular.z):
                    road.odometry = (self.odom_at - max(0., age), twist.linear.x, twist.angular.z)
            except (AttributeError, TypeError, ValueError, OverflowError):
                pass  # No prediction without a usable, timestamped body twist.

    def _pursuit(self, message):
        """Sandbox controller -> predictive unwind -> private velocity smoother.

        This callback never writes to the base. The existing _drive relay is
        still the only way for a smoothed navigation command to reach it.
        """
        from geometry_msgs.msg import Twist
        now = time.monotonic()
        if (self.goal_state not in ('navigating', 'joint_resuming')
                or not self.goal_handle or not self._lease_grants_goal(now)
                or self._traffic_holds() or self.quitting):
            self._smoother_input.publish(Twist())
            return
        v, w = message.linear.x, message.angular.z
        if not all(math.isfinite(x) for x in (v, message.linear.y, w)):
            self._smoother_input.publish(Twist())
            self._revoke('导航速度包含非法数值')
            return
        if self._resume_path and self.goal_state == 'navigating':
            if self._road_trace:
                self._road_trace.pursuit = now, v, w
            message.angular.z = self._road_tracking.steer(
                self._route_bends, self._joint_route_index, self._pose(), self.speed, v, w, now)
        self._smoother_input.publish(message)

    # AMCL 收敛得很好时，协方差会因浮点误差掉到 0 以下（现场实测 -7.6e-14）。
    # 负数没有物理意义，按 0 处理；否则会被判成「定位未就绪」，PC 随后取消导航，
    # 现场表现就是「雷达定位在动、车却一步不走」。
    COVARIANCE_FLOOR = -1e-9

    def _amcl(self, message):
        covariance = list(message.pose.covariance)
        floor = self.COVARIANCE_FLOOR
        self.pose_covariance_ok = (len(covariance) == 36 and
                                   all(math.isfinite(x) for x in covariance) and
                                   floor <= covariance[0] <= .50 and
                                   floor <= covariance[7] <= .50 and
                                   floor <= covariance[35] <= 1.)
        self.amcl_at = time.monotonic()

    def _path(self, message):
        if getattr(self,'_resume_path',None):return
        if message.header.frame_id != 'map':
            return
        points = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in message.poses]
        if len(points) <= 20000 and all(all(math.isfinite(v) for v in point) for point in points):
            self.path = points
            self._route_bends = RouteBends(points)

    def _angular_limit(self):
        road = getattr(self, '_road_tracking', None)
        return road.angular_limit if road else .35

    def _cap_command(self, forward, turn):
        # During a live reduction the smoother may still emit the previous
        # profile. Preserve its curvature, including for a cached command.
        if self.speed < forward <= MAX_DRIVE_SPEED:
            turn *= self.speed / forward
        bound = self._angular_limit()
        return (max(0., min(self.speed, forward)), 0., max(-bound, min(bound, turn)))

    def _velocity(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            self._revoke('导航速度包含非法数值')
            return
        self.command = self._cap_command(message.linear.x, message.angular.z)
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
        recoverable_resume_errors = (
            '路径验证期间控制许可失效',
            '验证期间位置变化，请重新规划',
        )
        if (request.get('internal_resume')
                and text in recoverable_resume_errors
                and self.goal_epoch > self.revoked_epoch
                and self.lease.get('allow') and same_epoch):
            self._pause_motion(
                '联合避障接回路线时定位或控制许可暂时变化，已停车；恢复后从最新位置继续',
                'recovery')
            return
        super()._road_check_failed(request, error)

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
               avoid=dict(enabled=False,
                          **getattr(self, '_avoid_view', dict(blocked=False, distance=None, since=0.))),
               joint_avoid=dict(self._joint_view),
               loop=self._loop.snapshot() if self._loop else self._loop_result,
               route_id=getattr(self,'route_id',None),blocked_at=getattr(self,'blocked_at',None),
               detail=self.detail, temporary_paths=[str(self.root / name) for name in
                 ('owner.json','lease.json','intent.lock','runtime.py','config_builder.py',
                  'drive_speed.py','route_speed.py','loop_route.py','loop_runtime.py',
                  'navigation.launch.py','road_runtime.py','joint_avoidance.py','joint_curve.py','joint_runtime.py',
                  'path_rules.py','map.yaml','map.pgm','nav2.yaml','state.json',
                  'supervisor.log','nav2.log') + (('road_config.py','road_steering.py','road_tracking.py',
                                                   'road_trace.py','road_trace.jsonl','road_trace.jsonl.1')
                    if getattr(self, '_road_tracking', None) else ())]))
        if self._road_trace:
            self._road_trace.flush()

    def _zero(self):
        from geometry_msgs.msg import Twist
        self.base.publish(Twist())
        self.last_sent = False

    def _revoke(self, reason='导航已取消'):
        self._end_loop()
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
        self._reset_joint()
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
        if self._road_trace and active:
            self._road_trace.stop('revoked', reason)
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
        if self._road_trace:
            self._road_trace.stop(source, reason)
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
                pose = self._pose()
                profile = getattr(getattr(self, '_route_bends', None), 'profile', None)
                if profile is not None:
                    index = advance_route(path, self._joint_route_index, pose)
                else:
                    index = min(range(len(path)), key=lambda i: math.dist(pose[:2], path[i][:2]))
                # The nearest point can sit behind the body; keeping it would make
                # _check_road read the resume as a backwards start and kill the
                # retained goal exactly when the road has just cleared.
                while index < len(path)-1 and not self._ahead(pose, path[index]):
                    index += 1
                request = dict(epoch=self.goal_epoch, internal_resume=True)
                if profile is not None:
                    request['turn_profile'] = (profile[index-1] if index else '?') + profile[index:]
                    request['approach_offset'] = self._route_bends.approach_offset(index, pose)
                self._check_road(request, [pose] + list(path[index:]))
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
        self._bend_distance = None
        self._bend_approach = None
        pose = self._pose()
        path = getattr(self, 'path', ())
        if not pose or len(path) < 2:
            return None
        if getattr(self, '_resume_path', None):
            self._joint_route_index = advance_route(path, getattr(self, '_joint_route_index', 0), pose)
        try:
            from path_rules import project_polyline
        except ImportError:
            from carapp.core.navigation_path import project_polyline
        try:
            arc_length, gap = project_polyline(path, pose[0], pose[1])
        except Exception:
            return None
        bends = getattr(self, '_route_bends', None)
        if bends:
            # A retained route can cross itself. Stay on its current local leg.
            s = bends.station(self._joint_route_index, pose) if self._resume_path else arc_length
            self._bend_distance, self._bend_approach = bends.speed_preview(s)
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
            road = getattr(self, '_road_tracking', None)
            if road and self._resume_path:
                pose = self._pose()
                command = road.filter_command(self._resume_path, self._joint_route_index,
                                              pose, command, now=now)
            limit = self.lease.get('traffic_speed_limit') if self.lease.get('traffic_enabled') else None
            if limit is not None:
                try:
                    limit = float(limit)
                    if not math.isfinite(limit) or not 0. < limit <= MAX_DRIVE_SPEED:
                        raise ValueError('交通场景速度限制无效')
                except (ValueError, TypeError):
                    self._revoke('交通场景速度限制无效，导航已停止')
                    return
            ramp = getattr(self, '_speed_ramp', None)
            if ramp:
                limit = ramp.limit(now, self.speed, bend=self._bend_distance,
                                   approach=self._bend_approach,
                                   cone=self._joint_limit, other=limit, command=command[0])
            if limit is not None:
                speed = math.hypot(command[0], command[1])
                ratio = min(1., limit / speed) if speed else 1.
                command = tuple(value * ratio for value in command)
            message = Twist()
            message.linear.x, message.linear.y, message.angular.z = command
            self.base.publish(message)
            self.last_sent = any(command)
            if self._road_trace and road and self._resume_path:
                self._road_trace.sample(now, pose, self._joint_route_index, road,
                                        self.command, command, limit)
        else:
            if self.last_sent:
                self._zero()
            if allowed and self._road_trace and self._resume_path:
                self._road_trace.stop('waiting_command' if self.command is None else 'command_timeout')

    def _speed_requests(self, target):
        """Use the same speed parameters as the active controller's startup profile."""
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
        from rcl_interfaces.srv import SetParameters

        def setting(name, value):
            return Parameter(name='FollowPath.' + name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))

        road = getattr(self, '_road_tracking', None)
        if road:
            parameters = [setting('desired_linear_vel', target)]
            radius = setting('regulated_linear_scaling_min_radius', road.curve_radius(target))
            # SetParameters applies each value separately. Enlarge the radius
            # before speeding up, and lower the speed before shrinking it.
            parameters.insert(0 if target > self._parameter_speed else 1, radius)
        else:
            parameters = [setting('max_vel_x', target), setting('max_speed_xy', target)]
        smoother = Parameter(
            name='max_velocity',
            value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                double_array_value=[float(target), 0., self._angular_limit()]))
        return (SetParameters.Request(parameters=parameters),
                SetParameters.Request(parameters=[smoother]))

    def _poll_speed_update(self, now):
        update = getattr(self, '_speed_update', None)
        if not update:
            return
        done = all(future.done() for future in update['futures'])
        if not done and now < update.get('deadline', now):
            return
        applied = done
        if done:
            for future, expected in zip(update['futures'], update['counts']):
                try:
                    response = future.result()
                    applied = applied and len(response.results) == expected and all(
                        bool(item.successful) for item in response.results)
                except Exception:
                    applied = False
        if applied:
            self._parameter_speed = update['target']
        else:
            self._speed_retry_at = now + 1.
        # Even if the user already selected the previous speed again, a partial
        # write can leave the controller and smoother on different profiles.
        self._speed_dirty = not applied
        self._speed_update = None

    def _sync_navigation_speed(self, now):
        """Apply lease speed changes without cancelling the retained goal."""
        value = self.lease.get('navigation_speed')
        try:
            if value is not None:
                self.speed = navigation_speed(value)
        except (TypeError, ValueError, OverflowError):
            pass  # Ignore an invalid override, keeping the last accepted speed.
        self._poll_speed_update(now)
        speed = getattr(self, 'speed', None)
        if isinstance(speed, bool) or not isinstance(speed, (int, float)):
            return
        # A lower live cap must also cover the last cached smoother command.
        command = getattr(self, 'command', None)
        if command and command[0] > speed:
            self.command = self._cap_command(command[0], command[2])
        # During a classified turn, run RPP and the smoother at the same
        # target as the relay. Only switch at zone boundaries, never on
        # every preview sample. self.speed remains the user's cruise setting.
        bends = getattr(self, '_route_bends', None)
        if (bends is not None and bends.profile is not None and self._bend_distance == 0.
                and getattr(self, '_road_tracking', None) and self.goal_state == 'navigating'):
            speed = min(speed, BEND_SPEED)
        if (getattr(self, '_speed_update', None) is not None
                or now < getattr(self, '_speed_retry_at', 0.)
                or (not getattr(self, '_speed_dirty', False)
                    and abs(getattr(self, '_parameter_speed', speed) - speed) <= 1e-9)):
            return
        clients = getattr(self, '_speed_clients', {})
        if not clients or not all(
                client.service_is_ready() for client in clients.values()):
            return
        requests = self._speed_requests(speed)
        try:
            futures = [clients[name].call_async(request)
                       for name, request in zip(('controller', 'smoother'), requests)]
        except Exception:
            self._speed_dirty = True
            self._speed_retry_at = now + 1.
            return
        counts = (2, 1)
        self._speed_update = dict(target=speed, futures=futures, counts=counts, deadline=now + 2.)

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
        self._sync_navigation_speed(now)
        road = getattr(self, '_road_tracking', None)
        if road:
            if self.goal_state not in ('accepted', 'navigating', 'joint_resuming', 'joint_avoid'):
                road.begin()
            road.sync(self._speed_clients['controller'], now)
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
        if self._owner_idle_expired(now):
            self.quitting = True
        if self.launch and self.launch.poll() is not None:
            self._revoke('Nav2 进程已退出')
            self.quitting = True
        self._step_loop(now)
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

    def _owner_idle_expired(self, now):
        """Retire only an owner that has no recoverable navigation goal."""
        return (now - self.lease.get('at', 0.) > 90.
                and self.goal_state in OWNER_IDLE_GOAL_STATES)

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
            profile = checked_turn_profile(payload.get('turn_profile'), payload['points'])
            self._loop_request(dict(request, pass_cost=payload.get('pass_cost', 253),
                                    turn_profile=profile), payload)
            return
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
        joint_resume = bool(request.get('joint_resume'))
        refill = request.get('refill')
        if not request.get('internal_resume'):
            self._loop = request.get('loop')
            self._loop_result = None
            self._reset_joint()
            self._explicitly_stopped = False
        if not refill:
            self._joint_route_index = 0
        road = getattr(self, '_road_tracking', None)
        if road and not refill:
            road.begin(moving=joint_resume)
        if path:
            self._explicitly_stopped = False
            from nav2_msgs.action import FollowPath
            from nav_msgs.msg import Path as RosPath
            goal=FollowPath.Goal();goal.path=RosPath();goal.path.header=self._stamped(*path[0]).header
            goal.path.poses=[self._stamped(*point) for point in path]
            goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
            if not refill:
                self.path=list(path)
        else:
            goal = NavigateToPose.Goal()
            goal.pose = self._stamped(*target)
        if not refill:
            self._resume_path=path
            self._route_bends = RouteBends(
                path or getattr(self, 'path', ()), request.get('turn_profile'),
                approach_offset=request.get('approach_offset', 0.),
                approach_tail=self._loop.window.approach_tail if self._loop else None)
            self._bend_distance = None
            self._bend_approach = None
            self._speed_ramp = SpeedRamp()
            self.route_id=uuid.uuid4().hex if path else None;self.blocked_at=None
            self._resume_target = target
            self._deviation_since = 0.
        epoch = int(request['epoch'])
        self.goal_epoch = epoch
        if getattr(self, '_pause_source', '') == 'obstacle':
            # A fresh route supersedes an obstacle stop; the guard re-evaluates
            # the new corridor on its next tick and pauses again if it is blocked.
            self._traffic_paused = False
            self._pause_source = ''
        self._navigation_accept_pending = True
        if not refill:
            self.goal_state = 'joint_resuming' if joint_resume else 'accepted'
            self.command = None
        future = (self.follower if path else self.navigator).send_goal_async(goal, feedback_callback=self._feedback)
        def accepted(done):
            stale = refill is not None and self._refill is not request
            try:
                handle = done.result()
                if stale:
                    if handle.accepted:
                        handle.cancel_goal_async()
                    return
                self._navigation_accept_pending = False
                if not handle.accepted:
                    raise RuntimeError('Nav2拒绝导航目标')
                if refill and not self._accept_refill(request, handle):
                    return
                self.goal_handle = handle
                self.cancel_future = None
                if epoch <= self.revoked_epoch or int(self.lease.get('epoch',-1)) > epoch:
                    self._revoke()
                    self._reply(request, error='导航已取消，未开始行驶')
                else:
                    self.revoke_reason = ''
                    self.goal_state = 'joint_resuming' if joint_resume else 'navigating'
                    if joint_resume:
                        self._joint_accepted_at = time.monotonic()
                        self.command = None
                    self.detail = '正在沿已验证道路路径行驶' if path else '正在导航'
                    if not joint_resume and (self._traffic_holds() or self._traffic_paused):
                        self._pause_for_traffic()
                    self._reply(request, dict(running=True, accepted=True, goal_state=self.goal_state))
                def finished(result):
                    if self.goal_handle is not handle:
                        return
                    if self._refill and self._refill['previous'] is handle:
                        # Preemption may retire the old action before the new ACK.
                        self._refill['retired'] = True
                        return
                    if self._joint is not None and handle is self._joint_old_handle:
                        self.goal_handle = None
                        self.cancel_future = None
                        self.command = None
                        self._joint_old_handle = None
                        try:
                            status = result.result().status
                            canceled = status == 5 or (status == 6 and self._joint_preempted)
                        except Exception:
                            canceled = False
                        if not canceled:
                            self._revoke('原导航目标异常结束，取消联合避障')
                        return
                    if self.goal_epoch != epoch:
                        return
                    if joint_resume and self._joint is not None:
                        self._joint = None
                    try:
                        code = result.result().status
                    except Exception:
                        code = None
                    if (code == 5 and getattr(self, '_traffic_paused', False)
                            and self._resume_target is not None):
                        # Only CANCELED acknowledges a deliberate pause. ABORTED
                        # must retire this goal even if a cancel raced the result.
                        self.goal_handle = None
                        self.cancel_future = None
                        self.command = None
                        self.goal_state = 'paused'
                        self._zero()
                        return
                    try:
                        if code is None:
                            raise RuntimeError('导航结果读取失败')
                        if code == 4 and self._loop:
                            self._loop.finish(self._pose())
                        self.goal_state = {4:'succeeded',5:'canceled',6:'aborted'}.get(code,'error')
                        aborted_detail = ('导航失败：' + self.revoke_reason
                                          if self.revoke_reason else
                                          '导航失败，请检查通路或定位')
                        self.detail = {'succeeded':'已到达目标点',
                                       'canceled':self.revoke_reason or '导航已取消',
                                       'aborted':aborted_detail}.get(self.goal_state,'导航异常结束')
                    except ValueError as exc:
                        self.goal_state, self.detail = 'error', str(exc)
                    except Exception:
                        self.goal_state, self.detail = 'error', '导航结果读取失败'
                    self._end_loop()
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
                    if self._road_trace and path:
                        self._road_trace.stop(self.goal_state, self.detail)
                handle.get_result_async().add_done_callback(finished)
            except Exception as exc:
                if stale:
                    return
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
