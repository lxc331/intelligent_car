"""Car-side cone approach, curve ownership and bounded moving Nav2 handoff."""
import math
import time

if __package__:
    from .drive_speed import MAX_DRIVE_SPEED
    from .joint_avoidance import JointAvoidSequence, JointAvoidSettings, joint_approach
    from .route_speed import JOINT_SPEED
    from .joint_curve import (ENTRY_RANGE, STANDARD_ENTRY, advance_route, curve_path,
                              entry_frame, entry_minimum, local, remaining_path)
    from .navigation_path import check_centerline, checked_path
else:
    from drive_speed import MAX_DRIVE_SPEED
    from joint_avoidance import JointAvoidSequence, JointAvoidSettings, joint_approach
    from route_speed import JOINT_SPEED
    from joint_curve import (ENTRY_RANGE, STANDARD_ENTRY, advance_route, curve_path,
                             entry_frame, entry_minimum, local, remaining_path)
    from path_rules import check_centerline, checked_path


def front_range(scan):
    """Nearest valid return in the same +/-15 degree sector as LaserMonitor."""
    if (not math.isfinite(scan.angle_min) or not math.isfinite(scan.angle_increment)
            or not 0. <= scan.range_min < scan.range_max <= 10000.
            or not 100 <= len(scan.ranges) <= 10000
            or not 5.5 <= scan.angle_increment * (len(scan.ranges) - 1) <= 6.5):
        return None
    half = math.radians(15.)
    return min((v for i, v in enumerate(scan.ranges)
                if 0. < v <= scan.range_max and v >= scan.range_min and
                abs(math.remainder(scan.angle_min + i * scan.angle_increment, math.tau)) <= half),
               default=None)


def joint_base_grid(metadata, pgm):
    """Decode only the normalized P5 produced by navigation_map.load_navigation_map."""
    from array import array

    magic, dimensions, maximum, pixels = pgm.split(b'\n', 3)
    width, height = map(int, dimensions.split())
    resolution = float(metadata['resolution'])
    origin = tuple(map(float, metadata['origin']))
    if (metadata['image'] != 'map.pgm' or metadata.get('mode', 'trinary') != 'trinary'
            or metadata.get('negate', 0) != 0 or magic != b'P5' or maximum != b'255'
            or min(width, height) <= 0 or not width * height == len(pixels) <= 4_000_000
            or not .001 <= resolution <= 2. or len(origin) != 3 or not all(map(math.isfinite, origin))
            or pixels.translate(None, b'\x00\xcd\xfe')):
        raise ValueError('导航底图格式无效')
    # PGM is top-down. OccupancyGrid starts at the bottom, with unknown = -1.
    cells = pixels.translate(bytes.maketrans(b'\x00\xcd\xfe', b'\x64\xff\x00'))
    data = array('b')
    for end in range(len(cells), 0, -width):
        data.frombytes(cells[end-width:end])
    return dict(width=width, height=height, resolution=resolution, origin=origin, data=data)


class JointRuntime:
    def _load_joint_base_grid(self):
        """Load once per owner, outside the control loop; never substitute the costmap."""
        import yaml
        try:
            metadata = yaml.safe_load((self.root / 'map.yaml').read_bytes())
            self._joint_base_grid = joint_base_grid(metadata, (self.root / 'map.pgm').read_bytes())
        except (OSError, ValueError, TypeError, KeyError, OverflowError, yaml.YAMLError):
            self._joint_base_grid = None

    def _reset_joint(self):
        self._joint = None
        self._joint_view = JointAvoidSequence().snapshot()
        self._joint_since = None
        self._joint_scan_at = None
        self._joint_limit = None
        self._joint_hold_at = None
        self._joint_exit_at = None
        self._joint_accepted_at = None
        self._joint_cooldown = 0.
        self._joint_old_handle = None
        self._joint_preempted = False
        self._joint_route_index = 0
        self._joint_turn_profile = None

    def _clear_joint_path(self, path):
        if self._joint_base_grid is None:
            raise ValueError('导航底图缺失或无效，无法检查避障路线中心线')
        check_centerline(path, self._joint_base_grid)

    def _cone_settings(self, now):
        hint = self.lease.get('joint_cone')
        if not hint or now < self._joint_cooldown:
            return None
        params = dict(hint)
        if not 0. <= float(params.pop('until')) - now <= 5.:
            return None
        return JointAvoidSettings(**params)

    def _approach_cone(self, now):
        self._joint_limit = None
        if (self.goal_state != 'navigating' or not self.goal_handle
                or not self._lease_grants_goal(now) or self._traffic_holds()):
            self._joint_since = None
            return
        settings = self._cone_settings(now)
        distance = getattr(self, '_joint_range', None)
        if (not settings or distance is None or now - self.scan_at > .55 or not self._ready()):
            self._joint_since = None
            return
        self._joint_limit = joint_approach(
            distance, trigger_distance=settings.radar_distance,
            slow_distance=settings.slow_distance, base_speed=self.speed,
            minimum_speed=settings.linear_speed)
        if distance > settings.slow_distance:
            self._joint_since = None
            return
        if self._joint_scan_at == self.scan_at:
            return
        self._joint_scan_at = self.scan_at
        if self._joint_since is None:
            self._joint_since = self.scan_at
        if (distance <= settings.radar_distance
                and self.scan_at - self._joint_since + 1e-9 >= settings.radar_confirm):
            self._enter_joint(settings, now)

    def _start_joint_avoid(self, request):
        """Compatibility RPC: cannot grant motion, skip the gate or replay a stop."""
        if self._explicitly_stopped or not (self._resume_path or self.path):
            raise RuntimeError('当前没有可恢复的剩余路线')
        if request['epoch'] != self.goal_epoch or self.goal_state != 'navigating':
            raise RuntimeError('原导航目标不再有效')
        self._step_joint_avoid(time.monotonic())
        self._reply(request, dict(running=True, accepted=self._joint is not None,
                                  goal_state=self.goal_state, motion_active=self.goal_state in
                                  ('navigating', 'joint_avoid', 'joint_resuming')))

    def _enter_joint(self, settings, now):
        distance = self._joint_range
        minimum = entry_minimum(self._joint_centre)
        if not minimum - 1e-6 <= distance <= ENTRY_RANGE[1] + 1e-6:
            raise ValueError('雷达触发距离 %.3f m 不在本车左绕曲线标定范围 %.3f–%.3f m' %
                             (distance, minimum, ENTRY_RANGE[1]))
        late = distance < STANDARD_ENTRY - 1e-6
        pose = self._pose()
        if not pose or self._explicitly_stopped or not self.follower.server_is_ready():
            raise ValueError('定位、原路线或跟随控制器不可用')
        refill = self._loop_for_detour(pose) if getattr(self, '_loop', None) else None
        path = self._resume_path or self.path
        if self._resume_path:
            start = advance_route(path, self._joint_route_index, pose)
        else:
            start = min(range(len(path)), key=lambda i: math.dist(path[i][:2], pose[:2]))
        if math.dist(pose[:2], path[start][:2]) > .15:
            raise ValueError('无法确认当前路线进度')
        path = checked_path(path[start:])
        origin = entry_frame(path, pose)
        arc = curve_path(origin, self._joint_centre, late=late)
        tail = remaining_path(path, origin, arc[-1], start=0)
        # The offset fades over a variable number of points, not a fixed 23.
        self._clear_joint_path((pose,) + arc + tail[1:])
        profile = getattr(getattr(self, '_route_bends', None), 'profile', None)
        self._joint_turn_profile = profile[start:] if profile is not None else None
        self._joint_profile_start = start
        self._resume_path = path
        self._joint = JointAvoidSequence(settings, centre=self._joint_centre, late=late)
        # _track_joint checks the measured pose in this frame before publishing.
        self._joint_view = self._joint.begin(origin, now)
        self._joint_arc = arc
        self._joint_since = self._joint_limit = None
        self._joint_exit_at = self._joint_accepted_at = self._joint_hold_at = None
        self._joint_cancel_deadline = now + 2.
        self._joint_old_handle = self.goal_handle
        self._joint_preempted = bool(refill)
        self.goal_state = 'joint_avoid'
        self.command = None
        self._deviation_since = 0.
        # Nav2 publishes only to the owner's private topic. Its asynchronous
        # cancel must never interrupt the new owner's velocity stream.
        if refill and refill.get('retired'):
            self.goal_handle = self._joint_old_handle = None
            self.cancel_future = None
        else:
            self.cancel_future = self.goal_handle.cancel_goal_async()

    def _step_joint_avoid(self, now):
        try:
            if self._joint is None:
                self._approach_cone(now)
            if self._joint is not None:
                self._track_joint(now)
        except Exception as exc:
            self._revoke('联合避障失败：' + str(exc))

    def _joint_speed(self):
        limit = self.lease.get('traffic_speed_limit') if self.lease.get('traffic_enabled') else None
        if limit is not None and not 0. < float(limit) <= MAX_DRIVE_SPEED:
            raise ValueError('交通场景速度限制无效')
        speed = min(self.speed, self._joint.settings.linear_speed, JOINT_SPEED)
        return min(speed, float(limit)) if limit is not None else speed

    def _track_joint(self, now):
        if (self.goal_epoch <= self.revoked_epoch or not self.lease.get('allow')
                or int(self.lease.get('epoch', -1)) != self.goal_epoch or self.quitting):
            raise RuntimeError('控制许可已撤销')
        if self._joint_old_handle is not None and now > self._joint_cancel_deadline:
            raise RuntimeError('原导航目标取消未确认')
        pose = self._pose()
        if not self._lease_grants_goal(now) or not pose or not self._ready() or self._traffic_holds():
            self._joint.extend_deadline(now)
            self._zero()
            if self._traffic_holds():
                self.detail = '联合避障暂停：等待交通联锁放行'
            else:
                self.detail = '联合避障暂停：等待控制许可、定位或传感器恢复'
                if self._joint_hold_at is None:
                    self._joint_hold_at = now
                if now - self._joint_hold_at > 5.:
                    raise RuntimeError('控制许可、定位或传感器中断超过 5 秒')
            return
        self._joint_hold_at = None
        speed = self._joint_speed()
        if self._joint_exit_at is not None:
            self._handoff_joint(now, pose, speed)
            return
        self._joint_view = view = self._joint.update(pose, now, speed)
        if view['failed']:
            raise ValueError(view['failed'])
        if view['done']:
            if self._joint_old_handle is not None:
                raise RuntimeError('原导航目标仍在执行')
            profile = self._joint_turn_profile
            segments = [] if profile is not None else None
            tail = checked_path(remaining_path(self._resume_path, self._joint.origin, pose,
                                               start=0, source_segments=segments))
            self._clear_joint_path(tail)
            self._joint_exit_at = now
            self._joint_tail = tail
            request = dict(epoch=self.goal_epoch, internal_resume=True, joint_resume=True)
            if profile is not None:
                request['turn_profile'] = ''.join(profile[i] for i in segments)
                if request['turn_profile'].startswith('A'):
                    index = self._joint_profile_start + segments[0]
                    request['approach_offset'] = self._route_bends.approach_offset(index, pose)
            self._navigate(request, tail[-1], tail)
            if self._joint is not None:
                self._handoff_joint(now, pose, speed)
            return
        i = int(view['progress'] * (len(self._joint_arc) - 1))
        self._clear_joint_path((pose,) + self._joint_arc[i+1:i+21])
        self._publish_joint(view['command'])
        self.detail = '向左沿四次曲线绕行 %.0f%%' % (view['progress'] * 100.)

    def _publish_joint(self, command):
        from geometry_msgs.msg import Twist
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = command
        self.base.publish(message)
        self.last_sent = True

    def _handoff_joint(self, now, pose, speed):
        """Short, clearance-checked bridge while a fresh FollowPath gets up to speed."""
        tail = self._joint_tail
        if now - self._joint_exit_at > 1.25 or math.dist(pose[:2], tail[0][:2]) > .13:
            raise RuntimeError('等待剩余路线接管超时')
        self._clear_joint_path((pose,) + tail[1:24])
        if (self._joint_accepted_at is not None and self.goal_handle and self.command
                and self.command_at > self._joint_accepted_at and now - self.command_at < .25
                and self.command[0] >= .8 * speed):
            self.goal_state = 'navigating'
            self._joint_cooldown = now + self._joint.settings.cooldown
            self._joint = None
            self._speed_ramp.resume(now, speed)
            self.detail = '联合避障完成，继续剩余路线'
            self._drive()
            return
        # Follow a forward carrot on the checked connector. Never continue past
        # its end, extrapolate an old twist, or turn on the spot to catch up.
        for point in tail[1:24]:
            x, y = local(pose, point)
            if x >= .09:
                break
        if x < .04 or abs(math.atan2(y, x)) > .55:
            raise ValueError('接回路线前向距离或方向不安全')
        k = 2. * y / (x*x + y*y)
        if abs(k) > 1e-8:
            speed = min(speed, self._joint.settings.angular_speed / abs(k))
        self._publish_joint((speed, 0., speed * k))
        self.detail = '正在从避障终点连续接回剩余路线'
