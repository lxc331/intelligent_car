"""Car-side cone approach, curve ownership and bounded moving Nav2 handoff."""
import math
import time

if __package__:
    from .joint_avoidance import JointAvoidSequence, JointAvoidSettings, joint_approach_speed_limit
    from .joint_curve import advance_route, curve_path, local, remaining_path
    from .navigation_path import checked_path, swept_clear
    from .sandbox_runtime import yaw_of
else:
    from joint_avoidance import JointAvoidSequence, JointAvoidSettings, joint_approach_speed_limit
    from joint_curve import advance_route, curve_path, local, remaining_path
    from path_rules import checked_path, swept_clear
    from road_runtime import yaw_of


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


def cost_grid(cost):
    m = cost.metadata
    o = m.origin
    if (cost.header.frame_id != 'map' or not .001 <= m.resolution <= 2.
            or not 0 < m.size_x * m.size_y == len(cost.data)):
        raise ValueError('代价地图无效')
    return dict(width=m.size_x, height=m.size_y, resolution=m.resolution,
                origin=(o.position.x, o.position.y, yaw_of(o.orientation)), data=cost.data)


class JointRuntime:
    def _reset_joint(self):
        self._joint = None
        self._joint_view = JointAvoidSequence().snapshot()
        self._joint_since = None
        self._joint_scan_at = None
        self._joint_limit = None
        self._joint_grid = None
        self._joint_grid_at = self._joint_query_at = -math.inf
        self._joint_query = None
        self._joint_hold_at = None
        self._joint_exit_at = None
        self._joint_accepted_at = None
        self._joint_cooldown = 0.
        self._joint_release_at = None
        self._joint_old_handle = None
        self._joint_route_index = 0

    def _refresh_joint_grid(self, now):
        # The global map contains both the road keepout filter and laser returns.
        # Never block the 20 Hz owner loop waiting for the costmap service.
        if now - self._joint_query_at < (.9 if self._joint_query is not None else .25):
            return
        if not self.costmap_client.service_is_ready():
            return
        from nav2_msgs.srv import GetCostmap
        self._joint_query_at = now
        query = self._joint_query = self.costmap_client.call_async(GetCostmap.Request())

        def received(done):
            if self._joint_query is not done:
                return
            self._joint_query = None
            try:
                self._joint_grid = cost_grid(done.result().map)
                self._joint_grid_at = now
            except Exception:
                self._joint_grid = None
        query.add_done_callback(received)

    def _clear_joint_path(self, now, path):
        if self._joint_grid is None or now - self._joint_grid_at > 1.:
            raise ValueError('避障代价地图尚未就绪或已过期')
        if not swept_clear(self._joint_grid, path, self.path_footprint, self._joint_pass_cost):
            raise ValueError('左绕曲线或接回路线超出道路边界、有障碍或未知区域')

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
        if (not settings or distance is None or now - self.scan_at > .55
                or distance > settings.slow_distance or not self._ready()):
            self._joint_since = None
            return
        self._joint_limit = joint_approach_speed_limit(
            distance, trigger_distance=settings.radar_distance,
            slow_distance=settings.slow_distance, base_speed=self.speed,
            minimum_speed=settings.linear_speed)
        self._refresh_joint_grid(now)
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
        pose = self._pose()
        if not pose or self._explicitly_stopped or not self.follower.server_is_ready():
            raise ValueError('定位、原路线或跟随控制器不可用')
        path = self._resume_path or self.path
        if self._resume_path:
            start = advance_route(path, self._joint_route_index, pose)
        else:
            start = min(range(len(path)), key=lambda i: math.dist(path[i][:2], pose[:2]))
        if math.dist(pose[:2], path[start][:2]) > .15:
            raise ValueError('无法确认当前路线进度')
        path = checked_path(path[start:])
        arc = curve_path(pose)
        tail = remaining_path(path, pose, arc[-1], start=0)
        self._clear_joint_path(now, arc + tail[1:24])
        self._resume_path = path
        self._joint = JointAvoidSequence(settings)
        self._joint_view = self._joint.begin(pose, now)
        self._joint_arc = arc
        self._joint_since = self._joint_limit = None
        self._joint_exit_at = self._joint_accepted_at = self._joint_hold_at = None
        self._joint_cancel_deadline = now + 2.
        self._joint_old_handle = self.goal_handle
        self.goal_state = 'joint_avoid'
        self.command = None
        self._deviation_since = 0.
        # Nav2 publishes only to the owner's private topic. Its asynchronous
        # cancel must never interrupt the new owner's velocity stream.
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
        if limit is not None and not 0. < float(limit) <= .15:
            raise ValueError('交通场景速度限制无效')
        return min(self.speed, self._joint.settings.linear_speed,
                   .15 if limit is None else float(limit))

    def _track_joint(self, now):
        if (self.goal_epoch <= self.revoked_epoch or not self.lease.get('allow')
                or int(self.lease.get('epoch', -1)) != self.goal_epoch or self.quitting):
            raise RuntimeError('控制许可已撤销')
        if self._joint_old_handle is not None and now > self._joint_cancel_deadline:
            raise RuntimeError('原导航目标取消未确认')
        self._refresh_joint_grid(now)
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
            tail = checked_path(remaining_path(self._resume_path, self._joint.origin, pose, start=0))
            self._clear_joint_path(now, tail[:24])
            self._joint_exit_at = now
            self._joint_tail = tail
            self._navigate(dict(epoch=self.goal_epoch, internal_resume=True, joint_resume=True),
                           tail[-1], tail)
            if self._joint is not None:
                self._handoff_joint(now, pose, speed)
            return
        i = int(view['progress'] * (len(self._joint_arc) - 1))
        self._clear_joint_path(now, (pose,) + self._joint_arc[i+1:i+21])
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
        self._clear_joint_path(now, (pose,) + tail[1:24])
        if (self._joint_accepted_at is not None and self.goal_handle and self.command
                and self.command_at > self._joint_accepted_at and now - self.command_at < .25
                and self.command[0] >= .8 * speed):
            self.goal_state = 'navigating'
            self._joint_cooldown = now + self._joint.settings.cooldown
            self._joint = None
            self._joint_release_at = now
            self._joint_release_speed = speed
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
