"""Car-side rolling FollowPath handover. Only the existing navigation relay drives."""
import math
import time

if __package__:
    from .loop_route import LoopRoute
    from .navigation_path import check_centerline
    from .route_speed import RouteBends
else:
    from loop_route import LoopRoute
    from path_rules import check_centerline
    from route_speed import RouteBends


class LoopRuntime:
    _loop = None
    _refill = None
    _loop_result = None

    def _loop_request(self, request, payload):
        points = payload['points']
        if 'laps' not in payload:
            return self._check_road(request, points)
        start = payload['loop_start']
        loop = LoopRoute(points, request['turn_profile'], payload['laps'], start)
        if self._joint_base_grid is None:
            raise ValueError('导航底图不可用，无法检查循环路线')
        check_centerline(points, self._joint_base_grid)
        loop.window = window = loop.prepare(points[:start])
        request.update(loop=loop, turn_profile=window.profile)
        return self._check_road(request, window.path)

    def _set_window(self, window):
        self._loop.window = window
        self.path = list(window.path)
        self._resume_path = window.path
        self._resume_target = window.path[-1]
        self._route_bends = RouteBends(window.path, window.profile,
                                       approach_offset=window.approach_offset,
                                       approach_tail=window.approach_tail)
        self._joint_route_index = 0
        self._bend_distance = None
        self._bend_approach = None

    def _end_loop(self):
        if self._loop:
            self._loop_result = self._loop.snapshot()
        if self._refill and self._refill.get('retired'):
            self.goal_handle = None
            self.cancel_future = None
        if self._refill:
            self._navigation_accept_pending = False
        self._loop = self._refill = None

    def _loop_for_detour(self, pose):
        loop = self._loop
        loop.advance(pose)
        pending, self._refill = self._refill, None
        if pending:
            self._navigation_accept_pending = False
            self._set_window(pending['refill'])
        elif not loop.window.final and loop.window.end - loop.distance < 2.4:
            self._set_window(loop.prepare())
        return pending

    def _step_loop(self, now):
        loop = self._loop
        if loop is None:
            return
        try:
            if self._refill and now > self._refill['deadline']:
                raise RuntimeError('新路径接管超时')
            if (self.goal_state not in ('navigating', 'joint_avoid', 'joint_resuming')
                    or not self._lease_grants_goal(now) or self._traffic_holds()
                    or self.quitting or not self._ready()):
                return
            pose = self._pose()
            if not pose:
                return
            loop.advance(pose)
            if (self.goal_state != 'navigating' or not self.goal_handle or self._refill
                    or self._joint is not None or not loop.needs_refill):
                return
            if not self.follower.server_is_ready():
                raise RuntimeError('跟随控制器未就绪')
            window = loop.prepare()
            if math.dist(pose[:2], window.path[0][:2]) > .15:
                raise RuntimeError('当前位置与续接路径不一致')
            request = dict(epoch=self.goal_epoch, internal_resume=True, refill=window,
                           deadline=now + 1.25, previous=self.goal_handle)
            self._refill = request
            self._navigate(request, window.path[-1], window.path)
        except Exception as exc:
            self._revoke('循环续接失败：' + str(exc))

    def _accept_refill(self, request, handle):
        now = time.monotonic()
        if (self._refill is not request or not self._loop or self.quitting
                or self.goal_epoch != request['epoch'] or self.goal_handle is not request['previous']):
            handle.cancel_goal_async()
            return False
        if (now > request['deadline'] or not self._lease_grants_goal(now)
                or self._explicitly_stopped):
            handle.cancel_goal_async()
            self._revoke('续接期间控制许可失效或接管超时')
            return False
        self._set_window(request['refill'])
        self._refill = None
        return True
