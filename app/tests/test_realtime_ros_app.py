"""会话消息路由：实时话题绕开 UI 队列、按会话分派（只使用假传输）。"""
import copy
import math
import threading
import unittest
from unittest.mock import Mock

from app_support import make_app, make_session

from carapp.config import DEFAULTS
from carapp.core.laser_scan import LaserMonitor
from carapp.features.base import AppContext
from carapp.features.cruise import CruiseFeature
from carapp.features.mapping import MappingFeature
from carapp.main import App


def message(sequence=1):
    return dict(header=dict(frame_id='lidar_frame', stamp=dict(sec=100, nanosec=sequence)),
                angle_min=0., angle_increment=math.tau / 400,
                range_min=.1, range_max=10., ranges=[4.] * 400)


class SessionMessageRoutingTests(unittest.TestCase):
    def setUp(self):
        self.monitor = LaserMonitor()
        self.session = make_session()
        self.app = make_app(sessions=[self.session])
        self.session.on_message = self.app._on_session_message
        self.session.set_realtime_handlers({"/scan_raw": (self.monitor.update,)},
                                           (self.monitor.reset,))
        self.session.bridge.on_status(True, "ws")

    def test_realtime_topic_runs_inline_and_skips_ui_queue(self):
        finished, error = threading.Event(), []

        def receive():
            try:
                self.session.bridge.on_message('/scan_raw', message())
            except BaseException as exc:
                error.append(exc)
            finally:
                finished.set()

        receiver = threading.Thread(target=receive)
        receiver.start()
        self.assertTrue(finished.wait(1))
        receiver.join(1)
        self.assertEqual(error, [])
        self.assertEqual(self.monitor.snapshot()['sequence'], 1)
        self.assertTrue(self.app._ui_queue.empty())

    def test_timestamp_is_captured_before_callback_work(self):
        self.session._clock = lambda: 123.45
        self.session.bridge.on_message('/scan_raw', message())
        self.assertEqual(self.monitor.snapshot()['received_at'], 123.45)
        self.assertTrue(self.app._ui_queue.empty())

    def test_telemetry_stays_on_ui_queue(self):
        self.session._clock = lambda: 123.45
        payload = {'voltage': 8000}
        self.session.bridge.on_message('/ros_robot_controller/battery', payload)
        callback, args = self.app._ui_queue.get_nowait()
        self.assertEqual(callback, self.app._on_ros_message)
        self.assertEqual(args, ('/ros_robot_controller/battery', payload, 123.45))
        self.assertEqual(self.monitor.snapshot()['sequence'], 0)

    def test_old_generation_cannot_touch_current_monitor(self):
        self.session.bridge.on_message('/scan_raw', message(sequence=2))
        expected = self.monitor.snapshot()
        stale = self.session.generation - 1
        self.session.delivery.deliver(stale, '/scan_raw', message(sequence=3), 1.0)
        self.session.delivery.set_connected(stale, False)
        self.assertEqual(self.monitor.snapshot(), expected)
        self.assertTrue(self.app._ui_queue.empty())

    def test_disconnect_resets_scan_state(self):
        self.session.bridge.on_message('/scan_raw', message())
        self.assertEqual(self.monitor.snapshot()['sequence'], 1)
        self.session.bridge.on_status(False, 'disconnected')
        self.assertEqual(self.monitor.snapshot()['sequence'], 0)
        self.assertFalse(self.session.state.get('ws_connected'))

    def test_closing_app_ignores_messages(self):
        self.app._closing = True
        self.session.bridge.on_message('/odom', {'pose': {'pose': {}}})
        self.assertTrue(self.app._ui_queue.empty())

    def test_inactive_session_does_not_forward_to_pages(self):
        other = make_session(profile_id="HW-OTHER", host="10.0.0.9")
        self.app.registry.add(other)
        other.on_message = self.app._on_session_message
        other.bridge.on_status(True, "ws")
        other.bridge.on_message('/ros_robot_controller/battery', {'voltage': 7000})
        self.assertTrue(self.app._ui_queue.empty())
        self.assertEqual(other.state.get('battery_mv'), 7000)


class FeatureWiringTests(unittest.TestCase):
    def test_wire_active_connects_scan_consumers_and_disconnect_resets(self):
        app = make_app()
        app.cfg = copy.deepcopy(DEFAULTS)
        session = make_session()
        app.registry.add(session)
        ctx = AppContext(app)
        cruise, mapping = CruiseFeature(ctx), MappingFeature(ctx)
        app.features = [cruise, mapping]
        app._wire_active = lambda: App._wire_active(app)

        app._wire_active()
        app.registry.active.bridge.on_status(True, "simulated transport")
        self.assertTrue(app.registry.active.delivery.handles('/scan_raw'))

        app.registry.active.bridge.on_message('/scan_raw', message())
        self.assertEqual(cruise.monitor.snapshot()['sequence'], 1)
        self.assertIsNotNone(mapping._scan_at)

        app.registry.active.bridge.on_status(False, "simulated disconnect")
        self.assertEqual(cruise.monitor.snapshot()['sequence'], 0)
        self.assertEqual(mapping._scan_at, 0.)


if __name__ == '__main__':
    unittest.main()
