"""切车后雷达不可用的回归测试。

历史 bug：change_host 先 _invalidate_ros_data() 把实时投递层置为断开，
_wire_active() 再用 delivery.begin() 重绑回调，也把 _connected 清零。已连接
的会话不会再触发 _on_status，于是 deliver() 永久丢弃 /scan_raw —— 切车后
雷达一直显示「等待 /scan_raw」。这里覆盖 delivery 层、会话层与真实切车路径。
"""
import copy
import math
import unittest
from unittest.mock import patch

from app_support import make_app, make_session

from carapp.config import DEFAULTS
from carapp.core.laser_scan import LaserMonitor
from carapp.main import App


def message(sequence=1):
    return dict(header=dict(frame_id='lidar_frame', stamp=dict(sec=100, nanosec=sequence)),
                angle_min=0., angle_increment=math.tau / 400,
                range_min=.1, range_max=10., ranges=[4.] * 400)


class RadarFeature:
    """只提供雷达实时回调的轻量页面，避开 Tk 与底盘动作。"""
    title = "雷达回归"

    def __init__(self):
        self.monitor = LaserMonitor()
        self.motion_active = False
        self.tracking = None

    def realtime_ros_handlers(self):
        return {"/scan_raw": self.monitor.update}

    def reset_realtime_ros(self):
        self.monitor.reset()

    def ros_subscriptions(self):
        return {"/scan_raw": 100}

    def ros_subscription_types(self):
        return {}

    def stop_all(self):
        pass

    def on_vehicle_change(self):
        pass


class RadarAfterVehicleSwitchTests(unittest.TestCase):
    def build(self):
        a = make_session("HW-10CCA58E", "192.168.167.118", stream=False)
        b = make_session("HW-A0857935", "192.168.167.136", stream=False)
        feature = RadarFeature()
        app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[a, b], features=[feature])
        app._wire_active = lambda: App._wire_active(app)
        app._apply_feature_subscriptions = lambda s: App._apply_feature_subscriptions(app, s)
        app._ui_ready = False
        for session in (a, b):
            session.on_message = app._on_session_message
            session.bridge.on_status(True, "ws")
        app._wire_active()
        return app, a, b, feature

    def test_baseline_scan_is_delivered(self):
        app, a, _b, feature = self.build()
        a.bridge.on_message('/scan_raw', message(1))
        self.assertEqual(feature.monitor.snapshot()['sequence'], 1)
        self.assertEqual(feature.monitor.snapshot()['error'], '')

    def test_switch_to_other_vehicle_keeps_radar_alive(self):
        app, a, b, feature = self.build()
        a.bridge.on_message('/scan_raw', message(1))
        with patch("carapp.main.save_preferences"):
            ok = app.change_host("192.168.167.136", "HW-A0857935", "sta")
        self.assertTrue(ok)
        self.assertEqual(app.registry.active_id, "HW-A0857935")
        self.assertTrue(app.registry.active.delivery.handles('/scan_raw'))
        self.assertTrue(app.registry.active.delivery._connected)
        # 切车后新车必须继续收到雷达帧；切车不清实时数据，序列应连续。
        b.bridge.on_message('/scan_raw', message(2))
        self.assertGreaterEqual(feature.monitor.snapshot()['sequence'], 2,
                                "切车不应清空实时数据（否则界面会闪一下「雷达不可用」）")
        self.assertEqual(feature.monitor.snapshot()['error'], '')

    def test_reselecting_current_vehicle_keeps_radar_alive(self):
        """点当前车重复切换时 key 不变，也必须重新对齐连接状态。"""
        app, a, _b, feature = self.build()
        a.bridge.on_message('/scan_raw', message(1))
        with patch("carapp.main.save_preferences"):
            ok = app.change_host("192.168.167.118", "HW-10CCA58E", "sta")
        self.assertTrue(ok)
        self.assertTrue(app.registry.active.delivery._connected)
        a.bridge.on_message('/scan_raw', message(2))
        self.assertGreaterEqual(feature.monitor.snapshot()['sequence'], 2)
        self.assertEqual(feature.monitor.snapshot()['error'], '')

    def test_inactive_vehicle_scan_does_not_leak_to_pages(self):
        app, a, b, feature = self.build()
        with patch("carapp.main.save_preferences"):
            self.assertTrue(app.change_host("192.168.167.136", "HW-A0857935", "sta"))
        a.bridge.on_message('/scan_raw', message(3))
        self.assertTrue(app._ui_queue.empty())
        self.assertTrue(b.delivery.handles('/scan_raw'))


if __name__ == '__main__':
    unittest.main()
