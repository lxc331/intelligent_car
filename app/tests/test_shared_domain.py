"""共享 ROS 域检测：两台车挂在同一个 DDS 域时，指令会同时到达两台车。

这是现场"选 2 号车却动了 1 号车"的底层原因之一：我们走的是每车一条
WebSocket（单播），但车端 rosbridge 把消息发进共享的 DDS 图，另一台车的
订阅者同样收得到。检测到重名节点时必须显式告警，并在遥控前要求确认。
"""
import copy
import unittest
import types
from unittest.mock import Mock

from carapp.config import DEFAULTS
from carapp.features.remote import RemoteFeature
from carapp.model.state import CarState
from app_support import make_session


class SharedGraphDetectionTests(unittest.TestCase):
    def session(self):
        return make_session("HW-A", "192.168.167.118", stream=False)

    def test_duplicate_node_names_are_reported(self):
        session = self.session()
        logs = []
        session.log = logs.append
        session._on_nodes_checked({"nodes": ["/body_control", "/odom_publisher",
                                             "/body_control", "/odom_publisher"]}, True)
        self.assertTrue(session.state.get("shared_graph"))
        self.assertEqual(session.state.get("duplicate_nodes"), 2)
        self.assertTrue(any("共享 ROS 域" in line for line in logs), logs)
        self.assertTrue(any("ROS_DOMAIN_ID" in line for line in logs), logs)
        session.stop()

    def test_unique_nodes_mean_isolated(self):
        session = self.session()
        logs = []
        session.log = logs.append
        session._on_nodes_checked({"nodes": ["/body_control", "/odom_publisher"]}, True)
        self.assertFalse(session.state.get("shared_graph"))
        self.assertEqual(session.state.get("duplicate_nodes"), 0)
        self.assertEqual(logs, [])
        session.stop()

    def test_failed_service_call_is_ignored(self):
        session = self.session()
        session._on_nodes_checked(None, False)
        self.assertFalse(session.state.get("shared_graph"))
        session.stop()

    def test_snapshot_exposes_shared_flag(self):
        session = self.session()
        session.state.update(shared_graph=True, duplicate_nodes=30)
        snap = session.snapshot()
        self.assertTrue(snap["shared_graph"])
        self.assertEqual(snap["duplicate_nodes"], 30)
        session.stop()


class RemoteSharedDomainGateTests(unittest.TestCase):
    def feature(self, shared, ui_ready=False, answer=True):
        state = CarState()
        state.update(ws_connected=True, shared_graph=shared)
        app = types.SimpleNamespace(_ui_ready=ui_ready)
        ctx = types.SimpleNamespace(
            state=state, app=app, root=None,
            cfg=copy.deepcopy(DEFAULTS),
            log=Mock(), motion_in_use=lambda exclude=None: False)
        feature = RemoteFeature(ctx)
        feature._active = True
        return feature

    def test_driving_is_allowed_without_shared_domain(self):
        feature = self.feature(shared=False)
        self.assertTrue(feature._ready())

    def test_shared_domain_requires_confirmation(self):
        feature = self.feature(shared=True, ui_ready=False)
        self.assertTrue(feature._ready(), "无界面环境下自动确认，只记一条警告")
        self.assertTrue(any("共享" in str(c.args[0]) for c in feature.ctx.log.call_args_list))

    def test_user_can_cancel_and_blocks_motion(self):
        feature = self.feature(shared=True, ui_ready=True)
        with unittest.mock.patch("tkinter.messagebox.askyesno", return_value=False):
            self.assertFalse(feature._ready())
        self.assertFalse(feature._domain_ack)

    def test_user_confirming_unlocks_for_the_session(self):
        feature = self.feature(shared=True, ui_ready=True)
        with unittest.mock.patch("tkinter.messagebox.askyesno", return_value=True):
            self.assertTrue(feature._ready())
        self.assertTrue(feature._domain_ack)
        self.assertTrue(feature._ready(), "确认后不再反复弹窗")


if __name__ == "__main__":
    unittest.main()
