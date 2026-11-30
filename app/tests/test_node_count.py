"""节点数的口径与归属：/rosapi/nodes 去重、按车写回、每台车都查。

现场「2 号车节点数变成 54」来自两处：周期轮询用 len(nodes) 把共享域里的
同名节点重复计数（连接时的一次性检查是去重的），以及回调写的是「回调时刻
的当前车」而不是「发起查询的那台车」。这里锁住这三条边界。
"""
import types
import unittest
from unittest.mock import Mock

from app_support import make_app, make_session
from carapp.core.vehicle_session import node_graph_summary


class NodeGraphSummaryTests(unittest.TestCase):
    def test_duplicates_are_counted_but_not_shown(self):
        self.assertEqual(node_graph_summary(["/a", "/b", "/a"]), (2, 1))

    def test_blank_entries_are_ignored(self):
        self.assertEqual(node_graph_summary(["", None, "/a"]), (1, 0))
        self.assertEqual(node_graph_summary(None), (0, 0))


class NodeCountTests(unittest.TestCase):
    def setUp(self):
        self.sessions = [make_session("HW-A", "192.168.167.118", stream=False),
                         make_session("HW-B", "192.168.167.136", stream=False)]
        self.app = make_app(sessions=self.sessions)

    def tearDown(self):
        for session in self.sessions:
            session.stop()

    def test_poll_dedups_nodes_from_a_shared_graph(self):
        session = self.sessions[0]
        self.app._on_nodes(session, {"nodes": ["/a", "/b", "/a", "/b", "/c"]}, True)
        self.assertEqual(session.state.get("node_count"), 3, "显示去重后的数量")
        self.assertTrue(session.state.get("shared_graph"))
        self.assertEqual(session.state.get("duplicate_nodes"), 2)

    def test_clean_graph_clears_the_shared_flag(self):
        session = self.sessions[0]
        session.state.update(shared_graph=True, duplicate_nodes=4)
        self.app._on_nodes(session, {"nodes": ["/a", "/b"]}, True)
        self.assertEqual(session.state.get("node_count"), 2)
        self.assertFalse(session.state.get("shared_graph"))
        self.assertEqual(session.state.get("duplicate_nodes"), 0)

    def test_failed_query_clears_only_that_vehicle(self):
        first, second = self.sessions
        second.state.update(node_count=7)
        self.app._on_nodes(first, None, False)
        self.assertIsNone(first.state.get("node_count"))
        self.assertEqual(second.state.get("node_count"), 7)

    def test_response_lands_on_the_vehicle_that_asked(self):
        first, second = self.sessions
        # make_app 用 Mock 覆盖了 _request_nodes（多数测试只关心"有没有查"），
        # 这里要跑真实实现。
        self.app.__dict__.pop("_request_nodes", None)
        requests = []
        first.bridge = types.SimpleNamespace(
            connected=True,
            call_service=lambda service, args, callback: requests.append(callback))
        self.app._post = lambda callback, *args: callback(*args)
        self.assertTrue(self.app._request_nodes(first))
        # 响应回来前切到 2 号车：数字不能写到 2 号车身上。
        self.app.registry.set_active(second.id)
        requests[0]({"nodes": ["/a", "/b", "/a"]}, True)
        self.assertEqual(first.state.get("node_count"), 2)
        self.assertIsNone(second.state.get("node_count"))

    def test_poll_asks_every_vehicle(self):
        self.app.root.after = Mock()
        self.app._poll_nodes()
        asked = [call.args[0] for call in self.app._request_nodes.call_args_list]
        self.assertEqual(asked, list(self.sessions))

    def test_one_broken_vehicle_does_not_stop_the_poll_chain(self):
        self.app._request_nodes = Mock(side_effect=[RuntimeError("boom"), None])
        self.app.root.after = Mock()
        self.app._poll_nodes()
        self.assertEqual(self.app._request_nodes.call_count, 2)
        self.app.root.after.assert_called_once()


if __name__ == "__main__":
    unittest.main()
