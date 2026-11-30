"""L2 注册表：多车并行准入规则与按车分发（全部离线）。"""
import unittest

from carapp.core.vehicle_registry import (MULTI_VEHICLE_TRANSPORTS, VehicleRegistry,
                                          can_parallel)
from carapp.core.vehicle_session import VehicleSession


class FakeBridge:
    def __init__(self, host, port, on_message=None, on_status=None, log=None, label=None):
        self.published = []
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def publish(self, topic, msg):
        self.published.append((topic, msg))
        return True

    def subscribe(self, topic, throttle_ms=0, message_type=None):
        return True

    def stats(self):
        return {"last_message_age": None, "messages": 0, "reconnects": 0}


class FakeCamera:
    def __init__(self, host, port, topic, mode, frames, log=None, width=0):
        self.topic = topic
        self.width = width
        self.connected = False
        self.size = None
        self.last_frame_at = 0.0
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def stop_record(self):
        pass

    def fps(self):
        return 0.0


def make_session(profile_id, host, *, transport="sta", ssid="", name=None):
    return VehicleSession(
        profile_id, host, name=name or profile_id, transport=transport, sta_ssid=ssid,
        bridge_factory=FakeBridge, camera_factory=FakeCamera)


class ParallelRuleTests(unittest.TestCase):
    def setUp(self):
        self.a = make_session("HW-A", "192.168.167.118", ssid="zte-lab", name="1 号车")

    def test_only_sta_is_allowed_for_parallel(self):
        self.assertEqual(MULTI_VEHICLE_TRANSPORTS, frozenset({"sta"}))
        wifi = make_session("HW-B", "192.168.149.1", transport="wifi", name="2 号车")
        ok, reason = can_parallel([self.a], wifi)
        self.assertFalse(ok)
        self.assertIn("STA", reason)

    def test_single_vehicle_may_use_any_transport(self):
        wifi = make_session("HW-B", "192.168.149.1", transport="wifi")
        ok, _reason = can_parallel([], wifi)
        self.assertTrue(ok)

    def test_two_sta_sessions_are_allowed(self):
        b = make_session("HW-B", "192.168.167.136", ssid="zte-lab", name="2 号车")
        ok, reason = can_parallel([self.a], b)
        self.assertTrue(ok, reason)

    def test_existing_non_sta_blocks_new_parallel(self):
        wifi = make_session("HW-W", "192.168.149.1", transport="wifi")
        b = make_session("HW-B", "192.168.167.136", ssid="zte-lab")
        ok, reason = can_parallel([wifi], b)
        self.assertFalse(ok)
        self.assertIn("STA", reason)

    def test_duplicate_id_is_rejected(self):
        twin = make_session("HW-A", "192.168.167.200", ssid="zte-lab")
        ok, reason = can_parallel([self.a], twin)
        self.assertFalse(ok)
        self.assertIn("已经", reason)

    def test_duplicate_address_is_rejected(self):
        twin = make_session("HW-B", "192.168.167.118", ssid="zte-lab", name="2 号车")
        ok, reason = can_parallel([self.a], twin)
        self.assertFalse(ok)
        self.assertIn("占用", reason)

    def test_different_ssid_is_rejected(self):
        b = make_session("HW-B", "192.168.167.136", ssid="another-lab", name="2 号车")
        ok, reason = can_parallel([self.a], b)
        self.assertFalse(ok)
        self.assertIn("Wi-Fi", reason)

    def test_blank_ssid_skips_the_check(self):
        b = make_session("HW-B", "192.168.167.136", ssid="", name="2 号车")
        ok, reason = can_parallel([self.a], b)
        self.assertTrue(ok, reason)


class RegistryTests(unittest.TestCase):
    def setUp(self):
        self.logs = []
        self.registry = VehicleRegistry(log=self.logs.append)
        self.a = make_session("HW-A", "192.168.167.118", ssid="zte-lab", name="1 号车")
        self.b = make_session("HW-B", "192.168.167.136", ssid="zte-lab", name="2 号车")

    def test_add_two_and_list(self):
        self.registry.add(self.a)
        self.registry.add(self.b)
        self.assertEqual(self.registry.ids(), ["HW-A", "HW-B"])
        self.assertEqual(len(self.registry), 2)

    def test_active_defaults_to_first(self):
        self.registry.add(self.a)
        self.registry.add(self.b)
        self.assertEqual(self.registry.active_id, "HW-A")
        self.assertIs(self.registry.active, self.a)

    def test_set_active_validates(self):
        self.registry.add(self.a)
        self.registry.set_active("HW-A")
        with self.assertRaises(ValueError):
            self.registry.set_active("HW-NOPE")

    def test_add_rejects_non_sta_second_vehicle(self):
        self.registry.add(self.a)
        wifi = make_session("HW-W", "192.168.149.1", transport="wifi")
        with self.assertRaises(ValueError) as ctx:
            self.registry.add(wifi)
        self.assertIn("STA", str(ctx.exception))
        self.assertEqual(len(self.registry), 1)

    def test_remove_resets_active(self):
        self.registry.add(self.a)
        self.registry.add(self.b)
        self.registry.remove("HW-A")
        self.assertEqual(self.registry.active_id, "HW-B")
        self.assertEqual(self.registry.ids(), ["HW-B"])

    def test_stop_all_stops_every_session(self):
        bridges = []
        for session in (self.a, self.b):
            session.start()
            bridges.append(session.bridge)
        self.registry.add(self.a)
        self.registry.add(self.b)
        self.registry.stop_all()
        self.assertTrue(all(bridge.stopped for bridge in bridges))

    def test_publish_targets_the_requested_session_only(self):
        self.registry.add(self.a)
        self.registry.add(self.b)
        self.a.start()
        self.b.start()
        self.registry.publish_twist("HW-B", .1, 0., 0.)
        self.assertEqual(self.a.bridge.published, [])
        self.assertEqual(len(self.b.bridge.published), 1)

    def test_publish_to_unknown_id_does_not_fall_back_to_active(self):
        self.registry.add(self.a)
        self.a.start()
        self.assertFalse(self.registry.publish_twist("HW-NOPE", .1, 0., 0.))
        self.assertEqual(self.a.bridge.published, [])

    def test_snapshots_cover_all_sessions(self):
        self.registry.add(self.a)
        self.registry.add(self.b)
        snapshots = self.registry.snapshots()
        self.assertEqual([item["id"] for item in snapshots], ["HW-A", "HW-B"])
        self.assertTrue(all("status" in item for item in snapshots))


if __name__ == "__main__":
    unittest.main()
