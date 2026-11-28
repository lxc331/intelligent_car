# -*- coding: utf-8 -*-
"""VehicleTaskRegistry：一车一实例、只停当前车、全停与关闭。"""
import unittest

from carapp.core.vehicle_tasks import VehicleTask, VehicleTaskRegistry


class FakeTask(VehicleTask):
    def __init__(self, vehicle_id):
        self.vehicle_id = vehicle_id
        self.running = False
        self.stops = 0
        self.closed = 0

    def active(self):
        return self.running

    def stop(self):
        self.running = False
        self.stops += 1

    def close(self):
        self.closed += 1
        self.stop()


class RegistryTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleTaskRegistry(FakeTask, key="test")

    def test_get_is_idempotent_per_vehicle(self):
        first = self.registry.get("A")
        again = self.registry.get("A")
        other = self.registry.get("B")
        self.assertIs(first, again, "同一台车必须复用同一个任务实例")
        self.assertIsNot(first, other, "不同车必须是不同实例")

    def test_ids_can_filter_active(self):
        self.registry.get("A").running = True
        self.registry.get("B")
        self.assertEqual(self.registry.ids(), {"A", "B"})
        self.assertEqual(self.registry.ids(active_only=True), {"A"})

    def test_stop_only_affects_one_vehicle(self):
        a, b = self.registry.get("A"), self.registry.get("B")
        a.running = b.running = True
        self.assertTrue(self.registry.stop("A"))
        self.assertFalse(a.running)
        self.assertTrue(b.running, "停 A 不能影响 B")
        self.assertFalse(self.registry.stop("missing"))

    def test_stop_all_and_close(self):
        a, b = self.registry.get("A"), self.registry.get("B")
        a.running = b.running = True
        self.registry.stop_all()
        self.assertFalse(a.running)
        self.assertFalse(b.running)
        self.registry.close()
        self.assertEqual((a.closed, b.closed), (1, 1))
        self.assertEqual(self.registry.ids(), set(), "close 后容器清空，可重新 lazy 创建")


if __name__ == '__main__':
    unittest.main()
