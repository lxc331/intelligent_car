# -*- coding: utf-8 -*-
"""按车关机：命令顺序、失败中止与「断了就算成功」。"""
import unittest

from carapp.core.vehicle_power import STEPS, VehiclePower


class _Runner:
    def __init__(self):
        self.commands = []
        self.closed = False

    def run(self, command, disconnect=False):
        self.commands.append((command, disconnect))
        return 0, ""

    def close(self):
        self.closed = True


class VehiclePowerTests(unittest.TestCase):
    def test_shutdown_stops_programs_then_powers_off(self):
        runner = _Runner()
        power = VehiclePower(connect=lambda *args: runner)
        ok, detail = power.shutdown("192.168.167.118", "pi", "secret", 22)
        self.assertTrue(ok, detail)
        self.assertEqual([command for command, _ in runner.commands], list(STEPS))
        self.assertTrue(runner.commands[-1][1], "最后一条必须是断连式 shutdown")
        self.assertTrue(runner.closed)

    def test_missing_host_is_rejected(self):
        power = VehiclePower(connect=lambda *args: _Runner())
        ok, detail = power.shutdown("")
        self.assertFalse(ok)
        self.assertIn("地址", detail)

    def test_failure_before_poweroff_stops_the_sequence(self):
        class Failing(_Runner):
            def run(self, command, disconnect=False):
                super().run(command, disconnect)
                return 1, "sudo: a password is required"

        runner = Failing()
        power = VehiclePower(connect=lambda *args: runner)
        ok, detail = power.shutdown("10.0.0.2")
        self.assertFalse(ok)
        self.assertIn("sudo: a password is required", detail)
        self.assertEqual(len(runner.commands), 1, "前置步骤失败就不再关机")

    def test_connect_failure_is_reported(self):
        def boom(*args):
            raise OSError("unreachable")

        power = VehiclePower(connect=boom)
        ok, detail = power.shutdown("10.0.0.3")
        self.assertFalse(ok)
        self.assertIn("unreachable", detail)

    def test_disconnect_after_poweroff_counts_as_success(self):
        class Drop(_Runner):
            def run(self, command, disconnect=False):
                if disconnect:
                    raise OSError("connection reset by peer")
                return super().run(command, disconnect)

        runner = Drop()
        power = VehiclePower(connect=lambda *args: runner)
        ok, detail = power.shutdown("10.0.0.4")
        self.assertTrue(ok, detail)
        self.assertEqual(len(runner.commands), len(STEPS) - 1)


if __name__ == "__main__":
    unittest.main()
