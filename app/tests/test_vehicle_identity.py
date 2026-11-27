"""Vehicle identity probe: serial -> profile mapping, recorded host keys, mismatch handling."""
import base64
import os
import tempfile
import threading
import time
import unittest

import paramiko

from app_support import make_session

from carapp.core.vehicle_identity import (_OnlyKnownKeys, _known_keys, identity_from_serial)


def wait_until(check, timeout=3.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(.01)
    return False


class SerialIdentityTests(unittest.TestCase):
    def test_pi_serial_maps_to_the_profile_id(self):
        # 实测值：2 号车 /proc/device-tree/serial-number
        self.assertEqual(identity_from_serial("e92c53fa0857935d"), "HW-A0857935")

    def test_too_short_or_garbage_serial_is_rejected(self):
        for value in ("", "   ", "1234", "e92c53faZZZZZZZZ"):
            self.assertEqual(identity_from_serial(value), "", value)

    def test_known_hosts_keeps_only_this_address(self):
        key = paramiko.RSAKey.generate(2048)
        blob = base64.b64encode(key.asbytes()).decode()
        text = ("HW-A0857935@192.168.150.2 %s %s\n"
                "HW-10CCA58E@192.168.150.3 %s %s\n") % (key.get_name(), blob, key.get_name(), blob)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "ssh_known_hosts")
            with open(path, "w", encoding="utf-8") as stream:
                stream.write(text)
            assert _known_keys("192.168.150.2", path) == [(key.get_name(), key.asbytes())]
            self.assertEqual(_known_keys("10.0.0.9", path), [])
            self.assertEqual(_known_keys("192.168.150.2", os.path.join(folder, "missing")), [])

    def test_policy_rejects_an_unrecorded_key(self):
        recorded, stranger = paramiko.RSAKey.generate(2048), paramiko.RSAKey.generate(2048)
        policy = _OnlyKnownKeys([(recorded.get_name(), recorded.asbytes())])
        policy.missing_host_key(None, "192.168.150.2", recorded)
        with self.assertRaises(paramiko.SSHException):
            policy.missing_host_key(None, "192.168.150.2", stranger)


class IdentityCheckTests(unittest.TestCase):
    def session(self, result, profile_id="HW-10CCA58E", logs=None):
        session = make_session(profile_id=profile_id, started=False,
                               identity_provider=lambda: result)
        if logs is not None:
            session.log = logs.append
        session.start()
        session.bridge.on_status(True, "ws")
        return session

    def test_mismatch_blocks_commands_and_warns(self):
        logs = []
        session = self.session({"ok": True, "identity": "HW-A0857935"}, logs=logs)
        self.assertTrue(wait_until(lambda: session.identity_ok is False))
        message = next(line for line in logs if "车辆身份不符" in line)
        self.assertIn("HW-A0857935", message)
        self.assertIn("HW-10CCA58E", message)
        self.assertFalse(session.state.get("vehicle_identity_ok"))
        self.assertFalse(session.publish_twist(.1, 0., 0.))

    def test_match_is_confirmed(self):
        logs = []
        session = self.session({"ok": True, "identity": "HW-10CCA58E"}, logs=logs)
        self.assertTrue(wait_until(lambda: session.identity_ok is True))
        self.assertTrue(any("核对通过" in line for line in logs))
        self.assertTrue(session.state.get("vehicle_identity_ok"))

    def test_unreachable_keeps_unverified_and_stays_quiet(self):
        logs = []
        session = self.session({"ok": False, "identity": "", "detail": "没有可用的登录密码"},
                               logs=logs)
        time.sleep(.05)
        self.assertIsNone(session.identity_ok)
        self.assertFalse(any("身份" in line for line in logs))
        self.assertTrue(session.publish_twist(.1, 0., 0.))   # 未核对不阻塞

    def test_manual_address_skips_the_comparison(self):
        logs = []
        session = self.session({"ok": True, "identity": "HW-00000000"},
                               profile_id="manual:192.168.150.9", logs=logs)
        self.assertTrue(wait_until(lambda: session.identity_ok is True))
        self.assertTrue(any("核对通过" in line for line in logs))

    def test_result_arriving_after_stop_is_ignored(self):
        gate = threading.Event()
        logs = []
        session = make_session(started=False,
                               identity_provider=lambda: (gate.wait(2),
                                                          {"ok": True, "identity": "HW-A0857935"})[1])
        session.log = logs.append
        session.start()
        session.bridge.on_status(True, "ws")
        session.stop()
        gate.set()
        time.sleep(.1)
        self.assertNotEqual(session.identity_ok, False)
        self.assertFalse(any("不符" in line for line in logs))


if __name__ == "__main__":
    unittest.main()
