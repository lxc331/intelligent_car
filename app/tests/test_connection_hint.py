# -*- coding: utf-8 -*-
"""长断线解释：把"一直 timeout"翻译成可执行的原因（尤其车处于热点模式）。"""
import unittest
from unittest.mock import patch

from carapp.core import connection
from carapp.main import App


NETSH_SAMPLE = """接口名称 : WLAN 7
当前有 2 个网络可见。

SSID 1 : Mju-1x
    Network type            : 结构
    BSSID 1               : 0e:16:51:af:c3:ed
         信号               : 26%

SSID 2 : HW-10CCA58E
    Network type            : 结构
    BSSID 1               : 88:a2:9e:a8:a3:c3
"""


class NearbySsidTests(unittest.TestCase):
    def test_only_ssid_lines_are_parsed(self):
        with patch.object(connection, "_run", return_value=NETSH_SAMPLE):
            self.assertEqual(connection.nearby_ssids(), ["Mju-1x", "HW-10CCA58E"])

    def test_bssid_and_attributes_are_not_mistaken_for_ssid(self):
        with patch.object(connection, "_run", return_value=NETSH_SAMPLE):
            names = connection.nearby_ssids()
        self.assertNotIn("0e:16:51:af:c3:ed", names)
        self.assertNotIn("结构", " ".join(names))

    def test_empty_ssid_is_skipped(self):
        with patch.object(connection, "_run", return_value="SSID 1 : \nSSID 2 : real\n"):
            self.assertEqual(connection.nearby_ssids(), ["real"])


class _FakeApp:
    cfg = {"cars": [{"id": "HW-10CCA58E", "name": "1 号车", "ssid": "HW-10CCA58E"}]}

    def __init__(self):
        self.logs = []

    def log(self, message):
        self.logs.append(str(message))

    _car_ap_ssid = App._car_ap_ssid


class OutageExplainTests(unittest.TestCase):
    def _explain(self, ssids, transport="sta", current_ssid=""):
        app = _FakeApp()
        with patch("carapp.main.nearby_ssids", return_value=ssids), \
                patch("carapp.main.wifi_ssid", return_value=current_ssid):
            App._explain_unreachable(app, "HW-10CCA58E", "1 号车", transport)
        return " ".join(app.logs)

    def test_hotspot_mode_is_named_explicitly(self):
        text = self._explain(["zte-lab", "HW-10CCA58E"])
        self.assertIn("热点", text)
        self.assertIn("192.168.149.1", text)
        self.assertIn("AP 热点", text)

    def test_connected_to_the_car_hotspot_says_just_switch_transport(self):
        text = self._explain(["HW-10CCA58E"], current_ssid="HW-10CCA58E")
        self.assertIn("已经连在它的热点上", text)
        self.assertIn("切到", text)

    def test_plain_unreachable_mentions_boot_delay_and_search(self):
        text = self._explain(["zte-lab"])
        self.assertIn("60~90 秒", text)
        self.assertIn("自动搜索", text)

    def test_ap_transport_does_not_blame_hotspot_mode(self):
        text = self._explain(["HW-10CCA58E"], transport="wifi")
        self.assertNotIn("热点模式", text)


if __name__ == "__main__":
    unittest.main()
