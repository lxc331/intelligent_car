"""顶栏车辆条：多车状态、点击切换、按档案接入方式寻址。"""
import copy
import tkinter as tk
import types
import unittest
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS
from carapp.core.connection_profiles import TRANSPORT_LABELS
from carapp.ui import theme
from carapp.ui.topbar import TopBar, short_reason


def snapshot(vehicle_id, name, status="online", reason="在线", battery=None,
             host="192.168.167.118", transport="sta"):
    return {"id": vehicle_id, "name": name, "status": status, "reason": reason,
            "battery_mv": battery, "host": host, "transport": transport,
            "streaming": status == "online", "ws_connected": status == "online"}


class FleetBarTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.geometry("1240x240")
        self.cfg = copy.deepcopy(DEFAULTS)
        self.cfg["cars"][0]["sta_host"] = "192.168.167.118"
        self.cfg["cars"][0]["sta_ssid"] = "zte-lab"
        self.cfg["cars"][1]["sta_host"] = "192.168.167.136"
        self.cfg["cars"][1]["sta_ssid"] = "zte-lab"
        # 现场实际配置：当前车是 STA 局域网
        self.cfg["car"].update(host="192.168.167.118", transport="sta",
                               profile_id="HW-10CCA58E", sta_ssid="zte-lab")
        self.sessions = [snapshot("HW-10CCA58E", "1 号车", battery=7820)]
        self.app = types.SimpleNamespace(
            cfg=self.cfg, log=Mock(),
            traffic_light=types.SimpleNamespace(toggle=Mock()),
            stop_all_motion=Mock(),
            registry=types.SimpleNamespace(active_id="HW-10CCA58E", get=lambda sid: None),
            change_host=Mock(return_value=True))
        self.bar = TopBar(self.root, self.app)
        self.bar.pack(fill="x")

    def tearDown(self):
        self.root.destroy()

    def state(self, vehicles=None, active_id="HW-10CCA58E"):
        return {"vehicles": self.sessions if vehicles is None else vehicles,
                "active_id": active_id, "ws_connected": True}

    def test_configured_but_unconnected_car_is_still_listed(self):
        self.bar.update_state(self.state())
        self.root.update()
        self.assertEqual(list(self.bar._pills), ["HW-10CCA58E", "HW-A0857935"],
                         "配置里的车都要显示，没连的车显示未连接")
        self.assertIn("在线", self.bar._pills["HW-10CCA58E"]["state"].cget("text"))
        self.assertIn("未连接", self.bar._pills["HW-A0857935"]["state"].cget("text"))

    def test_battery_and_active_highlight(self):
        self.bar.update_state(self.state())
        self.root.update()
        active = self.bar._pills["HW-10CCA58E"]
        idle = self.bar._pills["HW-A0857935"]
        self.assertIn("7.82V", active["state"].cget("text"))
        self.assertEqual(active["box"].cget("highlightbackground"), theme.ACCENT)
        self.assertEqual(idle["box"].cget("highlightbackground"), theme.BORDER)

    def test_click_switches_using_profile_transport_not_dropdown(self):
        # 下拉框停在哪一档，不应该决定点这台车时连到哪个地址。
        self.bar.var_transport.set(TRANSPORT_LABELS["wired"])
        self.bar.var_host.set("192.168.150.3")
        self.bar.update_state(self.state())
        self.bar._activate_vehicle("HW-A0857935")
        self.app.change_host.assert_called_once_with(
            "192.168.167.136", "HW-A0857935", "sta", sta_ssid="zte-lab")

    def test_clicking_active_car_does_nothing(self):
        self.bar.update_state(self.state())
        self.bar._activate_vehicle("HW-10CCA58E")
        self.app.change_host.assert_not_called()

    def test_power_off_asks_first_and_can_be_cancelled(self):
        self.app.registry.active = types.SimpleNamespace(
            host="192.168.167.118", name="1 号车")
        self.bar.power = Mock()
        with patch("carapp.ui.topbar.messagebox.askyesno", return_value=False) as ask:
            self.bar._power_off()
        ask.assert_called_once()
        self.bar.power.shutdown.assert_not_called()

    def test_power_off_only_targets_the_active_car(self):
        self.app.registry.active = types.SimpleNamespace(
            host="192.168.167.118", name="1 号车")
        self.bar.power = Mock()
        with patch("carapp.ui.topbar.messagebox.askyesno", return_value=True), \
                patch("carapp.ui.topbar.threading.Thread") as thread:
            self.bar._power_off()
        thread.assert_called_once()
        args = thread.call_args.kwargs["args"]
        self.assertEqual(args[0], "192.168.167.118")
        self.assertEqual(args[4], "1 号车")
        thread.return_value.start.assert_called_once()

    def test_power_worker_tells_the_user_to_wait_for_the_led(self):
        self.bar.power = Mock()
        self.bar.power.shutdown.return_value = (True, "已下发关机指令")
        self.bar._shutdown_worker("192.168.167.118", "pi", "x", 22, "1 号车")
        text = self.app.log.call_args[0][0]
        self.assertIn("指示灯熄灭", text)

    def test_manual_session_appears_as_extra_pill(self):
        self.sessions.append(snapshot("manual:192.168.150.9", "手动地址",
                                      host="192.168.150.9", transport="wired"))
        self.bar.update_state(self.state())
        self.root.update()
        self.assertIn("manual:192.168.150.9", self.bar._pills)

    def test_pills_are_rebuilt_only_when_vehicle_set_changes(self):
        self.bar.update_state(self.state())
        first = dict(self.bar._pills)
        self.bar.update_state(self.state())
        self.assertIs(self.bar._pills["HW-10CCA58E"], first["HW-10CCA58E"],
                      "车辆集合没变时不应重建控件")
        self.sessions.append(snapshot("manual:192.168.150.9", "手动地址",
                                      host="192.168.150.9", transport="wired"))
        self.bar.update_state(self.state())
        self.assertEqual(len(self.bar._pills), 3)

    def test_status_labels_cover_every_state(self):
        self.sessions = [
            snapshot("A", "A", status="connecting", reason="等待 ROS 连接"),
            snapshot("B", "B", status="degraded", reason="ROS 已连接，画面未就绪"),
            snapshot("C", "C", status="degraded", reason="车辆身份不符，已禁止下发指令"),
            snapshot("D", "D", status="stopped", reason="未连接"),
        ]
        cfg = copy.deepcopy(self.cfg)
        cfg["cars"] = []
        self.app.cfg = cfg
        self.bar.update_state(self.state(vehicles=self.sessions, active_id="A"))
        self.root.update()
        texts = {sid: pill["state"].cget("text") for sid, pill in self.bar._pills.items()}
        self.assertIn("连接中", texts["A"])
        self.assertIn("画面未就绪", texts["B"])
        self.assertIn("身份不符", texts["C"])
        self.assertIn("未连接", texts["D"])

    def test_missing_fleet_data_does_not_break_status_chips(self):
        state = {"ws_connected": True, "battery_mv": 8000}
        self.bar.update_state(state)   # 旧调用方没有 vehicles/active_id
        self.assertIn("已连接", self.bar.lbl_conn.cget("text"))

    def test_short_reason_is_short(self):
        self.assertEqual(short_reason("车辆身份不符，已禁止下发指令"), "身份不符")
        self.assertEqual(short_reason("ROS 已连接，画面未就绪"), "画面未就绪")
        self.assertEqual(short_reason("等待 ROS 连接"), "等待 ROS")
        self.assertEqual(short_reason(""), "受限")


if __name__ == "__main__":
    unittest.main()
