import json
import tempfile
import unittest
from pathlib import Path

from app_new.core.dashboard_data import DashboardRepository


class FakeProbe:
    def __init__(self, values):
        self.values = values

    def snapshot(self, vehicle_id=None):
        return self.values.get(vehicle_id, {})


class DashboardRepositoryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        settings = self.root / "app" / "config" / "settings.json"
        settings.parent.mkdir(parents=True)
        maps = self.root / "app" / "savedMap"
        (maps / "map_a").mkdir(parents=True)
        (maps / "map_b").mkdir(parents=True)
        (maps / "notes").mkdir(parents=True)
        (maps / "map_a" / "road_network.yaml").write_text("image: map.pgm\n", encoding="utf-8")
        (maps / "map_b" / "project.json").write_text('{"ok": true}', encoding="utf-8")
        payload = {
            "car": {
                "profile_id": "CAR-2",
                "transport": "sta",
                "ws_port": 9090,
                "http_port": 8080,
                "host": "manual.example",
            },
            "cars": [
                {
                    "id": "CAR-1",
                    "name": "一号车",
                    "host": "10.0.0.1",
                    "wifi_host": "192.168.4.1",
                    "sta_host": "10.0.0.11",
                    "sta_ssid": "lab",
                },
                {
                    "id": "CAR-2",
                    "name": "二号车",
                    "host": "10.0.0.2",
                    "wifi_host": "192.168.4.1",
                    "sta_host": "10.0.0.22",
                    "sta_ssid": "lab",
                },
            ],
            "camera": {
                "default_topic": "/image_raw",
                "save_dir": "C:/private/path",
            },
            "terminal": {
                "username": "pi",
                "password": "not-for-dashboard",
            },
        }
        settings.write_text(json.dumps(payload), encoding="utf-8")
        self.repo = DashboardRepository(settings, maps)

    def tearDown(self):
        self.temp.cleanup()

    def test_selects_configured_profile_and_counts_map_sets(self):
        snapshot = self.repo.snapshot()
        self.assertEqual(snapshot["vehicle"]["id"], "CAR-2")
        self.assertEqual(snapshot["vehicle"]["endpoint"], "10.0.0.22")
        self.assertEqual(snapshot["system"]["map_count"], 2)
        self.assertEqual(snapshot["system"]["feature_count"], 8)

    def test_snapshot_does_not_expose_terminal_credentials(self):
        text = json.dumps(self.repo.snapshot(), ensure_ascii=False)
        self.assertNotIn("not-for-dashboard", text)
        self.assertNotIn("private/path", text)

    def test_all_vehicle_view_aggregates_probe_status(self):
        repo = DashboardRepository(
            self.repo.paths.settings,
            self.repo.paths.saved_maps,
            probe=FakeProbe(
                {
                    "CAR-1": {"ros_reachable": True, "camera_reachable": False},
                    "CAR-2": {"ros_reachable": False, "camera_reachable": True},
                }
            ),
        )
        snapshot = repo.snapshot("all")
        self.assertEqual(snapshot["vehicle"]["id"], "all")
        self.assertTrue(snapshot["vehicle"]["online"])
        self.assertEqual(snapshot["system"]["online_count"], 2)
        self.assertEqual(snapshot["vehicle"]["ros_label"], "1 路可达")

    def test_camera_target_uses_configured_http_port(self):
        target = self.repo.camera_target("CAR-1")
        self.assertEqual(target["host"], "10.0.0.11")
        self.assertEqual(target["port"], 8080)
        self.assertIn("topic=/image_raw", target["path"])
        self.assertEqual(target["mode"], "jpeg")
        self.assertEqual(target["width"], 0)
        self.assertEqual(target["quality"], 75)

    def test_control_target_uses_original_base_topic(self):
        self.repo._config["base"] = {
            "topic": "/controller/cmd_vel",
            "turn_speed": 0.35,
        }
        target = self.repo.control_target("CAR-2")
        self.assertEqual(target["vehicle_id"], "CAR-2")
        self.assertEqual(target["host"], "10.0.0.22")
        self.assertEqual(target["base_topic"], "/controller/cmd_vel")
        self.assertEqual(target["turn_speed"], 0.35)

    def test_page_routes_keep_the_navigation_contract(self):
        snapshot = self.repo.snapshot()
        routes = snapshot["page_routes"]
        self.assertEqual(snapshot["system"]["page_count"], 5)
        self.assertEqual(
            [route["title"] for route in routes],
            ["基础功能", "沙盘生态", "AI助手", "实景导航", "集成终端"],
        )
        self.assertEqual(
            [route["hash"] for route in routes],
            [
                "#/basic-control",
                "#/sandbox",
                "#/ai-assistant",
                "#/real-navigation",
                "#/integrated-terminal",
            ],
        )
        self.assertTrue(all(route["implementation"] == "placeholder" for route in routes))
        self.assertTrue(all(route["status_label"] == "接口已保留" for route in routes))


if __name__ == "__main__":
    unittest.main()
