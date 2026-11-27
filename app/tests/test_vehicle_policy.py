"""L3 配置层：车辆清单、自动连接选择、每车标定、结构迁移（全部离线）。"""
import copy
import unittest

from carapp.config import (CALIBRATIONS, DEFAULTS, _deep_merge, apply_calibration,
                           calibration_overrides, effective_calibration)
from carapp.core.vehicle_policy import (auto_connect_specs, migrate_to_vehicles,
                                        profile_endpoints, vehicle_specs)

KNOWN = "HW-10CCA58E"
KNOWN2 = "HW-A0857935"


def base_cfg():
    cfg = copy.deepcopy(DEFAULTS)
    cfg["car"]["profile_id"] = KNOWN
    cfg["car"]["transport"] = "sta"
    cfg["cars"] = [
        {"id": KNOWN, "name": "1 号车", "host": "192.168.150.3",
         "wifi_host": "192.168.149.1", "ssid": KNOWN, "sta_host": "192.168.167.118",
         "sta_ssid": "zte-lab"},
        {"id": KNOWN2, "name": "2 号车", "host": "192.168.150.2",
         "wifi_host": "192.168.149.1", "ssid": KNOWN2, "sta_host": "192.168.167.136",
         "sta_ssid": "zte-lab"},
    ]
    return cfg


class EndpointTests(unittest.TestCase):
    def test_old_shape(self):
        endpoints = profile_endpoints({"host": "1.1.1.1", "wifi_host": "2.2.2.2",
                                       "sta_host": "3.3.3.3"})
        self.assertEqual(endpoints["wired"], "1.1.1.1")
        self.assertEqual(endpoints["wifi"], "2.2.2.2")
        self.assertEqual(endpoints["sta"], "3.3.3.3")

    def test_new_shape_wins(self):
        endpoints = profile_endpoints({"host": "1.1.1.1",
                                       "endpoints": {"wired": "9.9.9.9"}})
        self.assertEqual(endpoints["wired"], "9.9.9.9")

    def test_missing_fields_are_blank(self):
        self.assertEqual(profile_endpoints({}), {"wired": "", "wifi": "", "sta": ""})


class SpecTests(unittest.TestCase):
    def test_specs_follow_configuration_order(self):
        specs = vehicle_specs(base_cfg())
        self.assertEqual([spec["id"] for spec in specs], [KNOWN, KNOWN2])
        self.assertEqual(specs[0]["endpoint"], "192.168.167.118")
        self.assertEqual(specs[1]["endpoint"], "192.168.167.136")

    def test_spec_uses_global_transport_by_default(self):
        cfg = base_cfg()
        specs = vehicle_specs(cfg)
        self.assertTrue(all(spec["transport"] == "sta" for spec in specs))
        self.assertEqual(specs[0]["sta_ssid"], "zte-lab")

    def test_per_profile_transport_overrides_global(self):
        cfg = base_cfg()
        cfg["cars"][1]["transport"] = "wired"
        specs = vehicle_specs(cfg)
        self.assertEqual(specs[1]["transport"], "wired")
        self.assertEqual(specs[1]["endpoint"], "192.168.150.2")
        self.assertEqual(specs[1]["sta_ssid"], "")

    def test_auto_connect_skips_blank_endpoint(self):
        cfg = base_cfg()
        cfg["cars"][1]["sta_host"] = ""
        specs = auto_connect_specs(cfg)
        self.assertEqual([spec["id"] for spec in specs], [KNOWN])

    def test_auto_connect_respects_flag(self):
        cfg = base_cfg()
        cfg["cars"][1]["auto_connect"] = False
        self.assertEqual([spec["id"] for spec in auto_connect_specs(cfg)], [KNOWN])

    def test_missing_cars_is_empty(self):
        self.assertEqual(vehicle_specs({"car": {}}), [])


class MigrationTests(unittest.TestCase):
    def test_migrate_builds_items_and_active(self):
        cfg = base_cfg()
        vehicles = migrate_to_vehicles(cfg)
        self.assertEqual(vehicles["active"], KNOWN)
        self.assertEqual([item["id"] for item in vehicles["items"]], [KNOWN, KNOWN2])
        self.assertEqual(vehicles["items"][0]["endpoints"]["sta"], "192.168.167.118")
        self.assertEqual(vehicles["items"][0]["transport"], "sta")

    def test_migrate_does_not_mutate_source(self):
        cfg = base_cfg()
        before = copy.deepcopy(cfg)
        migrate_to_vehicles(cfg)
        self.assertEqual(cfg, before)

    def test_unknown_active_falls_back(self):
        cfg = base_cfg()
        cfg["car"]["profile_id"] = "HW-00000000"
        vehicles = migrate_to_vehicles(cfg)
        self.assertEqual(vehicles["active"], KNOWN)

    def test_empty_config(self):
        self.assertEqual(migrate_to_vehicles({"car": {}, "cars": []}),
                         {"active": "", "items": []})


class CalibrationTests(unittest.TestCase):
    def test_overrides_are_copies(self):
        first = calibration_overrides(KNOWN)
        first["servo"]["limits"]["pitch"] = [0, 1]
        self.assertEqual(CALIBRATIONS[KNOWN]["servo"]["limits"]["pitch"], [1150, 2250])

    def test_unknown_profile_has_no_overrides(self):
        self.assertEqual(calibration_overrides("HW-00000000"), {})
        self.assertEqual(calibration_overrides(""), {})

    def test_effective_calibration_applies_profile_values(self):
        cfg = base_cfg()
        cfg["servo"]["limits"]["pitch"] = [1000, 2000]
        effective = effective_calibration(cfg, KNOWN)
        self.assertEqual(effective["servo"]["limits"]["pitch"], [1150, 2250])

    def test_effective_calibration_keeps_custom_for_unknown_profile(self):
        cfg = base_cfg()
        cfg["servo"]["limits"]["pitch"] = [1000, 2000]
        effective = effective_calibration(cfg, "HW-00000000")
        self.assertEqual(effective["servo"]["limits"]["pitch"], [1000, 2000])

    def test_effective_calibration_does_not_mutate_cfg(self):
        cfg = base_cfg()
        before = copy.deepcopy(cfg)
        effective_calibration(cfg, KNOWN)
        self.assertEqual(cfg, before)

    def test_presets_are_replaced_not_merged(self):
        cfg = base_cfg()
        cfg["servo"]["presets"] = {"自定义": {"pitch": 1500}}
        effective = effective_calibration(cfg, KNOWN)
        self.assertNotIn("自定义", effective["servo"]["presets"])
        self.assertIn("待机（张爪）", effective["servo"]["presets"])

    def test_two_profiles_do_not_share_objects(self):
        cfg = base_cfg()
        a = effective_calibration(cfg, KNOWN)
        b = effective_calibration(cfg, KNOWN2)
        a["servo"]["limits"]["pitch"] = [0, 1]
        self.assertEqual(b["servo"]["limits"]["pitch"], [1150, 2250])

    def test_apply_calibration_still_mutates_for_legacy_callers(self):
        cfg = base_cfg()
        cfg["servo"]["limits"]["pitch"] = [1000, 2000]
        apply_calibration(cfg)
        self.assertEqual(cfg["servo"]["limits"]["pitch"], [1150, 2250])

    def test_apply_calibration_accepts_explicit_profile(self):
        cfg = base_cfg()
        cfg["car"]["profile_id"] = KNOWN
        cfg["servo"]["limits"]["pitch"] = [1000, 2000]
        apply_calibration(cfg, KNOWN2)
        self.assertEqual(cfg["servo"]["limits"]["pitch"], [1150, 2250])

    def test_deep_merge_replaces_lists(self):
        merged = _deep_merge({"a": [1, 2], "b": {"c": 1}}, {"a": [3], "b": {"d": 2}})
        self.assertEqual(merged, {"a": [3], "b": {"c": 1, "d": 2}})


if __name__ == "__main__":
    unittest.main()
