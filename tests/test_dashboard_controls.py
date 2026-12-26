import os
import sys
import unittest
from unittest.mock import MagicMock
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

_added_stubs = []
for _mod in (
    "zmq",
    "rich",
    "rich.console",
    "rich.layout",
    "rich.panel",
    "rich.live",
    "rich.text",
    "rich.table",
):
    if _mod not in sys.modules:
        try:
            __import__(_mod)
        except ImportError:
            sys.modules[_mod] = MagicMock()
            _added_stubs.append(_mod)

import dashboard  # noqa: E402


def tearDownModule():
    for _mod in _added_stubs:
        sys.modules.pop(_mod, None)


class TestDashboardControls(unittest.TestCase):
    def test_mode_transitions_and_disarm_resets_xy(self):
        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("a", "disarmed", 0.133, 0.0, 0.0)
        self.assertEqual((mode, sz, sx, sy, pub, quit_flag), ("armed", 0.133, 0.0, 0.0, True, False))

        # Pressing 'a' again when already armed does not republish
        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("a", "armed", 0.133, 0.0, 0.0)
        self.assertFalse(pub)

        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("x", "armed", 0.133, 0.0, 0.0)
        self.assertEqual((mode, sz, sx, sy, pub, quit_flag), ("ai", 0.133, 0.0, 0.0, True, False))

        # Disarming resets active XY shifts to 0.0 while preserving Z
        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("d", "ai", 0.133, 0.15, -0.10)
        self.assertEqual((mode, sz, sx, sy, pub, quit_flag), ("disarmed", 0.133, 0.0, 0.0, True, False))

        # Disarming when already disarmed with non-zero XY still resets XY and publishes
        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("d", "disarmed", 0.133, 0.05, 0.0)
        self.assertEqual((mode, sz, sx, sy, pub, quit_flag), ("disarmed", 0.133, 0.0, 0.0, True, False))

    def test_z_and_xy_step_round_trip_and_clamping(self):
        # W/S Z steps
        _, sz, _, _, pub, _ = dashboard.apply_key_command("w", "ai", 0.133, 0.0, 0.0)
        self.assertTrue(pub)
        self.assertEqual(sz, round(0.133 + dashboard.SHIFT_Z_STEP, 3))

        _, sz_max, _, _, _, _ = dashboard.apply_key_command("w", "ai", 0.995, 0.0, 0.0)
        self.assertEqual(sz_max, 1.0)
        _, sz_min, _, _, _, _ = dashboard.apply_key_command("s", "ai", -0.995, 0.0, 0.0)
        self.assertEqual(sz_min, -1.0)

        # I/K Forward/Backward (shift_y) and exact round-trip to 0.0
        _, _, sx, sy, pub, _ = dashboard.apply_key_command("i", "ai", 0.133, 0.0, 0.0)
        self.assertTrue(pub)
        self.assertEqual((sx, sy), (0.0, 0.05))
        _, _, sx, sy, pub, _ = dashboard.apply_key_command("k", "ai", 0.133, sx, sy)
        self.assertTrue(pub)
        self.assertEqual((sx, sy), (0.0, 0.0))

        # L/J Right/Left (shift_x) and exact round-trip to 0.0
        _, _, sx, sy, pub, _ = dashboard.apply_key_command("l", "ai", 0.133, 0.0, 0.0)
        self.assertTrue(pub)
        self.assertEqual((sx, sy), (0.05, 0.0))
        _, _, sx, sy, pub, _ = dashboard.apply_key_command("j", "ai", 0.133, sx, sy)
        self.assertTrue(pub)
        self.assertEqual((sx, sy), (0.0, 0.0))

        # Clamping at [-1.0, 1.0]
        _, _, sx_max, _, _, _ = dashboard.apply_key_command("l", "ai", 0.133, 0.98, 0.0)
        self.assertEqual(sx_max, 1.0)
        _, _, _, sy_min, _, _ = dashboard.apply_key_command("k", "ai", 0.133, 0.0, -0.98)
        self.assertEqual(sy_min, -1.0)

    def test_center_hold_xy_and_quit(self):
        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("c", "ai", 0.15, 0.25, -0.35)
        self.assertEqual((mode, sz, sx, sy, pub, quit_flag), ("ai", 0.15, 0.0, 0.0, True, False))

        mode, sz, sx, sy, pub, quit_flag = dashboard.apply_key_command("q", "ai", 0.15, 0.25, -0.35)
        self.assertTrue(quit_flag)
        self.assertFalse(pub)

    def test_evaluate_sensor_health_reports_ok_degraded_and_fail(self):
        now = 1000.0
        hbs = np.array([now - 0.1, now - 0.1, now - 0.1], dtype=np.float64)

        # All 3 sensors healthy (bitmask = 7)
        obs_ok = np.zeros(10, dtype=np.float64)
        obs_ok[9] = 7.0
        h_ok = dashboard.evaluate_sensor_health(hbs, obs_ok, now=now)
        self.assertTrue(h_ok["all_sensors_ok"])
        self.assertEqual(h_ok["sensors_label"], "Ok")

        # OpFlow dead (bitmask = 3: Down + Front ToF only) -> Degraded
        obs_deg = np.zeros(10, dtype=np.float64)
        obs_deg[9] = 3.0
        h_deg = dashboard.evaluate_sensor_health(hbs, obs_deg, now=now)
        self.assertFalse(h_deg["all_sensors_ok"])
        self.assertTrue(h_deg["down_tof_ok"])
        self.assertTrue(h_deg["front_tof_ok"])
        self.assertFalse(h_deg["opflow_ok"])
        self.assertEqual(h_deg["sensors_label"], "Degraded")

        # Stale heartbeat -> Fail
        hbs_stale = np.array([now - 2.0, now - 0.1, now - 0.1], dtype=np.float64)
        h_fail = dashboard.evaluate_sensor_health(hbs_stale, obs_ok, now=now)
        self.assertFalse(h_fail["sensors_hb_ok"])
        self.assertFalse(h_fail["all_sensors_ok"])
        self.assertEqual(h_fail["sensors_label"], "Fail")

    def test_evaluate_battery_status_thresholds_and_stale(self):
        now = 1000.0
        ok = dashboard.evaluate_battery_status(16.1, now - 0.5, now=now)
        self.assertEqual(ok["state"], "ok")
        self.assertEqual(ok["style"], "bold green")
        self.assertEqual(ok["warning"], "")
        self.assertIn("16.10V", ok["label"])

        low = dashboard.evaluate_battery_status(14.5, now - 0.5, now=now)
        self.assertEqual(low["state"], "low")
        self.assertEqual(low["style"], "bold yellow")
        self.assertIn("LOW BATTERY", low["warning"])

        crit = dashboard.evaluate_battery_status(13.7, now - 0.5, now=now)
        self.assertEqual(crit["state"], "critical")
        self.assertEqual(crit["style"], "bold red")
        self.assertIn("CRITICAL BATTERY", crit["warning"])

        high = dashboard.evaluate_battery_status(17.5, now - 0.5, now=now)
        self.assertEqual(high["state"], "high")
        self.assertEqual(high["style"], "bold red")
        self.assertIn("TOO HIGH", high["warning"])

        usb = dashboard.evaluate_battery_status(0.0, now - 0.5, now=now)
        self.assertEqual(usb["state"], "usb")
        self.assertEqual(usb["warning"], "")

        stale = dashboard.evaluate_battery_status(16.1, now - 4.0, now=now)
        self.assertEqual(stale["state"], "stale")
        self.assertEqual(stale["label"], "N/A")


if __name__ == "__main__":
    unittest.main()
