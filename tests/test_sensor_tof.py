import logging
import os
import struct
import sys
import threading
import time
import types
import unittest
from unittest.mock import MagicMock, patch


import importlib.util


def _load_sensor_real_module():
    sensor_real_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "../services/drone-sensors/sensor_real.py")
    )
    spec = importlib.util.spec_from_file_location("sensor_real_tof_test", sensor_real_path)
    module = importlib.util.module_from_spec(spec)
    stubs = {
        "board": types.ModuleType("board"),
        "digitalio": types.ModuleType("digitalio"),
        "adafruit_vl53l1x": types.ModuleType("adafruit_vl53l1x"),
        "pmw3901": types.ModuleType("pmw3901"),
    }
    stubs["board"].D17 = 17
    stubs["board"].D27 = 27
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


class TestSensorToFInterMeasurement(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sensor_real = _load_sensor_real_module()

    def test_set_vl53l1x_inter_measurement_ms_writes_expected_register(self):
        fake_sensor = MagicMock()
        # 0x0528 & 0x03FF = 0x0128 = 296; round(296 * 35 * 1.075) = round(11137.0) = 11137
        fake_sensor._read_register.return_value = struct.pack(">H", 0x0528)

        reg_val = self.sensor_real.set_vl53l1x_inter_measurement_ms(fake_sensor, 35)

        self.assertEqual(reg_val, 11137)
        fake_sensor._read_register.assert_called_once_with(
            self.sensor_real.VL53L1X_RESULT_OSC_CALIBRATE_VAL, 2
        )
        fake_sensor._write_register.assert_called_once_with(
            self.sensor_real.VL53L1X_SYSTEM_INTERMEASUREMENT_PERIOD,
            struct.pack(">I", 11137),
        )

    def test_set_vl53l1x_inter_measurement_ms_rejects_zero_clock_pll(self):
        for raw_word in (0x0000, 0xFC00):
            fake_sensor = MagicMock()
            fake_sensor._read_register.return_value = struct.pack(">H", raw_word)

            with self.assertRaises(ValueError):
                self.sensor_real.set_vl53l1x_inter_measurement_ms(fake_sensor, 35)

            fake_sensor._write_register.assert_not_called()


class TestSensorOpticalFlowRecovery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sensor_real = _load_sensor_real_module()

    def _make_bare_sensor(self):
        sr = self.sensor_real.SensorReal.__new__(self.sensor_real.SensorReal)
        sr.logger = logging.getLogger("Sensor_Real_Test")
        sr.flow = None
        sr.altitude = 0.0
        sr.front_dist = 0.0
        sr.shift_x = 0.0
        sr.shift_y = 0.0
        sr.vel_x_norm = 0.0
        sr.vel_y_norm = 0.0
        sr.filtered_dx = 0.0
        sr.filtered_dy = 0.0
        sr.raw_dx = 0.0
        sr.raw_dy = 0.0
        sr.last_down_tof_time = 0.0
        sr.last_front_tof_time = 0.0
        sr.flow_healthy = False
        sr.ALPHA_VEL = 0.3
        sr.last_time = time.time()
        sr.stop_thread = False
        sr.lock = threading.Lock()
        return sr

    def test_init_flow_retries_and_closes_previous_spi_dev(self):
        sr = self._make_bare_sensor()
        old_flow = MagicMock()
        old_flow.spi_dev = MagicMock()
        old_flow._cs = MagicMock()
        sr.flow = old_flow

        good_flow = MagicMock()
        good_flow.spi_dev = MagicMock()
        good_flow.get_id.return_value = (0x49, 0x00)

        with patch.object(
            self.sensor_real.pmw3901,
            "PMW3901",
            side_effect=[
                RuntimeError("Invalid Product ID or Revision for PMW3901: 0x00/0x00"),
                good_flow,
            ],
            create=True,
        ) as ctor_mock, patch.object(self.sensor_real.time, "sleep"):
            ok = sr._init_flow(max_attempts=3, retry_delay=0.01)

        self.assertTrue(ok)
        self.assertTrue(sr.flow_healthy)
        old_flow.spi_dev.close.assert_called_once()
        old_flow._cs.release.assert_called_once()
        self.assertEqual(ctor_mock.call_count, 2)
        self.assertIs(sr.flow, good_flow)
        good_flow.set_rotation.assert_called_once_with(0)
        self.assertEqual(good_flow.spi_dev.max_speed_hz, 500000)

    def test_airborne_stall_watchdog_triggers_reinit_only_when_airborne(self):
        # 1. On the floor (altitude < 0.08m), timeouts must NOT trigger _init_flow
        sr_floor = self._make_bare_sensor()
        sr_floor.altitude = 0.01
        floor_flow = MagicMock()
        floor_flow.get_id.return_value = (0x49, 0x00)
        stall_count = self.sensor_real.AIRBORNE_FLOW_STALL_TIMEOUTS
        calls = {"n": 0}

        def floor_get_motion(timeout=0.025):
            calls["n"] += 1
            if calls["n"] >= stall_count + 2:
                sr_floor.stop_thread = True
            raise RuntimeError("Timed out waiting for motion data.")

        floor_flow.get_motion.side_effect = floor_get_motion
        sr_floor.flow = floor_flow

        with patch.object(sr_floor, "_init_flow") as reinit_mock, patch.object(
            self.sensor_real.time, "time", side_effect=[100.0] + [110.0] * (stall_count + 5)
        ):
            sr_floor._poll_flow_loop()
        reinit_mock.assert_not_called()

        # 2. Airborne (altitude >= 0.08m), consecutive timeouts >= AIRBORNE_FLOW_STALL_TIMEOUTS trigger _init_flow
        sr_air = self._make_bare_sensor()
        sr_air.altitude = 0.25
        air_flow = MagicMock()
        air_flow.get_id.return_value = (0x49, 0x00)
        air_flow._read.side_effect = [120, 90]
        air_calls = {"n": 0}

        def air_get_motion(timeout=0.025):
            air_calls["n"] += 1
            if air_calls["n"] >= stall_count:
                sr_air.stop_thread = True
            raise RuntimeError("Timed out waiting for motion data.")

        air_flow.get_motion.side_effect = air_get_motion
        sr_air.flow = air_flow

        with patch.object(sr_air, "_init_flow", return_value=True) as reinit_mock, patch.object(
            self.sensor_real.time, "time", side_effect=[100.0] + [110.0] * (stall_count + 5)
        ), patch.object(sr_air.logger, "warning") as warn_mock:
            sr_air._poll_flow_loop()

        reinit_mock.assert_called_once_with(max_attempts=2, retry_delay=0.05)
        warn_mock.assert_called_once()
        self.assertIn("squal=120", warn_mock.call_args.args[0])

    def test_flow_periodic_id_check_detects_0x00_and_triggers_reinit(self):
        sr = self._make_bare_sensor()
        sr.flow_healthy = True
        bad_flow = MagicMock()
        bad_flow.get_id.return_value = (0x00, 0x00)
        sr.flow = bad_flow

        def stop_after_reinit(**kwargs):
            sr.stop_thread = True
            return False

        with patch.object(sr, "_init_flow", side_effect=stop_after_reinit) as reinit_mock, patch.object(
            self.sensor_real.time, "time", side_effect=[100.0, 102.0, 103.0]
        ), patch.object(sr.logger, "warning") as warn_mock:
            sr._poll_flow_loop()

        self.assertFalse(sr.flow_healthy)
        reinit_mock.assert_called_once_with(max_attempts=2, retry_delay=0.05)
        warn_mock.assert_called_once()
        self.assertIn("0x00/0x00", warn_mock.call_args.args[0])

    def test_read_reports_per_sensor_health_bitmask(self):
        sr = self._make_bare_sensor()
        sr.flow = MagicMock()
        now = time.time()

        # All healthy (1 | 2 | 4 = 7)
        sr.last_down_tof_time = now
        sr.last_front_tof_time = now
        sr.flow_healthy = True
        self.assertEqual(sr.read()[8], 7.0)

        # OpFlow dead -> Down + Front only (1 | 2 = 3)
        sr.flow_healthy = False
        self.assertEqual(sr.read()[8], 3.0)

        # Front ToF stale, OpFlow healthy -> Down + OpFlow (1 | 4 = 5)
        sr.last_front_tof_time = now - 5.0
        sr.flow_healthy = True
        self.assertEqual(sr.read()[8], 5.0)

        # All dead -> 0
        sr.last_down_tof_time = now - 5.0
        sr.flow_healthy = False
        self.assertEqual(sr.read()[8], 0.0)


if __name__ == "__main__":
    unittest.main()
