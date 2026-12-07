import importlib.util
import os
import struct
import sys
import types
import unittest
from unittest.mock import MagicMock, patch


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


if __name__ == "__main__":
    unittest.main()
