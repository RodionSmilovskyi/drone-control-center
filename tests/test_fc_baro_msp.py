import logging
import os
import struct
import sys
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "../services/drone-fc")))

_added_yamspy_stub = False
if "yamspy" not in sys.modules:
    try:
        import yamspy  # noqa: F401
    except ImportError:
        _yamspy_stub = MagicMock()
        sys.modules["yamspy"] = _yamspy_stub
        _added_yamspy_stub = True

_added_zmq_stub = False
if "zmq" not in sys.modules:
    try:
        import zmq  # noqa: F401
    except ImportError:
        sys.modules["zmq"] = MagicMock()
        _added_zmq_stub = True

import fc  # noqa: E402
import fc_real  # noqa: E402


def tearDownModule():
    if _added_yamspy_stub and "yamspy" in sys.modules:
        del sys.modules["yamspy"]
    if _added_zmq_stub and "zmq" in sys.modules:
        del sys.modules["zmq"]


class TestFCBaroMSP(unittest.TestCase):
    def _make_fc(self):
        fc = fc_real.FCReal.__new__(fc_real.FCReal)
        fc.logger = logging.getLogger("test-fc-real")
        fc.board = MagicMock()
        return fc

    def test_altitude_to_pressure_pa(self):
        self.assertAlmostEqual(fc_real.altitude_to_pressure_pa(0.0), 101325.0, places=5)
        self.assertAlmostEqual(fc_real.altitude_to_pressure_pa(-0.5), 101325.0, places=5)

        for alt_m in (0.40, 1.50):
            pressure_pa = fc_real.altitude_to_pressure_pa(alt_m)
            recovered_alt_m = 44330.0 * (1.0 - (pressure_pa / 101325.0) ** 0.190295)
            self.assertAlmostEqual(recovered_alt_m, alt_m, delta=0.001)

    def test_send_sensors_valid_altitude_packs_rf_of_and_baro(self):
        fc = self._make_fc()
        fc.send_sensors(0.40, 3.2, -1.8)

        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(len(calls), 3)

        # 1. Rangefinder (0x1F01)
        rf_cmd = calls[0].args[0]
        rf_data = bytes(calls[0].kwargs["data"])
        self.assertEqual(rf_cmd, 0x1F01)
        self.assertEqual(struct.unpack("<Bi", rf_data), (255, 400))

        # 2. Optical Flow (0x1F02)
        of_cmd = calls[1].args[0]
        of_data = bytes(calls[1].kwargs["data"])
        self.assertEqual(of_cmd, 0x1F02)
        self.assertEqual(struct.unpack("<Bii", of_data), (255, 3, -2))

        # 3. Barometer (0x1F05)
        baro_cmd = calls[2].args[0]
        baro_data = bytes(calls[2].kwargs["data"])
        self.assertEqual(baro_cmd, 0x1F05)
        self.assertEqual(len(baro_data), 11)
        instance, _time_ms, pressure_pa, temp_cc = struct.unpack("<BIfh", baro_data)
        self.assertEqual(instance, 0)
        self.assertAlmostEqual(pressure_pa, fc_real.altitude_to_pressure_pa(0.40), delta=0.05)
        self.assertEqual(temp_cc, 2500)

    def test_send_sensors_zero_altitude_keeps_baro_alive(self):
        fc = self._make_fc()
        fc.send_sensors(0.0, 0.0, 0.0)

        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(len(calls), 3)

        # 1. Rangefinder reports out-of-range below 0.005m
        self.assertEqual(calls[0].args[0], 0x1F01)
        self.assertEqual(struct.unpack("<Bi", bytes(calls[0].kwargs["data"])), (0, -1))

        # 3. Barometer stays alive at ground baseline 101325.0 Pa
        self.assertEqual(calls[2].args[0], 0x1F05)
        baro_data = bytes(calls[2].kwargs["data"])
        instance, _time_ms, pressure_pa, temp_cc = struct.unpack("<BIfh", baro_data)
        self.assertEqual(instance, 0)
        self.assertAlmostEqual(pressure_pa, 101325.0, delta=0.05)
        self.assertEqual(temp_cc, 2500)

    def test_send_sensors_suppresses_low_altitude_opflow_glare(self):
        fc = self._make_fc()

        # Below MIN_OPFLOW_ALTITUDE_M (0.08m), optical flow deltas must be zeroed while keeping quality=255
        for low_alt in (0.01, 0.06):
            fc.board.send_RAW_msg.reset_mock()
            fc.send_sensors(low_alt, -40.0, 184.0)
            calls = fc.board.send_RAW_msg.call_args_list
            self.assertEqual(calls[1].args[0], 0x1F02)
            self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (255, 0, 0))

        # At or above 0.08m, raw pixel deltas pass through normally
        fc.board.send_RAW_msg.reset_mock()
        fc.send_sensors(0.08, -40.0, 184.0)
        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(calls[1].args[0], 0x1F02)
        self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (255, -40, 184))

    def test_send_sensors_suppresses_opflow_spi_glitch(self):
        fc = self._make_fc()

        # Physically impossible SPI burst spikes (> MAX_OPFLOW_DELTA_PX = 200) must zero flow while keeping quality=255
        fc.send_sensors(0.34, 32.0, -796.0)
        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(calls[1].args[0], 0x1F02)
        self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (255, 0, 0))

        # Normal in-bounds airborne flow deltas pass through normally
        fc.board.send_RAW_msg.reset_mock()
        fc.send_sensors(0.34, 32.0, -45.0)
        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(calls[1].args[0], 0x1F02)
        self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (255, 32, -45))

    def test_send_sensors_warns_when_msp_send_returns_false(self):
        fc = self._make_fc()
        fc.board.send_RAW_msg.side_effect = [True, False, True]
        with patch.object(fc.logger, "warning") as warn_mock:
            fc.send_sensors(0.40, 0.0, 0.0)
        warn_mock.assert_called_once()
        self.assertIn("OPFLOW", warn_mock.call_args.args[0])

    def test_read_flight_debug_returns_nav_dbg_att_status_and_alt(self):
        fc = self._make_fc()
        fc.board.send_RAW_msg.return_value = True
        fc.board.receive_msg.return_value = {"dataView": [1, 3, 0, 1, 0, 19, 0]}
        fc.board.SENSOR_DATA = {"debug": [-10, 5, 1, 2], "kinematics": [-1.24, 2.36, 19.0], "altitude": 0.412}
        fc.board.CONFIG = {"activeSensors": 179, "mode": 524288}
        codes = {
            "MSP_NAV_STATUS": 121,
            "MSP_DEBUG": 247,
            "MSP_ATTITUDE": 108,
            "MSP_STATUS_EX": 150,
            "MSP_ALTITUDE": 109,
        }
        with patch.object(fc_real.MSPy, "MSPCodes", codes):
            nav, dbg, att, sens, mode, fc_alt = fc.read_flight_debug()
        self.assertEqual(nav, [1, 3, 0, 1, 0, 19, 0])
        self.assertEqual(dbg, [-10, 5, 1, 2])
        self.assertEqual(att, [-1.2, 2.4])
        self.assertEqual(sens, 179)
        self.assertEqual(mode, 524288)
        self.assertEqual(fc_alt, 0.41)

        fc.board = None
        self.assertEqual(fc.read_flight_debug(), ([], [], [], 0, 0, 0.0))

    def test_is_sensor_shm_stale(self):
        now = 1000.0
        self.assertTrue(fc.is_sensor_shm_stale(0.0, now))
        self.assertTrue(fc.is_sensor_shm_stale(-1.0, now))
        self.assertFalse(fc.is_sensor_shm_stale(now - 0.03, now))
        self.assertTrue(fc.is_sensor_shm_stale(now - 1.5, now))


if __name__ == "__main__":
    unittest.main()
