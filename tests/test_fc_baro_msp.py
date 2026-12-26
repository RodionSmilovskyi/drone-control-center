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
        fc.logger = logging.getLogger("drone-fc.real")
        fc.serial_port = None
        fc.max_retries = 2
        fc.board = MagicMock()
        fc.board.CONFIG = {}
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

    def test_send_sensors_marks_opflow_quality_zero_when_unhealthy(self):
        fc = self._make_fc()
        fc.send_sensors(0.40, 12.0, -8.0, opflow_healthy=False)
        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(calls[1].args[0], 0x1F02)
        self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (0, 0, 0))

        fc.board.send_RAW_msg.reset_mock()
        fc.send_sensors(0.40, 12.0, -8.0, opflow_healthy=True)
        calls = fc.board.send_RAW_msg.call_args_list
        self.assertEqual(calls[1].args[0], 0x1F02)
        self.assertEqual(struct.unpack("<Bii", bytes(calls[1].kwargs["data"])), (255, 12, -8))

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
        self.assertEqual(att, [-1.2, 2.4, 19.0])
        self.assertEqual(sens, 179)
        self.assertEqual(mode, 524288)
        self.assertEqual(fc_alt, 0.41)

        fc.board = None
        self.assertEqual(fc.read_flight_debug(), ([], [], [], 0, 0, 0.0))

    def test_read_battery_returns_voltage_or_none_on_error(self):
        fc = self._make_fc()
        fc.board.send_RAW_msg.return_value = True
        fc.board.ANALOG = {"voltage": 15.423}
        with patch.object(fc_real.MSPy, "MSPCodes", {"MSP_ANALOG": 110}):
            self.assertEqual(fc.read_battery(), 15.42)

        fc.board.send_RAW_msg.side_effect = RuntimeError("serial hiccup")
        with patch.object(fc_real.MSPy, "MSPCodes", {"MSP_ANALOG": 110}):
            self.assertIsNone(fc.read_battery())

        fc.board = None
        self.assertIsNone(fc.read_battery())

    def test_is_sensor_shm_stale(self):
        now = 1000.0
        self.assertTrue(fc.is_sensor_shm_stale(0.0, now))
        self.assertTrue(fc.is_sensor_shm_stale(-1.0, now))
        self.assertFalse(fc.is_sensor_shm_stale(now - 0.03, now))
        self.assertTrue(fc.is_sensor_shm_stale(now - 1.5, now))

    def test_is_inav_baro_healthy(self):
        self.assertTrue(fc_real.is_inav_baro_healthy(179))
        self.assertFalse(fc_real.is_inav_baro_healthy(32945))
        self.assertFalse(fc_real.is_inav_baro_healthy(177))
        self.assertFalse(fc_real.is_inav_baro_healthy(32768 | 2))
        self.assertFalse(fc_real.is_inav_baro_healthy(0))

    def test_fc_real_logger_is_child_of_drone_fc(self):
        parent_logger = logging.getLogger("drone-fc")
        records = []

        class CaptureHandler(logging.Handler):
            def emit(self, record):
                records.append(record.getMessage())

        handler = CaptureHandler()
        parent_logger.addHandler(handler)
        prev_level = parent_logger.level
        parent_logger.setLevel(logging.INFO)
        try:
            with patch.object(fc_real.FCReal, "_connect"), patch.object(fc_real.FCReal, "_ensure_baro_healthy"):
                instance = fc_real.FCReal()
            self.assertEqual(instance.logger.name, "drone-fc.real")
            self.assertIs(instance.logger.parent, parent_logger)
            instance.logger.warning("baro-test-propagation")
            self.assertEqual(records, ["baro-test-propagation"])
        finally:
            parent_logger.removeHandler(handler)
            parent_logger.setLevel(prev_level)

    def test_ensure_baro_healthy_already_ok_skips_probe_and_reboot(self):
        fc_inst = self._make_fc()
        fc_inst.board.CONFIG = {"flightControllerIdentifier": "INAV", "activeSensors": 179, "mode": 0}
        with patch.object(fc_inst, "_probe_baro_health") as probe_mock:
            ok = fc_inst._ensure_baro_healthy()
        self.assertTrue(ok)
        probe_mock.assert_not_called()
        fc_inst.board.send_RAW_msg.assert_not_called()

    def test_ensure_baro_healthy_recovers_during_probe_without_reboot(self):
        fc_inst = self._make_fc()
        fc_inst.board.CONFIG = {"flightControllerIdentifier": "INAV", "activeSensors": 32945, "mode": 524288}
        with patch.object(fc_inst, "_probe_baro_health", return_value=(179, 0)) as probe_mock, patch.object(
            fc_inst, "_connect"
        ) as connect_mock:
            ok = fc_inst._ensure_baro_healthy()
        self.assertTrue(ok)
        probe_mock.assert_called_once()
        connect_mock.assert_not_called()
        fc_inst.board.send_RAW_msg.assert_not_called()

    def test_ensure_baro_healthy_reboots_once_when_latched_disarmed(self):
        fc_inst = self._make_fc()
        initial_board = fc_inst.board
        initial_board.CONFIG = {"flightControllerIdentifier": "INAV", "activeSensors": 32945, "mode": 524288}
        reconnected_board = MagicMock()
        reconnected_board.CONFIG = {"flightControllerIdentifier": "INAV", "activeSensors": 32945, "mode": 0}

        def fake_reconnect(serial_port=None, max_retries=5):
            fc_inst.board = reconnected_board

        with patch.object(fc_real.MSPy, "MSPCodes", {"MSP_REBOOT": 68, "MSP_STATUS_EX": 150}), patch.object(
            fc_inst, "_probe_baro_health", side_effect=[(32945, 524288), (179, 0)]
        ) as probe_mock, patch.object(fc_inst, "_connect", side_effect=fake_reconnect) as connect_mock, patch(
            "fc_real.time.sleep"
        ) as sleep_mock:
            ok = fc_inst._ensure_baro_healthy()

        self.assertTrue(ok)
        initial_board.send_RAW_msg.assert_called_once_with(68, data=[])
        initial_board.__exit__.assert_called_once_with(None, None, None)
        sleep_mock.assert_called_once_with(2.5)
        connect_mock.assert_called_once_with(serial_port=None, max_retries=2)
        self.assertEqual(probe_mock.call_count, 2)

    def test_ensure_baro_healthy_refuses_reboot_when_armed(self):
        fc_inst = self._make_fc()
        fc_inst.board.CONFIG = {"flightControllerIdentifier": "INAV", "activeSensors": 32945, "mode": 9}
        with patch.object(fc_real.MSPy, "MSPCodes", {"MSP_REBOOT": 68, "MSP_STATUS_EX": 150}), patch.object(
            fc_inst, "_probe_baro_health", return_value=(32945, 9)
        ), patch.object(fc_inst, "_connect") as connect_mock:
            ok = fc_inst._ensure_baro_healthy()
        self.assertFalse(ok)
        fc_inst.board.send_RAW_msg.assert_not_called()
        connect_mock.assert_not_called()


if __name__ == "__main__":
    unittest.main()
