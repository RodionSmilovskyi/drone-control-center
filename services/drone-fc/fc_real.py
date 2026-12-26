import time
import logging
import glob
import os
import struct
from yamspy import MSPy

MSP2_SENSOR_RANGEFINDER = 0x1F01
MSP2_SENSOR_OPTICALFLOW = 0x1F02
MSP2_SENSOR_BARO = 0x1F05
MIN_OPFLOW_ALTITUDE_M = 0.08
MAX_OPFLOW_DELTA_PX = 200
INAV_SENSOR_BARO = 1 << 1
INAV_SENSOR_HARDWARE_FAILURE = 1 << 15
MSP_REBOOT_CODE = 68


def is_inav_baro_healthy(active_sensors: int) -> bool:
    """Returns True when iNAV reports BARO active without HARDWARE_FAILURE."""
    sensors = int(active_sensors)
    return bool((sensors & INAV_SENSOR_BARO) and not (sensors & INAV_SENSOR_HARDWARE_FAILURE))


def altitude_to_pressure_pa(altitude_m: float) -> float:
    """Converts altitude above ground (meters) to standard ISA pressure (Pascals) for MSP2_SENSOR_BARO."""
    safe_alt_m = max(0.0, float(altitude_m))
    return 101325.0 * (1.0 - safe_alt_m / 44330.0) ** 5.255

class FCReal:
    """Real provider for the flight controller using MSPy over a serial connection."""
    def __init__(self, serial_port=None, baudrate=115200, max_retries=5):
        self.logger = logging.getLogger("drone-fc.real")
        self.baudrate = baudrate
        self.serial_port = serial_port
        self.max_retries = max_retries
        self.board = None
        self.active_port = None
        self._last_sensor_drop_warn = 0.0

        self._connect(serial_port=serial_port, max_retries=max_retries)
        self._ensure_baro_healthy()

    def _connect(self, serial_port=None, max_retries=5):
        """Discovers serial port, connects MSPy, and runs initialization sequence."""
        if serial_port:
            candidate_ports = [serial_port]
        else:
            detected = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
            candidate_ports = detected if detected else ["/dev/ttyACM0", "/dev/ttyACM1"]

        last_error = None
        for attempt in range(1, max_retries + 1):
            for port in candidate_ports:
                if not os.path.exists(port) and len(candidate_ports) > 1:
                    continue
                try:
                    self.logger.info(f"[Attempt {attempt}/{max_retries}] Connecting to FC on {port}...")
                    board = MSPy(device=port, loglevel='WARNING', baudrate=self.baudrate)
                    if board.__enter__() == 1:
                        try:
                            board.__exit__(None, None, None)
                        except Exception:
                            pass
                        raise Exception(f"Could not connect to flight controller at {port}")

                    self.board = board
                    self.active_port = port
                    self.logger.info(f"Connected to FC on {port}! Running initialization sequence...")
                    self._init_sequence()
                    self.logger.info(f"FC initialization sequence complete on {port}.")
                    return
                except Exception as e:
                    last_error = e
                    self.logger.warning(f"Connection attempt on {port} failed: {e}")
                    if self.board:
                        try:
                            self.board.__exit__(None, None, None)
                        except Exception:
                            pass
                        self.board = None
                    time.sleep(0.5)

            time.sleep(0.5)
            # Re-scan ports in case USB re-enumerated during sleep
            if not serial_port:
                detected = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
                if detected:
                    candidate_ports = detected

        raise Exception(f"Failed to connect to flight controller after {max_retries} attempts. Last error: {last_error}")

    def _query_sensor_status(self):
        """Queries MSP_STATUS_EX and returns (active_sensors, mode_mask)."""
        if not self.board:
            return 0, 0
        try:
            if self.board.send_RAW_msg(MSPy.MSPCodes["MSP_STATUS_EX"], data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                active_sensors = int(self.board.CONFIG.get("activeSensors", 0))
                mode_mask = int(self.board.CONFIG.get("mode", 0))
                return active_sensors, mode_mask
        except Exception as e:
            self.logger.debug(f"_query_sensor_status MSP_STATUS_EX error: {e}")
        return 0, 0

    def _probe_baro_health(self, frames: int = 40, interval_sec: float = 0.04):
        """Streams MSPv2 sensor frames and polls MSP_STATUS_EX until BARO is healthy or frames expire."""
        sens, mode = 0, 0
        for _ in range(frames):
            self.send_sensors(0.01, 0.0, 0.0)
            time.sleep(interval_sec)
            sens, mode = self._query_sensor_status()
            if is_inav_baro_healthy(sens):
                break
        return sens, mode

    def _ensure_baro_healthy(self) -> bool:
        """
        Verifies iNAV MSP barometer health at startup; performs a single-shot disarmed
        MSP_REBOOT if iNAV latched HARDWARE_FAILURE across a drone-fc restart.
        """
        if not self.board or self.board.CONFIG.get("flightControllerIdentifier") != "INAV":
            return True

        sens = int(self.board.CONFIG.get("activeSensors", 0))
        mode = int(self.board.CONFIG.get("mode", 0))
        if is_inav_baro_healthy(sens):
            self.logger.info(f"FC BARO healthy on connect (sens={sens}).")
            return True

        sens, mode = self._probe_baro_health(frames=40, interval_sec=0.04)
        if is_inav_baro_healthy(sens):
            self.logger.info(f"FC BARO activated after MSPv2 sensor probe (sens={sens}).")
            return True

        if (mode & 1) != 0:
            self.logger.error(f"FC BARO unhealthy (sens={sens}) while ARMED (mode={mode}); skipping MSP_REBOOT.")
            return False

        self.logger.warning(
            f"FC BARO latched unhealthy (sens={sens}, mode={mode}) after MSPv2 probe; "
            "sending MSP_REBOOT to clear hardware failure..."
        )
        try:
            reboot_code = MSPy.MSPCodes.get("MSP_REBOOT", MSP_REBOOT_CODE)
            self.board.send_RAW_msg(reboot_code, data=[])
        except Exception as e:
            self.logger.warning(f"MSP_REBOOT send error: {e}")
        try:
            self.board.__exit__(None, None, None)
        except Exception:
            pass
        self.board = None

        time.sleep(2.5)
        self._connect(serial_port=self.serial_port, max_retries=self.max_retries)
        sens, mode = self._probe_baro_health(frames=50, interval_sec=0.04)
        if is_inav_baro_healthy(sens):
            self.logger.info(f"FC BARO recovered after MSP_REBOOT (sens={sens}).")
            return True

        self.logger.error(f"FC BARO still unhealthy after MSP_REBOOT (sens={sens}, mode={mode})!")
        return False

    def _init_sequence(self):
        # Essential initialization sequence to prevent failsafe
        command_list = [
            'MSP_API_VERSION', 'MSP_FC_VARIANT', 'MSP_FC_VERSION', 'MSP_BUILD_INFO', 
            'MSP_BOARD_INFO', 'MSP_UID', 'MSP_ACC_TRIM', 'MSP_NAME', 'MSP_STATUS', 'MSP_STATUS_EX',
            'MSP_BATTERY_CONFIG', 'MSP_BATTERY_STATE', 'MSP_BOXNAMES', 'MSP_ATTITUDE', 'MSP_ALTITUDE'
        ]
        
        for msg in command_list: 
            try:
                if self.board.send_RAW_msg(MSPy.MSPCodes[msg], data=[]):
                    dataHandler = self.board.receive_msg()
                    self.board.process_recv_data(dataHandler)
            except Exception as e:
                self.logger.debug(f"Init msg {msg} skipped: {e}")

    def send_rc(self, rc_commands: list):
        """Sends RC commands to the flight controller."""
        # rc_commands: [roll, pitch, throttle, yaw, aux1, aux2]
        if self.board:
            try:
                if self.board.send_RAW_RC(rc_commands):
                    dataHandler = self.board.receive_msg()
                    self.board.process_recv_data(dataHandler)
            except Exception as e:
                self.logger.error(f"send_rc error: {e}")

    def send_sensors(self, altitude_m: float, raw_dx: float, raw_dy: float, opflow_healthy: bool = True):
        """
        Forwards rangefinder altitude, optical flow deltas, and virtual barometer pressure to iNAV via MSPv2.
        IMPORTANT: Do NOT call receive_msg() after send_RAW_msg() for 0x1F01/0x1F02/0x1F05
        because iNAV returns MSP_RESULT_NO_REPLY for sensor injection frames.
        """
        if not self.board:
            return
        try:
            # 1. Rangefinder (0x1F01): <Bi (uint8 quality, int32 distance_mm)
            if altitude_m > 0.005:
                dist_mm = int(round(altitude_m * 1000.0))
                rf_payload = struct.pack("<Bi", 255, dist_mm)
            else:
                rf_payload = struct.pack("<Bi", 0, -1)
            ok_rf = self.board.send_RAW_msg(MSP2_SENSOR_RANGEFINDER, data=list(rf_payload))

            # 2. Optical Flow (0x1F02): <Bii (uint8 quality, int32 motionX, int32 motionY)
            # Send quality=0 when PMW3901 hardware is unhealthy; otherwise suppress floor glare
            # below minimum focal distance and reject SPI spikes while keeping quality=255.
            if not opflow_healthy:
                of_payload = struct.pack("<Bii", 0, 0, 0)
            else:
                if (
                    altitude_m >= MIN_OPFLOW_ALTITUDE_M
                    and abs(raw_dx) <= MAX_OPFLOW_DELTA_PX
                    and abs(raw_dy) <= MAX_OPFLOW_DELTA_PX
                ):
                    of_dx, of_dy = int(round(raw_dx)), int(round(raw_dy))
                else:
                    of_dx, of_dy = 0, 0
                of_payload = struct.pack("<Bii", 255, of_dx, of_dy)
            ok_of = self.board.send_RAW_msg(MSP2_SENSOR_OPTICALFLOW, data=list(of_payload))

            # 3. Barometer (0x1F05): <BIfh (uint8 instance, uint32 timeMs, float pressurePa, int16 temp_cC)
            time_ms = int(time.monotonic() * 1000.0) & 0xFFFFFFFF
            pressure_pa = altitude_to_pressure_pa(altitude_m)
            baro_payload = struct.pack("<BIfh", 0, time_ms, pressure_pa, 2500)
            ok_baro = self.board.send_RAW_msg(MSP2_SENSOR_BARO, data=list(baro_payload))

            if not (ok_rf and ok_of and ok_baro):
                now = time.monotonic()
                if now - getattr(self, "_last_sensor_drop_warn", 0.0) >= 1.0:
                    self._last_sensor_drop_warn = now
                    dropped = []
                    if not ok_rf:
                        dropped.append("RF")
                    if not ok_of:
                        dropped.append("OPFLOW")
                    if not ok_baro:
                        dropped.append("BARO")
                    self.logger.warning(f"send_sensors MSPv2 frame send returned falsy for: {','.join(dropped)}")
        except Exception as e:
            self.logger.error(f"send_sensors error: {e}")

    def read_flight_debug(self):
        """Reads iNAV nav state, DEBUG values, attitude, sensor/mode status, and fused altitude without raising on serial errors."""
        nav_status = []
        debug_vals = []
        attitude = []
        active_sensors = 0
        mode_mask = 0
        fc_alt = 0.0
        if not self.board:
            return nav_status, debug_vals, attitude, active_sensors, mode_mask, fc_alt
        try:
            nav_code = MSPy.MSPCodes.get('MSP_NAV_STATUS', 121)
            if self.board.send_RAW_msg(nav_code, data=[]):
                dh = self.board.receive_msg()
                if dh and 'dataView' in dh:
                    nav_status = list(dh['dataView'][:7])
        except Exception as e:
            self.logger.debug(f"read_flight_debug NAV_STATUS error: {e}")
        try:
            if self.board.send_RAW_msg(MSPy.MSPCodes['MSP_DEBUG'], data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                debug_vals = list(self.board.SENSOR_DATA.get('debug', [])[:4])
        except Exception as e:
            self.logger.debug(f"read_flight_debug MSP_DEBUG error: {e}")
        try:
            if self.board.send_RAW_msg(MSPy.MSPCodes['MSP_ATTITUDE'], data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                attitude = [round(float(v), 1) for v in self.board.SENSOR_DATA.get('kinematics', [])[:3]]
        except Exception as e:
            self.logger.debug(f"read_flight_debug MSP_ATTITUDE error: {e}")
        try:
            if self.board.send_RAW_msg(MSPy.MSPCodes['MSP_STATUS_EX'], data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                active_sensors = int(self.board.CONFIG.get('activeSensors', 0))
                mode_mask = int(self.board.CONFIG.get('mode', 0))
        except Exception as e:
            self.logger.debug(f"read_flight_debug MSP_STATUS_EX error: {e}")
        try:
            if self.board.send_RAW_msg(MSPy.MSPCodes['MSP_ALTITUDE'], data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                fc_alt = round(float(self.board.SENSOR_DATA.get('altitude', 0.0)), 2)
        except Exception as e:
            self.logger.debug(f"read_flight_debug MSP_ALTITUDE error: {e}")
        return nav_status, debug_vals, attitude, active_sensors, mode_mask, fc_alt

    def read_battery(self):
        """Reads pack voltage (Volts) via MSP_ANALOG, or returns None on error."""
        if not self.board:
            return None
        try:
            analog_code = MSPy.MSPCodes.get('MSP_ANALOG', 110)
            if self.board.send_RAW_msg(analog_code, data=[]):
                self.board.process_recv_data(self.board.receive_msg())
                voltage = getattr(self.board, 'ANALOG', {}).get('voltage')
                if voltage is not None:
                    return round(float(voltage), 2)
        except Exception as e:
            self.logger.debug(f"read_battery MSP_ANALOG error: {e}")
        return None

    def close(self):
        """Closes the connection to the flight controller with safe disarm."""
        if hasattr(self, 'board') and self.board:
            try:
                # Send safe disarm pulse before closing
                self.board.send_RAW_RC([1500, 1500, 900, 1500, 1000, 1000])
                time.sleep(0.05)
            except Exception:
                pass
            try:
                self.board.__exit__(None, None, None)
            except Exception as e:
                self.logger.error(f"Error closing FC board: {e}")
            self.board = None
