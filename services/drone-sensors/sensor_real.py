import time
import struct
import gc
import board
import digitalio
import adafruit_vl53l1x
import pmw3901
import logging
import sys
import os
import threading
import math

# Add project root to sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from core.drone_logging import setup_logger
from core.shared_memory_manager import (
    SENSOR_HEALTH_DOWN_TOF,
    SENSOR_HEALTH_FRONT_TOF,
    SENSOR_HEALTH_OPFLOW,
)

MAX_XY_SHIFT = 1.0

# --- Configuration ---
LOG_FILE = "sensor.log"

# --- Pin Definitions ---
DOWN_SENSOR_SHUT_PIN = board.D17
OBSTACLE_SENSOR_SHUT_PIN = board.D27
DOWN_SENSOR_ADDRESS = 0x30
FRONT_SENSOR_ADDRESS = 0x31
SPI_CS_PIN = 8 

VL53L1X_SYSTEM_INTERMEASUREMENT_PERIOD = 0x006C
VL53L1X_RESULT_OSC_CALIBRATE_VAL = 0x00DE
VL53L1X_TIMING_BUDGET_MS = 33
VL53L1X_INTER_MEASUREMENT_MS = 35

PMW3901_SPI_MAX_SPEED_HZ = 500000
PMW3901_INIT_RETRIES = 3
PMW3901_INIT_RETRY_DELAY_S = 0.15
PMW3901_EXPECTED_ID = (0x49, 0x00)
PMW3901_HEALTH_CHECK_INTERVAL_S = 1.0
SENSOR_FRESH_TIMEOUT_S = 1.0
AIRBORNE_FLOW_WATCHDOG_ALT_M = 0.08
AIRBORNE_FLOW_STALL_TIMEOUTS = 16


def set_vl53l1x_inter_measurement_ms(sensor, period_ms: int) -> int:
    """Configure VL53L1X SYSTEM__INTERMEASUREMENT_PERIOD (0x006C) using ST ULD formula."""
    osc_raw = sensor._read_register(VL53L1X_RESULT_OSC_CALIBRATE_VAL, 2)
    clock_pll = struct.unpack(">H", osc_raw)[0] & 0x03FF
    if clock_pll == 0:
        raise ValueError("VL53L1X RESULT__OSC_CALIBRATE_VAL (0x00DE) clock_pll is 0")
    reg_val = int(round(clock_pll * int(period_ms) * 1.075))
    sensor._write_register(VL53L1X_SYSTEM_INTERMEASUREMENT_PERIOD, struct.pack(">I", reg_val))
    return reg_val

class SensorReal:
    def __init__(self):
        self.logger = setup_logger("Sensor_Real", LOG_FILE, logging.INFO)
        self.sensor_down = None
        self.sensor_front = None
        self.flow = None
        
        # State variables
        self.altitude = 0.0
        self.front_dist = 0.0
        self.shift_x = 0.0
        self.shift_y = 0.0
        self.vel_x_norm = 0.0
        self.vel_y_norm = 0.0
        self.last_time = time.time()

        # Optical Flow Constants (PMW3901)
        self.FOV_DEGREES = 42.0
        self.RESOLUTION = 35.0
        # Calibrated value: 20cm move at ~13.7cm altitude resulted in 731 pixels.
        # Constant = 0.20 / (731 * 0.137) ≈ 0.001997
        self.FLOW_METERS_PER_PIXEL_PER_METER = 0.001997
        
        # Normalization and Calibration
        self.MAX_VELOCITY = 5.0
        self.MAX_XY_SHIFT = MAX_XY_SHIFT # From strategic_agent
        self.MAX_ALTITUDE = 3.0
        self.MAX_FRONT_DISTANCE = 3.0
        
        # Deadbands and Smoothing
        self.FLOW_DEADBAND = 0.05 # Threshold on filtered value to suppress jitter
        self.ALPHA_FLOW = 0.35   # Balanced smoothing on optical flow to suppress tilt-rate noise without excessive lag
        self.ALPHA_ALT = 0.75    # Lower phase lag for 30 Hz altitude feedback
        self.ALPHA_FRONT = 0.5
        self.ALPHA_VEL = 0.3
        self.GROUND_ALT_THRESHOLD = 0.045  # Above resting/spin-up ground height (~0.028-0.043m)
        self.MAX_FLOW_STEP_PX = 120  # Reject physically impossible single-burst PMW3901 SPI spikes

        self.filtered_dx = 0.0
        self.filtered_dy = 0.0
        self.raw_dx = 0.0
        self.raw_dy = 0.0

        self.last_down_tof_time = 0.0
        self.last_front_tof_time = 0.0
        self.flow_healthy = False

        self.lock = threading.Lock()
        self._init_hardware()
        
        # Start dedicated background polling threads for I2C (ToF) and SPI (Optical Flow)
        # so that blocking SPI motion waits never stall altitude ToF updates, and SPI burst
        # reads are never prematurely aborted before frame completion.
        self.stop_thread = False
        self.tof_thread = threading.Thread(target=self._poll_tof_loop, daemon=True)
        self.flow_thread = threading.Thread(target=self._poll_flow_loop, daemon=True)
        self.tof_thread.start()
        self.flow_thread.start()

    def _init_hardware(self):
        try:
            i2c = board.I2C()
            xshut_down = digitalio.DigitalInOut(DOWN_SENSOR_SHUT_PIN)
            xshut_down.direction = digitalio.Direction.OUTPUT

            xshut_front = digitalio.DigitalInOut(OBSTACLE_SENSOR_SHUT_PIN)
            xshut_front.direction = digitalio.Direction.OUTPUT
            
            # Shut down both sensors
            xshut_down.value = False
            xshut_front.value = False
            time.sleep(0.1)
            
            # Initialize Down Sensor
            try:
                xshut_down.value = True
                time.sleep(0.1)
                self.sensor_down = adafruit_vl53l1x.VL53L1X(i2c)
                self.sensor_down.set_address(DOWN_SENSOR_ADDRESS)
                self.sensor_down.distance_mode = 2
                self.sensor_down.timing_budget = VL53L1X_TIMING_BUDGET_MS
                down_reg_info = ""
                try:
                    reg_val = set_vl53l1x_inter_measurement_ms(
                        self.sensor_down, VL53L1X_INTER_MEASUREMENT_MS
                    )
                    down_reg_info = f", reg=0x{reg_val:08x}"
                except Exception as e:
                    self.logger.warning(f"Failed to set Down-Sensor inter-measurement period: {e}")
                self.sensor_down.start_ranging()
                self.logger.info(
                    f"Down-Sensor initialized (mode=2, timing_budget={VL53L1X_TIMING_BUDGET_MS}ms, "
                    f"inter_meas={VL53L1X_INTER_MEASUREMENT_MS}ms{down_reg_info})."
                )
            except Exception as e:
                self.logger.error(f"Failed to init Down-Sensor: {e}")

            # Initialize Front Sensor
            try:
                xshut_front.value = True
                time.sleep(0.1)
                self.sensor_front = adafruit_vl53l1x.VL53L1X(i2c)
                self.sensor_front.set_address(FRONT_SENSOR_ADDRESS)
                self.sensor_front.distance_mode = 2
                self.sensor_front.timing_budget = VL53L1X_TIMING_BUDGET_MS
                front_reg_info = ""
                try:
                    reg_val = set_vl53l1x_inter_measurement_ms(
                        self.sensor_front, VL53L1X_INTER_MEASUREMENT_MS
                    )
                    front_reg_info = f", reg=0x{reg_val:08x}"
                except Exception as e:
                    self.logger.warning(f"Failed to set Front-Sensor inter-measurement period: {e}")
                self.sensor_front.start_ranging()
                self.logger.info(
                    f"Front-Sensor initialized (mode=2, timing_budget={VL53L1X_TIMING_BUDGET_MS}ms, "
                    f"inter_meas={VL53L1X_INTER_MEASUREMENT_MS}ms{front_reg_info})."
                )
            except Exception as e:
                self.logger.error(f"Failed to init Front-Sensor: {e}")

            # Initialize Optical Flow
            self._init_flow()

        except Exception as e:
            self.logger.critical(f"Hardware Initialization Error: {e}")

    def _close_flow(self):
        """Releases PMW3901 SPI and GPIO CS handles cleanly before re-init."""
        old_flow = self.flow
        self.flow = None
        if old_flow is not None:
            if hasattr(old_flow, "spi_dev") and old_flow.spi_dev is not None:
                try:
                    old_flow.spi_dev.close()
                except Exception:
                    pass
            for attr in ("_gpio", "_cs", "_chip", "_line", "_lines"):
                handle = getattr(old_flow, attr, None)
                if handle is not None:
                    for method in ("release", "close"):
                        fn = getattr(handle, method, None)
                        if callable(fn):
                            try:
                                fn()
                            except Exception:
                                pass
            del old_flow
            gc.collect()

    def _init_flow(
        self,
        max_attempts: int = PMW3901_INIT_RETRIES,
        retry_delay: float = PMW3901_INIT_RETRY_DELAY_S,
    ) -> bool:
        """Initializes (or re-initializes) PMW3901 optical flow with retries and SPI speed cap."""
        with self.lock:
            self.flow_healthy = False
        self._close_flow()

        for attempt in range(1, max_attempts + 1):
            try:
                flow = pmw3901.PMW3901(spi_cs_gpio=SPI_CS_PIN)
                flow.set_rotation(0)
                if hasattr(flow, "spi_dev") and flow.spi_dev is not None:
                    flow.spi_dev.max_speed_hz = PMW3901_SPI_MAX_SPEED_HZ
                chip_id, rev = flow.get_id()
                if (chip_id, rev) != PMW3901_EXPECTED_ID:
                    raise RuntimeError(
                        f"Invalid PMW3901 ID after init: 0x{chip_id:02x}/0x{rev:02x}"
                    )
                if hasattr(flow, "spi_dev") and flow.spi_dev is not None:
                    self.logger.info(
                        f"Optical Flow initialized (attempt {attempt}/{max_attempts}, "
                        f"id=0x{chip_id:02x}/0x{rev:02x}, SPI max_speed_hz={flow.spi_dev.max_speed_hz})."
                    )
                else:
                    self.logger.info(
                        f"Optical Flow initialized (attempt {attempt}/{max_attempts}, id=0x{chip_id:02x}/0x{rev:02x})."
                    )
                with self.lock:
                    self.flow = flow
                    self.flow_healthy = True
                return True
            except Exception as e:
                log_fn = self.logger.error if attempt == max_attempts else self.logger.warning
                log_fn(f"Failed to init Optical Flow (attempt {attempt}/{max_attempts}): {e}")
                with self.lock:
                    self.flow_healthy = False
                self._close_flow()
                if attempt < max_attempts and retry_delay > 0.0:
                    time.sleep(retry_delay)
        return False

    def _read_flow_diagnostics(self) -> str:
        """Best-effort PMW3901 register diagnostics for stall logging (never raises)."""
        if self.flow is None:
            return "flow=None"
        parts = []
        try:
            chip_id, rev = self.flow.get_id()
            parts.append(f"id=0x{chip_id:02x}/0x{rev:02x}")
        except Exception as e:
            parts.append(f"id=err({e})")
        if hasattr(self.flow, "_read"):
            try:
                parts.append(f"squal={self.flow._read(0x07)}")
                parts.append(f"raw_sum={self.flow._read(0x08)}")
            except Exception:
                pass
        return " ".join(parts)

    def _poll_tof_loop(self):
        """Dedicated I2C polling loop for downward (altitude) and forward ToF sensors."""
        while not self.stop_thread:
            with self.lock:
                new_alt = self.altitude
                new_front = self.front_dist

            down_updated = False
            front_updated = False

            # 1. Altitude Reading
            if self.sensor_down:
                try:
                    if self.sensor_down.data_ready:
                        raw_dist = self.sensor_down.distance 
                        if raw_dist is not None:
                            raw_alt_m = max(0.0, min(self.MAX_ALTITUDE, raw_dist / 100.0))
                            new_alt = (self.ALPHA_ALT * raw_alt_m) + ((1.0 - self.ALPHA_ALT) * new_alt)
                            down_updated = True
                        self.sensor_down.clear_interrupt()
                except Exception:
                    pass

            # 2. Front Distance Reading
            if self.sensor_front:
                try:
                    if self.sensor_front.data_ready:
                        raw_front_dist = self.sensor_front.distance
                        if raw_front_dist is not None:
                            raw_front_m = max(0.0, min(self.MAX_FRONT_DISTANCE, raw_front_dist / 100.0))
                            new_front = (self.ALPHA_FRONT * raw_front_m) + ((1.0 - self.ALPHA_FRONT) * new_front)
                            front_updated = True
                        self.sensor_front.clear_interrupt()
                except Exception:
                    pass

            now = time.time()
            with self.lock:
                self.altitude = new_alt
                self.front_dist = new_front
                if down_updated:
                    self.last_down_tof_time = now
                if front_updated:
                    self.last_front_tof_time = now
                if new_alt < self.GROUND_ALT_THRESHOLD:
                    self.shift_x = 0.0
                    self.shift_y = 0.0
                    self.vel_x_norm = 0.0
                    self.vel_y_norm = 0.0
                    self.filtered_dx = 0.0
                    self.filtered_dy = 0.0

            time.sleep(0.01)

    def _poll_flow_loop(self):
        """Dedicated SPI polling loop for PMW3901 optical flow displacement & velocity."""
        warmup_end = time.time() + 5.0
        consecutive_airborne_timeouts = 0
        last_flow_err_log = 0.0
        last_flow_retry_time = 0.0
        last_flow_id_check = 0.0

        while not self.stop_thread:
            current_time = time.time()
            dt = current_time - self.last_time
            self.last_time = current_time

            if self.flow:
                if (current_time - last_flow_id_check) >= PMW3901_HEALTH_CHECK_INTERVAL_S:
                    last_flow_id_check = current_time
                    try:
                        chip_id, rev = self.flow.get_id()
                        if (chip_id, rev) == PMW3901_EXPECTED_ID:
                            with self.lock:
                                self.flow_healthy = True
                        else:
                            with self.lock:
                                self.flow_healthy = False
                            self.logger.warning(
                                f"Optical flow ID check failed (got 0x{chip_id:02x}/0x{rev:02x}, "
                                "expected 0x49/0x00); re-initializing PMW3901..."
                            )
                            self._init_flow(max_attempts=2, retry_delay=0.05)
                            consecutive_airborne_timeouts = 0
                            continue
                    except Exception as e:
                        with self.lock:
                            self.flow_healthy = False
                        self.logger.warning(f"Optical flow ID check error ({e}); re-initializing PMW3901...")
                        self._init_flow(max_attempts=2, retry_delay=0.05)
                        consecutive_airborne_timeouts = 0
                        continue

                try:
                    motion = self.flow.get_motion(timeout=0.025)
                    consecutive_airborne_timeouts = 0
                    if motion is not None and current_time > warmup_end:
                        dx, dy = motion
                        if abs(dx) > self.MAX_FLOW_STEP_PX or abs(dy) > self.MAX_FLOW_STEP_PX:
                            self.logger.warning(f"Rejected optical flow SPI spike: dx={dx}, dy={dy}")
                            time.sleep(0.01)
                            continue
                        with self.lock:
                            cur_alt = self.altitude
                            if cur_alt >= self.GROUND_ALT_THRESHOLD:
                                self.raw_dx += float(dx)
                                self.raw_dy += float(dy)
                            else:
                                self.raw_dx = 0.0
                                self.raw_dy = 0.0

                        if cur_alt >= self.GROUND_ALT_THRESHOLD:
                            # 3a. Low Pass Filter raw motion
                            self.filtered_dx = (self.ALPHA_FLOW * dx) + (1.0 - self.ALPHA_FLOW) * self.filtered_dx
                            self.filtered_dy = (self.ALPHA_FLOW * dy) + (1.0 - self.ALPHA_FLOW) * self.filtered_dy

                            # 3b. Apply Deadbands to filtered motion
                            f_dx = self.filtered_dx if abs(self.filtered_dx) > self.FLOW_DEADBAND else 0.0
                            f_dy = self.filtered_dy if abs(self.filtered_dy) > self.FLOW_DEADBAND else 0.0

                            integration_alt = max(0.02, cur_alt)

                            # distance in meters = counts * alt * (2*tan(FOV/2)/RES)
                            d_shift_x_m = f_dx * integration_alt * self.FLOW_METERS_PER_PIXEL_PER_METER
                            d_shift_y_m = f_dy * integration_alt * self.FLOW_METERS_PER_PIXEL_PER_METER
                            
                            with self.lock:
                                # Store in METERS
                                self.shift_x += d_shift_x_m
                                self.shift_y += d_shift_y_m
                                
                                # Hard Clamp shift in meters to [-MAX_XY_SHIFT, MAX_XY_SHIFT]
                                self.shift_x = max(-self.MAX_XY_SHIFT, min(self.MAX_XY_SHIFT, self.shift_x))
                                self.shift_y = max(-self.MAX_XY_SHIFT, min(self.MAX_XY_SHIFT, self.shift_y))
                                
                                if dt > 0:
                                    # Velocity normalized to MAX_VELOCITY
                                    raw_vx = max(-1.0, min(1.0, (d_shift_x_m / dt) / self.MAX_VELOCITY))
                                    raw_vy = max(-1.0, min(1.0, (d_shift_y_m / dt) / self.MAX_VELOCITY))
                                    self.vel_x_norm = (self.ALPHA_VEL * raw_vx) + ((1.0 - self.ALPHA_VEL) * self.vel_x_norm)
                                    self.vel_y_norm = (self.ALPHA_VEL * raw_vy) + ((1.0 - self.ALPHA_VEL) * self.vel_y_norm)
                        else:
                            with self.lock:
                                self.vel_x_norm = 0.0
                                self.vel_y_norm = 0.0
                                self.filtered_dx = 0.0
                                self.filtered_dy = 0.0
                                self.shift_x = 0.0
                                self.shift_y = 0.0
                    time.sleep(0.01)
                except RuntimeError:
                    with self.lock:
                        self.vel_x_norm *= (1.0 - self.ALPHA_VEL)
                        self.vel_y_norm *= (1.0 - self.ALPHA_VEL)
                        self.filtered_dx = 0.0
                        self.filtered_dy = 0.0
                        cur_alt = self.altitude
                    if current_time > warmup_end and cur_alt >= AIRBORNE_FLOW_WATCHDOG_ALT_M:
                        consecutive_airborne_timeouts += 1
                        if consecutive_airborne_timeouts >= AIRBORNE_FLOW_STALL_TIMEOUTS:
                            diag = self._read_flow_diagnostics()
                            with self.lock:
                                self.flow_healthy = False
                            self.logger.warning(
                                f"Optical flow stalled airborne ({consecutive_airborne_timeouts} timeouts, "
                                f"alt={cur_alt:.3f}m, {diag}); re-initializing PMW3901..."
                            )
                            self._init_flow(max_attempts=2, retry_delay=0.05)
                            consecutive_airborne_timeouts = 0
                    else:
                        consecutive_airborne_timeouts = 0
                except Exception as e:
                    consecutive_airborne_timeouts = 0
                    with self.lock:
                        self.vel_x_norm *= (1.0 - self.ALPHA_VEL)
                        self.vel_y_norm *= (1.0 - self.ALPHA_VEL)
                        self.filtered_dx = 0.0
                        self.filtered_dy = 0.0
                    if current_time - last_flow_err_log >= 1.0:
                        last_flow_err_log = current_time
                        self.logger.warning(f"Optical flow poll error: {type(e).__name__}: {e}")
                    time.sleep(0.01)
            else:
                with self.lock:
                    self.flow_healthy = False
                consecutive_airborne_timeouts = 0
                if current_time - last_flow_retry_time >= 2.0:
                    last_flow_retry_time = current_time
                    self._init_flow(max_attempts=1, retry_delay=0.0)
                time.sleep(0.05)

    def reset_shifts(self):
        with self.lock:
            self.shift_x = 0.0
            self.shift_y = 0.0

    def get_health_mask(self, now: float = None) -> int:
        """Returns 3-bit hardware health bitmask (Down ToF, Front ToF, PMW3901 0x49/0x00)."""
        if now is None:
            now = time.time()
        with self.lock:
            down_ok = self.last_down_tof_time > 0.0 and (now - self.last_down_tof_time) < SENSOR_FRESH_TIMEOUT_S
            front_ok = self.last_front_tof_time > 0.0 and (now - self.last_front_tof_time) < SENSOR_FRESH_TIMEOUT_S
            flow_ok = self.flow is not None and self.flow_healthy
        mask = 0
        if down_ok:
            mask |= SENSOR_HEALTH_DOWN_TOF
        if front_ok:
            mask |= SENSOR_HEALTH_FRONT_TOF
        if flow_ok:
            mask |= SENSOR_HEALTH_OPFLOW
        return mask

    def read(self):
        health_mask = self.get_health_mask()
        with self.lock:
            dx, dy = self.raw_dx, self.raw_dy
            self.raw_dx = 0.0
            self.raw_dy = 0.0
            # Longitudinal axis (Y) is inverted on PMW3901 hardware mount; negate shift_x and vel_x
            # so that forward drone movement produces positive Y displacement and velocity.
            return [
                self.altitude,
                self.front_dist,
                self.shift_y,
                -self.shift_x,
                self.vel_y_norm,
                -self.vel_x_norm,
                dx,
                dy,
                float(health_mask),
            ]
