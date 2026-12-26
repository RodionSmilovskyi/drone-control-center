import os
import time
import sys
import zmq
import json
import numpy as np
import signal
import argparse
import logging

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from core.shared_memory_manager import SharedMemoryManager, SENSOR_SHM_FLOATS, SENSOR_SHM_BYTES
from core.drone_logging import setup_logger
from flight_controller import FlightController

# Global flag for shutdown
shutting_down = False
MAX_ALTITUDE = 3.0  # Max altitude in meters, aligned with sensor_real.py
MAX_XY_SHIFT = 1.0  # Max horizontal shift in meters, aligned with sensor_real.py
DEFAULT_SHIFT_Z = round(0.4 / MAX_ALTITUDE, 4)
DEFAULT_SHIFT_X = 0.0
DEFAULT_SHIFT_Y = 0.0

def signal_handler(sig, frame):
    global shutting_down
    shutting_down = True

def handle_disarmed(obs: np.ndarray, fc: FlightController) -> list:
    """
    Mode: Disarmed. Returns dummy RC commands and resets FC.
    Format: ['roll', 'pitch', 'throttle', 'yaw', 'aux1', 'aux2']
    """
    fc.reset()
    return [1500, 1500, 900, 1500, 1000, 1000]

def handle_armed(obs: np.ndarray, fc: FlightController) -> list:
    """
    Mode: Armed. Returns dummy RC commands and resets FC.
    AUX1=1800 (Armed + Angle), AUX2=1000 (Nav Off during ground idle).
    Format: ['roll', 'pitch', 'throttle', 'yaw', 'aux1', 'aux2']
    """
    fc.reset()
    return [1500, 1500, 900, 1500, 1800, 1000]

def handle_ai(
    obs: np.ndarray,
    fc: FlightController,
    dt: float,
    desired_shift_z: float = DEFAULT_SHIFT_Z,
    desired_shift_x: float = DEFAULT_SHIFT_X,
    desired_shift_y: float = DEFAULT_SHIFT_Y,
    logger=None,
) -> list:
    """
    Mode: AI. Implements 2-stage soft takeoff followed by iNAV velocity-stick control.
    Stage 1 (alt < 0.06m before liftoff): gentle ANGLE-mode throttle ramp with AUX2=1000
      to prevent iNAV NAV ALTHOLD/SURFACE ground integrator windup.
    Stage 2 (airborne): FlightController velocity RC around 1500 PWM with AUX2=1800.
    Format: ['roll', 'pitch', 'throttle', 'yaw', 'aux1', 'aux2']
    """
    # 1. Clamp desired shifts to [-1, 1]
    shift_z = float(np.clip(desired_shift_z, -1.0, 1.0))
    shift_x = float(np.clip(desired_shift_x, -1.0, 1.0))
    shift_y = float(np.clip(desired_shift_y, -1.0, 1.0))

    # 2. Normalize current sensor altitude obs[0] to [0, 1] and horizontal shifts obs[2], obs[3] to [-1, 1]
    current_alt_m = float(obs[0])
    current_alt_norm = float(np.clip(current_alt_m / MAX_ALTITUDE, 0.0, 1.0))
    if fc.ref_alt_norm is None:
        fc.ref_alt_norm = current_alt_norm

    # Stage 1: Soft ANGLE-mode liftoff before engaging iNAV NAV ALTHOLD/POSHOLD/SURFACE
    if not fc.airborne:
        if current_alt_m >= fc.takeoff_alt_threshold_m:
            fc.airborne = True
            if fc.liftoff_throttle is None and fc.takeoff_throttle > fc.takeoff_start_throttle:
                fc.liftoff_throttle = fc.takeoff_throttle
                if logger is not None:
                    logger.info(
                        f"Soft takeoff complete at alt={current_alt_m:.3f}m, "
                        f"liftoff_thr={int(round(fc.liftoff_throttle))} PWM -> engaging NAV modes (AUX2=1800)"
                    )
        else:
            if shift_z <= 0.0:
                return [1500, 1500, 900, 1500, 1800, 1000]
            # Pre-seed throttle_pid derivative tracker during ramp so Stage 2 starts with live vertical velocity
            fc.throttle_pid.compute(current_alt_norm, dt, enable_integral=False)
            fc.takeoff_throttle = min(
                fc.takeoff_throttle + fc.takeoff_ramp_rate * dt,
                fc.takeoff_max_throttle,
            )
            return [1500, 1500, int(round(fc.takeoff_throttle)), 1500, 1800, 1000]

    # High-level action: [desired_shift_z, desired_shift_x, desired_shift_y, desired_yaw]
    high_level_action = np.array([shift_z, shift_x, shift_y, 0.0], dtype=np.float32)

    current_shift_x_norm = float(np.clip(obs[2] / MAX_XY_SHIFT, -1.0, 1.0))
    current_shift_y_norm = float(np.clip(obs[3] / MAX_XY_SHIFT, -1.0, 1.0))
    current_state = np.array([current_alt_norm, current_shift_x_norm, current_shift_y_norm, 0.0], dtype=np.float32)

    # 3. Compute low-level RC commands (4 channels: throttle, roll, pitch, yaw)
    low_level_rc = fc.compute_rc_commands(
        high_level_action,
        current_state,
        dt=dt,
    )

    # reorder to [roll, pitch, throttle, yaw, aux1, aux2]
    rc_throttle, rc_roll, rc_pitch, rc_yaw = low_level_rc.tolist()

    return [int(rc_roll), int(rc_pitch), int(rc_throttle), int(rc_yaw), 1800, 1800]

def main():
    global shutting_down
    
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-log", action="store_true", help="Disable periodic logging")
    args = parser.parse_args()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    logger = setup_logger("drone-inference", "inference.log")
    logger.info("Starting drone-inference service...")

    # Initialize Flight Controller
    fc = FlightController()

    # ZMQ Setup
    context = zmq.Context()
    
    # SUB to dashboard for modes
    mode_sub = context.socket(zmq.SUB)
    mode_sub.setsockopt(zmq.CONFLATE, 1)  # Keep only the last message
    mode_sub.connect("tcp://127.0.0.1:5555")
    mode_sub.setsockopt_string(zmq.SUBSCRIBE, "")
    
    # PUB for RC commands
    rc_pub = context.socket(zmq.PUB)
    rc_pub.setsockopt(zmq.CONFLATE, 1)
    rc_pub.bind("tcp://127.0.0.1:5556")

    # Shared Memory for observations (10 doubles: 80 bytes)
    shm_name = "drone_sensor_data"
    shm_size = SENSOR_SHM_BYTES  # 10 doubles
    shm_mgr = None

    # Heartbeat setup
    hb_shm_name = "system_heartbeats"
    hb_shm_size = 3 * 8
    hb_shm_mgr = None

    current_mode = "disarmed"
    desired_shift_z = DEFAULT_SHIFT_Z
    desired_shift_x = DEFAULT_SHIFT_X
    desired_shift_y = DEFAULT_SHIFT_Y
    
    # Wait for Sensors and FC services to be online before starting
    logger.info("Waiting for Sensors and FC services to be online...")
    while not shutting_down:
        if hb_shm_mgr is None:
            try:
                hb_shm_mgr = SharedMemoryManager(hb_shm_name, hb_shm_size, create=False)
            except Exception:
                pass
        
        if hb_shm_mgr:
            try:
                hbs = hb_shm_mgr.read_array(np.float64, (3,))
                sensors_ok = (hbs[0] > 0 and time.time() - hbs[0] < 1.0)
                fc_ok = (hbs[2] > 0 and time.time() - hbs[2] < 1.0)
                if sensors_ok and fc_ok:
                    logger.info("Sensors and FC are online. Starting inference loop.")
                    break
                if hbs[0] > 0 and (time.time() - hbs[0]) > 1.0:
                    hb_shm_mgr.close()
                    hb_shm_mgr = None
            except Exception:
                if hb_shm_mgr:
                    hb_shm_mgr.close()
                hb_shm_mgr = None
        time.sleep(0.5)

    last_sensor_time = 0.0
    last_alt = -999.0
    last_shm_reopen_time = 0.0
    rc_commands = [1500, 1500, 900, 1500, 1000, 1000]
    try:
        while not shutting_down:
            # 0. Update Heartbeat (Index 1 for Inference)
            if hb_shm_mgr is None:
                try:
                    hb_shm_mgr = SharedMemoryManager(hb_shm_name, hb_shm_size, create=False)
                except Exception:
                    hb_shm_mgr = None
            
            if hb_shm_mgr:
                try:
                    hb_shm_mgr.write_array_index(1, time.time(), np.float64, (3,))
                except Exception:
                    hb_shm_mgr.close()
                    hb_shm_mgr = None

            # 1. Non-blocking read mode and desired 3D shifts
            try:
                msg = mode_sub.recv_string(flags=zmq.NOBLOCK)
                if msg:
                    if msg.startswith("{"):
                        try:
                            payload = json.loads(msg)
                            if "mode" in payload:
                                new_mode = payload["mode"]
                                if new_mode != current_mode:
                                    current_mode = new_mode
                                    logger.info(f"Mode changed to: {current_mode}")
                            if "shift_z" in payload:
                                new_sz = float(np.clip(float(payload["shift_z"]), -1.0, 1.0))
                                if new_sz != desired_shift_z:
                                    desired_shift_z = new_sz
                                    logger.info(f"Desired shift_z changed to: {desired_shift_z:+.3f} ({desired_shift_z * MAX_ALTITUDE:+.2f}m)")
                            elif "target_alt" in payload:
                                new_sz = float(np.clip(float(payload["target_alt"]) / MAX_ALTITUDE, -1.0, 1.0))
                                if new_sz != desired_shift_z:
                                    desired_shift_z = new_sz
                                    logger.info(f"Desired shift_z (from target_alt) changed to: {desired_shift_z:+.3f}")
                            if "shift_x" in payload:
                                new_sx = float(np.clip(float(payload["shift_x"]), -1.0, 1.0))
                                if new_sx != desired_shift_x:
                                    desired_shift_x = new_sx
                                    logger.info(f"Desired shift_x changed to: {desired_shift_x:+.3f} ({desired_shift_x * MAX_XY_SHIFT:+.2f}m)")
                            if "shift_y" in payload:
                                new_sy = float(np.clip(float(payload["shift_y"]), -1.0, 1.0))
                                if new_sy != desired_shift_y:
                                    desired_shift_y = new_sy
                                    logger.info(f"Desired shift_y changed to: {desired_shift_y:+.3f} ({desired_shift_y * MAX_XY_SHIFT:+.2f}m)")
                        except Exception as je:
                            logger.warning(f"Failed to parse JSON mode msg '{msg}': {je}")
                    else:
                        if msg != current_mode:
                            current_mode = msg
                            logger.info(f"Mode changed to: {current_mode}")
            except zmq.Again:
                pass

            # 2. Read observation from Shared Memory
            obs = np.zeros(SENSOR_SHM_FLOATS, dtype=np.float64)
            if shm_mgr is None:
                try:
                    shm_mgr = SharedMemoryManager(shm_name, shm_size, create=False)
                except Exception:
                    shm_mgr = None
            
            if shm_mgr:
                try:
                    obs = shm_mgr.read_array(np.float64, (SENSOR_SHM_FLOATS,))
                    now = time.time()
                    if obs[6] > 0 and (now - obs[6]) > 1.0 and (now - last_shm_reopen_time) >= 1.0:
                        logger.warning(
                            f"Sensor SHM timestamp stale ({now - obs[6]:.2f}s); reopening SHM segments..."
                        )
                        last_shm_reopen_time = now
                        shm_mgr.close()
                        shm_mgr = None
                        if hb_shm_mgr:
                            hb_shm_mgr.close()
                            hb_shm_mgr = None
                except Exception:
                    shm_mgr.close()
                    shm_mgr = None

            # 3. Process if we have new sensor data
            current_sensor_time = obs[6]
            current_alt = obs[0]
            if current_sensor_time != last_sensor_time and current_sensor_time > 0:
                # Calculate dynamic dt from sensor timestamps
                if last_sensor_time == 0:
                    dt = 1/30.0 # Default for first frame
                else:
                    dt = current_sensor_time - last_sensor_time
                
                last_sensor_time = current_sensor_time
                last_alt = current_alt
                dt = float(np.clip(dt, 0.001, 0.05))  # Clamp dt to [1ms, 50ms] to prevent slew step spikes

                if current_mode == "armed":
                    rc_commands = handle_armed(obs, fc)
                elif current_mode == "ai":
                    rc_commands = handle_ai(
                        obs, fc, dt, desired_shift_z, desired_shift_x, desired_shift_y, logger=logger
                    )
                else:
                    rc_commands = handle_disarmed(obs, fc)

                # 4. Log observation and RC commands
                if not args.no_log and logger.isEnabledFor(logging.INFO):
                    logger.info(f"OBS: {obs.tolist()} | RC: {rc_commands}")

                # 5. Publish RC commands
            try:
                rc_pub.send_pyobj(rc_commands, flags=zmq.NOBLOCK)
            except zmq.Again:
                pass

            time.sleep(0.01)  # Poll at 100Hz
    except Exception as e:
        logger.error(f"Inference error: {e}")
    finally:
        if shm_mgr:
            shm_mgr.close()
        rc_pub.close()
        mode_sub.close()
        context.term()
        logger.info("Inference service shut down.")

if __name__ == "__main__":
    main()
