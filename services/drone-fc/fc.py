import os
import time
import sys
import signal
import json
import numpy as np
import zmq
import logging

# Add project root to sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from core.shared_memory_manager import (
    SharedMemoryManager,
    SENSOR_SHM_FLOATS,
    SENSOR_SHM_BYTES,
    SENSOR_HEALTH_OPFLOW,
)
from core.drone_logging import setup_logger

DRONE_ENV = os.environ.get("DRONE_ENV", "PI")
SENSOR_SHM_STALE_SEC = 1.0


def is_sensor_shm_stale(sensor_ts: float, now: float, stale_sec: float = SENSOR_SHM_STALE_SEC) -> bool:
    """Returns True when the sensor SHM timestamp is uninitialized or older than stale_sec."""
    return (sensor_ts <= 0.0) or ((now - sensor_ts) > stale_sec)

# Determine which provider to use
if DRONE_ENV == "WSL":
    from fc_mock import FCMock as FCProvider
else:
    try:
        from fc_real import FCReal as FCProvider
    except (ImportError, Exception) as e:
        print(f"[CRITICAL] Failed to load real FC on PI: {e}")
        print("Falling back to dummy mock provider.")
        from fc_mock import FCMock as FCProvider

def main():
    logger = setup_logger("drone-fc", "fc.log")
    logger.info(f"Starting drone-fc service in {DRONE_ENV} mode...")

    provider = None
    for attempt in range(1, 6):
        try:
            logger.info(f"Initializing FC provider (attempt {attempt}/5)...")
            provider = FCProvider()
            break
        except Exception as e:
            logger.warning(f"FC provider initialization attempt {attempt} failed: {e}")
            time.sleep(1.0)

    if provider is None:
        logger.critical("Failed to initialize FC provider after multiple attempts.")
        sys.exit(1)
    
    # Heartbeat Setup (Index 2 for FC)
    hb_shm_name = "system_heartbeats"
    hb_shm_size = 3 * 8
    hb_shm_mgr = None

    # Sensor SHM Setup for iNAV MSPv2 sensor forwarding
    sensor_shm_name = "drone_sensor_data"
    sensor_shm_size = SENSOR_SHM_BYTES
    sensor_shm_mgr = None
    last_sensor_ts = 0.0
    last_sensor_send_time = 0.0
    last_sent_alt = 0.0
    last_shm_reopen_time = 0.0
    last_debug_log_time = 0.0
    last_battery_poll_time = 0.0
    last_vbat = None
    
    # ZMQ Setup to receive RC commands from drone-inference
    context = zmq.Context()
    rc_sub = context.socket(zmq.SUB)
    rc_sub.setsockopt(zmq.CONFLATE, 1)  # Always get the latest command
    rc_sub.connect("tcp://127.0.0.1:5556")
    rc_sub.setsockopt_string(zmq.SUBSCRIBE, "")

    # ZMQ PUB for lightweight FC telemetry (e.g. battery voltage) to dashboard
    telem_pub = context.socket(zmq.PUB)
    telem_pub.setsockopt(zmq.CONFLATE, 1)
    telem_pub.bind("tcp://127.0.0.1:5557")

    def shutdown_handler(signum, frame):
        logger.info(f"Caught signal {signum}, shutting down...")
        if hasattr(provider, 'close'):
            provider.close()
        if sensor_shm_mgr:
            sensor_shm_mgr.close()
        if hb_shm_mgr:
            hb_shm_mgr.close()
        rc_sub.close()
        telem_pub.close()
        context.term()
        sys.exit(0)

    signal.signal(signal.SIGTERM, shutdown_handler)
    signal.signal(signal.SIGINT, shutdown_handler)

    logger.info("drone-fc service ready. Listening for commands on ZMQ 5556.")
    
    # Default safe commands: [roll, pitch, throttle, yaw, aux1, aux2]
    # throttle 900, others 1500, aux1 1000 (disarmed)
    rc_commands = [1500, 1500, 900, 1500, 1000, 1000]

    try:
        while True:
            # 1. Non-blocking read of the latest RC commands
            try:
                new_rc = rc_sub.recv_pyobj(flags=zmq.NOBLOCK)
                if new_rc and len(new_rc) == 6:
                    rc_commands = new_rc
            except zmq.Again:
                pass
            except Exception as e:
                logger.error(f"ZMQ Receive Error: {e}")

            # 2. Send commands to the FC provider
            try:
                provider.send_rc(rc_commands)
            except Exception as e:
                logger.error(f"Provider send_rc error: {e}")

            # 2b. Forward sensor data from SHM to iNAV when updated (or at 20Hz keepalive)
            if sensor_shm_mgr is None:
                try:
                    sensor_shm_mgr = SharedMemoryManager(sensor_shm_name, sensor_shm_size, create=False)
                except Exception:
                    sensor_shm_mgr = None

            if sensor_shm_mgr and hasattr(provider, "send_sensors"):
                try:
                    obs = sensor_shm_mgr.read_array(np.float64, (SENSOR_SHM_FLOATS,))
                    now = time.time()
                    sensor_ts = float(obs[6])
                    if is_sensor_shm_stale(sensor_ts, now):
                        if now - last_shm_reopen_time >= SENSOR_SHM_STALE_SEC:
                            age_str = f"{now - sensor_ts:.2f}s" if sensor_ts > 0.0 else "uninitialized"
                            logger.warning(f"Sensor SHM timestamp stale ({age_str}); reopening SHM segments...")
                            last_shm_reopen_time = now
                            sensor_shm_mgr.close()
                            sensor_shm_mgr = None
                            if hb_shm_mgr:
                                hb_shm_mgr.close()
                                hb_shm_mgr = None
                    elif (sensor_ts != last_sensor_ts) or (now - last_sensor_send_time >= 0.05):
                        is_new_frame = (sensor_ts != last_sensor_ts)
                        last_sensor_ts = sensor_ts
                        last_sensor_send_time = now
                        last_sent_alt = float(obs[0])
                        dx = obs[7] if is_new_frame else 0.0
                        dy = obs[8] if is_new_frame else 0.0
                        opflow_healthy = bool(int(round(obs[9])) & SENSOR_HEALTH_OPFLOW)
                        provider.send_sensors(obs[0], dx, dy, opflow_healthy=opflow_healthy)
                except Exception:
                    sensor_shm_mgr.close()
                    sensor_shm_mgr = None

            # 2c. Poll battery voltage at 1 Hz (armed & disarmed) and publish over ZMQ 5557
            if hasattr(provider, "read_battery"):
                now_bat = time.time()
                if now_bat - last_battery_poll_time >= 1.0:
                    last_battery_poll_time = now_bat
                    vbat = provider.read_battery()
                    if vbat is not None:
                        last_vbat = vbat
                        try:
                            telem_pub.send_string(
                                json.dumps({"vbat": vbat, "ts": now_bat}),
                                flags=zmq.NOBLOCK,
                            )
                        except zmq.Again:
                            pass

            # 2d. Log iNAV NAV_STATUS, DEBUG_FLOW, ATTITUDE, STATUS_EX, and ALTITUDE at 5 Hz while armed
            if rc_commands[4] > 1500 and hasattr(provider, "read_flight_debug"):
                now_dbg = time.time()
                if now_dbg - last_debug_log_time >= 0.2:
                    last_debug_log_time = now_dbg
                    nav, dbg, att, sens, mode, fc_alt = provider.read_flight_debug()
                    shm_age = (now_dbg - last_sensor_ts) if last_sensor_ts > 0 else -1.0
                    vbat_str = f"{last_vbat:.2f}V" if last_vbat is not None else "N/A"
                    logger.info(
                        f"FC_DBG: nav={nav} | dbg={dbg} | att={att} | sens={sens} | mode={mode} | fc_alt={fc_alt:.2f} | aux2={rc_commands[5]} | alt={last_sent_alt:.3f} | age={shm_age:.2f}s | vbat={vbat_str}"
                    )

            # 3. Update heartbeat (Index 2)
            if hb_shm_mgr is None:
                try:
                    hb_shm_mgr = SharedMemoryManager(hb_shm_name, hb_shm_size, create=False)
                except Exception:
                    pass
            # Update heartbeat (Index 2)
            if hb_shm_mgr:
                try:
                    hb_shm_mgr.write_array_index(2, time.time(), np.float64, (3,))
                except Exception as e:
                    logger.debug(f"Heartbeat write error: {e}")
                    hb_shm_mgr.close()
                    hb_shm_mgr = None
            
            # Run at 100Hz
            time.sleep(1/100.0)
            
    except Exception as e:
        logger.error(f"Unexpected error in main loop: {e}")
    finally:
        if sensor_shm_mgr:
            sensor_shm_mgr.close()
        if hb_shm_mgr:
            hb_shm_mgr.close()
        rc_sub.close()
        telem_pub.close()
        context.term()

if __name__ == "__main__":
    main()
