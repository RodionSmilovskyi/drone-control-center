# iNAV 9.1.0 3D Shift Control & Flight Testing Handoff Guide

> [!IMPORTANT]
> **Mandatory Rule for AI Agents:**
> 1. Before modifying any control parameters, iNAV CLI settings, MSPv2 sensor injection, or shift logic in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py), [`inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py), [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py), or [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py), read both [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) and this handoff document.
> 2. **Log Every Adjustment:** Append a new dated entry to **[Agent Setup & Tuning Log](#6-agent-setup--tuning-log-inav-910)** for every parameter, iNAV CLI, or code adjustment during testing, recording what changed, why (citing bench/telemetry log evidence), and the on-device outcome.
> 3. Keep [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) updated whenever architectural or parameter changes are finalized.

---

## 1. System Overview & Current iNAV 9.1.0 Control Architecture

The **Drone Control Center** runs on a **Raspberry Pi Zero 2 W** (512 MB RAM, `DRONE_ENV=PI`) connected over USB serial (`/dev/ttyACM*`) to a **SpeedyBee F405 Mini** flight controller flashed with **iNAV 9.1.0** (`SPEEDYBEEF405MINI`, `ICM42605` IMU, analog 4-in-1 ESC on `MULTISHOT`).

### Service Division & Data Flow

1. **`drone-sensors`** ([`sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py), [`sensor.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor.py)):
   - Polls hardware on two isolated background threads so SPI optical-flow timeouts never stall I2C altitude reads:
     - `_poll_tof_loop` (I2C): Downward VL53L1X (`0x30`, GPIO 17 `XSHUT`) and forward VL53L1X (`0x31`, GPIO 27 `XSHUT`), configured with `distance_mode = 2`, `timing_budget = 33 ms`, and `SYSTEM__INTERMEASUREMENT_PERIOD (0x006C) = 35 ms` (~28.6 Hz) with low-pass filtering ($\alpha = 0.75$ down, $\alpha = 0.5$ front).
     - `_poll_flow_loop` (SPI): PMW3901 optical flow (`CS GPIO 8`, SPI clock set to `spi_dev.max_speed_hz = 500000` for EMI immunity), rejecting SPI burst spikes exceeding `MAX_FLOW_STEP_PX = 120`, accumulating raw pixel deltas (`raw_dx`, `raw_dy`) under a lock only when `altitude >= 0.045 m` (`GROUND_ALT_THRESHOLD`, zeroed below threshold to suppress floor glare) and resetting them atomically on each 30 Hz `read()`.
   - Writes a **9-element `float64` (72-byte)** array to POSIX Shared Memory (`drone_sensor_data`):
     `[altitude, front_distance, shift_x, shift_y, vel_x, vel_y, timestamp, raw_flow_dx, raw_flow_dy]`.

2. **`drone-fc`** ([`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py), [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py)):
   - Streams `MSP_SET_RAW_RC` at 100 Hz from ZMQ `tcp://127.0.0.1:5556`.
   - Injects three fire-and-forget **MSPv2** sensor frames (`send_sensors`) whenever `obs[6]` (`timestamp`) advances or at a 20 Hz keepalive cadence (sending `0, 0` flow deltas on keepalive repeats):
     - `MSP2_SENSOR_RANGEFINDER` (`0x1F01`, `<Bi`): `quality = 255`, `distance_mm` when `altitude_m > 0.005 m` (else `quality = 0, -1`).
     - `MSP2_SENSOR_OPTICALFLOW` (`0x1F02`, `<Bii`): `quality = 255`, rounded `raw_dx`, `raw_dy` when `altitude_m >= 0.08 m` (`MIN_OPFLOW_ALTITUDE_M`) and `abs(raw_dx/dy) <= 200` (`MAX_OPFLOW_DELTA_PX`), or `(255, 0, 0)` below `0.08 m` or on SPI glitches to suppress floor glare and spikes while keeping `OPFLOW = OK` for arming.
     - `MSP2_SENSOR_BARO` (`0x1F05`, `<BIfh`): `instance = 0`, monotonic `timeMs`, standard ISA pressure in Pascals computed from VL53L1X `altitude_m` via `altitude_to_pressure_pa()`, and `temp = 2500` (25.00 °C).
   - Includes a startup MSPv2 BARO health probe + single-shot disarmed `MSP_REBOOT` recovery if iNAV latches `BARO` `HARDWARE_FAILURE` (`sens=32945`) across a `drone-fc` service restart. While armed (`aux1 > 1500`), logs `MSP_NAV_STATUS`, `MSP_DEBUG`, `MSP_ATTITUDE`, `MSP_STATUS_EX`, and `MSP_ALTITUDE` at 5 Hz (`FC_DBG: nav=... | dbg=... | att=... | sens=... | mode=... | fc_alt=... | aux2=... | alt=... | age=...s`) into `logs/fc.log`.

3. **`drone-inference`** ([`inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py), [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)):
   - Runs at 100 Hz over ZMQ `tcp://127.0.0.1:5555` / `5556` using the 6-channel iNAV AUX convention `[roll, pitch, throttle, yaw, aux1, aux2]`:
     - **`disarmed`**: `[1500, 1500, 900, 1500, 1000, 1000]` (`AUX1=1000` Disarmed, `AUX2=1000` Nav Off) and resets `FlightController`.
     - **`armed`**: `[1500, 1500, 900, 1500, 1800, 1000]` (`AUX1=1800` Armed + `ANGLE`, `AUX2=1000` Nav Off so `NAV ALTHOLD`/`POSHOLD` do not fight ground idle; `rc_throttle=900` satisfies `min_check` while `throttle_idle=15` spins motors smoothly at `1150 PWM`).
     - **`ai` Stage 1 — Soft `ANGLE` Liftoff (`alt < 0.06 m`, `!airborne`)**: Latches `ref_alt_norm`, holds `AUX2=1000` and Roll/Pitch/Yaw at `1500 PWM`, and ramps throttle from `1380 PWM` at `220 PWM/s` up to `1660 PWM` while pre-seeding `throttle_pid`'s derivative tracker for a bump-free Stage 2 handoff (`[1500, 1500, 900, 1500, 1800, 1000]` if `desired_shift_z <= 0.0`). Prevents ground integrator windup inside iNAV `NAV ALTHOLD`/`SURFACE`.
     - **`ai` Stage 2 — Airborne Velocity Handoff (`alt >= 0.06 m`)**: Latches `airborne = True`, logs empirical `liftoff_thr`, switches to `AUX2=1800` (`NAV ALTHOLD + NAV POSHOLD + SURFACE`), and delegates to [`FlightController.compute_rc_commands()`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py). Normalized 3D shifts (`desired_shift_z` over `MAX_ALTITUDE = 3.0 m`, default `+0.1333` $\approx +0.40\text{ m}$; `desired_shift_x/y` over `MAX_XY_SHIFT = 1.0 m`) are mapped into **velocity stick commands** centered around `1500 PWM` (`0 m/s` active hold).

---

## 2. Current Control Parameters (Python Outer Loop & iNAV Inner Loop)

### 2.1 Python Outer-Loop Mapper ([`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py))

| Component / Axis | Attribute | Gains / Parameters | Neutral (`0 m/s`) | Deadband Offset | Arrival Tolerance | Command Bounds (PWM) |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| **Vertical (Z)** | `throttle_pid` | `Kp=9.0, Ki=0.0, Kd=2.7, d_alpha=0.4` | `1500` | `inav_thr_deadband = 20.0` | `±2.5 cm` enter / `±4.5 cm` exit hysteresis (reset on target change, plus anti-reversal clamp) | `[-100, +100]` (`[1400, 1600]`, hard `[1350, 1700]`) |
| **Roll (X)** | `roll_pid` | `Kp=4.0, Ki=0.0, Kd=0.8, d_alpha=0.4` | `1500` | `inav_rp_deadband = 10.0` | `desired_shift_x == 0` or `0.030` (`3 cm`) + anti-reversal | `±150` (`[1350, 1650]`), `1500` below `0.050 m` & stationary (re-anchors `ref_shift_x`) |
| **Pitch (Y)** | `pitch_pid` | `Kp=4.0, Ki=0.0, Kd=0.8, d_alpha=0.4` | `1500` | `inav_rp_deadband = 10.0` | `desired_shift_y == 0` or `0.030` (`3 cm`) + anti-reversal | `±150` (`[1350, 1650]`), `1500` below `0.050 m` & stationary (re-anchors `ref_shift_y`) |
| **Yaw** | `yaw_pid` | `Kp=0.5, Ki=0.0, Kd=0.1` | `1500` | `—` | `—` | `±50` (`[1450, 1550]`) |
| **Stage 1 Liftoff** | Soft takeoff | `takeoff_alt_threshold_m = 0.06`, `ramp = 220 PWM/s` | `—` | `—` | `—` | `1380 -> 1660 PWM` (`AUX2=1000`) |

### 2.2 Current iNAV 9.1.0 CLI Settings on `SPEEDYBEEF405MINI`

> [!NOTE]
> [`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt) holds the **hardware-verified Gate 4 hover baseline** (`2026-12-12`, 73.2 s autonomous hover). Note: `control_profile 1` currently has `ez_enabled = ON` / `rc_expo = 80` (inactive at neutral `1500 PWM` during stationary hover; set `ez_enabled = OFF` and `rc_expo = 0` before active non-zero X/Y shift testing).

- **Receiver & Sensors:** `receiver_type = MSP`, `map = AETR`, `align_board_roll = 10`, `align_board_pitch = 16`, `rangefinder_hardware = MSP`, `opflow_hardware = MSP`, `align_opflow = CW270`, `opflow_scale = 10.500`, `baro_hardware = MSP`, `inav_reset_altitude = EACH_ARM`, `inav_w_z_baro_p = 1.5`, `inav_w_z_baro_v = 1.5`, `inav_max_surface_altitude = 200`, `inav_w_z_surface_p = 3.500`, `inav_w_z_surface_v = 6.100`, `inav_allow_dead_reckoning = ON`, `inav_w_xy_flow_p = 2.0`, `inav_w_xy_flow_v = 4.0`, `debug_mode = FLOW`.
- **Motors, Idle & Battery Compensation:** `motor_pwm_protocol = MULTISHOT`, `motorstop_on_low = OFF`, `throttle_idle = 15`, `feature THR_VBAT_COMP`, `thr_comp_weight = 1.000`, `vbat_max_cell_voltage = 420`.
- **Navigation, Vertical & Horizontal Loops:** `nav_mc_althold_throttle = MID_STICK`, `nav_mc_hover_thr = 1555`, `nav_user_control_mode = CRUISE`, `alt_hold_deadband = 20`, `pos_hold_deadband = 10`, `nav_mc_auto_climb_rate = 40`, `nav_mc_manual_climb_rate = 60`, `nav_mc_pos_z_p = 50`, `nav_mc_vel_z_p = 110`, `nav_mc_vel_z_i = 15`, `nav_mc_vel_z_d = 30`, `nav_manual_speed = 50`, `nav_auto_speed = 50`, `nav_mc_bank_angle = 15`, `nav_mc_pos_xy_p = 110`, `nav_mc_vel_xy_p = 95`, `nav_mc_vel_xy_i = 60`, `nav_mc_vel_xy_d = 55`, `nav_mc_vel_xy_ff = 0`.
- **Modes & GPS-less Arming Bypass:**
  - `aux 0 0 0 1700 2100` (`ARM` on `AUX1`)
  - `aux 1 1 0 1700 2100` (`ANGLE` on `AUX1`)
  - `aux 2 3 1 1700 2100` (`NAV ALTHOLD` on `AUX2`)
  - `aux 3 11 1 1700 2100` (`NAV POSHOLD` on `AUX2`)
  - `aux 4 33 1 1700 2100` (`SURFACE` on `AUX2`)
  - `logic 0 1 -1 22 0 0 0 0 0` (`LOGIC_CONDITION_OVERRIDE_ARMING_SAFETY`)

---

## 3. iNAV 9.1.0 Setup Journey — What We Tried, Failures Diagnosed, and Fixes

1. **ESC Protocol DMA Conflict (`DSHOT300` -> `MULTISHOT`):**
   - `SPEEDYBEEF405MINI` on iNAV 9.1.0 hits a `TIM3`/`TIM4` DMA timer conflict under `DSHOT300`, causing continuous ESC beeping and preventing motor spin. Switching to `motor_pwm_protocol = MULTISHOT` resolved it cleanly.

2. **Armed Motor Idle Below ESC Threshold (`throttle_idle = 8` -> `15`):**
   - `drone-inference` sends `rc_throttle = 900` in `armed` mode to satisfy `min_check < 1050`. iNAV's default `throttle_idle = 8` (`1080 PWM`) was below the 4-in-1 ESC's `~1130–1150 PWM` startup threshold, so iNAV reported `Motors = [1080, 1080, 1080, 1080]` while props sat stationary. Raising `throttle_idle = 15` (`1150 PWM`) with `motorstop_on_low = OFF` gave reliable 4-motor idle spin.

3. **Missing Modes & GPS Arming Lock (`aux 0..4` + `logic 0`):**
   - The iNAV Configurator GUI Modes tab hides `NAV POSHOLD` (`box 11`) when `gps_provider = NONE`, and iNAV 9.1.0 removed `nav_extra_arming_safety = OFF`, triggering `WAITING FOR GPS FIX` (`0x0800`).
   - Adding `aux 0..4` (explicitly adding `SURFACE` `box 33` on `AUX2`) and `logic 0 1 -1 22 0 0 0 0 0` (`LOGIC_CONDITION_OVERRIDE_ARMING_SAFETY`) in CLI allowed arming and `NAV ALTHOLD` + `SURFACE` engagement without GPS.

4. **`yamspy 0.3.3` MSPv2 Handling Quirks:**
   - Sensor injection frames (`0x1F00..0x1FFF`) return `MSP_RESULT_NO_REPLY`, and `yamspy 0.3.3`'s `receive_msg()` has an MSPv2 CRC8 read bug (`local_read(2)` instead of `local_read(1)`).
   - Fixed by calling `board.send_RAW_msg(...)` fire-and-forget for MSPv2 sensor packets (`0x1F01`, `0x1F02`, `0x1F05`) and using MSPv1 queries (`MSP_STATUS_EX`, `MSP_ALTITUDE`, `MSP_DEBUG`, `MSP_RAW_IMU`, `MSP_MOTOR`) for init and telemetry.

5. **Floor Integrator Windup -> 2-Stage Soft Takeoff:**
   - Engaging `NAV ALTHOLD` immediately on the ground caused `nav_mc_vel_z_i` windup and inconsistent liftoff. Adding Stage 1 (`ANGLE` throttle ramp `1200 -> 1620 PWM` with `AUX2=1000` until `alt >= 0.08 m`) before handing off to `AUX2=1800` gave clean liftoffs.

6. **Onboard `DPS310` Barometer Runaway (`+102 m / +10 m/s`) -> Virtual `MSP2_SENSOR_BARO` (`0x1F05`):**
   - **Symptom:** Early `NAV ALTHOLD` flights lifted off briefly, then throttled down and dropped back to the floor (`RC[2] = 1587 -> 1434 -> 1320`).
   - **Props-OFF Bench Diagnosis:** Running `MSP_ALTITUDE` (`109`) + `debug_mode = ALTITUDE` (`dbg = [est.pos.z, est.vel.z, baro.alt, accelNEU.z]`) while stationary on the desk showed `alt` jumping to `+2297 cm` and `+10,196 cm` (`+1001 cm/s` vario). Crucially:
     - `dbg[3]` (`accelNEU.z`) stayed at `0` (proving `ICM42605` IMU was clean).
     - `dbg[2]` (`baro.alt`) drifted `+86 cm` in 2 s even while disarmed (`-1001 -> -899 cm`), then exploded to `+102 m` when motors spun due to onboard `DPS310` thermal/EMI sensitivity.
     - Tested `baro_hardware = SPL06` to rule out driver mismatch -> `BARO=UNAVAILABLE`, confirming the physical chip is `DPS310`.
   - **Resolution:** Added virtual `MSP2_SENSOR_BARO` (`0x1F05`, `<BIfh`) driven by VL53L1X `altitude_to_pressure_pa()` in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py), and set `baro_hardware = MSP`, `inav_reset_altitude = EACH_ARM`, `inav_w_z_baro_p = 1.5`, `inav_w_z_baro_v = 1.5`. Props-OFF bench check confirmed `baro.alt` tracked `0 -> 7 -> 0 cm` accurately and motors climbed smoothly under `NAV ALTHOLD + SURFACE`.

7. **First Props-ON Tethered Flight ([`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), `2026-11-29 18:41:41`):**
   - **Breakthrough:** Clean Stage 1 liftoff at **`liftoff_thr = 1614 PWM`** (`alt = 0.082 m`), climbed to `0.324 m`, and stayed airborne for **6.7 seconds** (eliminating the floor drop completely).
   - **Two Remaining Gate 4 Issues Identified:**
     1. **Growing `~2.45 s` Vertical Oscillation (`0.324 m -> 0.139 m -> 0.508 m -> 0.080 m -> 0.672 m`):** Driven by (a) aggressive outer gains (`Kp=12.0, Kd=0.5`) with `_apply_deadband_offset(..., 40.0)` creating huge step kicks (`+43` to `-66 PWM` across setpoint), (b) unconditional `thr_corr = 0.0` (`1500 PWM`) inside `±3 cm` (`alt_arrival_tol_norm = 0.010`) shutting off `Kd` braking during high-speed crossings, and (c) iNAV inner `nav_mc_vel_z_i = 50` lag plus `nav_mc_hover_thr = 1580` (`34 PWM` below empirical `1614 PWM` liftoff).
     2. **`NAV POSHOLD` Not Active Yet:** `inav_allow_dead_reckoning = OFF` / GPS-less opflow lock was not active in iNAV boxes, leaving Roll/Pitch in `ANGLE` mode while Python commanded `±25..58 PWM` steps. Meanwhile, raw PMW3901 flow deltas (`obs[7..8]`) were responsive and clean throughout flight.

---

## 4. Step-by-Step iNAV Testing Procedure (Raspberry Pi Zero 2 W)

### Phase 1: Automated Unit Tests
Run the full unit test suite (currently 32 tests across baro/opflow MSP, VL53L1X timing, altitude/shift inference, shared memory, and dashboard sensors):
```bash
python3 -m unittest discover -s tests -v
```
Confirm all tests report `OK`.

### Phase 2: Props-OFF Bench Verification (PROPS OFF!)
1. **Sensor Bridge & Flow Orientation Check:**
   ```bash
   sudo systemctl stop drone-fc drone-inference drone-sensors
   python3 scripts/inav_sensor_check.py
   ```
   - Confirm `RF_Bit=OK`, `OF_Bit=OK`, and `Sonar=XXcm` tracks the VL53L1X reading.
   - With `set debug_mode = FLOW` in iNAV CLI, tilt the drone gently in place to verify `Dbg[0]` vs `Dbg[2]` (Roll) and `Dbg[1]` vs `Dbg[3]` (Pitch) match sign and magnitude (`align_opflow`).
2. **Altitude & Virtual Baro Stability Check (`debug_mode = ALTITUDE`):**
   - Arm with `RC = [1500, 1500, 900, 1500, 1800, 1000]` -> `STAGE1` -> `HOLD` (props OFF!) and verify `dbg[2]` (`baro.alt`) and `alt` remain stable near physical height (`0..10 cm`) with zero runaway.

### Phase 3: Props-ON Tethered Indoor Hover Test
> [!CAUTION]
> Verify physical tether attachment, clear the area, and keep a finger on `d` (DISARM) before entering `a` or `x`.

1. Restart all three background services cleanly:
   ```bash
   sudo systemctl restart drone-sensors drone-inference drone-fc
   ```
2. Launch the dashboard (automatically truncates `logs/*.log` for a clean capture):
   ```bash
   python3 dashboard.py
   ```
3. Confirm `Sensors`, `Inference`, and `FC` statuses all show **`Ok`** in green, and `System Status` shows `DISARMED`, `Shift Z: +0.133 (+0.40m)`, `Shift X/Y: +0.00, +0.00`.
4. Run the sequence:
   - Press `a` -> `ARMED` (4 motors spin evenly at `1150 PWM` idle).
   - Press `x` -> `AI` (Stage 1 smooth liftoff ramp -> Stage 2 `NAV ALTHOLD + SURFACE` handoff at `0.06 m` targeting `+0.40 m`).
   - Optionally press `w` (`+5 cm`) / `s` (`-5 cm`) once hover stabilizes.
   - Press `d` immediately to disarm (or `q` to quit).
5. Inspect the captured flight telemetry:
   ```bash
   tail -n 150 logs/inference.log
   ```

### Phase 4: Gate 4 Diagnostics & Tuning Checklist
When reading [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log) (`OBS: [alt, front, sx, sy, vx, vy, ts, raw_dx, raw_dy] | RC: [roll, pitch, throttle, yaw, aux1, aux2]`):
1. **Liftoff & Handoff:** Record `Soft takeoff complete at alt=... liftoff_thr=... PWM`. Set `nav_mc_hover_thr` slightly below or near `liftoff_thr` (noting battery sag) so `AUX2=1800` handoff doesn't sag.
2. **Vertical Settling (`obs[0]` & `RC[2]`):** Check whether `RC[2]` converges smoothly to `1500 PWM` around `desired_alt` (`ref_alt + desired_shift_z * 3.0`) instead of hunting across `alt_hold_deadband`.
3. **Optical Flow & `NAV POSHOLD`:** Check `obs[7..8]` (`raw_dx`, `raw_dy`) for live pixel counts while airborne, and confirm `NAV POSHOLD` mode box status via `MSP_STATUS_EX` / `MSP_BOXNAMES` before relying on hands-off X/Y hold.

---

## 5. Verification Gate Reminder (`GEMINI.md`)

- Never assume a code, gain, or iNAV CLI change works without on-device telemetry from the physical Raspberry Pi Zero 2 W and SpeedyBee F405 Mini.
- After every change, stop execution and ask the user to run the test on the device and paste the terminal output or `logs/inference.log`.
- Once Gate 4 (stable tethered hover + `NAV POSHOLD`) passes, run `diff all` in iNAV CLI and update [`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt) alongside [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) and [`docs/inav_migration_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/inav_migration_handoff.md).

---

## 6. Agent Setup & Tuning Log (iNAV 9.1.0)

> **Instructions for Agents:** Append a new dated subsection below for every change made during iNAV setup and Gate 4/5 testing. Include:
> - **Date / Session**
> - **Files & Parameters Modified**
> - **Reason / Bench or Telemetry Observation**
> - **Validation Status / Result**

### Entry 1 — iNAV 9.1.0 Initial Bring-Up, MSPv2 Bridge & 2-Stage Soft Takeoff (2026-11-29)
- **Files / Config Modified:**
  - iNAV 9.1.0 CLI (`SPEEDYBEEF405MINI`, baseline snapshot in [`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt))
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py), [`services/drone-sensors/sensor.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor.py)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py), [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py)
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py), [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py)
- **Setup Decisions & Fixes:**
  - Switched ESC protocol from `DSHOT300` to `MULTISHOT` (`TIM3`/`TIM4` DMA conflict) and raised `throttle_idle = 15` (`1150 PWM`) so `armed` mode (`rc_throttle = 900`) passes `min_check` while spinning all 4 motors reliably.
  - Configured `aux 0..4` (`ARM`, `ANGLE`, `NAV ALTHOLD`, `NAV POSHOLD`, `SURFACE` `BOX 33`) and `logic 0 1 -1 22 0 0 0 0 0` (`OVERRIDE_ARMING_SAFETY`) in CLI to arm GPS-less indoors.
  - Expanded SHM `drone_sensor_data` from `7` to `9` floats (`raw_dx`, `raw_dy`), added fire-and-forget `0x1F01`/`0x1F02` forwarding in `fc_real.py`, and implemented 2-stage soft takeoff (`ANGLE` ramp `< 0.08 m` with `AUX2=1000`, then `NAV ALTHOLD + SURFACE` handoff at `AUX2=1800`) with velocity mapping centered at `1500 PWM`.
- **Validation Status:** Props-OFF MSPv2 sensor check (`RF_Bit=OK`, `OF_Bit=OK`) and 4-motor idle spin verified; props-ON flights initially dropped back to the floor after liftoff, triggering Entry 2's altitude investigation.

### Entry 2 — Root-Causing `DPS310` Barometer Runaway & Virtual `MSP2_SENSOR_BARO` (`0x1F05`) (2026-11-29)
- **Files / Config Modified:**
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`MSP2_SENSOR_BARO = 0x1F05`, `altitude_to_pressure_pa()`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md)
  - iNAV CLI: `set baro_hardware = MSP`, `set inav_reset_altitude = EACH_ARM`, `set inav_w_z_baro_p = 1.5`, `set inav_w_z_baro_v = 1.5`, `set debug_mode = ALTITUDE`
- **Bench Observations:**
  - With `debug_mode = ALTITUDE` (`dbg = [est.pos.z, est.vel.z, baro.alt, accelNEU.z]`), stationary `DPS310` drifted `+86 cm` in 2 s disarmed and jumped to `+10,196 cm` (`+102 m` / `+1001 cm/s` vario) when armed, while `accelNEU.z` stayed clean at `0`. `baro_hardware = SPL06` returned `BARO=UNAVAILABLE`.
  - Replaced the physical barometer with virtual `MSP2_SENSOR_BARO` (`0x1F05`, `<BIfh`) driven by VL53L1X `altitude_m`.
- **Validation Status:**
  - All 14 WSL unit tests passed (`OK` in 1.059 s).
  - Props-OFF bench test verified `baro.alt` (`dbg[2]`) stayed accurate (`0 -> 7 -> 0 cm`) with zero runaway, and `NAV ALTHOLD + SURFACE` climbed motor output smoothly (`avg: 1666 -> 1913 PWM`).

### Entry 3 — First Props-ON Tethered Hover Flight Analysis (2026-11-29)
- **Telemetry Observations ([`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), lines 275–559):**
  1. **Airborne Milestone (`6.7 s` flight):** Stage 1 lifted off cleanly at `liftoff_thr = 1614 PWM` (`alt = 0.082 m`), climbed to `0.324 m`, and stayed airborne until manual disarm (`6.7 s`), confirming virtual `MSP2_SENSOR_BARO` eliminated the floor-drop bug.
  2. **Growing Vertical Oscillation (`~2.45 s` period):** Altitude swung `0.324 m -> 0.139 m -> 0.508 m -> 0.080 m -> 0.672 m` around the `0.408 m` target due to:
     - Outer-loop `Kp = 12.0, Kd = 0.5` + `inav_thr_deadband = 40.0` cliff jumps (`+43 PWM` to `-66 PWM` across `0.408 m`) and `thr_corr = 0.0` inside `±3 cm` disabling derivative braking during fast crossings.
     - Inner iNAV `nav_mc_vel_z_i = 50` integrator lag and `nav_mc_hover_thr = 1580` (`34 PWM` below empirical `1614 PWM` liftoff).
  3. **Horizontal Modes:** Raw PMW3901 flow deltas (`obs[7..8]`) were clean throughout flight, but `NAV POSHOLD` is not active yet (`inav_allow_dead_reckoning = OFF`), leaving Roll/Pitch in `ANGLE` mode.
- **Validation Status:** Diagnosed; ready for vertical outer/inner damping tune and Gate 4 tethered re-test.

### Entry 4 — Outer/Inner Vertical Damping, Velocity-Gated Arrival Hold & Deadband Reduction (2026-11-29)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md)
  - iNAV CLI: `nav_mc_hover_thr = 1610`, `nav_mc_vel_z_p = 80`, `nav_mc_vel_z_i = 20`, `nav_mc_vel_z_d = 15`, `nav_mc_manual_climb_rate = 60`, `alt_hold_deadband = 20`, `pos_hold_deadband = 10`
- **Adjustments Made:**
  - Tuned `throttle_pid` (`Kp = 8.0, Kd = 4.0, d_alpha = 0.4`), raised `takeoff_max_throttle` (`1620 -> 1660 PWM`), tightened Stage 2 throttle clamps (`+160 / -120 PWM`, `[1350, 1700]`), reduced MSP deadbands (`inav_thr_deadband = 20.0`, `inav_rp_deadband = 10.0`), raised `_apply_deadband_offset` `min_threshold = 3.0`, tuned `roll_pid`/`pitch_pid` (`Kp = 1.0, Kd = 0.25, d_alpha = 0.4`), and gated the `1500 PWM` arrival hold on both `±4 cm` and settled vertical speed (`<= 9 cm/s`).
- **Validation Status (`logs/inference.log`, 2026-11-29 19:09:32, lines 162–533):**
  - **15/15 WSL unit tests passed.**
  - **9.7 s converging props-ON flight:** Growing oscillation eliminated (`0.571 m -> 0.157 m -> 0.382 m -> 0.244 m -> 0.413 m -> 0.303..0.309 m ± 3 mm`), holding `RC[2] = 1500 PWM` cleanly on Peaks 2 and 3, with horizontal excursions contained inside `~4 cm` (`sx: -0.054..-0.017 m`, `sy: +0.049..+0.092 m`). Revealed an initial `0.571 m` liftoff pop and `~10 cm` late-flight droop (`0.306 m` vs `0.411 m`).

### Entry 5 — Stage 1 Liftoff Handoff Polish & Derivative Pre-Seeding (2026-11-29)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md)
  - [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Paired iNAV CLI updates: `set nav_mc_hover_thr = 1625`, `set nav_mc_vel_z_i = 30`
- **Telemetry Observations (`logs/inference.log`, 2026-11-29 19:09:32, lines 239–275 & 500–532):**
  1. **Initial Liftoff Overshoot (`0.571 m`):** Stage 1 (`takeoff_alt_threshold_m = 0.08 m`, `takeoff_ramp_rate = 150 PWM/s`) kept ramping to `1619 PWM` even after the quad was climbing through `0.057–0.078 m`, entering Stage 2 at `+31 -> +62 cm/s`. Because Stage 1 did not call `throttle_pid.compute(...)`, Stage 2 frame 1 (line 246) had `derivative = 0.0` and fired a `1600 PWM` climb kick on top of the upward surge.
  2. **`~10 cm` Steady-State Droop (`0.306 m` vs `0.411 m`):** `nav_mc_hover_thr = 1610` was slightly below sagged hover (`~1625 PWM`) and `nav_mc_vel_z_i = 20` integrated slowly against gentle `+3.5 cm/s` climb commands (`RC[2] = 1548`).
- **Adjustments Made:**
  - Lowered `takeoff_alt_threshold_m` (`0.08 -> 0.06 m`) and softened `takeoff_ramp_rate` (`150.0 -> 120.0 PWM/s`) in `FlightController`.
  - Pre-seeded `fc.throttle_pid.compute(current_alt_norm, dt, enable_integral=False)` during Stage 1 in `handle_ai` so `throttle_pid` enters Stage 2 with live vertical velocity tracking.
  - Updated iNAV CLI target trim to `nav_mc_hover_thr = 1625` and `nav_mc_vel_z_i = 30`.
- **Validation Status:**
  - **15/15 WSL unit tests passed (`OK` in 1.080 s).**
  - **12.5 s steady props-ON flight (`logs/inference.log`, `2026-11-29 19:37:36`):** Held `0.37–0.42 m` around `0.409 m` target with `RC[2] = 1500 PWM` locked across `1.0–1.55 s` stretches and zero droop until manual disarm. Revealed an initial fresh-pack handoff jump to `0.672 m` because `liftoff_thr = 1547 PWM` was `78 PWM` below fixed `nav_mc_hover_thr = 1625 PWM`.

### Entry 6 — `THR_VBAT_COMP` Battery Compensation, `nav_mc_hover_thr = 1535` & Vertical `Kd` Trim (2026-11-29)
- **Files / Config Modified:**
  - iNAV CLI (`SPEEDYBEEF405MINI`): `feature THR_VBAT_COMP`, `set nav_mc_hover_thr = 1535`
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid.Kd`: `4.0 -> 2.0`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Bench & Telemetry Observations:**
  - **Props-OFF VBAT Compensation Check:** Verified `THR_VBAT_COMP` (`thr_comp_weight = 1.000`, `vbat_max_cell_voltage = 420`) scaled `ANGLE_1500` to `avg = 1557 PWM` (`14.4 V`) and `HOLD_1500` (`nav_mc_hover_thr = 1535`) to `avg = 1636 PWM` (`14.3 V`).
  - **Props-ON Fresh-Battery Flight (`logs/inference.log`, `2026-11-29 20:15:14`):** Stage 1 lifted off cleanly at `liftoff_thr = 1531 PWM` (`alt = 0.062 m`) and climbed smoothly to `0.417 m` vs `0.412 m` target (`+5 mm` overshoot, eliminating the fresh-battery handoff jump).
  - **Post-Climb Dip & Cage Catch:** During the climb (`0.269 -> 0.417 m`), `throttle_pid`'s `Kd = 4.0` overpowered `Kp = 8.0` and commanded `RC[2] = 1472 -> 1452 PWM` (descent) for `0.68 s` while still `14 cm` below target, causing a dip (`0.417 -> 0.119 m`) before recovering to `0.400 m`. Late in the flight, the drone caught slightly on the protective cage and held flat at `0.307 m` because `NAV POSHOLD` is still disabled (`inav_allow_dead_reckoning = OFF`).
- **Adjustments Made:**
  - Trimmed `throttle_pid` derivative gain `Kd = 4.0 -> 2.0` in `FlightController` to keep active braking near setpoint without triggering premature descent commands mid-climb.
- **Validation Status:** **15/15 WSL unit tests passed (`OK` in `1.027 s`).** Completed `FLOW_RAW` alignment and `NAV POSHOLD` activation verification; led directly into Entry 7's first `NAV POSHOLD` flight test.

### Entry 7 — `align_opflow = CW270` Calibration, `NAV POSHOLD` Activation & Ground-Glare Opflow Guard (2026-12-01)
- **Files / Config Modified:**
  - iNAV CLI (`SPEEDYBEEF405MINI`): `set align_opflow = CW270`, `set inav_allow_dead_reckoning = ON`, `set debug_mode = FLOW` (`opflow_scale = 10.500` kept)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`MIN_OPFLOW_ALTITUDE_M = 0.08`)
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (ground cutoff gating for `raw_dx`, `raw_dy` below `GROUND_ALT_THRESHOLD = 0.045 m`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (`test_send_sensors_suppresses_low_altitude_opflow_glare`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Bench & Flight Observations:**
  - **`FLOW_RAW` Alignment Check:** Under initial `CW0FLIP`, `corr(fy, bx) = -0.91` and `corr(fx, by) = -0.93` (swapped & inverted). After switching to `align_opflow = CW270` (`opflow_scale = 10.500`), disarmed rocking over a textured floor verified `corr(fx, bx) = +0.96` (`rms(bx/fx) = 1.03`) and `corr(fy, by) = +0.94` (`rms(by/fy) = 1.00`).
  - **`NAV POSHOLD` Activation Check:** With `inav_allow_dead_reckoning = ON`, `HOLD_1500` bench check confirmed `modes = ['ARM', 'ANGLE', 'SURFACE', 'NAV POSHOLD', 'NAV ALTHOLD']` and `nav = [1, 3, 0, 1, 0, 2, 0]`.
  - **First `NAV POSHOLD` Props-ON Flight ([`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), `2026-12-01 18:59:11`, lines 1–319):** While stationary on the floor (`alt = 0.010 m`), the PMW3901 (below its `8 cm` minimum focal distance) output continuous floor-glare deltas `raw_dy = +183..+273 px/frame` (`~+5,500 px/s`) for `7.5 s` before liftoff. Because `fc_real.py` forwarded those un-gated deltas with `quality = 255`, iNAV's `NAV POSHOLD` estimator accumulated a large bogus backward velocity/position offset; on liftoff (`alt = 0.062 m`, `AUX2 = 1800`), `NAV POSHOLD` pitched forward into the front barrier (`front_dist: 0.245 -> 0.098 m`) and pinned the drone against the wall until manual disarm.
- **Adjustments Made:**
  - Added `MIN_OPFLOW_ALTITUDE_M = 0.08` in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py): `send_sensors()` sends `(255, 0, 0)` in `MSP2_SENSOR_OPTICALFLOW` below `0.08 m` (keeping `OPFLOW = OK` for arming without feeding defocused floor glare into iNAV's position estimator).
  - Gated `raw_dx`/`raw_dy` accumulation in [`sensor_real.py`](file:///home/rodion/projects/drone-sensors/sensor_real.py) below `GROUND_ALT_THRESHOLD = 0.045 m`.
  - Added unit test coverage in [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py).
- **Validation Status:** **16/16 WSL unit tests passed (`OK` in `1.049 s`).** Confirmed in `2026-12-01 19:04:52` props-ON flight ([`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log)): ground glare was 100% eliminated (`raw_dx = 0, raw_dy = 0` on lines 1–240) and vertical climb (`Kd = 2.0`) was smooth (`liftoff_thr = 1576 PWM -> 0.333 m`, `RC[2]` tapered cleanly to `1500`). Led directly into Entry 8 to resolve the remaining horizontal `NAV POSHOLD` oscillation.

### Entry 8 — Horizontal `NAV POSHOLD` Oscillation Damping & Stationary XY Hold Delegation (2026-12-01)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Applied iNAV CLI updates (`SPEEDYBEEF405MINI`): `set nav_mc_pos_xy_p = 30`, `set nav_mc_vel_xy_p = 25`, `set nav_mc_vel_xy_i = 10`, `set nav_mc_vel_xy_d = 15`, `set nav_mc_vel_xy_ff = 0` (`nav_mc_bank_angle` kept at `15`, iNAV 9.1.0 minimum allowed `15 - 45`)
- **Telemetry Observations ([`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), `2026-12-01 19:04:52`, lines 248–318):**
  - **2.7 Hz Horizontal Bounce Inside iNAV `NAV POSHOLD`:** Even while Python held neutral `RC[0] = 1500` (lines 256–263) and before contacting the barrier (`front_dist: 0.19 -> 0.14 m`), `raw_dy` whipped `-66 -> +57 -> -39 -> +20 -> -60 -> +31 -> -38` (`~0.37 s` period / `~2.7 Hz`), driven by phase lag on `30 Hz` MSP flow feeding iNAV's stock `nav_mc_vel_xy_d = 100`, `nav_mc_vel_xy_ff = 40`, `nav_mc_pos_xy_p = 65`, `nav_mc_vel_xy_p = 40`.
  - **Outer/Inner Conflict on Un-Gyro-Compensated Pixels:** `sensor_real.py` integrates raw PMW3901 pixels into `obs[2..3]` without gyro-rate subtraction, so braking tilts produced false `5–10 cm` shift (`sx`, `sy`). With `xy_arrival_tol_norm = 0.030`, Python fired sustained `RC[0] = 1463–1486` and `RC[1] = 1470–1486` commands (lines 248–255, 264–296) during stationary hover (`desired_shift_x/y == 0`), pulling iNAV out of position hold.
  - **Disarmed Level-Slide Check:** Confirmed `DEBUG_FLOW` stays `0` while disarmed (`estimationCalculateCorrection_XY_FLOW()` only runs armed), while `SLIDE_FORWARD` `dObs(sy) = +0.037` plus Entry 7's `FLOW_RAW` correlation (`+0.96 / +0.94`) confirmed `align_opflow = CW270`.
- **Adjustments Made:**
  - Updated [`FlightController.compute_rc_commands()`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) to hold `roll_corr = 0.0` / `pitch_corr = 0.0` (`1500 PWM`) whenever `abs(desired_shift_x) <= 1e-6` / `abs(desired_shift_y) <= 1e-6`, delegating stationary XY position hold strictly to iNAV's gyro-compensated `NAV POSHOLD` while keeping active velocity control for non-zero shift setpoints.
  - Updated `test_roll_and_pitch_velocity_control_and_bounds` in [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) to verify both stationary `1500 PWM` hold under pixel drift and non-zero shift deadband clearing.
  - Applied softened iNAV horizontal gains (`nav_mc_pos_xy_p = 30`, `nav_mc_vel_xy_p = 25`, `nav_mc_vel_xy_i = 10`, `nav_mc_vel_xy_d = 15`, `nav_mc_vel_xy_ff = 0`; `nav_mc_bank_angle = 15`, minimum allowed by iNAV 9.1.0).
- **Validation Status:** **16/16 WSL unit tests passed (`OK` in `1.063 s`).** All 5 horizontal PID gains (`nav_mc_pos_xy_p = 30`, `nav_mc_vel_xy_p = 25`, `nav_mc_vel_xy_i = 10`, `nav_mc_vel_xy_d = 15`, `nav_mc_vel_xy_ff = 0`) saved on FC. **Props-ON Flight (`2026-12-01 19:33:03`, [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), lines 202–358):** `RC[0]/RC[1]` stayed locked at `1500 PWM` (stopping outer/inner XY fighting and `2.7 Hz` shake), and liftoff was clean (`1545 PWM` at `0.079 m`), but revealed (1) vertical bounce (`0.407 m -> 0.063 m -> 0.484 m -> 0.068 m`) caused by `Kd = 2.0` + deadband step firing premature descent (`RC[2] = 1474 -> 1441`) while still `6–7 cm` below `0.411 m` target, (2) a corrupt `-796.0 px` single-frame PMW3901 SPI spike at line 242, and (3) unchecked forward drift (`front_dist: 0.300 -> 0.109 m`) without armed `DEBUG_FLOW` telemetry.

### Entry 9 — Vertical Anti-Reversal Braking, PMW3901 SPI Glitch Guard & 5 Hz Armed `FC_DBG` Logging (2026-12-01)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) & [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) & [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Adjustments Made:**
  - **Vertical Anti-Reversal & `Kd` Trim ([`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py)):** Lowered `throttle_pid.Kd` from `2.0 -> 0.8` and added an anti-reversal clamp holding `thr_corr = 0.0` (`1500 PWM` active `0 m/s` hold in iNAV `NAV ALTHOLD`) whenever `alt_error` and `thr_out` have opposite signs, eliminating deadband-jump descent kicks while still below target.
  - **PMW3901 SPI Glitch Guard:** Added `MAX_FLOW_STEP_PX = 120` in [`sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (`_poll_flow_loop` drops/logs out-of-range SPI bursts before integration or `raw_dx/dy` accumulation) and `MAX_OPFLOW_DELTA_PX = 200` in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`send_sensors` zeros spikes above `200 px` while keeping `quality = 255`).
  - **5 Hz Armed `FC_DBG` Telemetry:** Added [`FCReal.read_flight_debug()`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) and 5 Hz armed-only logging (`FC_DBG: nav=... | dbg=...`) in [`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) so live `MSP_NAV_STATUS` and `DEBUG_FLOW` (`[flowRateX, flowRateY, flowCoordX, flowCoordY]`) are recorded in `logs/fc.log` during tethered flights.
  - **Tests:** Updated `test_arrival_guard_brakes_fast_approach_and_holds_settled_hover` in [`test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) and added `test_send_sensors_suppresses_opflow_spi_glitch` in [`test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py).
- **Validation Status:** **17/17 WSL unit tests passed (`OK` in `1.059 s`).** Verified in `19:43:08` & `19:50:40` props-ON flights: SPI glitch guard caught massive corrupt bursts (`dy=-20228`, `dy=1925`, `dx=-12807`, `dy=-16481`), vertical bounce is completely gone (`RC[2] >= 1500 PWM` throughout), and `FC_DBG` confirmed `NAV POSHOLD` (`nav=[1, 3, 0, 1, ...]`, `dbg=[0..5]`), while exposing repeated motor-EMI SPI dropouts (`0, 0`) right at liftoff.

### Entry 10 — PMW3901 500 kHz SPI Hardening, Floor Level Trim (`align_board_roll = 9`), Flow Weight Boost & `MSP_ATTITUDE` In-Flight Logging (2026-12-01)
- **Files / Config Modified:**
  - iNAV CLI (`SPEEDYBEEF405MINI`): `set align_board_roll = 9`, `set inav_w_xy_flow_p = 2.0`, `set inav_w_xy_flow_v = 4.0`, `set nav_mc_pos_xy_p = 50`, `set nav_mc_vel_xy_p = 35`, `set nav_mc_vel_xy_i = 20`
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (`spi_dev.max_speed_hz = 500000`)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) & [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (`MSP_ATTITUDE` added to 5 Hz `FC_DBG`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (`test_read_flight_debug_returns_nav_dbg_and_attitude`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Bench & Flight Observations:**
  - **Floor Attitude Trim:** Disarmed `MSP_ATTITUDE` read `roll = -0.90 deg, pitch = +0.00 deg` on the floor; `set align_board_roll = 9` zeroed floor attitude to `roll = +0.00 deg, pitch = +0.00 deg` and eliminated rightward launch drift (`sx` stayed near `0.00 m` at liftoff in `19:50:46`).
  - **PMW3901 `SQUAL` & Motor-EMI SPI Dropouts:** Disarmed `SQUAL` check over the test floor read strong `117–128`, confirming good surface texture/lighting, while `19:50:45–46` motor spin-up triggered 7 SPI burst glitches (`-12807`, `-16481`, etc.) and `0, 0` dropouts during liftoff (`logs/fc.log`: `flowCoordX = 0` throughout), leaving `NAV POSHOLD` temporarily blind as the quad crept forward-right into the barrier.
- **Adjustments Made:**
  - Explicitly slowed `self.flow.spi_dev.max_speed_hz = 500000` (500 kHz) in [`sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) to prevent 4S motor/ESC EMI from corrupting PMW3901 SPI bursts.
  - Added `MSP_ATTITUDE` (`att=[roll, pitch]`) to [`FCReal.read_flight_debug()`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) and 5 Hz `FC_DBG` logging in [`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py), plus unit test coverage in [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py).
- **Validation Status:** **18/18 WSL unit tests passed (`OK` in `1.059 s`).** Confirmed in `2026-12-01 20:00:07` props-ON flight ([`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log) = **0 bytes**, zero SPI glitches; [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log) shows smooth, dropout-free 30 Hz `raw_dx/dy`), while exposing an orphaned-SHM reader bug in `drone-fc` led directly into Entry 11.

### Entry 11 — Persistent SHM Across `drone-sensors` Restarts & Stale-SHM Auto-Reattach (`drone-fc`, `drone-inference`) (2026-12-01)
- **Files / Config Modified:**
  - [`services/drone-sensors/sensor.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor.py) (removed `.unlink()` calls on shutdown/restart)
  - [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (`is_sensor_shm_stale()`, stale `obs[6]` > `1.0 s` auto-reattach, and `aux2/alt/age` fields on `FC_DBG`)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) (stale `hbs[0]` / `obs[6]` > `1.0 s` auto-reattach)
  - [`tests/test_shared_memory_manager.py`](file:///home/rodion/projects/drone-control-center/tests/test_shared_memory_manager.py) (`test_writer_restart_without_unlink_preserves_reader_visibility`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (`test_is_sensor_shm_stale`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Telemetry Observations (`2026-12-01 20:00:07` flight):**
  - `logs/sensor.log` was completely empty (`0` bytes) and `logs/inference.log` showed smooth 30 Hz optical flow (`raw_dx`, `raw_dy`) throughout flight, proving the 500 kHz SPI clock completely eliminated 4S motor-EMI SPI dropouts.
  - However, `logs/fc.log` recorded `nav=[0, 0, 0, 1, 0, ...]` (`NAV_MODE_NONE` — `NAV POSHOLD` never engaged) and frozen `dbg=[0, 0, -5, 3]` across all 41 lines (`20:00:08`–`20:00:17`), while `logs/inference.log` showed violent `0.551 -> 0.108 -> 0.621 -> 0.123 -> 0.616 m` altitude oscillation despite identical Stage 2 `AUX2=1800` commands.
  - **Root Cause:** Restarting `drone-sensors` called `.unlink()` on `drone_sensor_data` and `system_heartbeats` (`sensor.py`). Because `drone-fc` opened `/dev/shm/drone_sensor_data` before `drone-sensors` unlinked and recreated it, `drone-fc` remained pinned to the unlinked POSIX SHM inode sending frozen floor altitude (`~0.011 m`) and `(0, 0)` optical flow to iNAV for the entire flight.
- **Adjustments Made:**
  - Stopped `sensor.py` from calling `unlink()` in `shutdown_handler()` and `finally:` so restarted `SharedMemoryManager(..., create=True)` reuses the existing POSIX SHM segments in-place without orphaning open readers.
  - Added `is_sensor_shm_stale()` and `> 1.0 s` stale-SHM detection + close/reattach logic to [`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (avoiding forwarding frozen `obs[0]` when stale and logging `aux2`, `alt`, and `age` on `FC_DBG`) and matching `> 1.0 s` stale-SHM close/reattach logic to [`inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py).
  - Added unit test coverage in [`test_shared_memory_manager.py`](file:///home/rodion/projects/drone-control-center/tests/test_shared_memory_manager.py) and [`test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py).
- **Validation Status:** **20/20 WSL unit tests passed (`OK` in `1.059 s`).** Confirmed in `2026-12-06 18:46:52` props-ON flight ([`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log) & [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log)): SHM age stayed `0.00s..0.04s` with live `alt`, `NAV POSHOLD` engaged immediately (`aux2=1800` -> `nav=[1, 3, ...]`) with live `dbg`, altitude climbed smoothly to `0.415 m` (bounce-free), lateral `sx` held within `±2.5 cm`, and [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log) caught and rejected 1 SPI glitch; remaining forward drift into the front wall (`10 cm` clearance) led into Entry 12.

### Entry 12 — Forward Pitch Trim (`align_board_pitch = 15`) & Snappier `NAV POSHOLD` Braking (2026-12-06)
- **Files / Config Modified:**
  - iNAV CLI (`SPEEDYBEEF405MINI`): `set align_board_pitch = 15`, `set nav_mc_pos_xy_p = 65`, `set nav_mc_vel_xy_p = 55`, `set nav_mc_vel_xy_i = 25` (`nav_mc_vel_xy_d = 15`, `nav_mc_vel_xy_ff = 0`, `nav_mc_bank_angle = 15` kept)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Bench & Flight Observations (`2026-12-06 18:46:52` flight):**
  - At liftoff (`18:47:01.77`, `front_dist = 0.193 m` on floor vs `0.090 m` at wall -> `~10 cm` free forward clearance), forward CG/pitch bias caused forward drift (`raw_dx = -33..-42`) in Stage 1 `ANGLE` mode at `att=[-0.3, 0.0]`.
  - `NAV POSHOLD` reacted in the right direction (`flowRate[Y] = -35..-42 deg/s` -> nose-up `att[1] = -0.5..-1.1 deg`), but `nav_mc_vel_xy_p = 35` braked too gently to stop within `10 cm`, allowing the quad to contact and latch onto the front wall (`dbg=[0, 0, 0, 4]`), pitching nose-down (`att[1] = +1.3..+5.5 deg`) whenever it bounced slightly backward.
- **Adjustments Made:**
  - Applied `align_board_pitch = 15`, `nav_mc_pos_xy_p = 65`, `nav_mc_vel_xy_p = 55`, and `nav_mc_vel_xy_i = 25` on `SPEEDYBEEF405MINI` via CLI and saved.
- **Validation Status:** Disarmed `NEW_FLOOR_ATTITUDE` check (`n=15`) verified `roll=+0.10 deg | pitch=+1.29 deg`. **Props-ON Flight (`2026-12-06 18:56:40`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log) & [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log)):** [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log) was **0 bytes** (zero SPI glitches across an 18 s flight!), and `NAV POSHOLD` (`pos_xy_p=65, vel_xy_p=55, vel_xy_i=25`) actively braked (`att[1]=+1.6 deg`, `dbg[1]: +28 -> +18 -> +15 -> -9`) and held `flowCoord` within `±1 cm` for 10 s (`18:56:48`–`18:56:58`). However, `align_board_pitch = 15` (`+1.4°` floor angle) combined with the `3.15 s` Stage 1 ground ramp (`1200 -> 1579 PWM`) wound up `ANGLE` pitch I-term on the floor, snapping nose-up to `-2.7°` at liftoff (`alt=0.017 m`) and flinging the quad `40 cm` backward (`front_dist: 0.20 -> 0.60 m`) into the back-right corner before `NAV POSHOLD` stabilized it.

### Entry 13 — Crisp Stage 1 Soft Takeoff (`1380 PWM`, `300 PWM/s`) & Pitch Trim Back-Off (`align_board_pitch = 5`) (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`takeoff_start_throttle = 1380.0`, `takeoff_ramp_rate = 300.0`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (`test_two_stage_soft_takeoff_and_handoff`)
  - Pending iNAV CLI update (`SPEEDYBEEF405MINI`): `set align_board_pitch = 5` (down from `15`, after `0` drifted forward and `15` snapped backward)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Adjustments Made:**
  - Raised `takeoff_start_throttle` (`1200.0 -> 1380.0`) and `takeoff_ramp_rate` (`120.0 -> 300.0`) in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) so Stage 1 clears the floor in `~0.65 s` instead of `3.15 s`, eliminating floor `ANGLE` I-term pitch windup while keeping liftoff gentle (`~180 PWM` below `1556–1588 PWM` liftoff).
  - Updated `test_two_stage_soft_takeoff_and_handoff` in [`test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py).
- **Validation Status:**
  - **20/20 WSL unit tests passed (`OK` in `1.084 s`).**
  - **Props-ON Flight (`2026-12-06 19:00:57`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log) & [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log)):** `align_board_pitch` had not yet been changed from `15` (`att=[0.2, 1.4]` on floor). The crisp `1380 PWM` + `300 PWM/s` Stage 1 ramp completely eliminated the previous `-2.7°` floor pitch I-term snap (`att[1]` stayed within `-0.9°` through liftoff at `alt=0.060 m`, `liftoff_thr=1633 PWM`), though `300 PWM/s` pushed `liftoff_thr` hotter than prior `1556–1579 PWM` runs. Despite fresh SHM (`age=0.01..0.03s`, `alt=0.161 -> 0.597`) and `aux2=1800`, iNAV remained in `nav=[0, 0, 0, 1, 0, ...]` (`NAV_MODE_NONE`) with frozen `dbg=[0, 0, -7, 3]`, causing raw `ANGLE`-mode `0.13 <-> 0.60 m` vertical bouncing. Subsequent `19:21` DISARMED bench check confirmed `BEFORE_INJECT activeSensors=32945 (HARDWARE_FAILURE)` -> `AFTER_INJECT (AUX2=1800) activeSensors=179` (`0b10110011`: `ACC|BARO|RANGEFINDER|OPFLOW|TEMP` healthy, `HARDWARE_FAILURE=0`) and healthy `16.2 V` (`85%`) battery.

### Entry 14 — `FC_DBG` Sensor/Mode/Altitude Instrumentation, MSPv2 Drop Warning & `220 PWM/s` Takeoff Ramp (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`send_sensors()` rate-limited MSPv2 falsy-send warning; `read_flight_debug()` extended with `MSP_STATUS_EX` `sens`/`mode` and `MSP_ALTITUDE` `fc_alt`)
  - [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (`FC_DBG` updated to log `sens`, `mode`, and `fc_alt`)
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`takeoff_ramp_rate`: `300.0 -> 220.0 PWM/s`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) & [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Pending iNAV CLI update (`SPEEDYBEEF405MINI`): `set align_board_pitch = 5`
- **Adjustments Made:**
  - Extended [`FCReal.read_flight_debug()`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) and `FC_DBG` in [`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) to poll and log `MSP_STATUS_EX` (`sens={activeSensors}`, `mode={mode_mask}`) and `MSP_ALTITUDE` (`fc_alt`) at 5 Hz while armed, and added a 1 Hz rate-limited warning in `send_sensors()` if any MSPv2 sensor `send_RAW_msg` call returns falsy.
  - Trimmed `takeoff_ramp_rate` (`300.0 -> 220.0 PWM/s`) in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`~0.85 s` Stage 1 liftoff from `1380 PWM`) to preserve floor I-term anti-windup while avoiding the `1633 PWM` hot liftoff overshoot.
  - Updated unit test coverage in [`test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) and [`test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py).
- **Validation Status:**
  - **21/21 WSL unit tests passed (`OK` in `1.143 s`).**
  - **On-FC Pitch Trim:** Applied `set align_board_pitch = 5` + `save` on `SPEEDYBEEF405MINI`; disarmed `NEW_FLOOR_ATTITUDE` (`n=15`) verified `roll=+0.10 deg | pitch=+0.50 deg`.
  - **Props-ON Flight (`2026-12-06 19:31:20`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
    - `logs/sensor.log` was **0 bytes** (zero PMW3901 SPI glitches), `FC_DBG` confirmed `sens=179`, `mode=21513`, `nav=[1, 3, 0, 1, ...]` (`NAV ALTHOLD + NAV POSHOLD + SURFACE` active immediately upon Stage 2), `align_board_pitch = 5` + `220 PWM/s` ramp produced a clean `liftoff_thr = 1587 PWM` at `0.068 m` with centered `front_dist: 0.195 -> 0.328 m` (no wall slam).
    - Exposed a `2.4 s` (`0.58 <-> 0.05 m`) outer-loop vertical limit cycle: `fc_alt` lags `alt` by `~0.25 s` during fast moves, and `throttle_pid` (`Kp=8.0, Kd=0.8`, `0.10 s` lead time, `+160/-120 PWM` bounds) fired `+107 PWM` (`1607`) on liftoff and `-78 PWM` (`1422`) on overshoot (briefly dipping below `0.08 m` and zeroing opflow on troughs).

### Entry 15 — Outer Vertical Loop Damping (`Kp = 4.0`, `Kd = 1.6`) & Tightened Z Clamps (`+80 / -60 PWM`) (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid`: `Kp = 8.0 -> 4.0`, `Kd = 0.8 -> 1.6`; `max_climb_correction = 160.0 -> 80.0`, `max_descent_correction = -120.0 -> -60.0`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (updated `test_climb_and_descent_velocity_bounds` comments & added `test_vertical_lead_braking_prevents_overshoot_before_setpoint`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Adjustments Made:**
  - Halved `throttle_pid.Kp` (`8.0 -> 4.0`) and doubled `throttle_pid.Kd` (`0.8 -> 1.6`) in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) to raise derivative lead time from `0.10 s` to `0.40 s`, triggering the anti-reversal `1500 PWM` active brake earlier on fast climbs so iNAV's `~0.25 s` lagged `fc_alt` settles smoothly onto `0.40 m`.
  - Tightened Stage 2 outer vertical bounds to `+80 / -60 PWM` (`[1440, 1580]`), preventing large climb/dive kicks against `NAV ALTHOLD` (`nav_mc_manual_climb_rate = 60`).
  - Added `test_vertical_lead_braking_prevents_overshoot_before_setpoint` in [`test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py).
- **Validation Status:**
  - WSL unit tests passed (`22/22` `OK`).
  - **Blocked on `19:35:45` & `19:36:14` flights (`sens=32945`):** Both flights occurred right after `systemctl restart drone-fc` while the FC stayed powered, so iNAV latched `BARO` `HARDWARE_FAILURE` (`sens=32945`, `mode=9`, `nav=[0, 0, ...]`), leaving the quad in raw `ANGLE` mode (`0.10 <-> 0.59 m` bounce). Entry 15's `Kp=4.0, Kd=1.6` tune is still awaiting a valid `sens=179` (`NAV ALTHOLD`) flight (see Entry 16).

### Entry 16 — `FCReal` Child Logger (`drone-fc.real`) & Automatic Startup `MSP_REBOOT` Recovery for Latched MSP BARO `HARDWARE_FAILURE` (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`is_inav_baro_healthy()`, `_connect()`, `_query_sensor_status()`, `_probe_baro_health()`, `_ensure_baro_healthy()`, logger `"drone-fc.real"`)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (6 unit tests for `is_inav_baro_healthy`, logger hierarchy, probe recovery, single-shot disarmed `MSP_REBOOT`, and armed safety guard)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Root Cause & Telemetry Evidence (`logs/fc.log`, `logs/inference.log`, `journalctl -u drone-fc`):**
  - At `19:31:28`, `drone-fc` (PID 2978) was healthy (`sens=179`, `mode=21513`, `nav=[1, 3, ...]`, `fc_alt` live).
  - At `19:35:18`, `systemctl restart drone-fc` stopped `drone-fc` for `3 s` (`19:35:18 -> 19:35:21`) while the SpeedyBee F405 Mini stayed powered. During that gap without `MSP2_SENSOR_BARO` (`0x1F05`) frames, iNAV 9.1.0 timed out `baro_hardware = MSP` and permanently latched `activeSensors=32945` (`HARDWARE_FAILURE` set, `BARO` cleared) + `armingDisableFlags=32776`, already present when PID 3271 connected at `19:35:21`.
  - Despite `58 s` of continuous 30 Hz `send_sensors()` (`19:35:21 -> 19:36:19`), iNAV kept `sens=32945` and `fc_alt=-0.06` latched, blocking `NAV ALTHOLD / NAV POSHOLD / SURFACE` (`mode=9`) and causing raw-throttle `ANGLE` bouncing (`0.10 <-> 0.59 m`) on both the `19:35:45` and `19:36:14` runs.
  - `FCReal` also logged to `"drone-fc-real"` instead of `"drone-fc.real"`, preventing `FCReal` warnings/errors from reaching `logs/fc.log`.
- **Adjustments Made:**
  - Changed `FCReal` logger to `"drone-fc.real"` so all `FCReal` logs propagate to `drone-fc`'s `logs/fc.log` handler.
  - Added startup `_ensure_baro_healthy()` in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py): if iNAV reports unhealthy BARO on connect, streams `0x1F01/0x1F02/0x1F05` probes for up to `1.6 s` (`40 x 0.04 s`) to allow fresh-boot calibration; if still latched unhealthy while disarmed (`(mode & 1) == 0`), executes a single-shot `MSP_REBOOT` (`68`), waits `2.5 s`, reconnects, and re-probes up to `2.0 s` (`50 x 0.04 s`). Never reboots if armed.
- **Validation Status:** **28/28 local unit tests passed (`OK` in `26.324 s`).** Confirmed on-device in the `2026-12-06 20:10:06` props-ON flight ([`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)): `sens=179` (`BARO=OK`, `HARDWARE_FAILURE=0`), `mode=21513`, `nav=[1, 3, ...]`, live `fc_alt`, and `0`-byte `sensor.log`.

### Entry 17 — 30 Hz (`33 ms`) VL53L1X Ranging, Unconditional `±4 cm` Arrival Hold & Front-Wall Repulsion Guard (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (`distance_mode = 2`, `timing_budget = 33` on down & front `VL53L1X`; `ALPHA_ALT`: `0.6 -> 0.75`, `ALPHA_FRONT`: `0.3 -> 0.5`)
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (unconditional `±4 cm` `1500 PWM` vertical arrival hold; `front_wall_min_dist_m = 0.16`, `front_wall_repulse_gain = 800.0`, optional `front_dist_m` on `compute_rc_commands`)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) (passes `front_dist_m=float(obs[1])` from `handle_ai`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (added `test_arrival_band_holds_1500_even_on_fast_millimeter_overshoot` & `test_front_wall_repulsion_guard`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Telemetry Observations (`2026-12-06 20:10:06`–`20:10:14`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log) & [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log)):**
  1. **10 Hz (`100 ms`) VL53L1X Staircase + Deadband Descent Kick (`0.576 <-> 0.059 <-> 0.552 m`):** `sensor_real.py` left `VL53L1X` at its `100 ms` default `timing_budget`, repeating identical `obs[0]` values for 3 consecutive 30 Hz SHM frames (`inference.log` lines 276–305). Combined with `ALPHA_ALT = 0.6`, `fc_alt` lagged true `alt` by `~0.25 s` (`14.4 cm` at `fc.log` line 21). Additionally, gating `1500 PWM` hold on `abs(derivative) <= 9 cm/s` fired an active `1450 -> 1442` descent kick at only `+0.8 mm` above target (`inference.log` line 293, `0.4092` vs `0.4084 m`), cancelling `NAV ALTHOLD` lock.
  2. **Glued to Front Wall (`front_dist: 0.270 -> 0.097 m`, `att[1] = +2.0°..+5.4°`):** After touching the front wall (`fc.log` line 15) and rocking (`lines 22–23`), `dbg[3]` (`flowCoordY`) drifted to `-5..-7`, placing iNAV's `NAV POSHOLD` target behind the wall and pitching `+2.0°..+5.4°` nose-down into the barrier while `obs[1]` (`0.097–0.118 m`) was unused.
- **Adjustments Made:**
  - Configured both `VL53L1X` sensors with `distance_mode = 2` and `timing_budget = 33` (30 Hz) before `start_ranging()`, and raised `ALPHA_ALT = 0.75`, `ALPHA_FRONT = 0.5` to cut sensor phase lag.
  - Changed vertical arrival hold in `FlightController` to hold `1500 PWM` unconditionally inside `±4 cm` (`abs(alt_error) <= alt_arrival_tol_norm`), keeping anti-reversal braking outside `±4 cm`.
  - Added airborne front-wall repulsion guard (`0.01 < front_dist_m < 0.16 m`) applying `min(pitch_corr, repulse_corr)` at `800.0 PWM/m` penetration to pull back from the front enclosure wall.
- **Validation Status:**
  - **30/30 local unit tests passed (`OK` in `21.673 s`).**
  - **Props-ON Flight (`2026-12-06 20:18:43–20:18:51`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
    - **Health & Vertical Stability:** `sens=179`, `mode=21513`, `nav=[1, 3, ...]`, `logs/sensor.log` = **0 bytes**, and `fc_alt` tracked `alt` within `1–3 cm`. Violent vertical bouncing was eliminated: smooth climb to `0.348 m` after `liftoff_thr = 1580 PWM`, one dip to `0.089 m` on front-wall contact, then stable hover at `0.186–0.281 m` until disarm. Front-wall repulsion fired (`RC[1] = 1434..1478`) and broke the nose-down wall lock (`att[1] = -0.1°..-1.3°` nose-up).
    - **Remaining Issues Identified:** (1) `obs[0]`/`obs[1]` still updated at `10 Hz` (`~100 ms`) because `adafruit_vl53l1x`'s `timing_budget` setter does not update `SYSTEM__INTERMEASUREMENT_PERIOD` (`0x006C`); (2) `-35..-66 PWM` (`~2.5..5.6 cm/s`) repulsion kept `front_dist = 0.090–0.129 m` rather than pulling back into open air; (3) altitude plateaued at `0.186–0.281 m` vs `0.41 m` target under gentle `+10..+53 PWM` climb commands (`+1.2..+6.6 cm/s`) while brushing the front wall.

### Entry 18 — VL53L1X `0x006C` 35 ms Inter-Measurement Period (~28.6 Hz), Stronger Front-Wall Repulsion (`0.18 m`, `180 PWM`) & Firmer Climb Authority (`Kp = 5.5`, `+120 PWM`) (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (`set_vl53l1x_inter_measurement_ms()`, `VL53L1X_INTER_MEASUREMENT_MS = 35` applied to both `sensor_down` and `sensor_front` before `start_ranging()`)
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid.Kp = 5.5`, `max_climb_correction = 120.0`, `front_wall_min_dist_m = 0.18`, `front_wall_repulse_gain = 2000.0`, `front_wall_max_repulse = 180.0`)
  - [`tests/test_sensor_tof.py`](file:///home/rodion/projects/drone-control-center/tests/test_sensor_tof.py) & [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Adjustments Made:**
  - Added `set_vl53l1x_inter_measurement_ms()` in [`sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) reading `RESULT__OSC_CALIBRATE_VAL` (`0x00DE`) and writing `round((clock_pll & 0x03FF) * 35 * 1.075)` to `SYSTEM__INTERMEASUREMENT_PERIOD` (`0x006C`) for both ToF sensors before `start_ranging()`, eliminating the `100 ms` hardware inter-measurement sleep so ranging updates at `~28.6 Hz`.
  - Raised front-wall repulsion authority in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`front_wall_min_dist_m: 0.16 -> 0.18 m`, `front_wall_repulse_gain: 800.0 -> 2000.0 PWM/m`, dedicated cap `front_wall_max_repulse = 180.0 PWM`) while preserving `max_rp_correction = 80.0 PWM` for normal shift commands.
  - Raised `throttle_pid.Kp` (`4.0 -> 5.5`) and `max_climb_correction` (`80.0 -> 120.0 PWM`, `[1440, 1620]`) while preserving `Kd = 1.6`, anti-reversal braking, and unconditional `±4 cm` `1500 PWM` arrival hold. Optional iNAV CLI suggestion: `set nav_mc_hover_thr = 1560`.
- **Validation Status:**
  - **32/32 local unit tests passed (`OK` in `19.022 s`).**
  - **Props-ON Flight (`2026-12-06 20:28:28`, [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):** Confirmed true `~28–30 Hz` VL53L1X updates (`obs[0]`/`obs[1]` updating every `33 ms` frame), `fc_alt` tracking `alt` within `1–2 cm`, `0`-byte `sensor.log`, and bounce-free `12 s` hover (`0.260–0.286 m`). Identified `rc_expo = 80` + `nav_user_control_mode = ATTI` crushing `RC[1] = 1350..1396` down to `-0.8°..-1.2°` pitch.
  - **Props-ON Flight (`2026-12-06 20:39:43`, after `rc_expo = 0`, `nav_user_control_mode = CRUISE`, `nav_mc_hover_thr = 1565`, `align_board_pitch = 8`):** `align_board_pitch = 8` centered Stage 1 liftoff (`front_dist: 0.20 -> 0.385 m`), `sens=179`, `mode=21513`, `0`-byte `sensor.log`. However, `NAV POSHOLD` (`pos_xy_p=65, vel_xy_p=55, vel_xy_i=25, vel_xy_d=15`) was too soft to arrest the `26 cm` forward and `16 cm` lateral drift (`att[1]` stayed `-0.4°..-0.9°`), and `CRUISE` velocity mode (`nav_manual_speed = 50`) limited `RC[1] = 1320..1376` repulsion to `< 1°` tilt (`liftoff_thr` also rose to `1617 PWM` from battery sag).

### Entry 19 — Remove Hardcoded Front-Wall Guard & Tighten 4-Direction `NAV POSHOLD` (2026-12-06)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (removed `front_wall_*` attributes and `front_dist_m` repulsion override from `compute_rc_commands()`)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) (removed `front_dist_m=float(obs[1])` from `handle_ai()`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (replaced `test_front_wall_repulsion_guard` with `test_stationary_hover_holds_neutral_pitch_near_front_wall`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Pending iNAV CLI update (`SPEEDYBEEF405MINI`): `set nav_mc_pos_xy_p = 90`, `set nav_mc_vel_xy_p = 80`, `set nav_mc_vel_xy_i = 40`, `set nav_mc_vel_xy_d = 45`, `set nav_mc_vel_xy_ff = 0`
- **Adjustments Made:**
  - Removed the front-ToF-only repulsion guard from [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) and [`inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) so stationary hover holds `RC[0]=1500, RC[1]=1500` cleanly and delegates all 4-direction position hold symmetrically to iNAV's `NAV POSHOLD`.
  - Documented the symmetric `NAV POSHOLD` CLI tighten-up (`pos_xy_p: 65 -> 90`, `vel_xy_p: 55 -> 80`, `vel_xy_i: 25 -> 40`, `vel_xy_d: 15 -> 45`, `vel_xy_ff = 0`) now that `500 kHz` SPI optical flow and `~30 Hz` ToF provide clean, low-lag feedback.
- **Validation Status:** **32/32 local unit tests passed.** Verified on-device in the `2026-12-12 13:52` props-ON flight with `90/80/40/45` (`align_board_roll = 9`, `align_board_pitch = 8`): Python held pure `RC[0]=1500, RC[1]=1500` throughout with zero oscillation, confirming clean symmetric `NAV POSHOLD` behavior and exposing the hover CG attitude offset (`att ≈ [-0.6°, -1.5°]`) addressed in Entry 20.

### Entry 20 — Symmetric 4-Direction `NAV POSHOLD`, Board Trim (`10 / 16`) & Z-Loop Damping (`110 / 15 / 30`, `hover_thr = 1555`) — Gate 4 Passed (2026-12-12)
- **Files / Config Modified:**
  - [`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt) (fresh hardware-verified `diff all` snapshot from `SPEEDYBEEF405MINI`, iNAV 9.1.0)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Final iNAV CLI settings (`SPEEDYBEEF405MINI`): `align_board_roll = 10`, `align_board_pitch = 16`, `nav_mc_pos_xy_p = 110`, `nav_mc_vel_xy_p = 95`, `nav_mc_vel_xy_i = 60`, `nav_mc_vel_xy_d = 55`, `nav_mc_vel_xy_ff = 0`, `nav_mc_vel_z_p = 110`, `nav_mc_vel_z_i = 15`, `nav_mc_vel_z_d = 30`, `nav_mc_hover_thr = 1555`
- **Iterative `2026-12-12` Flight Progression:**
  1. `13:52` (`pos_xy=90, vel_xy=80/40/45, align=9/8`): Zero horizontal oscillation; exposed steady hover CG tilt (`att ≈ [-0.6°, -1.5°]`).
  2. `14:00` (`pos_xy=110, vel_xy=95/60/55, align=15/16, hover_thr=1555`): 15 s free hover completely clear of enclosure walls (`front_dist = 0.58–0.64 m`), pitch centered (`-0.2°`), slight leftward takeoff shift (`align_board_roll = 15` overshot `+0.5°`), and gentle `±5 cm` (`0.27–0.38 m`) vertical breathing.
  3. `14:23` (Invalid test): Latched `BARO` `HARDWARE_FAILURE` (`sens=32945`, `mode=9`, `nav=[0, 0, ...]`, `fc_alt=1.02`) after saving CLI changes prevented `NAV ALTHOLD`/`POSHOLD` from engaging; cleared via `sudo systemctl restart drone-fc` (startup `MSP_REBOOT` + MSPv2 probe confirmed `sens=179`).
  4. `14:26` (`align=10/16, hover_thr=1570, vel_z_i=45`): `align_board_roll = 10` completely eliminated the leftward takeoff shift (`dbg[2..3] = [-4..-5, -2..-4]`), zero wall contact, zero SPI glitches. A/B comparison proved `nav_mc_vel_z_i = 45` enlarged the `3.2 s` Z limit-cycle wave (`0.18–0.44 m` even while Python held `RC[2] = 1500`).
  5. `15:16` (`vel_z=110/15/30, hover_thr=1570`): 34 s bounce-free hover (`0.315–0.410 m`, locking onto `0.400–0.412 m` on pure `RC=[1500, 1500, 1500, 1500]`), `dbg[2..3]` within `[-2..+2, -1..-7]` ending `[0, -2]`, `1 mm` landing drift (`front_dist: 0.180 -> 0.181 m`), `0`-byte `sensor.log`. Only remaining artifact was a single fresh-battery initial climb hop to `0.678 m` (`liftoff_thr = 1543 PWM` vs `hover_thr = 1570`).
- **Final Gate 4 Verification Flight (`2026-12-12 15:44:08–15:45:22`, `hover_thr = 1555`, fresh battery — [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
  - **73.2 s airborne (`2,175` inference frames):** Soft takeoff completed at `alt = 0.064 m`, `liftoff_thr = 1550 PWM`.
  - **Initial climb & vertical lock:** Peaked cleanly at `0.471 m` (`fc_alt = 0.45 m`, `+6 cm` gentle crest above the `0.41 m` target), eliminating the `0.678 m` hop. Steady altitude (`t >= 3 s`) held `0.271–0.460 m` (mean `0.362 m`, std `3.9 cm`), converging smoothly onto `0.408 m` mean with `87–99%` of frames at pure `RC[2] = 1500 PWM` over `t = 50–73 s` and zero bouncing.
  - **Symmetric 4-direction XY lock:** `RC[0] = 1500, RC[1] = 1500` on 100% of frames; `dbg[2..3]` (`flowCoord`) stayed locked inside `[-4..+2, -5..0]` ending at `[-3, 0]`; `front_dist` stayed clear in `0.67–1.79 m`; takeoff-to-landing drift was `0 mm` (`front_dist: 0.180 m -> 0.180 m`).
  - **Health & attitude:** Mean hover attitude `roll = +0.18°`, `pitch = -0.66°`; `sens = 179`, `mode = 21513`, `age <= 0.04 s` across 100% of samples; `logs/sensor.log` = **0 bytes**.
- **Validation Status:** **Gate 4 PASSED.** Fresh `diff all` archived in [`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt). Next milestone: active 3D shift testing (`w`/`s` Z shifts and X/Y shifts after setting `ez_enabled = OFF` and `rc_expo = 0` in `control_profile 1`).

### Entry 21 — Stage 1 Preparation: Active 3D Shift Controls (`i/k/j/l/c`), Stationary XY Re-Anchoring, XY Anti-Reversal & `CRUISE` Gain Scaling (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`roll_pid`/`pitch_pid` `Kp=4.0, Kd=0.8`, `max_rp_correction=150.0`, continuous stationary XY `ref_shift_x_norm`/`ref_shift_y_norm` re-anchoring, horizontal anti-reversal braking guard)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) (explicit `zmq.NOBLOCK` on `rc_pub.send_pyobj`, meter-annotated `shift_x`/`shift_y` log lines)
  - [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py) (`apply_key_command()` with `i/k/j/l` `±5 cm` X/Y shift, `c` Hold XY, `d` XY reset, `tty`/`termios` Windows-safe import guard, `zmq.NOBLOCK` on `pub_socket`, updated legend)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) & [`tests/test_dashboard_controls.py`](file:///home/rodion/projects/drone-control-center/tests/test_dashboard_controls.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
  - Pending iNAV CLI prerequisite (`control_profile 1`, props OFF): `set ez_enabled = OFF`, `set rc_expo = 0`, `save`
- **Reasoning & Gate 4 Log Evidence:**
  - In the 73.2 s Gate 4 flight (`2026-12-12 15:44:08`), un-gyro-compensated optical flow in `sensor_real.py` accumulated `sx = -0.093 m` (`min -0.199 m`) and `sy = +0.055 m` (`max +0.153 m`) while physical drift was `0 mm` (`front_dist: 0.180 -> 0.180 m`). Latching `ref_shift_x/y` once at takeoff would have caused a `+5 cm` shift command to move in the wrong direction to "return" to `0.0`. Re-anchoring `ref_shift_x_norm`/`ref_shift_y_norm` continuously whenever `desired_shift == 0` ensures any active X/Y shift is relative to the drone's current `NAV POSHOLD` position.
  - Scaled `roll_pid`/`pitch_pid` to `Kp=4.0, Kd=0.8` with `max_rp_correction=150.0` (`[1350, 1650]`, `~14.3 cm/s` max in iNAV `CRUISE` `nav_manual_speed = 50`) and added horizontal anti-reversal braking (`1500 PWM`) so `5–10 cm` shift taps produce responsive, damped motion without deadband-reversal kicks.
- **Validation Status:** Local unit tests passed; awaiting on-device Raspberry Pi Zero 2 W Stage 1 verification (`ez_enabled = OFF`, `rc_expo = 0`, props-OFF sign check, and tethered Stage 1A/1B flights).

### Entry 22 — PMW3901 Init Retry & Airborne Stall Watchdog (`sensor_real.py`) (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py) (`_init_flow()`, `_read_flow_diagnostics()`, airborne stall watchdog in `_poll_flow_loop()`, rate-limited poll error logging)
  - [`tests/test_sensor_tof.py`](file:///home/rodion/projects/drone-control-center/tests/test_sensor_tof.py) (`TestSensorOpticalFlowRecovery`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Bench & Flight Observations (`2026-12-26 15:27:45` & `15:36:08`):**
  - **Restart `0x00/0x00` Failure (`15:27:45`):** After `systemctl restart drone-sensors`, single-shot `pmw3901.PMW3901()` failed once with `Invalid Product ID or Revision for PMW3901: 0x00/0x00`, leaving `self.flow = None` while `drone-sensors` still reported a green heartbeat and streamed `(0, 0)` flow.
  - **Silent Airborne Zero-Flow (`15:36:08`):** Even after `Optical Flow initialized` at `15:34:54`, [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log) and [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log) showed `0.0, 0.0` flow (`dbg=[0, 0, 0, 0]`) across the entire flight while `logs/sensor.log` remained `0` bytes because `_poll_flow_loop()` swallowed all exceptions silently.
  - **Props-OFF Verification (`15:40–15:46`):** Standalone PMW3901 check confirmed `ID=0x49`, `SQUAL=116–127`, `RawSum=85–97`, live `dx/dy`, and live SHM updates across both disarmed and props-OFF armed (`a` → `d`) checks.
- **Adjustments Made:**
  - Added `_init_flow()` with `PMW3901_INIT_RETRIES = 3` (closing any prior `spi_dev` before re-opening and re-applying `max_speed_hz = 500000`), plus periodic `2.0 s` recovery if `self.flow is None`.
  - Added `_read_flow_diagnostics()` and an airborne stall watchdog (`AIRBORNE_FLOW_STALL_TIMEOUTS = 16` consecutive `RuntimeError` timeouts while `altitude >= 0.08 m`) that logs `id`/`squal`/`raw_sum` to `logs/sensor.log` and auto-reinitializes PMW3901, plus 1 Hz rate-limited logging for unexpected SPI errors.
- **Validation Status:** Local unit tests passed; awaiting on-device Raspberry Pi verification.

### Entry 24 — Stage 1A Vertical Shift Authority (`Kp=14.0, Kd=3.5`, `+140/-120 PWM`), Arrival Hysteresis (`±2.5 / ±4.5 cm`) & `FC_DBG` IMU Yaw Logging (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid` `Kp=14.0, Kd=3.5`, `max_climb_correction=140.0`, `max_descent_correction=-120.0`, Schmitt-trigger arrival hysteresis `alt_arrival_tol_norm = 0.025 / 3.0` enter / `alt_hold_exit_tol_norm = 0.045 / 3.0` exit with reset on target change)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`read_flight_debug()` extended `kinematics[:3]` to log IMU yaw in `att=[roll, pitch, yaw]`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (`test_vertical_arrival_hysteresis_and_setpoint_change_reset` added; bounds/lead comments updated)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (`test_read_flight_debug_returns_nav_dbg_att_status_and_alt` updated for 3-element `att`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Stage 1A Flight Telemetry (`2026-12-26 17:37:27–17:37:49`, `21.86 s` airborne, `650` frames — [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
  - **Hardware & Lock Wins:** `obs[9] (h) = 7` on `650/650` frames, `logs/sensor.log` = **0 bytes**, `sens=179`, `mode=21513`, `age <= 0.04 s`, `RC[0]=1500, RC[1]=1500` with `dbg[2..3]` locked in `[-6..+1, 0..+4]`.
  - **Sluggish Climbs & Stalled Descent:** Soft takeoff completed at `0.060 m` (`liftoff_thr=1565 PWM`, crest `0.581 m`). Upward `w` taps (`+0.45 m`, `+0.50 m`) only commanded `RC[2]=1535–1548` (`~+2.5 cm/s` under `nav_mc_manual_climb_rate = 60`, `alt_hold_deadband = 20`). Downward `s` taps (`+0.40 m`, `+0.35 m`, target `0.356 m`) stalled at `0.386–0.474 m` (`RC[2]=1456–1474`, `-0.8..-3.0 cm/s`) because `Kp=5.5` / `max_descent_correction=-60` was too weak and the single-threshold `±4 cm` arrival band chattered `1500 <-> 1460` at the `0.396 m` edge.
  - **Yaw Observation:** `RC[3]` was strictly `1500`, and `nav[5..6]` (`getHeadingHoldTarget()`) stayed `349°–350°` for the first 11 s, then rotated `-154°` CCW (`345° -> 191°`) during the `t=14–22 s` descent oscillation pulses.
- **Adjustments Made:**
  - Raised `throttle_pid` to `Kp=14.0, Kd=3.5` (`0.25 s` lead time) and vertical clamps to `+140 / -120 PWM` (`[1380, 1640]`) in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py), and replaced the single `±4 cm` band with `±2.5 cm` enter / `±4.5 cm` exit hysteresis (cleared on `desired_alt_norm` change).
  - Extended `MSP_ATTITUDE` parsing in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) to include IMU yaw (`kinematics[:3]`) in `FC_DBG`.
- **Validation Status:** Local unit tests passed (`44/44 OK`); awaiting on-device Raspberry Pi Stage 1A re-test (`a` -> `x` -> `w`/`s` -> `d`) and prop/tether check.

### Entry 25 — Live 4S Battery Telemetry (`MSP_ANALOG` → ZMQ 5557) & Dashboard Low/Critical Voltage Warnings (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) & [`services/drone-fc/fc_mock.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_mock.py) (`read_battery()` querying `MSP_ANALOG`)
  - [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (1 Hz battery polling, non-blocking ZMQ PUB `tcp://127.0.0.1:5557` with `CONFLATE=1`, `vbat` appended to `FC_DBG`)
  - [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py) (`evaluate_battery_status()`, ZMQ SUB `5557`, `Battery:` row in `Statuses`, border alerts, and `System Status` `LOW`/`CRITICAL` warnings)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) & [`tests/test_dashboard_controls.py`](file:///home/rodion/projects/drone-control-center/tests/test_dashboard_controls.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Flight & Bench Evidence (`2026-12-26 17:51:19–17:51:36`):**
  - `liftoff_thr` climbed to `1587 PWM` (up from `1550` fresh / `1565` prior flight), and sustained max-climb `RC[2]=1600–1640 PWM` ended in a sudden Rear-Left thrust collapse (`0.408 -> 0.064 m`, `att=[-8.1, -4.4, 190.0]`, `-166°` CCW spin) with `0`-byte `sensor.log` and `h=7`. Unloaded motor test in iNAV Configurator passed smoothly, pointing to 4S LiPo voltage sag under load (or prop slip).
- **Adjustments Made:**
  - Added 1 Hz `MSP_ANALOG` battery polling in `drone-fc` broadcast over non-blocking ZMQ `tcp://127.0.0.1:5557` and logged in `FC_DBG`.
  - Added live 4S battery readout (`V` + `V/cell`) and warnings (`LOW < 14.80 V / 3.70 V/c`, `CRITICAL < 14.00 V / 3.50 V/c`, `HIGH > 17.20 V`) to `dashboard.py`.
- **Validation Status:** Local unit tests passed (`46/46 OK`); awaiting on-device Raspberry Pi verification of battery readout and Stage 1A re-test on a charged pack.

### Entry 26 — Stage 1A Vertical Z-Loop Damping Polish (`Kp=9.0, Kd=2.7`, `±100 PWM`) (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid` `Kp=9.0, Kd=2.7`, `max_climb_correction=100.0`, `max_descent_correction=-100.0`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (updated lead-braking & bounds assertions/comments)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Stage 1A Flight Telemetry (`2026-12-26 18:10:15–18:10:47`, `31.7 s` airborne, `941` frames — [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
  - **Tracking, Yaw & Sensor Wins:** `w`/`s` shifts tracked cleanly across `0.30 -> 0.54 -> 0.24 m` (locking `+0.30 m` at `0.307–0.318 m` with `97%` `RC[2]=1500`); IMU yaw (`att[2]`) held `70°–88°`; `h=7` on 100% of frames; `logs/sensor.log` = **0 bytes**; `sens=179`, `mode=21513`.
  - **Findings:** (1) `Kp=14.0, Kd=3.5` (`+140/-120 PWM`) caused a `~2.4 s` initial vertical bounce (`0.25–0.50 m`) over `t=0–10 s` before settling; (2) live `vbat` revealed `16.30 -> 12.30 V` sag under `~22 A` hover draw on the Tattu 650 mAh 95C 4S pack; (3) `SURFACE` mode held a `~0.26–0.28 m` floor when commanded below `+0.15 m`.
- **Adjustments Made:**
  - Polishes `throttle_pid` to `Kp=9.0, Kd=2.7` (`0.30 s` lead time) and clamps to `±100 PWM` (`[1400, 1600]`) while keeping the `±2.5 / ±4.5 cm` arrival hysteresis.
- **Validation Status:** Local unit tests passed (`46/46 OK`); awaiting on-device Raspberry Pi Stage 1A verification flight (`0.30–0.55 m` `w`/`s` steps on charged pack).

### Entry 23 — Per-Sensor Hardware Health Bitmask (`0x49/0x00` Check) in SHM, Dashboard & MSPv2 OpFlow Quality (2026-12-26)
- **Files / Config Modified:**
  - [`core/shared_memory_manager.py`](file:///home/rodion/projects/drone-control-center/core/shared_memory_manager.py) (`SENSOR_SHM_FLOATS = 10`, `SENSOR_SHM_BYTES = 80`, `SENSOR_HEALTH_DOWN_TOF`, `SENSOR_HEALTH_FRONT_TOF`, `SENSOR_HEALTH_OPFLOW`, `SENSOR_HEALTH_ALL`)
  - [`services/drone-sensors/sensor_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_real.py), [`sensor_mock.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor_mock.py), [`sensor.py`](file:///home/rodion/projects/drone-control-center/services/drone-sensors/sensor.py) (`_close_flow()` GPIO CS release, 1 Hz `get_id() == (0x49, 0x00)` verification, `get_health_mask()` at `obs[9]`)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py), [`fc_mock.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_mock.py), [`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (sends `quality = 0` in `MSP2_SENSOR_OPTICALFLOW` when `SENSOR_HEALTH_OPFLOW` is cleared)
  - [`services/drone-inference/inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) (`SENSOR_SHM_BYTES` / `SENSOR_SHM_FLOATS`)
  - [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py) (`evaluate_sensor_health()`, `Sensors: Ok / Degraded / Fail` + `Down ToF`, `Front ToF`, `OpFlow (0x49)` sub-rows)
  - [`tests/test_sensor_tof.py`](file:///home/rodion/projects/drone-control-center/tests/test_sensor_tof.py), [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py), [`tests/test_dashboard_controls.py`](file:///home/rodion/projects/drone-control-center/tests/test_dashboard_controls.py), [`tests/test_dashboard_sensors.py`](file:///home/rodion/projects/drone-control-center/tests/test_dashboard_sensors.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Adjustments Made:**
  - Expanded `drone_sensor_data` from 9 to 10 `float64` values (`obs[9]` = 3-bit hardware health bitmask) so a dead PMW3901 (`0x00/0x00`) or stale ToF sensor immediately turns `dashboard.py` `Sensors:` to `Degraded` and flags `OpFlow (0x49): Fail` instead of showing green `Ok`.
  - Added `_close_flow()` in `sensor_real.py` to release `pmw3901`'s SPI and GPIO CS handles before re-init, preventing `[Errno 16] Device or resource busy` during automatic recovery.
  - Updated `fc.py` / `fc_real.py` to send `quality = 0` in `MSP2_SENSOR_OPTICALFLOW` whenever `SENSOR_HEALTH_OPFLOW` is cleared.
- **Validation Status:** Local unit tests passed; awaiting on-device Raspberry Pi verification.

### Entry 24 — Stage 1A Vertical Shift Authority (`Kp=14.0, Kd=3.5`, `+140/-120 PWM`), Arrival Hysteresis (`±2.5 / ±4.5 cm`) & `FC_DBG` IMU Yaw Logging (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid` `Kp=14.0, Kd=3.5`, `max_climb_correction=140.0`, `max_descent_correction=-120.0`, Schmitt-trigger arrival hysteresis `alt_arrival_tol_norm = 0.025 / 3.0` enter / `alt_hold_exit_tol_norm = 0.045 / 3.0` exit with reset on target change)
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) (`read_flight_debug()` extended `kinematics[:3]` to log IMU yaw in `att=[roll, pitch, yaw]`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (`test_vertical_arrival_hysteresis_and_setpoint_change_reset` added; bounds/lead comments updated)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) (`test_read_flight_debug_returns_nav_dbg_att_status_and_alt` updated for 3-element `att`)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Stage 1A Flight Telemetry (`2026-12-26 17:37:27–17:37:49`, `21.86 s` airborne, `650` frames — [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
  - **Hardware & Lock Wins:** `obs[9] (h) = 7` on `650/650` frames, `logs/sensor.log` = **0 bytes**, `sens=179`, `mode=21513`, `age <= 0.04 s`, `RC[0]=1500, RC[1]=1500` with `dbg[2..3]` locked in `[-6..+1, 0..+4]`.
  - **Sluggish Climbs & Stalled Descent:** Soft takeoff completed at `0.060 m` (`liftoff_thr=1565 PWM`, crest `0.581 m`). Upward `w` taps (`+0.45 m`, `+0.50 m`) only commanded `RC[2]=1535–1548` (`~+2.5 cm/s` under `nav_mc_manual_climb_rate = 60`, `alt_hold_deadband = 20`). Downward `s` taps (`+0.40 m`, `+0.35 m`, target `0.356 m`) stalled at `0.386–0.474 m` (`RC[2]=1456–1474`, `-0.8..-3.0 cm/s`) because `Kp=5.5` / `max_descent_correction=-60` was too weak and the single-threshold `±4 cm` arrival band chattered `1500 <-> 1460` at the `0.396 m` edge.
  - **Yaw Observation:** `RC[3]` was strictly `1500`, and `nav[5..6]` (`getHeadingHoldTarget()`) stayed `349°–350°` for the first 11 s, then rotated `-154°` CCW (`345° -> 191°`) during the `t=14–22 s` descent oscillation pulses.
- **Adjustments Made:**
  - Raised `throttle_pid` to `Kp=14.0, Kd=3.5` (`0.25 s` lead time) and vertical clamps to `+140 / -120 PWM` (`[1380, 1640]`) in [`flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py), and replaced the single `±4 cm` band with `±2.5 cm` enter / `±4.5 cm` exit hysteresis (cleared on `desired_alt_norm` change).
  - Extended `MSP_ATTITUDE` parsing in [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) to include IMU yaw (`kinematics[:3]`) in `FC_DBG`.
- **Validation Status:** Local unit tests passed (`44/44 OK`); awaiting on-device Raspberry Pi Stage 1A re-test (`a` -> `x` -> `w`/`s` -> `d`) and prop/tether check.

### Entry 25 — Live 4S Battery Telemetry (`MSP_ANALOG` → ZMQ 5557) & Dashboard Low/Critical Voltage Warnings (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-fc/fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py) & [`services/drone-fc/fc_mock.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_mock.py) (`read_battery()` querying `MSP_ANALOG`)
  - [`services/drone-fc/fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) (1 Hz battery polling, non-blocking ZMQ PUB `tcp://127.0.0.1:5557` with `CONFLATE=1`, `vbat` appended to `FC_DBG`)
  - [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py) (`evaluate_battery_status()`, ZMQ SUB `5557`, `Battery:` row in `Statuses`, border alerts, and `System Status` `LOW`/`CRITICAL` warnings)
  - [`tests/test_fc_baro_msp.py`](file:///home/rodion/projects/drone-control-center/tests/test_fc_baro_msp.py) & [`tests/test_dashboard_controls.py`](file:///home/rodion/projects/drone-control-center/tests/test_dashboard_controls.py)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Flight & Bench Evidence (`2026-12-26 17:51:19–17:51:36`):**
  - `liftoff_thr` climbed to `1587 PWM` (up from `1550` fresh / `1565` prior flight), and sustained max-climb `RC[2]=1600–1640 PWM` ended in a sudden Rear-Left thrust collapse (`0.408 -> 0.064 m`, `att=[-8.1, -4.4, 190.0]`, `-166°` CCW spin) with `0`-byte `sensor.log` and `h=7`. Unloaded motor test in iNAV Configurator passed smoothly, pointing to 4S LiPo voltage sag under load (or prop slip).
- **Adjustments Made:**
  - Added 1 Hz `MSP_ANALOG` battery polling in `drone-fc` broadcast over non-blocking ZMQ `tcp://127.0.0.1:5557` and logged in `FC_DBG`.
  - Added live 4S battery readout (`V` + `V/cell`) and warnings (`LOW < 14.80 V / 3.70 V/c`, `CRITICAL < 14.00 V / 3.50 V/c`, `HIGH > 17.20 V`) to `dashboard.py`.
- **Validation Status:** Local unit tests passed (`46/46 OK`); awaiting on-device Raspberry Pi verification of battery readout and Stage 1A re-test on a charged pack.

### Entry 26 — Stage 1A Vertical Z-Loop Damping Polish (`Kp=9.0, Kd=2.7`, `±100 PWM`) (2026-12-26)
- **Files / Config Modified:**
  - [`services/drone-inference/flight_controller.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/flight_controller.py) (`throttle_pid` `Kp=9.0, Kd=2.7`, `max_climb_correction=100.0`, `max_descent_correction=-100.0`)
  - [`tests/test_inference_altitude.py`](file:///home/rodion/projects/drone-control-center/tests/test_inference_altitude.py) (updated lead-braking & bounds assertions/comments)
  - [`DESIGN.md`](file:///home/rodion/projects/drone-control-center/DESIGN.md) & [`docs/shift_pid_testing_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/shift_pid_testing_handoff.md)
- **Stage 1A Flight Telemetry (`2026-12-26 18:10:15–18:10:47`, `31.7 s` airborne, `941` frames — [`logs/inference.log`](file:///home/rodion/projects/drone-control-center/logs/inference.log), [`logs/fc.log`](file:///home/rodion/projects/drone-control-center/logs/fc.log), [`logs/sensor.log`](file:///home/rodion/projects/drone-control-center/logs/sensor.log)):**
  - **Tracking, Yaw & Sensor Wins:** `w`/`s` shifts tracked cleanly across `0.30 -> 0.54 -> 0.24 m` (locking `+0.30 m` at `0.307–0.318 m` with `97%` `RC[2]=1500`); IMU yaw (`att[2]`) held `70°–88°`; `h=7` on 100% of frames; `logs/sensor.log` = **0 bytes**; `sens=179`, `mode=21513`.
  - **Findings:** (1) `Kp=14.0, Kd=3.5` (`+140/-120 PWM`) caused a `~2.4 s` initial vertical bounce (`0.25–0.50 m`) over `t=0–10 s` before settling; (2) live `vbat` revealed `16.30 -> 12.30 V` sag under `~22 A` hover draw on the Tattu 650 mAh 95C 4S pack; (3) `SURFACE` mode held a `~0.26–0.28 m` floor when commanded below `+0.15 m`.
- **Adjustments Made:**
  - Polishes `throttle_pid` to `Kp=9.0, Kd=2.7` (`0.30 s` lead time) and clamps to `±100 PWM` (`[1400, 1600]`) while keeping the `±2.5 / ±4.5 cm` arrival hysteresis.
- **Validation Status:** Local unit tests passed (`46/46 OK`); awaiting on-device Raspberry Pi Stage 1A verification flight (`0.30–0.55 m` `w`/`s` steps on charged pack).

---

## 7. Deferred Backlog & Next Major Stages

### Deferred Follow-Ups (Post-Gate 4 Polish)

- [ ] **Active 3D Shift Testing (`Z` and `X/Y`):**
  - Test live `w` (`+5 cm`) / `s` (`-5 cm`) altitude shifts via [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py) during `NAV ALTHOLD + NAV POSHOLD` hover.
  - Test non-zero `X` / `Y` shift & velocity commands in `FlightController`.
  - *Prerequisite in iNAV CLI (`control_profile 1`):* Run `set ez_enabled = OFF`, `set rc_expo = 0`, `save` so `rc_expo = 80` does not dampen small Roll/Pitch stick deflections.
- [ ] **Disarmed Runtime BARO `HARDWARE_FAILURE` Watchdog ([`fc.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc.py) & [`fc_real.py`](file:///home/rodion/projects/drone-control-center/services/drone-fc/fc_real.py)):**
  - Periodically inspect `activeSensors` (`sens = 32945`) while disarmed (`aux1 <= 1500`) and automatically trigger single-shot `MSP_REBOOT` + MSPv2 re-probe recovery if the FC reboots or saves CLI changes while `drone-fc` is already running (avoiding manual `sudo systemctl restart drone-fc`).

### Next Major Stages

1. **Checkpoint & Merge (`inav-migration` -> `main`):** Merge the hardware-verified iNAV 9.1.0 stationary hover baseline ([`docs/inav_9.1.0_diff_all.txt`](file:///home/rodion/projects/drone-control-center/docs/inav_9.1.0_diff_all.txt)) into `main` so autonomy development starts from a verified checkpoint.
2. **Stage 1 — Active 3D Velocity & Shift Maneuvering:** Validate clean setpoint tracking, deceleration, and symmetric 4-direction braking across `Z` (`w`/`s`) and `X/Y` shifts under `CRUISE` mode before handing stick authority to a learned policy.
3. **Stage 2 — Neural Network / TFLite Policy Integration ([`docs/inav_migration_handoff.md`](file:///home/rodion/projects/drone-control-center/docs/inav_migration_handoff.md) Phase 4 & `rl-ai` Sim-to-Real Sync):**
   - Align `rl-ai` training observation/action spaces with the iNAV velocity-control interface — choosing between **Mode A** (high-level 3D shift outputs routed through `FlightController`) and **Mode B** (direct bounded velocity outputs `[vx, vy, vz, yaw_rate]` around `1500 PWM` sent directly to iNAV `NAV ALTHOLD + NAV POSHOLD`).
   - Integrate `tflite_runtime.interpreter.Interpreter` ([`models/master-model.tflite`](file:///home/rodion/projects/drone-control-center/models/master-model.tflite)) in [`inference.py`](file:///home/rodion/projects/drone-control-center/services/drone-inference/inference.py) with one-time startup tensor allocation (within the 512 MB RAM budget), indoor safety clamps, and a dashboard switch between stationary hover and neural policy control.
4. **Stage 3 — Operational Hardening & Free-Flight Safety:**
   - Controlled auto-landing descent ramp (instead of disarming mid-air from `0.40 m`), live battery voltage telemetry (`MSP_ANALOG`) + low-battery auto-land warning/trigger in [`dashboard.py`](file:///home/rodion/projects/drone-control-center/dashboard.py), and the deferred disarmed BARO watchdog.
