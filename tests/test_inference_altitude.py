import unittest
import numpy as np
import sys
import os

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../services/drone-inference')))

from flight_controller import FlightController
from inference import handle_armed, handle_disarmed, handle_ai, MAX_ALTITUDE, MAX_XY_SHIFT


class TestInferenceAltitude(unittest.TestCase):
    def setUp(self):
        self.fc = FlightController()

    def test_mode_aux_channels_for_inav(self):
        obs = np.zeros(9, dtype=np.float64)
        self.assertEqual(handle_disarmed(obs, self.fc), [1500, 1500, 900, 1500, 1000, 1000])
        self.assertEqual(handle_armed(obs, self.fc), [1500, 1500, 900, 1500, 1800, 1000])

    def test_vertical_shift_relative_to_reference_math(self):
        # Starting on ground (ref_alt = 0.0m), desired_shift_z = +0.4 / 3.0
        obs_ground = np.array([0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        shift_z = 0.4 / MAX_ALTITUDE
        rc_stage1 = handle_ai(obs_ground, self.fc, dt=0.033, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertAlmostEqual(self.fc.ref_alt_norm, 0.0, places=5)
        self.assertEqual(rc_stage1[4], 1800)
        self.assertEqual(rc_stage1[5], 1000)

        # Once lifted past 0.06m threshold, Stage 2 engages NAV modes relative to ground ref_alt_norm
        obs_lifted = np.array([0.09, 1.5, 0.0, 0.0, 0.0, 0.0, 101.0, 0.0, 0.0], dtype=np.float64)
        rc_climb = handle_ai(obs_lifted, self.fc, dt=0.3, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_climb[5], 1800)
        self.assertAlmostEqual(self.fc.ref_alt_norm + shift_z, 0.4 / MAX_ALTITUDE, places=5)
        self.assertGreater(rc_climb[2], int(self.fc.hover_throttle + self.fc.inav_thr_deadband))

        # Starting mid-air (ref_alt = 1.2m), negative desired_shift_z = -0.3 / 3.0 (-0.1) -> target 0.9m
        self.fc.reset()
        obs_midair = np.array([1.2, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        neg_shift_z = -0.3 / MAX_ALTITUDE
        for _ in range(10):
            rc = handle_ai(obs_midair, self.fc, dt=0.033, desired_shift_z=neg_shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertAlmostEqual(self.fc.ref_alt_norm, 1.2 / MAX_ALTITUDE, places=5)
        self.assertAlmostEqual(self.fc.throttle_pid.setpoint, 0.9 / MAX_ALTITUDE, places=4)
        self.assertLess(rc[2], int(self.fc.hover_throttle - self.fc.inav_thr_deadband))

    def test_handle_ai_steady_state_at_setpoint(self):
        # Simulate 9-float sensor obs at 0.4m within arrival tolerance -> 1500 PWM hold across all axes
        obs = np.array([0.4, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 3.0, -2.0], dtype=np.float64)

        handle_ai(obs, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        rc = handle_ai(obs, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)

        self.assertEqual(len(rc), 6)
        roll, pitch, throttle, yaw, aux1, aux2 = rc
        self.assertEqual(roll, 1500)
        self.assertEqual(pitch, 1500)
        self.assertEqual(throttle, 1500)
        self.assertEqual(yaw, 1500)
        self.assertEqual(aux1, 1800)
        self.assertEqual(aux2, 1800)

        # Still within arrival tolerances (<= 2.5cm enter Z and <= 3cm X/Y) -> holds at 1500 PWM
        obs_near = np.array([0.42, 1.5, 0.02, -0.02, 0.0, 0.0, 101.0, 0.0, 0.0], dtype=np.float64)
        rc_near = handle_ai(obs_near, self.fc, dt=0.5, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_near[:4], [1500, 1500, 1500, 1500])

    def test_arrival_guard_brakes_fast_approach_and_holds_settled_hover(self):
        # Simulate airborne climb approaching 0.40m setpoint from 0.0m ground ref
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        self.fc.airborne = True
        shift_z = 0.4 / MAX_ALTITUDE

        for idx, alt_m in enumerate([0.30, 0.34, 0.38]):
            obs = np.array([alt_m, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0 + idx, 0.0, 0.0], dtype=np.float64)
            rc_fast = handle_ai(obs, self.fc, dt=0.08, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)

        # Still below target (0.38m vs 0.40m) while climbing fast -> anti-reversal clamp holds 1500 PWM
        # (active 0 m/s iNAV braking instead of premature active descent)
        self.assertEqual(rc_fast[2], 1500)

        # Overshoot above target (0.46m vs 0.40m) triggers active descent (< 1500 - deadband)
        obs_over = np.array([0.46, 1.5, 0.0, 0.0, 0.0, 0.0, 103.0, 0.0, 0.0], dtype=np.float64)
        rc_over = handle_ai(obs_over, self.fc, dt=0.08, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertLess(rc_over[2], 1500 - int(self.fc.inav_thr_deadband))

        # Once vertical velocity settles at 0.38m, arrival guard holds steady 1500 PWM
        obs_hold = np.array([0.38, 1.5, 0.0, 0.0, 0.0, 0.0, 104.0, 0.0, 0.0], dtype=np.float64)
        for _ in range(30):
            rc_settled = handle_ai(obs_hold, self.fc, dt=0.08, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_settled[2], 1500)

    def test_vertical_lead_braking_prevents_overshoot_before_setpoint(self):
        # Simulate ~0.35 m/s climb toward 0.40m target -> 0.25s lead time (Kd/Kp=3.5/14.0) brakes at 1500 PWM by 0.34m
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        self.fc.airborne = True
        shift_z = 0.4 / MAX_ALTITUDE

        for idx, alt_m in enumerate([0.15, 0.22, 0.29, 0.34]):
            obs = np.array([alt_m, 1.5, 0.0, 0.0, 0.0, 0.0, 200.0 + idx, 0.0, 0.0], dtype=np.float64)
            rc_climb = handle_ai(obs, self.fc, dt=0.20, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_climb[2], 1500)

        # Modest +6cm overshoot (0.46m vs 0.40m at 0 m/s) commands descent in [1380, 1480]
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        self.fc.airborne = True
        obs_over = np.array([0.46, 1.5, 0.0, 0.0, 0.0, 0.0, 205.0, 0.0, 0.0], dtype=np.float64)
        handle_ai(obs_over, self.fc, dt=0.10, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        rc_over = handle_ai(obs_over, self.fc, dt=0.10, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertGreaterEqual(rc_over[2], 1380)
        self.assertLessEqual(rc_over[2], 1480)

    def test_handle_ai_below_and_above_setpoint_deadband_offset(self):
        # At 0.2m, command +0.6m climb -> outside alt_hold_deadband (20) above 1500
        obs = np.array([0.2, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        self.fc.reset()
        shift_z = 0.6 / MAX_ALTITUDE
        rc_up = handle_ai(obs, self.fc, dt=0.033, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertGreater(rc_up[2], 1500 + int(self.fc.inav_thr_deadband))

        # At 1.0m, command -0.6m descent -> outside alt_hold_deadband (20) below 1500
        obs_high = np.array([1.0, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        self.fc.reset()
        rc_down = handle_ai(obs_high, self.fc, dt=0.033, desired_shift_z=-shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertLess(rc_down[2], 1500 - int(self.fc.inav_thr_deadband))

    def test_climb_and_descent_velocity_bounds(self):
        # Extreme climb command clamps to 1500 + 140 = 1640
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        high_action = np.array([2.5 / MAX_ALTITUDE, 0.0, 0.0, 0.0], dtype=np.float32)
        rc = self.fc.compute_rc_commands(high_action, current_state=0.05 / MAX_ALTITUDE, dt=0.033)
        self.assertEqual(rc[0], self.fc.hover_throttle + self.fc.max_climb_correction)
        self.assertLessEqual(rc[0], self.fc.max_throttle)

        # Extreme descent command clamps to 1500 - 120 = 1380
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        low_action = np.array([0.1 / MAX_ALTITUDE, 0.0, 0.0, 0.0], dtype=np.float32)
        rc_desc = self.fc.compute_rc_commands(low_action, current_state=2.0 / MAX_ALTITUDE, dt=0.033)
        self.assertEqual(rc_desc[0], self.fc.hover_throttle + self.fc.max_descent_correction)
        self.assertGreaterEqual(rc_desc[0], self.fc.min_throttle)

    def test_roll_and_pitch_velocity_control_and_bounds(self):
        # Latch reference at origin while airborne at 0.4m
        self.fc.reset()
        obs_origin = np.array([0.4, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        handle_ai(obs_origin, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)

        # Stationary hover (desired_shift_x/y == 0) holds 1500 PWM even if un-gyro-compensated obs_drifted shifts
        obs_drifted = np.array([0.4, 1.5, 0.3, -0.3, 0.0, 0.0, 101.0, 0.0, 0.0], dtype=np.float64)
        handle_ai(obs_drifted, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        rc_stationary = handle_ai(obs_drifted, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_stationary[0], 1500)
        self.assertEqual(rc_stationary[1], 1500)
        self.assertEqual(rc_stationary[3], 1500)

        # Non-zero horizontal shift commands (-0.3m X, +0.3m Y from origin) clear pos_hold_deadband (10)
        self.fc.reset()
        handle_ai(obs_origin, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=-0.3, desired_shift_y=0.3)
        rc = handle_ai(obs_origin, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=-0.3, desired_shift_y=0.3)
        roll, pitch, throttle, yaw, _, _ = rc
        self.assertLess(roll, 1500 - int(self.fc.inav_rp_deadband))
        self.assertGreater(pitch, 1500 + int(self.fc.inav_rp_deadband))
        self.assertEqual(yaw, 1500)

        # Extreme desired shift clamps Roll/Pitch to 1500 ± 150 ([1350, 1650])
        rc_extreme = handle_ai(obs_origin, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=1.0, desired_shift_y=-1.0)
        self.assertEqual(rc_extreme[0], 1500 + int(self.fc.max_rp_correction))
        self.assertEqual(rc_extreme[1], 1500 - int(self.fc.max_rp_correction))
        self.assertEqual(self.fc.max_rp_correction, 150.0)

    def test_stationary_xy_reanchors_reference_against_optical_flow_drift(self):
        # Hover stationary while un-gyro-compensated optical flow drifts to (-0.13m, +0.07m)
        self.fc.reset()
        self.fc.airborne = True
        obs_start = np.array([0.4, 1.5, 0.0, 0.0, 0.0, 0.0, 500.0, 0.0, 0.0], dtype=np.float64)
        handle_ai(obs_start, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)

        # Simulate gradual drift over hover, then settled at (-0.13m, +0.07m)
        obs_drifted = np.array([0.4, 1.5, -0.13, 0.07, 0.0, 0.0, 501.0, 0.0, 0.0], dtype=np.float64)
        for _ in range(30):
            rc_stat = handle_ai(obs_drifted, self.fc, dt=0.1, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_stat[0], 1500)
        self.assertEqual(rc_stat[1], 1500)
        self.assertAlmostEqual(self.fc.ref_shift_x_norm, -0.13, places=5)
        self.assertAlmostEqual(self.fc.ref_shift_y_norm, 0.07, places=5)

        # Now command a -0.05m Left shift from the drifted position: must command leftward (< 1490), not rightward
        rc_left = handle_ai(obs_drifted, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=-0.05, desired_shift_y=0.0)
        self.assertLess(rc_left[0], 1500 - int(self.fc.inav_rp_deadband))
        self.assertEqual(rc_left[1], 1500)

        # Pressing Hold XY (0.0) immediately restores 1500 PWM on Roll
        rc_hold = handle_ai(obs_drifted, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_hold[0], 1500)
        self.assertEqual(rc_hold[1], 1500)

    def test_xy_anti_reversal_holds_1500_on_fast_approach(self):
        # Fast approach toward +0.15m X and Y targets -> derivative braking opposes err -> hold 1500 PWM
        self.fc.reset()
        self.fc.airborne = True
        self.fc.ref_alt_norm = 0.0
        self.fc.ref_shift_x_norm = 0.0
        self.fc.ref_shift_y_norm = 0.0

        for idx, pos in enumerate([0.00, 0.05, 0.10]):
            obs = np.array([0.4, 1.5, pos, pos, 0.0, 0.0, 600.0 + idx, 0.0, 0.0], dtype=np.float64)
            rc_approach = handle_ai(obs, self.fc, dt=0.05, desired_shift_z=0.0, desired_shift_x=0.15, desired_shift_y=0.15)
        self.assertEqual(rc_approach[0], 1500)
        self.assertEqual(rc_approach[1], 1500)

        # Overshooting beyond xy_arrival_tol_norm (0.20m vs 0.15m) commands active return (< 1490)
        obs_over = np.array([0.4, 1.5, 0.20, 0.20, 0.0, 0.0, 603.0, 0.0, 0.0], dtype=np.float64)
        rc_over = handle_ai(obs_over, self.fc, dt=0.05, desired_shift_z=0.0, desired_shift_x=0.15, desired_shift_y=0.15)
        self.assertLess(rc_over[0], 1500 - int(self.fc.inav_rp_deadband))
        self.assertLess(rc_over[1], 1500 - int(self.fc.inav_rp_deadband))

    def test_level_liftoff_guard_below_ground_threshold(self):
        # When altitude is below 0.050m, Roll/Pitch/Yaw stay strictly at 1500 PWM even with non-zero shift
        self.fc.reset()
        obs_ground = np.array([0.005, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        rc = handle_ai(obs_ground, self.fc, dt=0.033, desired_shift_z=0.2, desired_shift_x=0.5, desired_shift_y=-0.5)
        self.assertEqual(rc[0], 1500)
        self.assertEqual(rc[1], 1500)
        self.assertEqual(rc[3], 1500)

    def test_two_stage_soft_takeoff_and_handoff(self):
        # Non-positive desired_shift_z on ground keeps safe armed idle without ramping
        self.fc.reset()
        obs_ground = np.array([0.02, 1.5, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0], dtype=np.float64)
        rc_idle = handle_ai(obs_ground, self.fc, dt=0.05, desired_shift_z=0.0)
        self.assertEqual(rc_idle, [1500, 1500, 900, 1500, 1800, 1000])
        self.assertFalse(self.fc.airborne)

        # Stage 1: Ramps from 1380 at 220 PWM/s, seeds derivative tracker, keeps AUX2=1000 and Roll/Pitch/Yaw=1500
        rc_step1 = handle_ai(obs_ground, self.fc, dt=0.05, desired_shift_z=0.2, desired_shift_x=0.5, desired_shift_y=-0.5)
        self.assertEqual(rc_step1, [1500, 1500, 1391, 1500, 1800, 1000])
        self.assertFalse(self.fc.airborne)
        self.assertIsNotNone(self.fc.throttle_pid.last_measurement)

        # Continue ramping for 4.0s -> caps cleanly at takeoff_max_throttle (1660 PWM)
        for _ in range(80):
            rc_cap = handle_ai(obs_ground, self.fc, dt=0.05, desired_shift_z=0.2)
        self.assertEqual(rc_cap, [1500, 1500, 1660, 1500, 1800, 1000])

        # Stage 2 handoff: crossing 0.06m latches airborne=True, records liftoff_throttle, sets AUX2=1800
        obs_air = np.array([0.065, 1.5, 0.0, 0.0, 0.0, 0.0, 101.0, 0.0, 0.0], dtype=np.float64)
        rc_handoff = handle_ai(obs_air, self.fc, dt=0.033, desired_shift_z=0.2)
        self.assertTrue(self.fc.airborne)
        self.assertEqual(self.fc.liftoff_throttle, 1660.0)
        self.assertEqual(rc_handoff[4], 1800)
        self.assertEqual(rc_handoff[5], 1800)

        # Brief dip below 0.06m while airborne keeps AUX2=1800 until handle_armed/handle_disarmed reset
        obs_dip = np.array([0.04, 1.5, 0.0, 0.0, 0.0, 0.0, 102.0, 0.0, 0.0], dtype=np.float64)
        rc_dip = handle_ai(obs_dip, self.fc, dt=0.033, desired_shift_z=0.2)
        self.assertTrue(self.fc.airborne)
        self.assertEqual(rc_dip[5], 1800)

        # Armed/disarmed resets airborne flag and ramp throttle
        self.assertEqual(handle_armed(obs_ground, self.fc), [1500, 1500, 900, 1500, 1800, 1000])
        self.assertFalse(self.fc.airborne)
        self.assertEqual(self.fc.takeoff_throttle, 1380.0)
        self.assertIsNone(self.fc.liftoff_throttle)

    def test_arrival_band_holds_1500_even_on_fast_millimeter_overshoot(self):
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        self.fc.airborne = True
        shift_z = 0.4 / MAX_ALTITUDE

        for idx, alt_m in enumerate([0.30, 0.36, 0.41]):
            obs = np.array([alt_m, 1.5, 0.0, 0.0, 0.0, 0.0, 300.0 + idx, 0.0, 0.0], dtype=np.float64)
            rc_fast_over = handle_ai(obs, self.fc, dt=0.08, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)

        # +1cm overshoot while moving fast stays inside +-2.5cm enter band -> holds 1500 PWM
        self.assertEqual(rc_fast_over[2], 1500)

        # +6cm overshoot (0.46m vs 0.40m) exits +-4.5cm band -> active descent command
        obs_over = np.array([0.46, 1.5, 0.0, 0.0, 0.0, 0.0, 303.0, 0.0, 0.0], dtype=np.float64)
        rc_over = handle_ai(obs_over, self.fc, dt=0.08, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertLess(rc_over[2], 1480)

    def test_vertical_arrival_hysteresis_and_setpoint_change_reset(self):
        self.fc.reset()
        self.fc.ref_alt_norm = 0.0
        self.fc.airborne = True
        shift_z = 0.40 / MAX_ALTITUDE

        # Start settled at 0.46m, then descend toward 0.40m: at 0.435m (3.5cm error > 2.5cm enter) still commands descent
        obs_high = np.array([0.46, 1.5, 0.0, 0.0, 0.0, 0.0, 700.0, 0.0, 0.0], dtype=np.float64)
        handle_ai(obs_high, self.fc, dt=0.10, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        obs_mid = np.array([0.435, 1.5, 0.0, 0.0, 0.0, 0.0, 701.0, 0.0, 0.0], dtype=np.float64)
        rc_mid = handle_ai(obs_mid, self.fc, dt=0.50, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertLess(rc_mid[2], 1480)

        # Crossing into +-2.5cm (0.42m) latches 1500 PWM hold
        obs_in = np.array([0.42, 1.5, 0.0, 0.0, 0.0, 0.0, 702.0, 0.0, 0.0], dtype=np.float64)
        rc_in = handle_ai(obs_in, self.fc, dt=0.50, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_in[2], 1500)

        # Hover breath back to 0.435m (3.5cm <= 4.5cm exit band) stays calmly locked at 1500 PWM
        obs_breath = np.array([0.435, 1.5, 0.0, 0.0, 0.0, 0.0, 703.0, 0.0, 0.0], dtype=np.float64)
        rc_breath = handle_ai(obs_breath, self.fc, dt=0.50, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_breath[2], 1500)

        # Drifting past +-4.5cm (0.45m) exits hold and commands descent
        obs_exit = np.array([0.45, 1.5, 0.0, 0.0, 0.0, 0.0, 704.0, 0.0, 0.0], dtype=np.float64)
        rc_exit = handle_ai(obs_exit, self.fc, dt=0.50, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertLess(rc_exit[2], 1480)

        # Re-enter hold at 0.40m, then step desired_shift_z down by -5cm -> immediately clears hold and commands descent
        obs_at = np.array([0.40, 1.5, 0.0, 0.0, 0.0, 0.0, 705.0, 0.0, 0.0], dtype=np.float64)
        rc_locked = handle_ai(obs_at, self.fc, dt=0.50, desired_shift_z=shift_z, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_locked[2], 1500)
        rc_step_down = handle_ai(
            obs_at,
            self.fc,
            dt=0.50,
            desired_shift_z=shift_z - (0.05 / MAX_ALTITUDE),
            desired_shift_x=0.0,
            desired_shift_y=0.0,
        )
        self.assertLess(rc_step_down[2], 1480)

    def test_stationary_hover_holds_neutral_pitch_near_front_wall(self):
        # Stationary hover (desired_shift_x/y == 0) holds Roll/Pitch at 1500 PWM even near a front wall,
        # delegating all 4-direction position hold symmetrically to iNAV NAV POSHOLD.
        self.fc.reset()
        self.fc.airborne = True
        obs_near = np.array([0.4, 0.11, 0.0, 0.0, 0.0, 0.0, 401.0, 0.0, 0.0], dtype=np.float64)
        rc_stat = handle_ai(obs_near, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_stat[0], 1500)
        self.assertEqual(rc_stat[1], 1500)

        # Non-zero forward shift still commands normal forward pitch without a front-wall override
        handle_ai(obs_near, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.5)
        rc_fwd = handle_ai(obs_near, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.5)
        self.assertGreater(rc_fwd[1], 1500 + int(self.fc.inav_rp_deadband))

        # Invalid/uninitialized front ToF (0.0m <= 0.01m) -> guard inactive
        obs_invalid = np.array([0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 402.0, 0.0, 0.0], dtype=np.float64)
        rc_invalid = handle_ai(obs_invalid, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_invalid[1], 1500)

        # Below airborne XY threshold (0.02m < 0.050m) even with close wall -> level-liftoff guard keeps 1500 PWM
        obs_ground = np.array([0.02, 0.10, 0.0, 0.0, 0.0, 0.0, 403.0, 0.0, 0.0], dtype=np.float64)
        rc_ground = handle_ai(obs_ground, self.fc, dt=0.033, desired_shift_z=0.0, desired_shift_x=0.0, desired_shift_y=0.0)
        self.assertEqual(rc_ground[1], 1500)


if __name__ == "__main__":
    unittest.main()
