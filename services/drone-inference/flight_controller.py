import numpy as np
from pid_controller import PIDController


class FlightController:
    """
    High-level shift-to-velocity RC mapper for iNAV (NAV ALTHOLD + NAV POSHOLD).
    In iNAV navigation modes:
      - 1500 PWM on Roll, Pitch, Throttle, Yaw commands 0.0 m/s (Active 3D Position & Altitude Hold).
      - Deflections outside iNAV's deadband command proportional target velocities (cm/s).
    """

    def __init__(self):
        # Outer-loop PD velocity gains around iNAV NAV ALTHOLD / NAV POSHOLD
        self.throttle_pid = PIDController(Kp=14.0, Ki=0.0, Kd=3.5, integral_limit=0.2, integral_min=-0.2, d_alpha=0.4)
        self.roll_pid = PIDController(Kp=4.0, Ki=0.0, Kd=0.8, integral_limit=0.2, integral_min=-0.2, d_alpha=0.4)
        self.pitch_pid = PIDController(Kp=4.0, Ki=0.0, Kd=0.8, integral_limit=0.2, integral_min=-0.2, d_alpha=0.4)
        self.yaw_pid = PIDController(Kp=0.5, Ki=0.0, Kd=0.1, integral_limit=0.2, integral_min=-0.2)

        # In iNAV NAV ALTHOLD, 1500 PWM is zero vertical velocity (hold altitude)
        self.hover_throttle = 1500.0
        self.min_throttle = 1350.0
        self.max_throttle = 1700.0
        self.max_climb_correction = 140.0
        self.max_descent_correction = -120.0

        # iNAV deadbands (matching CLI: alt_hold_deadband = 20, pos_hold_deadband = 10)
        self.inav_thr_deadband = 20.0
        self.inav_rp_deadband = 10.0

        # Arrival tolerances (normalized): 2.5cm enter / 4.5cm exit vertical hysteresis, 9cm/s vertical settle, 3cm horizontal (0.03/1.0)
        self.alt_arrival_tol_norm = 0.025 / 3.0
        self.alt_hold_exit_tol_norm = 0.045 / 3.0
        self.alt_settle_vel_norm = 0.09 / 3.0
        self.xy_arrival_tol_norm = 0.030

        # Max velocity stick deflection on Roll/Pitch (±150 PWM beyond 1500)
        self.max_rp_correction = 150.0
        self.max_yaw_correction = 50.0
        self.xy_airborne_threshold_norm = 0.050 / 3.0

        # 2-stage soft takeoff (ANGLE ramp below 0.06m before engaging NAV ALTHOLD/SURFACE)
        self.takeoff_alt_threshold_m = 0.06
        self.takeoff_start_throttle = 1380.0
        self.takeoff_max_throttle = 1660.0
        self.takeoff_ramp_rate = 220.0  # PWM per second

        self.ref_alt_norm = None
        self.ref_shift_x_norm = None
        self.ref_shift_y_norm = None
        self.airborne = False
        self.takeoff_throttle = self.takeoff_start_throttle
        self.liftoff_throttle = None
        self._alt_holding = False
        self._last_desired_alt_norm = None
        self.reset()

    def reset(self):
        self.throttle_pid.reset()
        self.roll_pid.reset()
        self.pitch_pid.reset()
        self.yaw_pid.reset()
        self.ref_alt_norm = None
        self.ref_shift_x_norm = None
        self.ref_shift_y_norm = None
        self.airborne = False
        self.takeoff_throttle = self.takeoff_start_throttle
        self.liftoff_throttle = None
        self._alt_holding = False
        self._last_desired_alt_norm = None

    @staticmethod
    def _apply_deadband_offset(
        correction: float,
        deadband: float,
        max_mag: float,
        min_threshold: float = 3.0,
    ) -> float:
        """Maps a non-zero correction outside iNAV's RC deadband so gentle commands are not ignored."""
        if abs(correction) < min_threshold:
            return 0.0
        sign = 1.0 if correction > 0.0 else -1.0
        scaled = deadband + abs(correction)
        return float(sign * min(scaled, max_mag))

    def compute_rc_commands(
        self,
        high_level_action: np.ndarray,
        current_state: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        if np.ndim(current_state) == 0:
            current_alt_norm = float(current_state)
            current_shift_x_norm = 0.0
            current_shift_y_norm = 0.0
            current_yaw_norm = 0.0
        else:
            current_alt_norm = float(current_state[0])
            current_shift_x_norm = float(current_state[1]) if len(current_state) > 1 else 0.0
            current_shift_y_norm = float(current_state[2]) if len(current_state) > 2 else 0.0
            current_yaw_norm = float(current_state[3]) if len(current_state) > 3 else 0.0

        desired_shift_z = float(np.clip(high_level_action[0], -1.0, 1.0))
        desired_shift_x = float(np.clip(high_level_action[1], -1.0, 1.0))
        desired_shift_y = float(np.clip(high_level_action[2], -1.0, 1.0))
        desired_yaw_norm = float(np.clip(high_level_action[3], -1.0, 1.0))

        is_xy_airborne = current_alt_norm >= self.xy_airborne_threshold_norm

        if self.ref_alt_norm is None:
            self.ref_alt_norm = current_alt_norm

        if not is_xy_airborne:
            self.ref_shift_x_norm = 0.0
            self.ref_shift_y_norm = 0.0
        else:
            if self.ref_shift_x_norm is None or abs(desired_shift_x) <= 1e-6:
                self.ref_shift_x_norm = current_shift_x_norm
            if self.ref_shift_y_norm is None or abs(desired_shift_y) <= 1e-6:
                self.ref_shift_y_norm = current_shift_y_norm

        desired_alt_norm = float(np.clip(self.ref_alt_norm + desired_shift_z, 0.0, 1.0))
        desired_x_norm = float(np.clip(self.ref_shift_x_norm + desired_shift_x, -1.0, 1.0))
        desired_y_norm = float(np.clip(self.ref_shift_y_norm + desired_shift_y, -1.0, 1.0))

        self.throttle_pid.setpoint = desired_alt_norm
        self.roll_pid.setpoint = desired_x_norm
        self.pitch_pid.setpoint = desired_y_norm
        self.yaw_pid.setpoint = desired_yaw_norm

        # 1. Vertical Velocity Command (Throttle around 1500 PWM)
        if self._last_desired_alt_norm is None or abs(desired_alt_norm - self._last_desired_alt_norm) > (0.005 / 3.0):
            self._alt_holding = False
            self._last_desired_alt_norm = desired_alt_norm

        alt_error = desired_alt_norm - current_alt_norm
        thr_out = self.throttle_pid.compute(current_alt_norm, dt, enable_integral=False)
        if self._alt_holding:
            if abs(alt_error) > self.alt_hold_exit_tol_norm:
                self._alt_holding = False
        elif abs(alt_error) <= self.alt_arrival_tol_norm:
            self._alt_holding = True

        if self._alt_holding:
            thr_corr = 0.0
        elif (alt_error > 0.0 and thr_out < 0.0) or (alt_error < 0.0 and thr_out > 0.0):
            # In iNAV NAV ALTHOLD (MID_STICK), 1500 PWM is already active 0 m/s braking;
            # avoid jumping across the deadband into opposite-direction velocity while still short of target.
            thr_corr = 0.0
        else:
            raw_thr_corr = float(np.clip(100.0 * thr_out, self.max_descent_correction, self.max_climb_correction))
            max_mag = self.max_climb_correction if raw_thr_corr >= 0.0 else abs(self.max_descent_correction)
            thr_corr = self._apply_deadband_offset(raw_thr_corr, self.inav_thr_deadband, max_mag)
        rc_throttle = self.hover_throttle + thr_corr

        # 2. Horizontal Velocity Commands (Roll/Pitch around 1500 PWM)
        roll_out = self.roll_pid.compute(current_shift_x_norm, dt, enable_integral=False)
        pitch_out = self.pitch_pid.compute(current_shift_y_norm, dt, enable_integral=False)
        yaw_out = self.yaw_pid.compute(current_yaw_norm, dt, enable_integral=False)

        if is_xy_airborne:
            err_x = desired_x_norm - current_shift_x_norm
            err_y = desired_y_norm - current_shift_y_norm
            # Hold 1500 PWM during stationary hover (desired_shift == 0) so un-gyro-compensated
            # optical flow integration in sensor_real does not fight iNAV's NAV POSHOLD loop.
            # Also apply anti-reversal braking when derivative lead opposes err so we don't kick across deadband.
            if abs(desired_shift_x) <= 1e-6 or abs(err_x) <= self.xy_arrival_tol_norm:
                roll_corr = 0.0
            elif (err_x > 0.0 and roll_out < 0.0) or (err_x < 0.0 and roll_out > 0.0):
                roll_corr = 0.0
            else:
                roll_corr = self._apply_deadband_offset(100.0 * roll_out, self.inav_rp_deadband, self.max_rp_correction)

            if abs(desired_shift_y) <= 1e-6 or abs(err_y) <= self.xy_arrival_tol_norm:
                pitch_corr = 0.0
            elif (err_y > 0.0 and pitch_out < 0.0) or (err_y < 0.0 and pitch_out > 0.0):
                pitch_corr = 0.0
            else:
                pitch_corr = self._apply_deadband_offset(100.0 * pitch_out, self.inav_rp_deadband, self.max_rp_correction)

            yaw_corr = float(np.clip(100.0 * yaw_out, -self.max_yaw_correction, self.max_yaw_correction))
        else:
            roll_corr = 0.0
            pitch_corr = 0.0
            yaw_corr = 0.0

        rc_roll = 1500.0 + roll_corr
        rc_pitch = 1500.0 + pitch_corr
        rc_yaw = 1500.0 + yaw_corr

        rc_commands = np.clip([rc_throttle, rc_roll, rc_pitch, rc_yaw], 1000, 2000)
        rc_commands[0] = np.clip(rc_commands[0], self.min_throttle, self.max_throttle)
        return rc_commands.astype(np.float32)
