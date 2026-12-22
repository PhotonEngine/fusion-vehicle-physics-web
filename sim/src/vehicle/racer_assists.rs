//! Driver assists; see `docs/assists.md`.

/// An assist's level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Off = 0,
    /// Permissive: lets the car move around.
    Low = 1,
    /// Protective: holds slip close to the peak.
    High = 2,
}

#[derive(Clone, Debug)]
pub struct RacerAssists {
    // Traction control: engine cut first, then brake the spinning wheel.
    pub traction_control: Level,
    pub tc_slip_target_low: f64,
    pub tc_slip_target_high: f64,
    /// Throttle cut per unit of slip excess.
    pub tc_gain: f64,
    /// How fast the cut may grow.
    pub tc_attack_per_s: f64,
    pub tc_release_per_s: f64,
    /// N*m per unit of slip excess.
    pub tc_brake_gain: f64,
    pub tc_brake_max_nm: f64,

    // ABS: the same slip-target controller mirrored onto braking.
    pub abs_control: Level,
    pub abs_slip_target_low: f64,
    pub abs_slip_target_high: f64,
    /// Brake cut per unit of slip excess.
    pub abs_gain: f64,
    pub abs_attack_per_s: f64,
    pub abs_release_per_s: f64,

    // ESC: yaw-rate error against a bicycle-model reference, corrected by asymmetric braking.
    pub stability_control: Level,
    /// rad/s of error tolerated.
    pub esc_yaw_deadband_low: f64,
    pub esc_yaw_deadband_high: f64,
    /// N*m per rad/s of error past the deadband.
    pub esc_brake_gain: f64,
    pub esc_brake_max_nm: f64,
    /// K_us, s^2/m.
    pub esc_understeer_gradient: f64,
    /// Body slip angle past which it helps, deg.
    pub esc_sideslip_deg: f64,
    /// N*m per degree past that.
    pub esc_sideslip_gain: f64,
    /// Max throttle cut on power oversteer.
    pub esc_throttle_cut: f64,
    /// Slew limit on the corrective torque.
    pub esc_rate_per_s: f64,

    // Steering assist: less lock as speed rises; min_scale 1.0 is the off switch. See `steer_scale`.
    /// Fraction of lock left at the end speed.
    pub steer_assist_min_scale: f64,
    /// m/s where the taper begins.
    pub steer_assist_start_speed: f64,
    /// m/s where it reaches min scale.
    pub steer_assist_end_speed: f64,
}

impl Default for RacerAssists {
    fn default() -> Self {
        RacerAssists {
            traction_control: Level::Low,
            tc_slip_target_low: 0.12,
            tc_slip_target_high: 0.08,
            tc_gain: 3.0,
            tc_attack_per_s: 14.0,
            tc_release_per_s: 8.0,
            tc_brake_gain: 2200.0,
            tc_brake_max_nm: 400.0,
            abs_control: Level::Low,
            abs_slip_target_low: 0.22,
            abs_slip_target_high: 0.13,
            abs_gain: 4.0,
            abs_attack_per_s: 25.0,
            abs_release_per_s: 10.0,
            stability_control: Level::Low,
            esc_yaw_deadband_low: 0.22,
            esc_yaw_deadband_high: 0.09,
            esc_brake_gain: 2600.0,
            esc_brake_max_nm: 1200.0,
            esc_understeer_gradient: 0.0025,
            esc_sideslip_deg: 12.0,
            esc_sideslip_gain: 60.0,
            esc_throttle_cut: 0.5,
            esc_rate_per_s: 20.0,
            steer_assist_min_scale: 0.55,
            steer_assist_start_speed: 15.0,
            steer_assist_end_speed: 30.0,
        }
    }
}

impl RacerAssists {
    // Level -> number. Callers still test the level for Off.

    pub fn tc_slip_target(&self) -> f64 {
        if self.traction_control == Level::High { self.tc_slip_target_high } else { self.tc_slip_target_low }
    }

    pub fn abs_slip_target(&self) -> f64 {
        if self.abs_control == Level::High { self.abs_slip_target_high } else { self.abs_slip_target_low }
    }

    pub fn esc_yaw_deadband(&self) -> f64 {
        if self.stability_control == Level::High { self.esc_yaw_deadband_high } else { self.esc_yaw_deadband_low }
    }

    /// Steer multiplier for a speed (m/s, either sign): 1 up to the start speed, then linear down to the min scale
    /// (clamped to 0.05..1) at the end speed. An end below the start becomes a cliff just past the start.
    pub fn steer_scale(&self, speed: f64) -> f64 {
        let lo = self.steer_assist_start_speed;
        let hi = self.steer_assist_end_speed.max(lo + 0.1);
        let t = ((speed.abs() - lo) / (hi - lo)).clamp(0.0, 1.0);
        1.0 + (self.steer_assist_min_scale.clamp(0.05, 1.0) - 1.0) * t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn level_picks_the_target() {
        let mut a = RacerAssists::default();
        assert_eq!((a.tc_slip_target(), a.abs_slip_target(), a.esc_yaw_deadband()), (0.12, 0.22, 0.22));
        a.traction_control = Level::High;
        a.abs_control = Level::High;
        a.stability_control = Level::High;
        assert_eq!((a.tc_slip_target(), a.abs_slip_target(), a.esc_yaw_deadband()), (0.08, 0.13, 0.09));
        a.traction_control = Level::Off;
        a.abs_control = Level::Off;
        a.stability_control = Level::Off;
        assert_eq!((a.tc_slip_target(), a.abs_slip_target(), a.esc_yaw_deadband()), (0.12, 0.22, 0.22));
    }

    #[test]
    fn steer_scale_tapers_with_speed() {
        let mut a = RacerAssists::default();
        assert_eq!(a.steer_scale(10.0), 1.0);
        assert_eq!(a.steer_scale(15.0), 1.0);
        assert!(close(a.steer_scale(22.5), 0.775));
        assert!(close(a.steer_scale(-22.5), 0.775));
        assert!(close(a.steer_scale(30.0), 0.55));
        assert!(close(a.steer_scale(60.0), 0.55));

        a.steer_assist_min_scale = 1.0;
        assert_eq!(a.steer_scale(60.0), 1.0);
        a.steer_assist_min_scale = 0.0;
        assert!(close(a.steer_scale(60.0), 0.05));

        // End below start: the ramp spans start..start + 0.1.
        a.steer_assist_min_scale = 0.55;
        a.steer_assist_start_speed = 20.0;
        a.steer_assist_end_speed = 10.0;
        assert!(close(a.steer_scale(20.05), 0.775));
        assert!(close(a.steer_scale(25.0), 0.55));
    }
}
