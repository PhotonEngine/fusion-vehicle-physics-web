//! The engine; see `docs/drivetrain.md`.
//!
//! All SI: torque in N*m, inertia in kg*m^2, speeds in rpm here and rad/s inside the solver. There is no torque curve
//! (no car needs one), so the torque is always the analytic shape.

use std::f64::consts::TAU;

#[derive(Clone, Debug)]
pub struct RacerEngine {
    /// N*m
    pub peak_torque_nm: f64,
    pub peak_torque_rpm: f64,
    pub idle_rpm: f64,
    pub stall_rpm: f64,
    pub redline_rpm: f64,
    /// Torque fades linearly to zero across this band below redline instead of being cut dead at it.
    pub limiter_band_rpm: f64,
    /// kg*m^2, crank + flywheel + clutch basket.
    pub inertia: f64,
    /// Engine braking, the Coulomb term, N*m.
    pub friction_nm: f64,
    /// Engine braking, the viscous term, N*m per rad/s.
    pub friction_nm_per_rads: f64,
}

impl Default for RacerEngine {
    fn default() -> Self {
        RacerEngine {
            peak_torque_nm: 320.0,
            peak_torque_rpm: 4200.0,
            idle_rpm: 900.0,
            stall_rpm: 450.0,
            redline_rpm: 6800.0,
            limiter_band_rpm: 250.0,
            inertia: 0.22,
            friction_nm: 14.0,
            friction_nm_per_rads: 0.055,
        }
    }
}

impl RacerEngine {
    /// Gross torque at wide-open throttle, N*m; no limiter, no friction. Two parabola halves meeting at 1.0 on the
    /// peak: ~0.45 of peak at 0 rpm, never under 0.15.
    pub fn torque_at(&self, rpm: f64) -> f64 {
        let n = rpm / self.peak_torque_rpm.max(1.0);
        let d = n - 1.0;
        let a = if n < 1.0 { 0.55 } else { 1.20 };
        self.peak_torque_nm * (1.0 - a * d * d).clamp(0.15, 1.0)
    }

    /// Positive magnitude of the engine's own drag torque, N*m.
    pub fn friction_at(&self, rpm: f64) -> f64 {
        let omega = rpm.abs() * (TAU / 60.0);
        self.friction_nm.max(0.0) + self.friction_nm_per_rads.max(0.0) * omega
    }

    /// 1 below the limiter band, falling to 0 at redline.
    pub fn limiter_scale(&self, rpm: f64) -> f64 {
        let band = self.limiter_band_rpm.max(1.0);
        let start = self.redline_rpm - band;
        if rpm <= start {
            return 1.0;
        }
        (1.0 - (rpm - start) / band).clamp(0.0, 1.0)
    }

    /// Net crank torque for a throttle demand, friction and limiter included.
    pub fn net_torque(&self, rpm: f64, throttle: f64) -> f64 {
        let t = throttle.clamp(0.0, 1.0);
        self.torque_at(rpm) * t * self.limiter_scale(rpm) - self.friction_at(rpm)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn torque_shape() {
        let e = RacerEngine::default();
        assert!(close(e.torque_at(4200.0), 320.0));
        assert!(close(e.torque_at(0.0), 320.0 * 0.45));
        assert!(close(e.torque_at(2100.0), 320.0 * 0.8625));
        assert!(close(e.torque_at(6300.0), 320.0 * 0.7));
        assert!(close(e.torque_at(10000.0), 320.0 * 0.15));
    }

    #[test]
    fn friction_is_coulomb_plus_viscous() {
        let e = RacerEngine::default();
        assert!(close(e.friction_at(0.0), 14.0));
        assert!(close(e.friction_at(6000.0), 48.55751918948772));
        assert!(close(e.friction_at(-6000.0), 48.55751918948772));
    }

    #[test]
    fn limiter_fades_across_the_band() {
        let e = RacerEngine::default();
        assert_eq!(e.limiter_scale(6550.0), 1.0);
        assert!(close(e.limiter_scale(6675.0), 0.5));
        assert_eq!(e.limiter_scale(6800.0), 0.0);
        assert_eq!(e.limiter_scale(7000.0), 0.0);
    }

    #[test]
    fn net_torque_clamps_throttle() {
        let e = RacerEngine::default();
        assert!(close(e.net_torque(6675.0, 1.0), 40.881290513939824));
        assert_eq!(e.net_torque(3000.0, 2.0), e.net_torque(3000.0, 1.0));
        assert_eq!(e.net_torque(3000.0, -1.0), -e.friction_at(3000.0));
    }
}
