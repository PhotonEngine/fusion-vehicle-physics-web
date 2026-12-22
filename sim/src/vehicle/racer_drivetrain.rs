//! The drivetrain: engine, clutch, gearbox, differentials and brakes; see `docs/drivetrain.md`.

use super::racer_engine::RacerEngine;

/// Stands in for "infinite" on a spool: large enough that the coupling impulse always saturates at its cap, small
/// enough to stay far from overflow.
const LOCKED_DIFF_TORQUE: f64 = 1.0e7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiffType {
    /// Equal torque both sides, speed free.
    Open = 0,
    /// Preload + torque-proportional locking.
    Lsd = 1,
    /// Spool: speeds forced together.
    Locked = 2,
}

/// The locking torque a differential can transmit across itself, N*m. A true open diff transmits only its preload.
fn lock_torque(diff_type: DiffType, preload_nm: f64, power_lock: f64, coast_lock: f64, torque_in: f64) -> f64 {
    match diff_type {
        DiffType::Locked => LOCKED_DIFF_TORQUE,
        DiffType::Open => preload_nm.max(0.0),
        DiffType::Lsd => {
            let ramp = if torque_in >= 0.0 { power_lock } else { coast_lock };
            preload_nm.max(0.0) + ramp.max(0.0) * torque_in.abs()
        }
    }
}

/// Drivetrain hardware for one axle. Entry i lines up with entry i of `RacerSuspension::axles`.
#[derive(Clone, Debug)]
pub struct RacerAxleDrive {
    pub driven: bool,
    /// Relative weight among driven axles, normalized at runtime.
    pub torque_share: f64,
    pub diff_type: DiffType,
    pub diff_preload_nm: f64,
    /// Locking torque = preload + lock * |torque into the diff|, on power and on coast.
    pub diff_power_lock: f64,
    pub diff_coast_lock: f64,
    /// N*m at full pedal; per axle, so it is the bias.
    pub brake_torque_max: f64,
    /// N*m, usually rear only.
    pub handbrake_torque: f64,
}

impl Default for RacerAxleDrive {
    fn default() -> Self {
        RacerAxleDrive {
            driven: false,
            torque_share: 1.0,
            diff_type: DiffType::Lsd,
            diff_preload_nm: 40.0,
            diff_power_lock: 0.35,
            diff_coast_lock: 0.15,
            brake_torque_max: 1800.0,
            handbrake_torque: 0.0,
        }
    }
}

impl RacerAxleDrive {
    /// Locking torque this diff can transmit across itself, N*m.
    pub fn lock_torque(&self, torque_in: f64) -> f64 {
        lock_torque(self.diff_type, self.diff_preload_nm, self.diff_power_lock, self.diff_coast_lock, torque_in)
    }
}

/// Engine + clutch + gearbox + differentials + brakes for one car.
#[derive(Clone, Debug)]
pub struct RacerDrivetrain {
    pub engine: Option<RacerEngine>,

    /// Forward gears, 1st first.
    pub gear_ratios: Vec<f64>,
    pub reverse_ratio: f64,
    pub final_drive: f64,

    pub automatic: bool,
    pub upshift_rpm: f64,
    pub downshift_rpm: f64,
    /// A downshift is refused unless the post-shift rpm stays this far below `upshift_rpm`.
    pub shift_hysteresis_rpm: f64,
    /// s of torque cut + declutch.
    pub shift_time: f64,
    /// Kick down when the lower gear would pull harder.
    pub power_downshift: bool,
    /// Throttle above which the kick-down is considered.
    pub power_downshift_throttle: f64,
    /// The fraction the lower gear must win by.
    pub power_downshift_margin: f64,
    /// Downshift under braking: brake pedal above which the box drops gears early.
    pub downshift_brake_factor: f64,
    /// No upshift while the driven wheels spin faster than the car by more than this fraction of its speed.
    pub upshift_spin_factor: f64,

    /// N*m the clutch can hold.
    pub clutch_torque_max: f64,
    /// N*m per rad/s of slip while engaging.
    pub clutch_stiffness: f64,
    /// Fully open at or below.
    pub clutch_engage_rpm_lo: f64,
    /// Fully closed at or above.
    pub clutch_engage_rpm_hi: f64,
    /// Must exceed peak torque / clutch_stiffness, or lock-up never happens.
    pub clutch_lock_slip_rads: f64,

    pub axles: Vec<RacerAxleDrive>,

    pub centre_diff_type: DiffType,
    pub centre_diff_preload_nm: f64,
    pub centre_diff_power_lock: f64,
    pub centre_diff_coast_lock: f64,
}

impl Default for RacerDrivetrain {
    fn default() -> Self {
        RacerDrivetrain {
            engine: None,
            gear_ratios: Vec::new(),
            reverse_ratio: 3.20,
            final_drive: 3.90,
            automatic: true,
            upshift_rpm: 6200.0,
            downshift_rpm: 2300.0,
            shift_hysteresis_rpm: 500.0,
            shift_time: 0.22,
            power_downshift: false,
            power_downshift_throttle: 0.6,
            power_downshift_margin: 0.10,
            downshift_brake_factor: 0.5,
            upshift_spin_factor: 0.2,
            clutch_torque_max: 600.0,
            clutch_stiffness: 50.0,
            clutch_engage_rpm_lo: 1000.0,
            clutch_engage_rpm_hi: 2100.0,
            clutch_lock_slip_rads: 8.0,
            axles: Vec::new(),
            centre_diff_type: DiffType::Lsd,
            centre_diff_preload_nm: 30.0,
            centre_diff_power_lock: 0.30,
            centre_diff_coast_lock: 0.15,
        }
    }
}

impl RacerDrivetrain {
    pub fn gear_count(&self) -> i32 {
        self.gear_ratios.len() as i32
    }

    /// Total ratio engine:wheel for a gear index (-1 reverse, 0 neutral, 1..gear_count forward). 0 means no drive
    /// connection.
    pub fn total_ratio(&self, gear: i32) -> f64 {
        if gear < 0 {
            return -self.reverse_ratio * self.final_drive;
        }
        if gear == 0 || gear > self.gear_count() {
            return 0.0;
        }
        self.gear_ratios[(gear - 1) as usize] * self.final_drive
    }

    /// Locking torque of the centre diff, N*m.
    pub fn centre_lock_torque(&self, torque_in: f64) -> f64 {
        lock_torque(
            self.centre_diff_type,
            self.centre_diff_preload_nm,
            self.centre_diff_power_lock,
            self.centre_diff_coast_lock,
            torque_in,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn total_ratio_per_gear() {
        let d = RacerDrivetrain { gear_ratios: vec![3.5, 2.0, 1.0], ..Default::default() };
        assert_eq!(d.gear_count(), 3);
        assert!(close(d.total_ratio(-1), -3.2 * 3.9));
        assert_eq!(d.total_ratio(0), 0.0);
        assert!(close(d.total_ratio(1), 3.5 * 3.9));
        assert!(close(d.total_ratio(3), 3.9));
        assert_eq!(d.total_ratio(4), 0.0);
    }

    #[test]
    fn axle_lock_torque() {
        let mut a = RacerAxleDrive::default();
        assert!(close(a.lock_torque(100.0), 40.0 + 35.0));
        assert!(close(a.lock_torque(-100.0), 40.0 + 15.0));
        assert_eq!(a.lock_torque(0.0), 40.0);
        a.diff_type = DiffType::Open;
        assert_eq!(a.lock_torque(100.0), 40.0);
        a.diff_preload_nm = -5.0;
        assert_eq!(a.lock_torque(100.0), 0.0);
        a.diff_type = DiffType::Locked;
        assert_eq!(a.lock_torque(100.0), 1.0e7);
    }

    #[test]
    fn centre_lock_torque() {
        let mut d = RacerDrivetrain::default();
        assert!(close(d.centre_lock_torque(100.0), 30.0 + 30.0));
        assert!(close(d.centre_lock_torque(-100.0), 30.0 + 15.0));
        d.centre_diff_type = DiffType::Open;
        assert_eq!(d.centre_lock_torque(100.0), 30.0);
        d.centre_diff_type = DiffType::Locked;
        assert_eq!(d.centre_lock_torque(100.0), 1.0e7);
    }
}
