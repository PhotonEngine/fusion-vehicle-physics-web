//! The hatch: the car of the vehicle tests, and the one the page's JavaScript prefab (`web/hatch.js`, the same
//! numbers) is checked against.

use rapier3d::glamx::DVec3;
use rapier3d::prelude::*;

use super::racer_assists::RacerAssists;
use super::racer_body::{HullBox, RacerBody};
use super::racer_drivetrain::{DiffType, RacerAxleDrive, RacerDrivetrain};
use super::racer_engine::RacerEngine;
use super::racer_settings::{RacerAxleSettings, RacerSuspension};
use super::racer_vehicle::RacerVehicle;

/// The hatch's settings. The default settings alone have no axles, no engine and no gears, so they make no car.
pub fn settings() -> (RacerSuspension, RacerDrivetrain, RacerAssists) {
    let mut front = RacerAxleSettings::default();
    front.offset_z = -1.2018897542953493;
    front.height_y = -0.1988;
    front.half_track = 0.895334858417511;
    front.wheel_radius = 0.30321234157681465;
    front.wheel_mass = 71.78416200000001;
    front.spring_rate = 49740.0;
    front.travel = 0.19;
    front.bump_stop_rate = 313752.74998975045;
    front.damper_bump = 3960.0;
    front.damper_rebound = 6330.0;
    front.anti_roll_rate = 9360.0;
    front.steer_enabled = true;
    front.steer_rate_deg_s = 170.0;
    front.mu_peak = 1.22;
    front.mu_slide = 1.15;
    front.load_sensitivity = 0.08;
    front.fz_nominal = 3086.999999999999;
    front.friction_scale = 0.99;
    front.long_grip_scale = 1.45;
    front.camber_deg = -2.0;
    let mut rear = RacerAxleSettings::default();
    rear.offset_z = 0.9485472539961338;
    rear.height_y = -0.1837;
    rear.half_track = 0.895334858417511;
    rear.wheel_radius = 0.30321234157681465;
    rear.wheel_mass = 71.78416200000001;
    rear.spring_rate = 43860.0;
    rear.travel = 0.19;
    rear.bump_stop_rate = 209168.499993167;
    rear.damper_bump = 3035.0;
    rear.damper_rebound = 4855.0;
    rear.anti_roll_rate = 6080.0;
    rear.steer_rate_deg_s = 170.0;
    rear.mu_peak = 1.22;
    rear.mu_slide = 1.15;
    rear.peak_slip_angle_deg = 7.6;
    rear.load_sensitivity = 0.08;
    rear.fz_nominal = 2058.0;
    rear.friction_scale = 0.99;
    rear.long_grip_scale = 1.45;
    rear.camber_deg = -1.5;
    let mut suspension = RacerSuspension::default();
    suspension.axles = vec![front, rear];
    let drivetrain = RacerDrivetrain {
        engine: Some(RacerEngine {
            peak_torque_nm: 235.0,
            peak_torque_rpm: 4600.0,
            idle_rpm: 850.0,
            redline_rpm: 6400.0,
            inertia: 0.2,
            friction_nm: 10.0,
            friction_nm_per_rads: 0.024,
            ..Default::default()
        }),
        gear_ratios: vec![
            2.925676980149608,
            2.1156424754200716,
            1.5298828661435773,
            1.1063029842293937,
            0.8000000000000003,
        ],
        reverse_ratio: 3.6,
        final_drive: 4.596526636376919,
        upshift_rpm: 5824.0,
        downshift_rpm: 3450.0,
        shift_time: 0.15,
        power_downshift: true,
        clutch_torque_max: 587.5,
        clutch_stiffness: 120.0,
        clutch_lock_slip_rads: 10.0,
        axles: vec![
            RacerAxleDrive {
                driven: true,
                diff_preload_nm: 30.0,
                diff_power_lock: 0.2,
                diff_coast_lock: 0.1,
                brake_torque_max: 1300.0,
                ..Default::default()
            },
            RacerAxleDrive {
                diff_type: DiffType::Open,
                diff_preload_nm: 0.0,
                brake_torque_max: 420.0,
                handbrake_torque: 2600.0,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let assists = RacerAssists {
        tc_slip_target_low: 0.08,
        tc_slip_target_high: 0.06,
        abs_slip_target_low: 0.13,
        abs_slip_target_high: 0.1,
        steer_assist_min_scale: 0.14,
        steer_assist_start_speed: 7.0,
        steer_assist_end_speed: 23.0,
        ..Default::default()
    };
    (suspension, drivetrain, assists)
}

/// The hatch's body: its mass, centre of mass, inertia box, two-box hull and its shell friction.
pub fn body() -> RacerBody {
    RacerBody {
        mass: 1050.0,
        center_of_mass: DVec3::new(0.0, 0.0, -0.34171495),
        inertia_box: DVec3::new(2.273969, 1.5928974, 3.2959895),
        friction: 0.02,
        hull: vec![
            HullBox {
                size: DVec3::new(2.2765799, 0.9158829, 3.2960482),
                position: DVec3::new(0.0, 0.1998545, -0.1578628),
            },
            HullBox {
                size: DVec3::new(1.7917085, 0.6769431, 2.0161712),
                position: DVec3::new(0.0, 0.9962674, 0.2905635),
            },
        ],
        ..Default::default()
    }
}

/// The hatch in `world` at `xform`.
pub fn spawn(world: &mut PhysicsWorld, xform: Pose) -> RacerVehicle {
    spawn_tuned(world, xform, |_, _| {})
}

/// `spawn`, its settings changed by `tune` first.
pub fn spawn_tuned(
    world: &mut PhysicsWorld,
    xform: Pose,
    tune: impl FnOnce(&mut RacerSuspension, &mut RacerAssists),
) -> RacerVehicle {
    let (mut suspension, drivetrain, mut assists) = settings();
    tune(&mut suspension, &mut assists);
    body().spawn(world, xform, RacerVehicle::new(suspension, Some(drivetrain), Some(assists)))
}
