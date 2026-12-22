//! The vehicle's telemetry; see `docs/telemetry.md`.
//!
//! One `RacerWheelTelemetry` per wheel, one `RacerBodyTelemetry` and one `RacerDrivetrainTelemetry` per vehicle, held
//! by the vehicle and updated in place at the end of every tick. Read-only from outside (getters only): only the
//! vehicle writes them. All values SI unless the name says otherwise.

use rapier3d::glamx::DVec3;

use super::racer_settings::SurfaceKind;

/// Per-wheel telemetry.
#[derive(Clone, Debug)]
pub struct RacerWheelTelemetry {
    // Suspension.
    pub(super) grounded: bool,
    pub(super) bottomed_out: bool,
    /// m of stroke used (0 = full droop).
    pub(super) travel_used: f64,
    /// travel_used / travel.
    pub(super) compression_ratio: f64,
    /// N
    pub(super) spring_force: f64,
    /// N (signed, + = bump).
    pub(super) damper_force: f64,
    /// N (signed contribution to this wheel).
    pub(super) anti_roll_force: f64,
    /// N, the real Fz, damper and ARB included.
    pub(super) normal_load: f64,
    /// m/s (+ = compressing).
    pub(super) damper_velocity: f64,
    pub(super) contact_point: DVec3,
    pub(super) contact_normal: DVec3,
    /// World-space strut axis (body down).
    pub(super) suspension_axis: DVec3,
    pub(super) hub_position: DVec3,

    // Friction.
    pub(super) steer_angle_deg: f64,
    /// Wheel spin, rad/s.
    pub(super) omega: f64,
    /// omega * R, m/s.
    pub(super) surface_speed: f64,
    /// kappa
    pub(super) slip_ratio: f64,
    pub(super) slip_angle_deg: f64,
    /// The LAGGED slip angle, the one that actually generated the force, after the relaxation-length filter.
    pub(super) slip_angle_lagged_deg: f64,
    /// |normalized combined slip|
    pub(super) sigma: f64,
    pub(super) mu: f64,
    /// The kind of surface under this wheel (`None` in the air or on an untagged collider) and the tire's grip on it,
    /// the multiplier on mu.
    pub(super) surface: SurfaceKind,
    pub(super) surface_grip: f64,
    /// N along t_long.
    pub(super) friction_force_long: f64,
    /// N along t_lat.
    pub(super) friction_force_lat: f64,
    /// |F| / limit, against the friction ellipse.
    pub(super) saturation: f64,
    /// sigma > 1
    pub(super) slipping: bool,
    /// World.
    pub(super) friction_force: DVec3,

    // Tire state: the wheel's state and its grip multiplier on mu.
    /// deg C
    pub(super) tire_temperature: f64,
    /// bar (gauge)
    pub(super) tire_pressure: f64,
    /// 1 new .. 0 worn out.
    pub(super) tire_condition: f64,
    pub(super) tire_grip: f64,

    // Drivetrain.
    /// N*m delivered to this wheel by the engine.
    pub(super) drive_torque: f64,
    /// N*m actually applied (assists included).
    pub(super) brake_torque: f64,
    /// N*m from the differential coupling, signed.
    pub(super) diff_torque: f64,
    /// Wheel inertia PLUS the engine's inertia reflected through the gears, kg*m^2.
    pub(super) effective_inertia: f64,
    pub(super) driven: bool,
}

impl Default for RacerWheelTelemetry {
    fn default() -> Self {
        RacerWheelTelemetry {
            grounded: false,
            bottomed_out: false,
            travel_used: 0.0,
            compression_ratio: 0.0,
            spring_force: 0.0,
            damper_force: 0.0,
            anti_roll_force: 0.0,
            normal_load: 0.0,
            damper_velocity: 0.0,
            contact_point: DVec3::ZERO,
            contact_normal: DVec3::ZERO,
            suspension_axis: DVec3::ZERO,
            hub_position: DVec3::ZERO,
            steer_angle_deg: 0.0,
            omega: 0.0,
            surface_speed: 0.0,
            slip_ratio: 0.0,
            slip_angle_deg: 0.0,
            slip_angle_lagged_deg: 0.0,
            sigma: 0.0,
            mu: 0.0,
            surface: SurfaceKind::None,
            surface_grip: 1.0,
            friction_force_long: 0.0,
            friction_force_lat: 0.0,
            saturation: 0.0,
            slipping: false,
            friction_force: DVec3::ZERO,
            tire_temperature: 0.0,
            tire_pressure: 0.0,
            tire_condition: 1.0,
            tire_grip: 1.0,
            drive_torque: 0.0,
            brake_torque: 0.0,
            diff_torque: 0.0,
            effective_inertia: 0.0,
            driven: false,
        }
    }
}

impl RacerWheelTelemetry {
    pub fn is_grounded(&self) -> bool { self.grounded }
    pub fn is_bottomed_out(&self) -> bool { self.bottomed_out }
    pub fn travel_used(&self) -> f64 { self.travel_used }
    pub fn compression_ratio(&self) -> f64 { self.compression_ratio }
    pub fn spring_force(&self) -> f64 { self.spring_force }
    pub fn damper_force(&self) -> f64 { self.damper_force }
    pub fn anti_roll_force(&self) -> f64 { self.anti_roll_force }
    pub fn normal_load(&self) -> f64 { self.normal_load }
    pub fn damper_velocity(&self) -> f64 { self.damper_velocity }
    pub fn contact_point(&self) -> DVec3 { self.contact_point }
    pub fn contact_normal(&self) -> DVec3 { self.contact_normal }
    pub fn suspension_axis(&self) -> DVec3 { self.suspension_axis }
    pub fn hub_position(&self) -> DVec3 { self.hub_position }

    pub fn steer_angle_deg(&self) -> f64 { self.steer_angle_deg }
    pub fn omega(&self) -> f64 { self.omega }
    pub fn surface_speed(&self) -> f64 { self.surface_speed }
    pub fn slip_ratio(&self) -> f64 { self.slip_ratio }
    pub fn slip_angle_deg(&self) -> f64 { self.slip_angle_deg }
    pub fn slip_angle_lagged_deg(&self) -> f64 { self.slip_angle_lagged_deg }
    pub fn sigma(&self) -> f64 { self.sigma }
    pub fn mu(&self) -> f64 { self.mu }
    pub fn surface(&self) -> SurfaceKind { self.surface }
    pub fn surface_grip(&self) -> f64 { self.surface_grip }
    pub fn friction_force_long(&self) -> f64 { self.friction_force_long }
    pub fn friction_force_lat(&self) -> f64 { self.friction_force_lat }
    pub fn saturation(&self) -> f64 { self.saturation }
    pub fn is_slipping(&self) -> bool { self.slipping }
    pub fn friction_force(&self) -> DVec3 { self.friction_force }

    pub fn tire_temperature(&self) -> f64 { self.tire_temperature }
    pub fn tire_pressure(&self) -> f64 { self.tire_pressure }
    pub fn tire_condition(&self) -> f64 { self.tire_condition }
    pub fn tire_grip(&self) -> f64 { self.tire_grip }

    pub fn drive_torque(&self) -> f64 { self.drive_torque }
    pub fn brake_torque(&self) -> f64 { self.brake_torque }
    pub fn diff_torque(&self) -> f64 { self.diff_torque }
    pub fn effective_inertia(&self) -> f64 { self.effective_inertia }
    pub fn is_driven(&self) -> bool { self.driven }
}

/// Whole-body telemetry, one per vehicle.
#[derive(Clone, Debug)]
pub struct RacerBodyTelemetry {
    /// m/s
    pub(super) speed: f64,
    /// World.
    pub(super) velocity: DVec3,
    /// Body frame (x right, y up, -z forward).
    pub(super) local_velocity: DVec3,
    /// rad/s about body up.
    pub(super) yaw_rate: f64,
    pub(super) accel_long_g: f64,
    pub(super) accel_lat_g: f64,
    pub(super) accel_vert_g: f64,
    pub(super) com_world: DVec3,
    /// N, sum of wheel normal loads.
    pub(super) total_load: f64,
    pub(super) roll_deg: f64,
    pub(super) pitch_deg: f64,
    pub(super) wheels_grounded: i32,
    /// Cost of one tick, us: smoothed, plus the worst seen since the last reset (the average hides the spikes that
    /// actually drop frames).
    pub(super) physics_step_us: f64,
    pub(super) physics_step_us_peak: f64,
    pub(super) substeps: i32,
    /// Impact yaw damping: whether it is armed right now, and the corrective torque it applied last tick.
    pub(super) impact_damping_active: bool,
    /// N*m
    pub(super) impact_yaw_torque: f64,
}

impl Default for RacerBodyTelemetry {
    fn default() -> Self {
        RacerBodyTelemetry {
            speed: 0.0,
            velocity: DVec3::ZERO,
            local_velocity: DVec3::ZERO,
            yaw_rate: 0.0,
            accel_long_g: 0.0,
            accel_lat_g: 0.0,
            accel_vert_g: 0.0,
            com_world: DVec3::ZERO,
            total_load: 0.0,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            wheels_grounded: 0,
            physics_step_us: 0.0,
            physics_step_us_peak: 0.0,
            substeps: 0,
            impact_damping_active: false,
            impact_yaw_torque: 0.0,
        }
    }
}

impl RacerBodyTelemetry {
    pub fn speed(&self) -> f64 { self.speed }
    pub fn velocity(&self) -> DVec3 { self.velocity }
    pub fn local_velocity(&self) -> DVec3 { self.local_velocity }
    pub fn yaw_rate(&self) -> f64 { self.yaw_rate }
    pub fn accel_long_g(&self) -> f64 { self.accel_long_g }
    pub fn accel_lat_g(&self) -> f64 { self.accel_lat_g }
    pub fn accel_vert_g(&self) -> f64 { self.accel_vert_g }
    pub fn com_world(&self) -> DVec3 { self.com_world }
    pub fn total_load(&self) -> f64 { self.total_load }
    pub fn roll_deg(&self) -> f64 { self.roll_deg }
    pub fn pitch_deg(&self) -> f64 { self.pitch_deg }
    pub fn wheels_grounded(&self) -> i32 { self.wheels_grounded }
    pub fn physics_step_us(&self) -> f64 { self.physics_step_us }
    pub fn physics_step_us_peak(&self) -> f64 { self.physics_step_us_peak }
    pub fn reset_physics_step_peak(&mut self) { self.physics_step_us_peak = 0.0; }
    pub fn substeps(&self) -> i32 { self.substeps }
    pub fn is_impact_damping_active(&self) -> bool { self.impact_damping_active }
    pub fn impact_yaw_torque(&self) -> f64 { self.impact_yaw_torque }
}

/// Drivetrain telemetry and assist state, one per vehicle.
#[derive(Clone, Debug)]
pub struct RacerDrivetrainTelemetry {
    pub(super) engine_rpm: f64,
    /// N*m net at the crank, friction included.
    pub(super) engine_torque: f64,
    pub(super) engine_power_kw: f64,
    /// What the driver asked for.
    pub(super) throttle_input: f64,
    /// What the assists let through.
    pub(super) throttle_effective: f64,
    /// -1 reverse, 0 neutral, 1..N forward.
    pub(super) gear: i32,
    pub(super) gear_count: i32,
    /// engine:wheel for the current gear.
    pub(super) total_ratio: f64,
    /// 0 open .. 1 closed.
    pub(super) clutch_engagement: f64,
    /// Engine rpm minus driveline-implied rpm.
    pub(super) clutch_slip_rpm: f64,
    pub(super) clutch_locked: bool,
    /// Wheel speed expressed at the crank.
    pub(super) driveline_rpm: f64,
    pub(super) shifting: bool,
    pub(super) rev_limiting: bool,
    pub(super) automatic: bool,

    // Assists.
    pub(super) tc_active: bool,
    /// 0..1 of throttle removed.
    pub(super) tc_cut: f64,
    pub(super) abs_active: bool,
    pub(super) esc_active: bool,
    /// rad/s, actual minus reference.
    pub(super) esc_yaw_error: f64,
    /// rad/s
    pub(super) esc_yaw_reference: f64,
    pub(super) steer_assist_scale: f64,
}

impl Default for RacerDrivetrainTelemetry {
    fn default() -> Self {
        RacerDrivetrainTelemetry {
            engine_rpm: 0.0,
            engine_torque: 0.0,
            engine_power_kw: 0.0,
            throttle_input: 0.0,
            throttle_effective: 0.0,
            gear: 0,
            gear_count: 0,
            total_ratio: 0.0,
            clutch_engagement: 0.0,
            clutch_slip_rpm: 0.0,
            clutch_locked: false,
            driveline_rpm: 0.0,
            shifting: false,
            rev_limiting: false,
            automatic: true,
            tc_active: false,
            tc_cut: 0.0,
            abs_active: false,
            esc_active: false,
            esc_yaw_error: 0.0,
            esc_yaw_reference: 0.0,
            steer_assist_scale: 1.0,
        }
    }
}

impl RacerDrivetrainTelemetry {
    pub fn engine_rpm(&self) -> f64 { self.engine_rpm }
    pub fn engine_torque(&self) -> f64 { self.engine_torque }
    pub fn engine_power_kw(&self) -> f64 { self.engine_power_kw }
    pub fn throttle_input(&self) -> f64 { self.throttle_input }
    pub fn throttle_effective(&self) -> f64 { self.throttle_effective }
    pub fn gear(&self) -> i32 { self.gear }
    pub fn gear_count(&self) -> i32 { self.gear_count }
    pub fn total_ratio(&self) -> f64 { self.total_ratio }
    pub fn clutch_engagement(&self) -> f64 { self.clutch_engagement }
    pub fn clutch_slip_rpm(&self) -> f64 { self.clutch_slip_rpm }
    pub fn is_clutch_locked(&self) -> bool { self.clutch_locked }
    pub fn driveline_rpm(&self) -> f64 { self.driveline_rpm }
    pub fn is_shifting(&self) -> bool { self.shifting }
    pub fn is_rev_limiting(&self) -> bool { self.rev_limiting }
    pub fn is_automatic(&self) -> bool { self.automatic }

    pub fn is_tc_active(&self) -> bool { self.tc_active }
    pub fn tc_cut(&self) -> f64 { self.tc_cut }
    pub fn is_abs_active(&self) -> bool { self.abs_active }
    pub fn is_esc_active(&self) -> bool { self.esc_active }
    pub fn esc_yaw_error(&self) -> f64 { self.esc_yaw_error }
    pub fn esc_yaw_reference(&self) -> f64 { self.esc_yaw_reference }
    pub fn steer_assist_scale(&self) -> f64 { self.steer_assist_scale }
}
