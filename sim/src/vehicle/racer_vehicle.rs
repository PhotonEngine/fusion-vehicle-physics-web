//! The vehicle simulation: per-wheel suspension (spring + damper + anti-roll couple), normalized-combined-slip tire
//! friction with a semi-implicit reduced-mass slip solve, and a lumped-inertia driveline (engine, auto-clutch,
//! gearbox, differentials, brakes), all run once per physics tick on a Rapier rigid body with internal substeps.
//! Also here are the driver assists (TC, ABS, ESC), the aero, the slipstream, the tire state, the surface kinds, the
//! impact damping and the telemetry. Driver assists sit on top as per-tick controllers that only ever produce a
//! throttle scale and per-wheel brake torque.
//!
//! The vehicle maths is `f64`; Rapier is `f32`, converted at its boundary. The axes are Rapier's: Y up, forward is
//! -Z, right is +X.

use std::collections::HashMap;
use std::f64::consts::TAU;

use rapier3d::glamx::{DMat3, DQuat, DVec3};
use rapier3d::prelude::*;

use super::racer_assists::{Level, RacerAssists};
use super::racer_drivetrain::{RacerAxleDrive, RacerDrivetrain};
use super::racer_engine::RacerEngine;
use super::racer_settings::{ForceMode, RacerAeroElement, RacerAxleSettings, RacerSuspension, SurfaceKind};
use super::racer_surface;
use super::racer_telemetry::{RacerBodyTelemetry, RacerDrivetrainTelemetry, RacerWheelTelemetry};

/// The `user_data` of a body made by `RacerVehicle::spawn`. The slipstream counts only a hit on another vehicle; a
/// Rapier body has no class, so this tag marks it.
pub const RACER_VEHICLE_USER_DATA: u128 = 0x5241_4345_5256_4548_4943_4C45; // "RACERVEHICLE"

/// m/s, low-speed slip regularization.
const SLIP_SPEED_FLOOR: f64 = 0.5;
/// Below this contact speed a tire is one Coulomb constraint (static friction); it blends back into the slip law by
/// `SLIP_SPEED_FLOOR`. m/s.
const STATIC_HOLD_SPEED: f64 = 0.5 * SLIP_SPEED_FLOOR;
/// |F_damper| <= factor * F_spring + floor.
const DAMPER_CLAMP_FACTOR: f64 = 2.0;
/// N, so touchdowns still damp a little.
const DAMPER_CLAMP_FLOOR: f64 = 200.0;
const RPM_TO_RADS: f64 = TAU / 60.0;
const RADS_TO_RPM: f64 = 60.0 / TAU;
/// Below this the car counts as stopped for gear-direction selection, m/s.
const STANDSTILL_SPEED: f64 = 0.5;
/// Brake torque applied to EVERY wheel while inputs are disabled: the "paused" wheel lock. Deliberately not a tune
/// value; `apply_coulomb` clamps at the zero crossing, so a big number here cannot overshoot or reverse anything.
const PAUSE_LOCK_TORQUE_NM: f64 = 20000.0;
const GRAVITY_G: f64 = 9.80665;
/// EMA weight for the step-cost readout.
pub(crate) const STEP_US_SMOOTHING: f64 = 0.05;
/// Reference speed for the slip-velocity assists, m/s. Slip RATIO is undefined at a standstill (it is divided by
/// max(|vx|, SLIP_SPEED_FLOOR)), so a ratio-based TC reads any wheel rotation at rest as huge slip and the car can never
/// launch. Working in slip velocity against max(|vx|, ASSIST_SPEED_REF) makes the allowance proportional at speed and
/// finite at rest: ~1.4 m/s of permitted wheelspin off the line for TC, and no ABS intervention at all as the car comes
/// to a halt (where locking is fine).
const ASSIST_SPEED_REF: f64 = 12.0;
/// The highest temperature the tire state's own heating reaches, deg C (a set temperature is not capped).
const TIRE_TEMP_MAX: f64 = 300.0;
/// AERO. Sea-level air, kg/m^3, for the elements' 0.5 * rho * u^2.
const AIR_DENSITY: f64 = 1.225;
/// Below this air speed along the car (m/s, forward only) the elements make no force, and below this speed the car
/// probes for no slipstream.
const AERO_MIN_SPEED: f64 = 0.5;
const SLIPSTREAM_MIN_SPEED: f64 = 5.0;
/// The two slipstream rays sit this far either side of the centre line, m.
const SLIPSTREAM_RAY_OFFSET: f64 = 0.5;

/// A monotonic clock in microseconds, for the step cost. `std::time::Instant`
/// is not available on `wasm32-unknown-unknown`, so the browser's `performance.now()` stands in there.
#[cfg(target_arch = "wasm32")]
pub(crate) fn ticks_usec() -> f64 {
    use wasm_bindgen::prelude::*;
    #[wasm_bindgen]
    extern "C" {
        #[wasm_bindgen(js_namespace = performance, js_name = now)]
        fn performance_now() -> f64;
    }
    performance_now() * 1000.0
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn ticks_usec() -> f64 {
    use std::sync::OnceLock;
    use std::time::Instant;
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64() * 1e6
}

/// Clamps `v` to `[lo, hi]`: unlike `f64::clamp` it never panics when `lo > hi`.
fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

fn clamp01(v: f64) -> f64 {
    clamp(v, 0.0, 1.0)
}

fn sign_of(v: f64) -> f64 {
    if v >= 0.0 { 1.0 } else { -1.0 }
}

fn move_toward_d(from: f64, to: f64, delta: f64) -> f64 {
    if (to - from).abs() <= delta {
        return to;
    }
    from + if to > from { delta } else { -delta }
}

/// Harmonic-mean impulse limiter: |J| = |des|*cap/(|des|+cap). Smoothly saturates the explicit friction impulse at
/// the impulse that would bring the slip velocity exactly to zero, so the solve can never overshoot and chatter
/// regardless of stiffness or timestep. The differential couplings reuse it for exactly the same reason.
fn limited_impulse(j_desired: f64, j_cap: f64) -> f64 {
    let a = j_desired.abs();
    if a < 1e-12 || j_cap <= 0.0 {
        return 0.0;
    }
    (j_desired / a) * (a * j_cap) / (a + j_cap)
}

/// Coulomb torque with a sign-preserving zero crossing: never reverses the thing it is slowing, no matter how big
/// the torque or the step.
fn apply_coulomb(omega: &mut f64, torque: f64, inertia: f64, h: f64) {
    if torque <= 0.0 || inertia <= 0.0 {
        return;
    }
    let dw = torque * h / inertia;
    if omega.abs() <= dw {
        *omega = 0.0;
    } else {
        *omega -= if *omega > 0.0 { dw } else { -dw };
    }
}

/// Scales a contact impulse back onto the friction ellipse: `j_lim` laterally, `k_long * j_lim` longitudinally.
fn clamp_to_ellipse(jx: &mut f64, jy: &mut f64, k_long: f64, j_lim: f64) {
    let e = (*jx * *jx / (k_long * k_long) + *jy * *jy).sqrt();
    if e > j_lim {
        *jx *= j_lim / e;
        *jy *= j_lim / e;
    }
}

/// The drivetrain entry of axle `i`: the drivetrain's axle array is indexed in PARALLEL with the suspension one, and a
/// missing entry just means "no drive, no brakes on this axle".
fn axle_drive(drivetrain: &Option<RacerDrivetrain>, i: usize) -> Option<&RacerAxleDrive> {
    drivetrain.as_ref().and_then(|d| d.axles.get(i))
}

/// The body's world-space inverse inertia tensor, in `f64`.
fn world_inv_inertia(mprops: &MassProperties, rotation: DQuat) -> DMat3 {
    let r = DMat3::from_quat(rotation * mprops.principal_inertia_local_frame.as_dquat());
    r * DMat3::from_diagonal(mprops.inv_principal_inertia.as_dvec3()) * r.transpose()
}

#[derive(Clone, Debug)]
struct WheelState {
    /// rad/s
    omega: f64,
    /// This wheel, after Ackermann.
    steer_rad: f64,
    // Per-tick probe results.
    grounded: bool,
    contact_point: DVec3,
    contact_normal: DVec3,
    anchor_world: DVec3,
    /// Stroke used, m.
    x: f64,
    /// Its change since the last probe, m/s (+ = compressing).
    v_damper: f64,
    // Substep working state.
    f_spring: f64,
    f_damper: f64,
    f_arb: f64,
    fz: f64,
    bottomed: bool,
    // Friction results (last substep, for telemetry).
    kappa: f64,
    tan_alpha: f64,
    /// RELAXATION STATE: the lagged tan(slip angle) that actually feeds the friction law. `tan_alpha` stays the
    /// instantaneous value. Persists across substeps, and is zeroed whenever the wheel leaves the ground or the car
    /// is reset, because an unloaded tire carries no carcass deflection.
    alpha_lag: f64,
    /// The kind of surface under this wheel (`None` in the air or on an untagged collider), and the tire's grip on
    /// it (its axle's surface grip), the multiplier on mu.
    surface: SurfaceKind,
    surface_grip: f64,
    sigma_len: f64,
    mu: f64,
    /// The friction ellipse's longitudinal stretch (long_grip_scale and camber), last substep.
    k_long: f64,
    f_long: f64,
    f_lat: f64,
    /// Self-aligning torque about the wheel's steering axis, last substep, N*m, + = toward a left turn.
    m_align: f64,
    /// Longitudinal velocity of the contact patch, m/s (for the assists).
    v_long: f64,
    f_fric: DVec3,
    // Drivetrain.
    driven: bool,
    /// Fraction of engine torque, sums to 1.
    drive_share: f64,
    /// Wheel inertia PLUS the engine's inertia reflected through the gears while the clutch is locked. Divides every
    /// torque applied here, and feeds the tire solve's impulse cap.
    i_eff: f64,
    /// N*m from the engine, last substep.
    t_drive: f64,
    /// N*m of brake actually applied, last substep.
    t_brake: f64,
    /// N*m from the AXLE diff coupling, last substep.
    t_diff: f64,
    // Assists, recomputed once per tick.
    /// N*m added by TC / ESC.
    assist_brake: f64,
    /// 0..1 of pedal brake removed by ABS.
    abs_cut: f64,
    // TIRE STATE: set at start and on reset, evolved once per tick when tire_temperature_auto /
    // tire_wear_auto are on, settable either way. tire_grip is their multiplier on mu, worked out at the start of each
    // tick. e_slide / e_roll gather the tick's sliding and rolling-resistance work, J, which heats and wears the tire.
    /// deg C
    tire_temp: f64,
    /// bar (gauge)
    tire_pressure: f64,
    /// 1 new .. 0 worn out.
    tire_condition: f64,
    tire_grip: f64,
    e_slide: f64,
    e_roll: f64,
    telem: RacerWheelTelemetry,
}

impl Default for WheelState {
    fn default() -> Self {
        WheelState {
            omega: 0.0,
            steer_rad: 0.0,
            grounded: false,
            contact_point: DVec3::ZERO,
            contact_normal: DVec3::ZERO,
            anchor_world: DVec3::ZERO,
            x: 0.0,
            v_damper: 0.0,
            f_spring: 0.0,
            f_damper: 0.0,
            f_arb: 0.0,
            fz: 0.0,
            bottomed: false,
            kappa: 0.0,
            tan_alpha: 0.0,
            alpha_lag: 0.0,
            surface: SurfaceKind::None,
            surface_grip: 1.0,
            sigma_len: 0.0,
            mu: 0.0,
            k_long: 1.0,
            f_long: 0.0,
            f_lat: 0.0,
            m_align: 0.0,
            v_long: 0.0,
            f_fric: DVec3::ZERO,
            driven: false,
            drive_share: 0.0,
            i_eff: 0.0,
            t_drive: 0.0,
            t_brake: 0.0,
            t_diff: 0.0,
            assist_brake: 0.0,
            abs_cut: 0.0,
            tire_temp: 0.0,
            tire_pressure: 0.0,
            tire_condition: 1.0,
            tire_grip: 1.0,
            e_slide: 0.0,
            e_roll: 0.0,
            telem: RacerWheelTelemetry::default(),
        }
    }
}

/// One axle's runtime state. Its settings are `RacerSuspension::axles[i]` and its drive `RacerDrivetrain::axles[i]`,
/// for the same index `i`.
#[derive(Clone, Debug, Default)]
struct AxleState {
    /// Rate-limited axle steer state.
    steer_rad: f64,
    driven: bool,
    /// This axle's share of engine torque.
    share: f64,
    /// 0 = left (-X), 1 = right (+X).
    wheel: [WheelState; 2],
}

/// A car on a Rapier rigid body. Create it with `new`, put it in the world with `spawn`, then call
/// `integrate_forces` once per tick, right before `PhysicsWorld::step`.
pub struct RacerVehicle {
    // The settings. The vehicle owns its own copies.
    suspension: RacerSuspension,
    drivetrain: Option<RacerDrivetrain>,
    assists: Option<RacerAssists>,
    input_enabled: bool,
    /// TRAILER MODE: this vehicle has no engine. It cuts the engine, the gearbox and the clutch out of the driveline
    /// and nothing else.
    trailer_mode: bool,
    /// TIRE STATE SWITCHES, decided per race: on, the vehicle computes that part of each wheel's tire state
    /// (temperature with the pressure that follows it; the condition); off, the state stays where it was set (the start
    /// state, or whatever was written). Off by default.
    tire_temperature_auto: bool,
    tire_wear_auto: bool,
    /// GRIP SCALE: one more factor on every tire's friction limit (the weather), and on the ESC's yaw ceiling.
    /// 1 drives as without it.
    grip_scale: f64,

    // The body.
    body: Option<RigidBodyHandle>,
    mass: f64,
    /// Body-local.
    center_of_mass: DVec3,
    /// THE FAKE INERTIA BOX, m (width, height, length): the tensor comes from a box of the car's mass, not from the
    /// collider. Zero on any axis means "unset".
    inertia_box: DVec3,
    /// Scales all three moments.
    inertia_scale: f64,

    in_throttle: f64,
    in_brake: f64,
    in_steer: f64,
    in_handbrake: f64,
    /// Pedals AFTER the reverse swap, resolved once per tick: in reverse the brake pedal is the accelerator and the
    /// throttle pedal brakes.
    pedal_throttle: f64,
    pedal_brake: f64,

    // Driveline state.
    /// rad/s at the crank.
    engine_omega: f64,
    /// -1 reverse, 0 neutral, 1..N forward.
    gear: i32,
    /// s of remaining torque cut.
    shift_timer: f64,
    /// +1 / -1 requested from script.
    pending_shift: i32,
    manual_mode: bool,
    clutch_locked: bool,
    clutch_engagement: f64,
    // Assist controller state (per tick, not per substep).
    tc_cut: f64,
    esc_cut: f64,
    esc_torque: f64,
    front_axle: Option<usize>,
    rear_axle: Option<usize>,
    steer_axle: Option<usize>,
    /// Mean peak mu, for the ESC yaw-rate ceiling.
    mu_estimate: f64,
    // Last substep's driveline values, kept for telemetry only.
    last_engine_torque: f64,
    // Kept, and read nowhere.
    #[allow(dead_code)]
    last_shaft_torque: f64,
    last_driveline_omega: f64,
    last_steer_assist: f64,

    /// Seconds of impact yaw damping still owed, counted down per tick. Armed by a qualifying (non-ground) contact
    /// impulse; the damping torque scales with what is left, so it ramps out instead of switching off.
    impact_timer: f64,
    /// Peak yaw-damping torque applied last tick, telemetry only.
    last_impact_torque: f64,

    /// SURFACE CACHE: collider -> its surface kind, so the steady-state cost of the surface feature is one lookup per
    /// wheel per tick. Only a miss reads the collider's tag.
    surface_cache: HashMap<ColliderHandle, SurfaceKind>,

    pending_reset: bool,
    reset_xform: Pose,
    /// The wheels' last stroke was measured at another pose (none yet, or before a reset): the next probe takes no
    /// damper speed from it.
    stroke_stale: bool,

    axles: Vec<AxleState>,
    /// Last tick's slipstream cut (0..slipstream_drag_cut) and the aero elements' summed downforce, N (negative is
    /// lift).
    slipstream: f64,
    aero_downforce: f64,
    body_telem: RacerBodyTelemetry,
    drive_telem: RacerDrivetrainTelemetry,
    prev_velocity: DVec3,
    wheelbase: f64,
    step_us_avg: f64,
    step_us_peak: f64,
}

impl RacerVehicle {
    /// A vehicle with these settings, not yet in a world.
    pub fn new(
        suspension: RacerSuspension,
        drivetrain: Option<RacerDrivetrain>,
        assists: Option<RacerAssists>,
    ) -> Self {
        RacerVehicle {
            suspension,
            drivetrain,
            assists,
            input_enabled: true,
            trailer_mode: false,
            tire_temperature_auto: false,
            tire_wear_auto: false,
            grip_scale: 1.0,
            body: None,
            mass: 1.0,
            center_of_mass: DVec3::ZERO,
            inertia_box: DVec3::ZERO,
            inertia_scale: 1.0,
            in_throttle: 0.0,
            in_brake: 0.0,
            in_steer: 0.0,
            in_handbrake: 0.0,
            pedal_throttle: 0.0,
            pedal_brake: 0.0,
            engine_omega: 0.0,
            gear: 1,
            shift_timer: 0.0,
            pending_shift: 0,
            manual_mode: false,
            clutch_locked: false,
            clutch_engagement: 0.0,
            tc_cut: 0.0,
            esc_cut: 0.0,
            esc_torque: 0.0,
            front_axle: None,
            rear_axle: None,
            steer_axle: None,
            mu_estimate: 1.0,
            last_engine_torque: 0.0,
            last_shaft_torque: 0.0,
            last_driveline_omega: 0.0,
            last_steer_assist: 1.0,
            impact_timer: 0.0,
            last_impact_torque: 0.0,
            surface_cache: HashMap::new(),
            pending_reset: false,
            reset_xform: Pose::IDENTITY,
            stroke_stale: true,
            axles: Vec::new(),
            slipstream: 0.0,
            aero_downforce: 0.0,
            body_telem: RacerBodyTelemetry::default(),
            drive_telem: RacerDrivetrainTelemetry::default(),
            prev_velocity: DVec3::ZERO,
            wheelbase: 2.5,
            step_us_avg: 0.0,
            step_us_peak: 0.0,
        }
    }

    /// Puts the car in the world at `xform`: a dynamic body of `mass` (kg) with its centre of mass at
    /// `center_of_mass` (body-local, m) and the inertia box's tensor, then the runtime setup. The body's
    /// colliders are the caller's: attach them to the returned handle with density 0, since the mass is the body's.
    pub fn spawn(
        &mut self,
        world: &mut PhysicsWorld,
        xform: Pose,
        mass: f64,
        center_of_mass: DVec3,
    ) -> RigidBodyHandle {
        self.mass = mass;
        self.center_of_mass = center_of_mass;
        // A sleeping body would stop the wheel solve, so the car can never fall asleep mid-corner.
        let body = world.insert_body(
            RigidBodyBuilder::dynamic()
                .pose(xform)
                .can_sleep(false)
                .user_data(RACER_VEHICLE_USER_DATA)
                .additional_mass_properties(MassProperties::new(center_of_mass.as_vec3(), mass as f32, Vector::ZERO)),
        );
        self.body = Some(body);
        // Before the runtime setup.
        self.apply_inertia_box(world);
        world.bodies[body].recompute_mass_properties_from_colliders(&world.colliders);
        self.setup_runtime();
        body
    }

    /// The car's rigid body, once spawned.
    pub fn body(&self) -> Option<RigidBodyHandle> {
        self.body
    }

    /// Principal moments of a solid box of this car's mass, about the three body axes through the centre of mass:
    /// x = PITCH, y = YAW, z = ROLL. Zero when the box is unset or degenerate.
    pub fn computed_inertia(&self) -> DVec3 {
        let w = self.inertia_box.x;
        let h = self.inertia_box.y;
        let d = self.inertia_box.z;
        if w <= 0.0 || h <= 0.0 || d <= 0.0 {
            return DVec3::ZERO;
        }
        let k = self.mass * self.inertia_scale.max(0.0) / 12.0;
        DVec3::new(k * (h * h + d * d), k * (w * w + d * d), k * (w * w + h * h))
    }

    /// Pushes `computed_inertia()` into the body, if there is one to push into.
    fn apply_inertia_box(&self, world: &mut PhysicsWorld) {
        let Some(body) = self.body else {
            return;
        };
        let tensor = self.computed_inertia();
        if tensor != DVec3::ZERO {
            let props = MassProperties::new(self.center_of_mass.as_vec3(), self.mass as f32, tensor.as_vec3());
            world.bodies[body].set_additional_mass_properties(props, true);
            world.bodies[body].recompute_mass_properties_from_colliders(&world.colliders);
        }
    }

    /// Sets the inertia box and re-applies the tensor when the car is already in the world.
    pub fn set_inertia_box(&mut self, world: &mut PhysicsWorld, v: DVec3) {
        self.inertia_box = v;
        self.apply_inertia_box(world);
    }

    pub fn inertia_box(&self) -> DVec3 {
        self.inertia_box
    }

    /// Sets the inertia scale and re-applies the tensor when the car is already in the world.
    pub fn set_inertia_scale(&mut self, world: &mut PhysicsWorld, v: f64) {
        self.inertia_scale = v;
        self.apply_inertia_box(world);
    }

    pub fn inertia_scale(&self) -> f64 {
        self.inertia_scale
    }

    fn setup_runtime(&mut self) {
        self.axles.clear();
        self.slipstream = 0.0;
        self.aero_downforce = 0.0;
        // Colliders are per-track and this runs per car at spawn, so a stale entry can never be consulted.
        self.surface_cache.clear();
        self.impact_timer = 0.0;
        self.last_impact_torque = 0.0;
        let mut z_min = 1e9_f64;
        let mut z_max = -1e9_f64;
        let mut mu_sum = 0.0;
        let mut mu_count = 0;
        for cfg in &self.suspension.axles {
            self.axles.push(AxleState::default());
            z_min = z_min.min(cfg.offset_z);
            z_max = z_max.max(cfg.offset_z);
            mu_sum += cfg.mu_peak * cfg.friction_scale;
            mu_count += 1;
        }
        self.wheelbase = if (z_max - z_min) > 0.3 { z_max - z_min } else { 2.5 };
        self.mu_estimate = if mu_count > 0 { mu_sum / mu_count as f64 } else { 1.0 };

        // Forward is -Z, so the FRONT axle is the most negative offset_z.
        self.front_axle = None;
        self.rear_axle = None;
        self.steer_axle = None;
        let mut best_front = 1e9;
        let mut best_rear = -1e9;
        for (i, cfg) in self.suspension.axles.iter().enumerate() {
            let z = cfg.offset_z;
            if z < best_front {
                best_front = z;
                self.front_axle = Some(i);
            }
            if z > best_rear {
                best_rear = z;
                self.rear_axle = Some(i);
            }
            if self.steer_axle.is_none() && cfg.steer_enabled {
                self.steer_axle = Some(i);
            }
        }

        self.resolve_drive_shares();
        self.reset_tires();

        self.body_telem = RacerBodyTelemetry::default();
        self.drive_telem = RacerDrivetrainTelemetry::default();
        // The body spawn just made is at rest.
        self.prev_velocity = DVec3::ZERO;

        // Neutral in trailer mode, and it stays there.
        self.gear = if self.trailer_mode { 0 } else { 1 };
        self.shift_timer = 0.0;
        self.pending_shift = 0;
        self.clutch_locked = false;
        self.clutch_engagement = 0.0;
        self.engine_omega = 0.0;
        if !self.trailer_mode {
            if let Some(eng) = self.drivetrain.as_ref().and_then(|d| d.engine.as_ref()) {
                self.engine_omega = eng.idle_rpm * RPM_TO_RADS;
            }
        }
    }

    /// Called from `set_trailer_mode` as well as the runtime setup: the mode decides whether any axle counts as
    /// driven.
    fn resolve_drive_shares(&mut self) {
        let mut total = 0.0;
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let drive = axle_drive(&self.drivetrain, i);
            ax.driven = !self.trailer_mode && drive.is_some_and(|d| d.driven && d.torque_share > 0.0);
            if ax.driven {
                total += drive.map_or(0.0, |d| d.torque_share);
            }
        }
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let drive = axle_drive(&self.drivetrain, i);
            ax.share = if ax.driven && total > 0.0 { drive.map_or(0.0, |d| d.torque_share) / total } else { 0.0 };
            for w in &mut ax.wheel {
                w.driven = ax.driven;
                // Shares are per WHEEL and sum to 1 across the whole driveline.
                w.drive_share = ax.share * 0.5;
            }
        }
    }

    /// The start state: the start temperature, the pressure the cold pressure gives there on a day at the ambient
    /// temperature, and a new tire. With the defaults that is the optimum, where the grip multiplier is exactly 1.
    fn reset_tires(&mut self) {
        // There always is a suspension, so its ambient temperature.
        let ambient = self.suspension.ambient_temp;
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let cfg = &self.suspension.axles[i];
            for w in &mut ax.wheel {
                w.tire_temp = cfg.tire_start_temp;
                w.tire_pressure = cfg.tire_pressure_at(w.tire_temp, ambient);
                w.tire_condition = 1.0;
                w.tire_grip = cfg.tire_grip(w.tire_temp, w.tire_pressure, w.tire_condition);
                w.e_slide = 0.0;
                w.e_roll = 0.0;
            }
        }
    }

    /// Heating, cooling and wear, once per tick, from the work the substeps gathered. The temperature decays toward
    /// the ambient temperature exactly over the tick (exp, so no cooling rate can overshoot it), then takes the tick's
    /// heat; the pressure follows it by the gas law from the cold pressure.
    fn update_tires(&mut self, dt: f64, speed: f64) {
        if !self.tire_temperature_auto && !self.tire_wear_auto {
            return;
        }
        let ambient = self.suspension.ambient_temp;
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let cfg = &self.suspension.axles[i];
            for w in &mut ax.wheel {
                if self.tire_temperature_auto {
                    let k = (cfg.tire_cool_rate + cfg.tire_cool_rate_speed * speed).max(0.0);
                    let heat = cfg.tire_heat_rate * (w.e_slide + w.e_roll) * 0.001;
                    // Capped, so a long burnout cannot run the temperature (and the pressure that follows it) away.
                    w.tire_temp = (ambient + (w.tire_temp - ambient) * (-k * dt).exp() + heat).min(TIRE_TEMP_MAX);
                    w.tire_pressure = cfg.tire_pressure_at(w.tire_temp, ambient);
                }
                if self.tire_wear_auto {
                    w.tire_condition = (w.tire_condition - cfg.tire_wear_rate * w.e_slide * 1e-6).max(0.0);
                }
            }
        }
    }

    /// The wheels in tire-state array order: axle by axle, left then right (FL, FR, RL, RR).
    fn tire_values(&self, field: fn(&WheelState) -> f64) -> Vec<f64> {
        self.axles.iter().flat_map(|a| &a.wheel).map(field).collect()
    }

    /// A shorter array sets the first wheels only.
    fn set_tire_values(&mut self, field: fn(&mut WheelState) -> &mut f64, values: &[f64]) {
        for (w, &v) in self.axles.iter_mut().flat_map(|a| &mut a.wheel).zip(values) {
            *field(w) = v;
        }
    }

    pub fn set_tire_temperature_auto(&mut self, v: bool) {
        self.tire_temperature_auto = v;
    }

    pub fn tire_temperature_auto(&self) -> bool {
        self.tire_temperature_auto
    }

    pub fn set_tire_wear_auto(&mut self, v: bool) {
        self.tire_wear_auto = v;
    }

    pub fn tire_wear_auto(&self) -> bool {
        self.tire_wear_auto
    }

    /// deg C per wheel (FL, FR, RL, RR).
    pub fn tire_temperatures(&self) -> Vec<f64> {
        self.tire_values(|w| w.tire_temp)
    }

    pub fn set_tire_temperatures(&mut self, v: &[f64]) {
        self.set_tire_values(|w| &mut w.tire_temp, v);
    }

    /// `set_tire_temperatures`, then every tire's pressure to the one its temperature gives by the gas law from the
    /// cold pressure, as tire_temperature_auto does each tick: the whole state from the temperatures alone, for a
    /// car that runs no tick.
    pub fn set_tire_temperatures_with_pressures(&mut self, v: &[f64]) {
        self.set_tire_temperatures(v);
        let ambient = self.suspension.ambient_temp;
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let cfg = &self.suspension.axles[i];
            for w in &mut ax.wheel {
                w.tire_pressure = cfg.tire_pressure_at(w.tire_temp, ambient);
            }
        }
    }

    /// bar (gauge) per wheel. With tire_temperature_auto on, the pressure follows the temperature on the next tick.
    pub fn tire_pressures(&self) -> Vec<f64> {
        self.tire_values(|w| w.tire_pressure)
    }

    pub fn set_tire_pressures(&mut self, v: &[f64]) {
        self.set_tire_values(|w| &mut w.tire_pressure, v);
    }

    /// 1 new .. 0 worn out, per wheel.
    pub fn tire_conditions(&self) -> Vec<f64> {
        self.tire_values(|w| w.tire_condition)
    }

    pub fn set_tire_conditions(&mut self, v: &[f64]) {
        self.set_tire_values(|w| &mut w.tire_condition, v);
    }

    /// Each wheel's steer angle after Ackermann, rad (+ = left turn), in the tire arrays' order. On a steering axle
    /// the next tick works it out again from the axle's rate-limited steer.
    pub fn wheel_steers(&self) -> Vec<f64> {
        self.tire_values(|w| w.steer_rad)
    }

    pub fn set_wheel_steers(&mut self, v: &[f64]) {
        self.set_tire_values(|w| &mut w.steer_rad, v);
    }

    /// Each wheel's rotational speed, rad/s (+ = rolling forward), in the tire arrays' order.
    pub fn wheel_omegas(&self) -> Vec<f64> {
        self.tire_values(|w| w.omega)
    }

    pub fn set_wheel_omegas(&mut self, v: &[f64]) {
        self.set_tire_values(|w| &mut w.omega, v);
    }

    /// Each wheel's hub in body space, where the page draws the wheel: the full-droop pose
    /// (the axle's `height_y` and `offset_z`, `half_track` to the side) raised by the stroke used while grounded.
    pub fn wheel_hubs(&self) -> Vec<DVec3> {
        let mut hubs = Vec::with_capacity(self.axles.len() * 2);
        for (i, ax) in self.axles.iter().enumerate() {
            let cfg = &self.suspension.axles[i];
            for (s, w) in ax.wheel.iter().enumerate() {
                let side_x = if s == 0 { -cfg.half_track } else { cfg.half_track };
                let x_display = if w.grounded { w.x } else { 0.0 };
                hubs.push(DVec3::new(side_x, cfg.height_y + x_display, cfg.offset_z));
            }
        }
        hubs
    }

    /// One value of each wheel's axle settings, in the tire arrays' order.
    fn axle_values(&self, field: fn(&RacerAxleSettings) -> f64) -> Vec<f64> {
        self.suspension.axles.iter().take(self.axles.len()).flat_map(|cfg| [field(cfg); 2]).collect()
    }

    /// Each wheel's radius, m, in the tire arrays' order.
    pub fn wheel_radii(&self) -> Vec<f64> {
        self.axle_values(|cfg| cfg.wheel_radius)
    }

    /// Each tire's optimum temperature, deg C, from its axle's settings, in the tire arrays' order.
    pub fn tire_optimum_temps(&self) -> Vec<f64> {
        self.axle_values(|cfg| cfg.tire_optimum_temp)
    }

    /// Each tire's temperature window, deg C, from its axle's settings, in the tire arrays' order.
    pub fn tire_temp_windows(&self) -> Vec<f64> {
        self.axle_values(|cfg| cfg.tire_temp_window)
    }

    /// Last tick's slipstream cut, 0 (none) to the suspension's slipstream_drag_cut.
    pub fn slipstream(&self) -> f64 {
        self.slipstream
    }

    /// Last tick's summed downforce of the aero elements, N.
    pub fn aero_downforce(&self) -> f64 {
        self.aero_downforce
    }

    pub fn axle_count(&self) -> usize {
        self.axles.len()
    }

    /// The telemetry of one wheel (side 0 = left, 1 = right); `None` for an axle or side that does not exist.
    pub fn wheel_telemetry(&self, axle: usize, side: usize) -> Option<&RacerWheelTelemetry> {
        self.axles.get(axle).and_then(|a| a.wheel.get(side)).map(|w| &w.telem)
    }

    pub fn body_telemetry(&self) -> &RacerBodyTelemetry {
        &self.body_telem
    }

    /// For `reset_physics_step_peak`, the one thing a reader may change.
    pub fn body_telemetry_mut(&mut self) -> &mut RacerBodyTelemetry {
        &mut self.body_telem
    }

    pub fn drivetrain_telemetry(&self) -> &RacerDrivetrainTelemetry {
        &self.drive_telem
    }

    /// The driver inputs: throttle and brake 0..1, steer -1..1 (+ = left turn), handbrake 0..1.
    pub fn set_input(&mut self, throttle: f64, brake: f64, steer: f64, handbrake: f64) {
        self.in_throttle = clamp01(throttle);
        self.in_brake = clamp01(brake);
        self.in_steer = clamp(steer, -1.0, 1.0);
        self.in_handbrake = clamp01(handbrake);
    }

    /// The raw driver inputs `set_input` wrote, before the reverse pedal swap.
    pub fn throttle(&self) -> f64 {
        self.in_throttle
    }

    pub fn brake(&self) -> f64 {
        self.in_brake
    }

    pub fn steer(&self) -> f64 {
        self.in_steer
    }

    pub fn handbrake(&self) -> f64 {
        self.in_handbrake
    }

    pub fn set_input_enabled(&mut self, v: bool) {
        self.input_enabled = v;
    }

    pub fn input_enabled(&self) -> bool {
        self.input_enabled
    }

    /// Entering holds neutral and parks the crank; leaving hands back first. Both re-resolve the drive shares.
    pub fn set_trailer_mode(&mut self, v: bool) {
        if v == self.trailer_mode {
            return;
        }
        self.trailer_mode = v;
        self.gear = if v { 0 } else { 1 };
        if v {
            self.engine_omega = 0.0;
        }
        self.resolve_drive_shares();
    }

    pub fn trailer_mode(&self) -> bool {
        self.trailer_mode
    }

    /// Clamped at 0.01: a zero or negative scale would make the car undriveable.
    pub fn set_grip_scale(&mut self, v: f64) {
        self.grip_scale = v.max(0.01);
    }

    pub fn grip_scale(&self) -> f64 {
        self.grip_scale
    }

    /// Clamped against the drivetrain; with none there are no forward gears, so neutral and reverse are all that is
    /// left.
    pub fn set_gear(&mut self, v: i32) {
        let count = self.drivetrain.as_ref().map_or(0, |d| d.gear_count());
        self.gear = v.clamp(-1, count);
    }

    pub fn gear(&self) -> i32 {
        self.gear
    }

    /// Either shift call switches to manual mode; the box shifts for itself again after `set_manual_mode(false)`.
    pub fn shift_up(&mut self) {
        self.pending_shift = 1;
    }

    pub fn shift_down(&mut self) {
        self.pending_shift = -1;
    }

    pub fn set_manual_mode(&mut self, v: bool) {
        self.manual_mode = v;
    }

    pub fn manual_mode(&self) -> bool {
        self.manual_mode
    }

    pub fn engine_rpm(&self) -> f64 {
        self.engine_omega * RADS_TO_RPM
    }

    /// The engine's settings, if the car has one.
    pub fn engine(&self) -> Option<&RacerEngine> {
        self.drivetrain.as_ref().and_then(|d| d.engine.as_ref())
    }

    /// Moves the car to `xform` at rest on the next tick, with the driveline and the wheels back at their start. The
    /// tires go back to their start state at once: they need no body, and so the state read before that tick (what
    /// the network sends) already has them.
    pub fn reset_to(&mut self, xform: Pose) {
        self.pending_reset = true;
        self.reset_xform = xform;
        self.reset_tires();
    }

    fn ackermann(&self, axle_steer: f64, signed_half_track: f64) -> f64 {
        if axle_steer.abs() < 1e-4 {
            return axle_steer;
        }
        let t = axle_steer.tan();
        let mut denom = self.wheelbase + signed_half_track * t;
        // Clamp the denominator away from its singularity.
        let min_denom = 0.1 * self.wheelbase;
        if denom.abs() < min_denom {
            denom = if denom < 0.0 { -min_denom } else { min_denom };
        }
        (self.wheelbase * t / denom).atan()
    }

    fn update_steering(&mut self, dt: f64, speed: f64) {
        // Speed-sensitive steering assist. It scales the TARGET only.
        self.last_steer_assist = self.assists.as_ref().map_or(1.0, |a| a.steer_scale(speed));

        for i in 0..self.axles.len() {
            let cfg = &self.suspension.axles[i];
            if !cfg.steer_enabled {
                continue;
            }
            let dir = if cfg.invert_steer { -1.0 } else { 1.0 };
            // The steer input carries the geometric yaw sign (positive rotation about body Y = LEFT turn).
            let target = self.in_steer * cfg.max_steer_deg.to_radians() * dir * self.last_steer_assist;
            let rate = cfg.steer_rate_deg_s.to_radians();
            // Unconditional rate limit, both toward lock and back to centre.
            let steer = move_toward_d(self.axles[i].steer_rad, target, rate * dt);
            self.axles[i].steer_rad = steer;
            for s in 0..2 {
                let signed_ht = if s == 0 { -cfg.half_track } else { cfg.half_track };
                let full = self.ackermann(steer, signed_ht);
                let f = clamp01(cfg.ackermann_factor);
                self.axles[i].wheel[s].steer_rad = steer + (full - steer) * f;
            }
        }
    }

    fn probe_wheels(&mut self, world: &PhysicsWorld, body: RigidBodyHandle, dt: f64) {
        let pose = world.bodies[body].position();
        let basis = DMat3::from_quat(pose.rotation.as_dquat());
        let origin = pose.translation.as_dvec3();
        let up = basis.y_axis;
        let filter = ray_filter(body, self.suspension.ground_layer_mask);
        let ray_origin_offset = self.suspension.ray_origin_offset();

        for i in 0..self.axles.len() {
            let cfg = &self.suspension.axles[i];
            let travel = cfg.travel;
            let radius = cfg.wheel_radius;
            for s in 0..2 {
                let w = &mut self.axles[i].wheel[s];
                let x_prev = w.x;
                let side_x = if s == 0 { -cfg.half_track } else { cfg.half_track };
                // height_y is the hub at full droop; the strut anchor sits one full travel above it.
                let anchor_local = DVec3::new(side_x, cfg.height_y + travel, cfg.offset_z);
                w.anchor_world = basis * anchor_local + origin;
                let to = w.anchor_world - up * (travel + radius);
                // The ray STARTS above the strut anchor, so a rolled chassis cannot put the start under the surface.
                // The anchor itself does not move: compression is still measured from it below.
                let from = w.anchor_world + up * ray_origin_offset;

                // A single ray, from `from` to `to` (time of impact 0..1 along it).
                let ray = Ray::new(from.as_vec3(), (to - from).as_vec3());
                // A collider the ray STARTS inside is ignored: with solid = false Rapier would
                // return the face the ray leaves it through, which is not ground. Parry's own test for "the ray starts
                // inside" is a solid cast whose time of impact is exactly 0. A mesh or heightfield is a surface with no
                // inside, so it is never skipped. The ray still finds whatever valid surface lies beyond it.
                let outside =
                    |_: ColliderHandle, c: &Collider| c.shape().cast_ray(c.position(), &ray, 1.0, true) != Some(0.0);
                let hit = world.query_pipeline_with_filter(filter.predicate(&outside)).cast_ray_and_get_normal(
                    &ray,
                    1.0,
                    false,
                );
                w.grounded = hit.is_some();
                if let Some((collider, hit)) = hit {
                    w.contact_point = from + (to - from) * hit.time_of_impact as f64;
                    w.contact_normal = hit.normal.as_dvec3();
                    // Measured from the ANCHOR, never from the lifted origin, and signed along the strut axis,
                    // because the lifted origin can find ground ABOVE the anchor.
                    let d = w.contact_point - w.anchor_world;
                    let along = d.dot(-up);
                    if along >= 0.0 {
                        let dist = d.length();
                        w.x = clamp(travel - (dist - radius), 0.0, travel);
                    } else {
                        // Ray origin dove under the surface: saturate to full compression and pull the contact point
                        // down to the max-compression patch.
                        w.x = travel;
                        w.contact_point = w.anchor_world - up * radius;
                    }
                    w.surface = surface_kind_for(&mut self.surface_cache, &world.colliders, collider);
                } else {
                    w.contact_point = to;
                    w.contact_normal = DVec3::ZERO;
                    w.x = 0.0;
                    w.surface = SurfaceKind::None;
                    // An airborne tire carries no carcass deflection, so the relaxation state must not survive the
                    // flight and bite on landing.
                    w.alpha_lag = 0.0;
                }
                // The tire's grip on that kind, read per tick: the tire type can change.
                w.surface_grip = cfg.surface_grip_for(w.surface as i32);
                // Damper velocity: the change in the measured stroke since the last probe. None off the ground, and
                // none from a stroke measured at another pose.
                w.v_damper = if w.grounded && !self.stroke_stale { (w.x - x_prev) / dt } else { 0.0 };
                w.bottomed = w.grounded && w.x >= travel * 0.999;
            }
        }
        self.stroke_stale = false;
    }

    fn update_transmission(&mut self, dt: f64, forward_speed: f64) {
        // No engine to shift for. Trailer mode holds the box in neutral, which keeps the brake pedal a brake.
        if self.drivetrain.is_none() || self.trailer_mode {
            if self.trailer_mode {
                self.gear = 0;
            }
            self.clutch_engagement = 0.0;
            self.clutch_locked = false;
            self.pending_shift = 0;
            return;
        }
        let Some(dtr) = self.drivetrain.as_ref() else {
            return;
        };
        let eng = dtr.engine.as_ref();
        let count = dtr.gear_count();
        if self.shift_timer > 0.0 {
            self.shift_timer -= dt;
        }

        // A manual request always wins over the automatic logic and latches the box into manual.
        if self.pending_shift != 0 {
            self.manual_mode = true;
            let g = (self.gear + self.pending_shift).clamp(-1, count);
            if g != self.gear && self.shift_timer <= 0.0 {
                self.gear = g;
                self.shift_timer = dtr.shift_time;
            }
            self.pending_shift = 0;
        }

        let rpm = self.engine_omega * RADS_TO_RPM;

        // Direction selection, always automatic: brake-to-reverse.
        if forward_speed.abs() < STANDSTILL_SPEED && self.shift_timer <= 0.0 && self.input_enabled {
            if self.gear >= 0 && self.in_brake > 0.5 && self.in_throttle < 0.05 {
                self.gear = -1;
            } else if self.gear < 0 && self.in_throttle > 0.5 && self.in_brake < 0.05 {
                self.gear = 1;
            }
        }

        if dtr.automatic
            && !self.manual_mode
            && self.gear >= 1
            && self.shift_timer <= 0.0
            && let Some(eng) = eng
        {
            // The driven wheels against the road: their surface speed for the upshift hold, and the shaft speed the
            // road speed would give (per unit of ratio) for the downshifts.
            let mut v_wheels = 0.0;
            let mut road_omega = 0.0;
            for (i, ax) in self.axles.iter().enumerate() {
                let radius = self.suspension.axles[i].wheel_radius.max(0.05);
                for w in &ax.wheel {
                    if w.driven {
                        v_wheels += w.drive_share * w.omega * radius;
                        road_omega += w.drive_share * forward_speed / radius;
                    }
                }
            }
            let hold_upshift = v_wheels - forward_speed > dtr.upshift_spin_factor * forward_speed.abs().max(1.0)
                || self.last_driveline_omega * RADS_TO_RPM <= dtr.upshift_rpm;
            if rpm > dtr.upshift_rpm && self.gear < count {
                if !hold_upshift {
                    self.gear += 1;
                    self.shift_timer = dtr.shift_time;
                }
            } else if self.gear > 1 && dtr.total_ratio(self.gear) != 0.0 {
                // Kick-down: in_throttle, not pedal_throttle (that is last tick's value here), so gated by
                // input_enabled explicitly.
                let kick = dtr.power_downshift && self.input_enabled && self.in_throttle > dtr.power_downshift_throttle;
                let r_from = dtr.total_ratio(self.gear);
                // The rpm a downshift must land under.
                let guard = dtr.upshift_rpm - dtr.shift_hysteresis_rpm;
                // The braking downshift: how far the brake pedal is past downshift_brake_factor.
                let brake_factor = dtr.downshift_brake_factor;
                let braking = self.input_enabled && self.in_brake > brake_factor;
                let brake_over = if braking {
                    clamp((self.in_brake - brake_factor) / (1.0 - brake_factor).max(1e-3), 0.0, 1.0)
                } else {
                    0.0
                };
                // Walk down from the current gear, one step per gear; without the kick-down the walk stops after
                // one step.
                let mut target = self.gear;
                while target > 1 {
                    let r_now = dtr.total_ratio(target);
                    let r_low = dtr.total_ratio(target - 1);
                    let at = rpm * r_now / r_from;
                    let post = rpm * r_low / r_from;
                    // A downshift lands at the engine's rpm or the road's, the higher; not during a kick-down.
                    let land = if !kick { post.max(road_omega * r_low * RADS_TO_RPM) } else { post };
                    // Reason 1, always on: the engine is lugging.
                    let mut want = at < dtr.downshift_rpm;
                    // Reason 2, the kick-down: the lower gear would pull HARDER at the rpm it would land on.
                    if !want && kick {
                        want = eng.torque_at(post) * r_low
                            > eng.torque_at(at) * r_now * (1.0 + dtr.power_downshift_margin);
                    }
                    // Reason 3: braking past the factor.
                    if !want && braking {
                        let lo = dtr.downshift_rpm * r_low / r_now;
                        want = land < lo + (guard - lo) * brake_over;
                    }
                    // The guard has the final say: the landing rpm stays clear of the upshift point.
                    if !want || land >= guard {
                        break;
                    }
                    target -= 1;
                    if !kick {
                        break;
                    }
                }
                if target != self.gear {
                    self.gear = target;
                    self.shift_timer = dtr.shift_time;
                }
            }
        }

        // Auto-clutch: fully open in neutral and through a shift, otherwise a straight ramp on engine speed.
        let target = if self.shift_timer > 0.0 || self.gear == 0 {
            0.0
        } else {
            let lo = dtr.clutch_engage_rpm_lo;
            let hi = dtr.clutch_engage_rpm_hi.max(lo + 1.0);
            clamp((rpm - lo) / (hi - lo), 0.0, 1.0)
        };
        self.clutch_engagement = target;

        // Lock-up: once fully closed and the slip has collapsed; released by the engagement ramp or by the lugging
        // check inside the driveline solve.
        if self.clutch_engagement < 0.999 {
            self.clutch_locked = false;
        } else if !self.clutch_locked {
            let ratio = dtr.total_ratio(self.gear);
            if ratio != 0.0 {
                let mut w_ds = 0.0;
                for ax in &self.axles {
                    for w in &ax.wheel {
                        if w.driven {
                            w_ds += w.drive_share * w.omega;
                        }
                    }
                }
                if (self.engine_omega - ratio * w_ds).abs() < dtr.clutch_lock_slip_rads {
                    self.clutch_locked = true;
                }
            }
        }
    }

    fn update_assists(&mut self, dt: f64, v_fwd: f64, v_lat: f64, yaw_rate: f64) {
        for ax in &mut self.axles {
            for w in &mut ax.wheel {
                w.assist_brake = 0.0;
            }
        }
        let Some(asst) = self.assists.as_ref() else {
            self.tc_cut = 0.0;
            self.esc_cut = 0.0;
            self.esc_torque = 0.0;
            for ax in &mut self.axles {
                for w in &mut ax.wheel {
                    w.abs_cut = 0.0;
                }
            }
            let dtel = &mut self.drive_telem;
            dtel.tc_active = false;
            dtel.tc_cut = 0.0;
            dtel.abs_active = false;
            dtel.esc_active = false;
            dtel.esc_yaw_error = 0.0;
            dtel.esc_yaw_reference = 0.0;
            return;
        };

        // --- Traction control. Engine cut first, then a brake on the individual wheel that is spinning, which also
        // acts as a poor-man's LSD when the differential is open.
        let mut desired_cut: f64 = 0.0;
        let on_power = self.pedal_throttle > 0.05 && self.shift_timer <= 0.0 && self.gear != 0;
        if asst.traction_control != Level::Off && on_power {
            let target = asst.tc_slip_target();
            // In reverse the driving slip is negative; measure it signed by the direction the gear actually drives.
            let dir = if self.gear < 0 { -1.0 } else { 1.0 };
            for (i, ax) in self.axles.iter_mut().enumerate() {
                let radius = self.suspension.axles[i].wheel_radius;
                for w in &mut ax.wheel {
                    if !w.driven || !w.grounded {
                        continue;
                    }
                    // Slip velocity against a reference speed, NOT the slip ratio: see ASSIST_SPEED_REF.
                    let v_ref = w.v_long.abs().max(ASSIST_SPEED_REF);
                    let v_slip = (w.omega * radius - w.v_long) * dir;
                    let excess = (v_slip - target * v_ref) / v_ref;
                    if excess <= 0.0 {
                        continue;
                    }
                    desired_cut = desired_cut.max(excess * asst.tc_gain);
                    w.assist_brake += clamp((excess - 0.05) * asst.tc_brake_gain, 0.0, asst.tc_brake_max_nm);
                }
            }
        }
        desired_cut = clamp01(desired_cut);
        let tc_rate = if desired_cut > self.tc_cut { asst.tc_attack_per_s } else { asst.tc_release_per_s };
        self.tc_cut = move_toward_d(self.tc_cut, desired_cut, tc_rate.max(0.0) * dt);

        // --- ABS. The same slip-target controller, mirrored onto the braking side and rate limited so it modulates
        // instead of chattering.
        let mut abs_any = false;
        let abs_on = asst.abs_control != Level::Off && self.pedal_brake > 0.05;
        let abs_target = asst.abs_slip_target();
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let radius = self.suspension.axles[i].wheel_radius;
            for w in &mut ax.wheel {
                let mut want = 0.0;
                if abs_on && w.grounded {
                    // Braking slip velocity, positive when the wheel turns slower than the ground, whichever way the
                    // car travels. The allowance is floored at ASSIST_SPEED_REF while the slip cannot exceed |vx|, so
                    // ABS stops intervening as the car comes to a halt.
                    let v_ref = w.v_long.abs().max(ASSIST_SPEED_REF);
                    let v_slip = (w.v_long - w.omega * radius) * sign_of(w.v_long);
                    let excess = (v_slip - abs_target * v_ref) / v_ref;
                    want = clamp(excess * asst.abs_gain, 0.0, 1.0);
                }
                let rate = if want > w.abs_cut { asst.abs_attack_per_s } else { asst.abs_release_per_s };
                w.abs_cut = move_toward_d(w.abs_cut, want, rate.max(0.0) * dt);
                if w.abs_cut > 0.05 {
                    abs_any = true;
                }
            }
        }

        // --- ESC. Yaw-rate error against a bicycle-model reference, corrected by braking one wheel: the outer front
        // kills excess rotation, the inner rear tightens a car that is ploughing on.
        let mut esc_desired: f64 = 0.0;
        let mut yaw_ref = 0.0;
        let mut yaw_err = 0.0;
        let mut esc_axle: Option<usize> = None;
        let mut esc_side: Option<usize> = None;
        let mut oversteer = false;
        let esc_on = asst.stability_control != Level::Off;
        if let (true, Some(steer_axle)) = (esc_on, self.steer_axle)
            && v_fwd.abs() > 2.0
        {
            let delta = self.axles[steer_axle].steer_rad;
            let denom = (self.wheelbase + asst.esc_understeer_gradient * v_fwd * v_fwd).max(0.1);
            yaw_ref = v_fwd * delta / denom;
            // No reference the tires could not actually deliver.
            let yaw_max = self.mu_estimate * self.grip_scale * GRAVITY_G / v_fwd.abs().max(1.0);
            yaw_ref = clamp(yaw_ref, -yaw_max, yaw_max);
            yaw_err = yaw_rate - yaw_ref;

            let s_dir = if yaw_ref.abs() > 1e-3 { sign_of(yaw_ref) } else { sign_of(yaw_rate) };
            oversteer = (yaw_err * s_dir) > 0.0;
            let mag = (yaw_err.abs() - asst.esc_yaw_deadband()).max(0.0);
            let beta_deg = v_lat.atan2(v_fwd.abs().max(1.0)).to_degrees();
            let beta_excess = (beta_deg.abs() - asst.esc_sideslip_deg).max(0.0);
            esc_desired =
                (mag * asst.esc_brake_gain + beta_excess * asst.esc_sideslip_gain).min(asst.esc_brake_max_nm);
            if oversteer {
                esc_axle = self.front_axle;
                esc_side = Some(if s_dir > 0.0 { 1 } else { 0 }); // outer front (turning left -> right wheel)
            } else {
                esc_axle = self.rear_axle;
                esc_side = Some(if s_dir > 0.0 { 0 } else { 1 }); // inner rear
            }
        }
        let esc_slew = asst.esc_rate_per_s.max(0.0) * asst.esc_brake_max_nm.max(1.0) * dt;
        self.esc_torque = move_toward_d(self.esc_torque, esc_desired, esc_slew);
        if let (true, Some(a), Some(s)) = (self.esc_torque > 1.0, esc_axle, esc_side) {
            self.axles[a].wheel[s].assist_brake += self.esc_torque;
        }
        self.esc_cut = if esc_on && oversteer {
            asst.esc_throttle_cut * clamp01(self.esc_torque / asst.esc_brake_max_nm.max(1.0))
        } else {
            0.0
        };

        let dtel = &mut self.drive_telem;
        dtel.tc_active = self.tc_cut > 0.01;
        dtel.tc_cut = self.tc_cut;
        dtel.abs_active = abs_any;
        dtel.esc_active = self.esc_torque > 1.0;
        dtel.esc_yaw_error = yaw_err;
        dtel.esc_yaw_reference = yaw_ref;
    }

    fn update_driveline(&mut self, h: f64) {
        let dtr = self.drivetrain.as_ref();
        // THE WHOLE OF TRAILER MODE IS THIS LINE: no engine, so every block that adds torque is off; the brakes and
        // the cross-axle diff coupling keep running.
        let eng = if self.trailer_mode { None } else { dtr.and_then(|d| d.engine.as_ref()) };
        let ratio = dtr.map_or(0.0, |d| d.total_ratio(self.gear));
        let has_drive = eng.is_some() && ratio != 0.0;
        let i_engine = eng.map_or(1.0, |e| e.inertia.max(1e-4));

        // --- a. driveline shaft speed, from the driven wheels only.
        let mut w_ds = 0.0;
        if has_drive {
            for ax in &self.axles {
                for w in &ax.wheel {
                    if w.driven {
                        w_ds += w.drive_share * w.omega;
                    }
                }
            }
        }
        self.last_driveline_omega = ratio * w_ds;

        // Lugging: a locked clutch cannot hold the engine below idle, so it slips.
        let mut locked = has_drive && self.clutch_locked;
        if let Some(eng) = eng {
            if locked && ratio * w_ds < eng.idle_rpm * RPM_TO_RADS {
                locked = false;
                self.clutch_locked = false;
            }
        }

        // --- b. effective inertia: with the clutch locked each driven wheel also accelerates its share of the
        // engine, reflected through the square of the gear ratio.
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let i_wheel = self.suspension.axles[i].wheel_inertia();
            for w in &mut ax.wheel {
                let mut inertia = i_wheel;
                if w.driven && locked {
                    inertia += w.drive_share * i_engine * ratio * ratio;
                }
                w.i_eff = inertia.max(1e-6);
                w.t_drive = 0.0;
            }
        }

        // --- c. engine torque.
        let mut t_engine = 0.0;
        if let Some(eng) = eng {
            if locked {
                self.engine_omega = ratio * w_ds;
            }
            let rpm = self.engine_omega * RADS_TO_RPM;
            let mut throttle = self.pedal_throttle * (1.0 - self.tc_cut) * (1.0 - self.esc_cut);
            if self.shift_timer > 0.0 || self.gear == 0 {
                throttle = 0.0;
                // The rev-match blip of the automatic box through a downshift.
                if let Some(dtr) = dtr {
                    if !self.manual_mode
                        && dtr.automatic
                        && has_drive
                        && self.gear >= 1
                        && self.pedal_throttle <= dtr.power_downshift_throttle
                        && self.engine_omega < ratio * w_ds
                    {
                        throttle = 1.0;
                    }
                }
            }
            // Idle governor: without one the friction term alone drags the engine to a stop.
            let gov = clamp((eng.idle_rpm + 150.0 - rpm) / 400.0, 0.0, 1.0);
            throttle = throttle.max(gov * 0.45);
            t_engine = eng.torque_at(rpm) * throttle * eng.limiter_scale(rpm) - eng.friction_at(rpm);
        }
        self.last_engine_torque = t_engine;

        // --- d. through the clutch to the wheels.
        let mut t_shaft = 0.0;
        if let (true, Some(dtr)) = (has_drive, dtr) {
            if locked {
                // Rigid: i_eff already carries the engine, so the crank torque goes straight through.
                t_shaft = t_engine;
            } else {
                // Implicit: the torque is taken against the slip at the END of the substep.
                let mut m = 1.0 / i_engine;
                for ax in &self.axles {
                    for w in &ax.wheel {
                        if w.driven {
                            m += ratio * ratio * w.drive_share * w.drive_share / w.i_eff;
                        }
                    }
                }
                let k = dtr.clutch_stiffness;
                let slip = self.engine_omega - ratio * w_ds + t_engine * h / i_engine;
                let cap = dtr.clutch_torque_max * self.clutch_engagement;
                t_shaft = clamp(k * slip / (1.0 + k * h * m), -cap, cap);
            }
            for ax in &mut self.axles {
                for w in &mut ax.wheel {
                    if !w.driven {
                        continue;
                    }
                    w.t_drive = w.drive_share * t_shaft * ratio;
                    w.omega += w.t_drive * h / w.i_eff;
                }
            }
        }
        self.last_shaft_torque = t_shaft;

        // --- e. brakes. Against i_eff, so braking a driven wheel with the clutch locked has to slow the engine too.
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let ad = axle_drive(&self.drivetrain, i);
            for w in &mut ax.wheel {
                let mut t_b = 0.0;
                if let Some(ad) = ad {
                    // ABS modulates the pedal only, never the handbrake.
                    t_b = self.pedal_brake * ad.brake_torque_max * (1.0 - w.abs_cut)
                        + self.in_handbrake * ad.handbrake_torque;
                }
                t_b += w.assist_brake;
                // PAUSED MEANS PAUSED: inputs disabled locks the wheels outright.
                if !self.input_enabled {
                    t_b = PAUSE_LOCK_TORQUE_NM;
                }
                w.t_brake = t_b;
                apply_coulomb(&mut w.omega, t_b, w.i_eff, h);
            }
        }

        // --- f. differentials: centre between axles first, then across each axle.
        if let (true, Some(dtr)) = (has_drive, dtr) {
            let t_in = t_shaft * ratio;
            let mut prev: Option<usize> = None;
            for i in 0..self.axles.len() {
                if !self.axles[i].driven {
                    continue;
                }
                if let Some(p) = prev {
                    couple_axles(&mut self.axles, p, i, dtr.centre_lock_torque(t_in), h);
                }
                prev = Some(i);
            }
        }
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let Some(ad) = axle_drive(&self.drivetrain, i) else {
                ax.wheel[0].t_diff = 0.0;
                ax.wheel[1].t_diff = 0.0;
                continue;
            };
            let t_in_axle = if ax.driven { ax.share * t_shaft * ratio } else { 0.0 };
            couple_wheels(ax, ad.lock_torque(t_in_axle), h);
        }

        // Re-derive the shaft speed AFTER the wheels have moved, so a locked engine reflects the end of this substep.
        if has_drive {
            let mut w_end = 0.0;
            for ax in &self.axles {
                for w in &ax.wheel {
                    if w.driven {
                        w_end += w.drive_share * w.omega;
                    }
                }
            }
            self.last_driveline_omega = ratio * w_end;
            if locked {
                self.engine_omega = self.last_driveline_omega;
            }
        }

        // --- g. the engine's own equation of motion, only while it is free of the wheels.
        if let Some(eng) = eng {
            if !locked {
                self.engine_omega += (t_engine - t_shaft) * h / i_engine;
                let min_w = eng.stall_rpm * RPM_TO_RADS;
                let max_w = (eng.redline_rpm + 1500.0) * RPM_TO_RADS;
                self.engine_omega = clamp(self.engine_omega, min_w, max_w);
            }
        }
    }

    /// The vehicle's tick: call it once per physics tick, right before
    /// `world.step()`. It reads the body's state, solves the wheels over the suspension's substeps, and sets the summed
    /// force and torque as the body's force and torque for that step. dt is the world's step.
    pub fn integrate_forces(&mut self, world: &mut PhysicsWorld) {
        // A frozen (not dynamic) body ignores every force the solve applies, so solving it would wind the wheel
        // spins up against a car that never moves. A reset_to() issued meanwhile stays pending.
        let Some(handle) = self.body else {
            return;
        };
        if self.axles.is_empty() || !world.bodies[handle].is_dynamic() {
            return;
        }
        let dt = world.integration_parameters.dt as f64;
        if dt <= 0.0 {
            return;
        }

        if self.pending_reset {
            self.pending_reset = false;
            let body = &mut world.bodies[handle];
            body.set_position(self.reset_xform, true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
            // A Rapier force lasts until it is reset: none on this tick.
            body.reset_forces(true);
            body.reset_torques(true);
            self.prev_velocity = DVec3::ZERO;
            self.gear = 1;
            self.shift_timer = 0.0;
            self.pending_shift = 0;
            self.clutch_locked = false;
            self.clutch_engagement = 0.0;
            self.tc_cut = 0.0;
            self.esc_cut = 0.0;
            self.esc_torque = 0.0;
            self.engine_omega = 0.0;
            if let Some(eng) = self.drivetrain.as_ref().and_then(|d| d.engine.as_ref()) {
                self.engine_omega = eng.idle_rpm * RPM_TO_RADS;
            }
            self.impact_timer = 0.0;
            self.last_impact_torque = 0.0;
            self.slipstream = 0.0;
            self.aero_downforce = 0.0;
            for ax in &mut self.axles {
                ax.steer_rad = 0.0;
                for w in &mut ax.wheel {
                    w.omega = 0.0;
                    w.steer_rad = 0.0;
                    w.abs_cut = 0.0;
                    w.assist_brake = 0.0;
                    // A reset car has no deflection to carry into its first tick at the new pose.
                    w.alpha_lag = 0.0;
                }
            }
            self.stroke_stale = true;
            return;
        }

        let t_start = ticks_usec();

        let body = &world.bodies[handle];
        let pose = body.position();
        let rotation = pose.rotation.as_dquat();
        let basis = DMat3::from_quat(rotation);
        let origin = pose.translation.as_dvec3();
        let up = basis.y_axis;
        let fwd = -basis.z_axis;
        let right = basis.x_axis;
        let mprops = &body.mass_properties().local_mprops;
        // The centre of mass in world space.
        let com = basis * mprops.local_com.as_dvec3() + origin;
        let inv_mass = mprops.inv_mass as f64;
        let mass = if inv_mass > 0.0 { 1.0 / inv_mass } else { 1.0 };
        let inv_inertia = world_inv_inertia(mprops, rotation);
        let gravity = world.gravity.as_dvec3() * body.gravity_scale() as f64;

        let v_now = body.linvel().as_dvec3();
        let w_now = body.angvel().as_dvec3();
        let v_fwd = v_now.dot(fwd);
        let v_lat = v_now.dot(right);
        let yaw_rate = w_now.dot(up);

        // Gear and clutch first: the pedal mapping depends on which gear we end up in, and the assists need to know
        // whether we are on power.
        self.update_transmission(dt, v_fwd);
        let reversing = self.gear < 0;
        let (throttle, brake) =
            if reversing { (self.in_brake, self.in_throttle) } else { (self.in_throttle, self.in_brake) };
        self.pedal_throttle = if self.input_enabled { throttle } else { 0.0 };
        self.pedal_brake = if self.input_enabled { brake } else { 0.0 };

        // Assist controllers run ONCE per tick from the previous tick's slip and yaw: they are control loops with their
        // own rate limits, not something to re-close inside the substep loop.
        self.update_assists(dt, v_fwd, v_lat, yaw_rate);
        self.update_steering(dt, v_fwd);
        self.probe_wheels(world, handle, dt);

        let substeps = self.suspension.substeps();
        let h = dt / substeps as f64;
        let force_mode = self.suspension.force_mode;
        let force_off = self.suspension.force_offset_down;
        let roll_scale = self.suspension.roll_moment_scale;
        let total_wheels = self.axles.len() * 2;
        let m_share = mass / total_wheels.max(1) as f64;
        let relax_relaxing = self.suspension.relaxation_enabled;
        let surface_affects_slip = self.suspension.surface_affects_slip_angle;
        // Lumped aero drag coefficient, read once per tick like the two above. See the application site at the tail of
        // the substep loop.
        let aero_k = self.suspension.aero_drag_coef();
        // SLIPSTREAM, once per tick from the tick's opening state: the cut on the body drag and on every aero
        // element's force.
        self.slipstream = self.probe_slipstream(world, handle, com, right, v_now);
        let aero_scale = 1.0 - self.slipstream;
        // The elements' coefficient times area, per tick: a tuning can move an angle between ticks, never inside one.
        let n_aero = self.suspension.aero_elements.len();
        let mut aero_lever = Vec::with_capacity(n_aero); // element position from the CoM, world
        let mut aero_cl_a = Vec::with_capacity(n_aero);
        let mut aero_cd_a = Vec::with_capacity(n_aero);
        for e in &self.suspension.aero_elements {
            let (cl, cd) = RacerAeroElement::coefficients(e.angle_deg);
            let position = DVec3::new(e.position[0] as f64, e.position[1] as f64, e.position[2] as f64);
            aero_lever.push(basis * position + origin - com);
            aero_cl_a.push(cl * e.area());
            aero_cd_a.push(cd * e.area());
        }
        self.aero_downforce = 0.0;

        // TIRE STATE: each wheel's grip multiplier for this tick, from its state as it stands now (evolved or set since
        // the last tick), and a clean slate for the work the substeps gather.
        for (i, ax) in self.axles.iter_mut().enumerate() {
            let cfg = &self.suspension.axles[i];
            for w in &mut ax.wheel {
                w.tire_grip = cfg.tire_grip(w.tire_temp, w.tire_pressure, w.tire_condition);
                w.e_slide = 0.0;
                w.e_roll = 0.0;
            }
        }

        // Predicted body state, advanced substep by substep so the slip sees the effect of the forces already applied
        // within this tick.
        let mut vp = v_now;
        let mut wp = w_now;
        let mut j_lin = DVec3::ZERO; // accumulated linear impulse
        let mut j_ang = DVec3::ZERO; // accumulated angular impulse about the CoM

        for _ in 0..substeps {
            let mut f_sub = DVec3::ZERO;
            let mut t_sub = DVec3::ZERO;

            // Pass 1: stroke, spring, damper and the anti-roll couple, for every axle. Split from pass 2 because the
            // driveline in between has to see EVERY wheel's omega before any of them is solved against the ground.
            for i in 0..self.axles.len() {
                let cfg = &self.suspension.axles[i];
                let ax = &mut self.axles[i];
                let travel = cfg.travel;

                for w in &mut ax.wheel {
                    w.f_spring = 0.0;
                    w.f_damper = 0.0;
                    w.f_arb = 0.0;
                    w.fz = 0.0;
                    // The stroke and its rate are the ray's, once per tick: the substeps do not move the stroke.
                    if !w.grounded || w.x <= 0.0 {
                        continue; // fully extended: no load
                    }
                    let dxdt = w.v_damper;
                    let x = w.x;
                    let mut f_spring = cfg.preload + cfg.spring_rate * x * (1.0 + cfg.progression * (x / travel));
                    let bump_start = travel - cfg.bump_stop_range;
                    if x > bump_start {
                        f_spring += cfg.bump_stop_rate * (x - bump_start);
                    }
                    w.f_spring = f_spring;
                    let c = if dxdt > 0.0 { cfg.damper_bump } else { cfg.damper_rebound };
                    let f_damper = c * dxdt;
                    // The damper is clamped relative to the spring so a touchdown cannot spike.
                    let d_max = DAMPER_CLAMP_FACTOR * f_spring + DAMPER_CLAMP_FLOOR;
                    w.f_damper = clamp(f_damper, -d_max, d_max);
                }

                // Anti-roll bar: a true equal-and-opposite couple, neutral when either wheel is off the ground.
                if ax.wheel[0].grounded && ax.wheel[1].grounded && ax.wheel[0].x > 0.0 && ax.wheel[1].x > 0.0 {
                    let f = cfg.anti_roll_rate * (ax.wheel[1].x - ax.wheel[0].x);
                    ax.wheel[1].f_arb = f;
                    ax.wheel[0].f_arb = -f;
                }
            }

            // Engine, clutch, gears, brakes and differentials.
            self.update_driveline(h);

            // Pass 2: normal load, force application, tire friction. The static hold's warm start: this substep's
            // loads plus every wheel's last friction (torque in yaw only). Each wheel swaps its own new friction in
            // as it solves.
            let mut f_pred = DVec3::ZERO;
            let mut t_pred = DVec3::ZERO;
            for ax in &self.axles {
                for w in &ax.wheel {
                    let fz = w.f_spring + w.f_damper + w.f_arb;
                    if w.grounded && w.x > 0.0 && fz > 0.0 {
                        let f = w.contact_normal * fz + w.f_fric;
                        f_pred += f;
                        t_pred += up * up.dot((w.contact_point - com).cross(f));
                    }
                }
            }
            for i in 0..self.axles.len() {
                let cfg = &self.suspension.axles[i];
                let ax = &mut self.axles[i];
                let travel = cfg.travel;
                let radius = cfg.wheel_radius;

                for (s, w) in ax.wheel.iter_mut().enumerate() {
                    if !w.grounded || w.x <= 0.0 {
                        w.kappa = 0.0;
                        w.tan_alpha = 0.0;
                        // Unloaded: no carcass deflection to carry forward.
                        w.alpha_lag = 0.0;
                        w.sigma_len = 0.0;
                        w.mu = 0.0;
                        w.f_long = 0.0;
                        w.f_lat = 0.0;
                        w.m_align = 0.0;
                        w.v_long = 0.0;
                        w.f_fric = DVec3::ZERO;
                        continue;
                    }
                    w.fz = (w.f_spring + w.f_damper + w.f_arb).max(0.0);
                    let n = w.contact_normal;

                    let mut p = match force_mode {
                        ForceMode::WheelHub => w.anchor_world - up * (travel - w.x),
                        ForceMode::StrutAnchor => w.anchor_world,
                        ForceMode::ContactPatch => w.contact_point,
                    };
                    p -= up * force_off;
                    let rel = p - com;

                    // Suspension force along the contact normal, full torque.
                    let f_n = n * w.fz;
                    f_sub += f_n;
                    t_sub += rel.cross(f_n);

                    if w.fz <= 0.0 {
                        continue;
                    }

                    // Contact frame, properly orthonormal in the contact plane.
                    let sd = w.steer_rad.sin();
                    let cd = w.steer_rad.cos();
                    let wf = basis * DVec3::new(-sd, 0.0, -cd);
                    let mut t_long = wf - n * wf.dot(n);
                    let tl_len = t_long.length();
                    if tl_len < 1e-4 {
                        continue; // wheel axis parallel to the normal; degenerate
                    }
                    t_long /= tl_len;
                    let t_lat = n.cross(t_long);

                    // Contact-point velocity from the rigid body, not from differenced raycast hits.
                    let v_c = vp + wp.cross(w.contact_point - com);
                    let v_pl = v_c - n * v_c.dot(n);
                    let vx = v_pl.dot(t_long);
                    let vy = v_pl.dot(t_lat);
                    let vxf = vx.abs().max(SLIP_SPEED_FLOOR);

                    let kappa = (w.omega * radius - vx) / vxf;
                    let tan_alpha = vy / vxf;
                    // Static weight: 1 while the patch neither moves nor slips (below STATIC_HOLD_SPEED), 0 from
                    // SLIP_SPEED_FLOOR up.
                    let v_patch = v_pl.length().max((w.omega * radius - vx).abs());
                    let b_static = clamp01((SLIP_SPEED_FLOOR - v_patch) / (SLIP_SPEED_FLOOR - STATIC_HOLD_SPEED));

                    // LATERAL RELAXATION: a first-order filter over the relaxation length, tau = length / speed, in
                    // the exp() form that is bounded in (0,1) for every h and tau. Bypassed while the tire holds
                    // fully static.
                    let relax_len = cfg.relax_length_lat;
                    if relax_relaxing && relax_len > 1e-4 && b_static < 1.0 {
                        let tau = relax_len / vxf;
                        let a = 1.0 - (-h / tau).exp();
                        w.alpha_lag += (tan_alpha - w.alpha_lag) * a;
                    } else {
                        w.alpha_lag = tan_alpha;
                    }

                    // SURFACE GRIP: k scales peak mu and, with surface_affects_slip_angle, widens both slip
                    // normalizers by 1/k.
                    let k_surf = w.surface_grip;
                    let stiff = if surface_affects_slip && k_surf > 1e-3 { k_surf } else { 1.0 };

                    let sx = kappa / (cfg.peak_slip_ratio / stiff).max(1e-3);
                    let tan_peak = cfg.peak_slip_angle_deg.max(0.5).to_radians().tan() / stiff;
                    let sy = -w.alpha_lag / tan_peak;
                    let sigma_len = (sx * sx + sy * sy).sqrt();

                    let mut load_sens = 1.0 - cfg.load_sensitivity * (w.fz / cfg.fz_nominal.max(1.0) - 1.0);
                    load_sens = clamp(load_sens, 0.6, 1.4);

                    // CAMBER: the static camber plus, by camber_roll_factor, the angle between the body's axle line
                    // and the contact surface.
                    let mut camber = cfg.camber_deg;
                    let roll_k = cfg.camber_roll_factor;
                    if roll_k != 0.0 {
                        let axle_out = basis * DVec3::new(cd, 0.0, -sd) * if s == 0 { -1.0 } else { 1.0 };
                        camber -= roll_k * clamp(axle_out.dot(n), -1.0, 1.0).asin().to_degrees();
                    }
                    let cam_lat = cfg.camber_lat_scale(camber);
                    let cam_long = cfg.camber_long_scale(camber);

                    // The tire state multiplier and the vehicle's grip_scale scale both axes, as mu does.
                    let mu = cfg.evaluate_mu(sigma_len)
                        * cfg.friction_scale
                        * load_sens
                        * k_surf
                        * cam_lat
                        * w.tire_grip
                        * self.grip_scale;
                    let f_mag = mu * w.fz;

                    let mut jx = 0.0;
                    let mut jy = 0.0;
                    // The driveline's effective inertia, not the bare wheel.
                    let inertia = w.i_eff;
                    // FRICTION ELLIPSE: long_grip_scale stretches the limit along the longitudinal axis only; camber's
                    // longitudinal multiplier rides on it, over the lateral one that is already in mu.
                    let k_long = cfg.long_grip_scale.max(1e-3) * cam_long / cam_lat;
                    if sigma_len > 1e-6 {
                        let f_des_x = f_mag * sx / sigma_len * k_long;
                        let f_des_y = f_mag * sy / sigma_len;
                        // Per-axis slip velocities the impulses are allowed to cancel, with the reduced mass of each
                        // coupling.
                        let v_slip_x = w.omega * radius - vx;
                        let v_slip_y = -vy;
                        let m_eff_x = 1.0 / (radius * radius / inertia + 1.0 / m_share);
                        let m_eff_y = m_share;
                        jx = limited_impulse(f_des_x * h, m_eff_x * v_slip_x.abs());
                        jy = limited_impulse(f_des_y * h, m_eff_y * v_slip_y.abs());
                    }

                    // Friction torque: the vertical lever arm is scaled by roll_moment_scale.
                    let rel_vert = up * rel.dot(up);
                    let rel_eff = (rel - rel_vert) + rel_vert * roll_scale;

                    // STATIC HOLD: the tire is the impulse that stops the patch at the end of the substep, warm
                    // started from its last one, on the contact's effective mass, clamped to the ellipse at peak grip.
                    // A wheel whose brake can take the reaction counts as locked; otherwise its inertia joins in.
                    let rc = w.contact_point - com;
                    let mut j_held = 0.0;
                    if b_static > 0.0 {
                        let v_end = v_c + (gravity + f_pred * inv_mass + (inv_inertia * t_pred).cross(rc)) * h;
                        let ux = w.omega * radius - v_end.dot(t_long);
                        let kx = inv_mass + (inv_inertia * rel_eff.cross(t_long)).cross(rc).dot(t_long);
                        let ky = inv_mass + (inv_inertia * rel_eff.cross(t_lat)).cross(rc).dot(t_lat);
                        let j_lim = cfg.mu_peak
                            * cfg.friction_scale
                            * load_sens
                            * k_surf
                            * cam_lat
                            * w.tire_grip
                            * self.grip_scale
                            * w.fz
                            * h;
                        let mut jx_s = w.f_long * h + ux / kx;
                        let mut jy_s = w.f_lat * h - v_end.dot(t_lat) / ky;
                        clamp_to_ellipse(&mut jx_s, &mut jy_s, k_long, j_lim);
                        if jx_s.abs() * radius > w.t_brake * h {
                            jx_s = w.f_long * h
                                + (ux - w.f_long * h * radius * radius / inertia) / (radius * radius / inertia + kx);
                            clamp_to_ellipse(&mut jx_s, &mut jy_s, k_long, j_lim);
                        } else {
                            j_held = b_static * jx_s;
                        }
                        jx = jx * (1.0 - b_static) + jx_s * b_static;
                        jy = jy * (1.0 - b_static) + jy_s * b_static;
                    }

                    let f_fric = t_long * (jx / h) + t_lat * (jy / h);
                    f_sub += f_fric;
                    t_sub += rel_eff.cross(f_fric);
                    f_pred += f_fric - w.f_fric;
                    t_pred += up * up.dot(rc.cross(f_fric - w.f_fric));

                    // TIRE WORK for the tire state, J: each friction impulse times the slip speed it acts against, and
                    // the rolling resistance's work. Read only by update_tires, never by the solve.
                    w.e_slide += (jx * (w.omega * radius - vx)).abs() + (jy * vy).abs();
                    w.e_roll += cfg.rolling_resistance_coeff * w.fz * radius * w.omega.abs() * h;

                    // Exact reaction on the wheel (a held wheel's brake takes its share), then rolling resistance
                    // with a sign-preserving zero crossing.
                    w.omega += -((jx - j_held) * radius) / inertia;
                    apply_coulomb(&mut w.omega, cfg.rolling_resistance_coeff * w.fz * radius, inertia, h);

                    w.kappa = kappa;
                    w.tan_alpha = tan_alpha;
                    w.sigma_len = sigma_len;
                    w.mu = mu;
                    w.k_long = k_long;
                    w.f_long = jx / h;
                    w.f_lat = jy / h;
                    // SELF-ALIGNING TORQUE: the side force acts the pneumatic trail behind the contact centre,
                    // a lever that shrinks as the lateral slip nears its peak. + = left turn, like steer_rad.
                    let trail = cfg.pneumatic_trail * (1.0 - sy.abs()).max(0.0);
                    w.m_align = -trail * w.f_lat;
                    w.v_long = vx;
                    w.f_fric = f_fric;
                }
            }

            // --- Aerodynamic drag, INSIDE the substep loop and against the PREDICTED velocity `vp` rather than the
            // tick's opening `v_now`: that makes the drag semi-implicit (evaluated on the substep's start velocity it
            // over-predicts at high speed, a shallow speed oscillation at the top of a straight instead of a clean
            // asymptote), and a vertical aero force has to reach w.fz through the suspension. Applied at the CoM, so a
            // pure force with no moment (a centre of pressure is deliberately not modelled). `|v| * v`: quadratic in
            // magnitude, opposing the direction of travel, zero at rest.
            if aero_k > 0.0 {
                let v_mag = vp.length();
                if v_mag > 0.01 {
                    f_sub -= vp * (aero_k * v_mag * aero_scale);
                }
            }

            // --- Aero elements, here for the same reasons: each one's downforce (along the car's down) and
            // drag (along its back) from the air speed along the car, applied at the element, so its moment pitches
            // the body and the load reaches the wheels through the springs over the following substeps. Forward air
            // only: a car going backwards gets none. The slipstream scales them like the body drag.
            if !aero_lever.is_empty() {
                let u = vp.dot(fwd);
                let mut down_sum = 0.0;
                if u > AERO_MIN_SPEED {
                    let q = 0.5 * AIR_DENSITY * u * u * aero_scale;
                    for i in 0..aero_lever.len() {
                        let down = q * aero_cl_a[i];
                        let f = -up * down - fwd * (q * aero_cd_a[i]);
                        f_sub += f;
                        t_sub += aero_lever[i].cross(f);
                        down_sum += down;
                    }
                }
                self.aero_downforce = down_sum;
            }

            j_lin += f_sub * h;
            j_ang += t_sub * h;
            // Advance the predicted body state (gravity included in the prediction only; the engine integrates the
            // real one).
            vp += (f_sub * inv_mass + gravity) * h;
            wp += inv_inertia * t_sub * h;
        }

        // The tick's impulses as this step's force and torque. A Rapier force lasts until it is reset, so the last
        // tick's is replaced.
        let body = &mut world.bodies[handle];
        body.reset_forces(false);
        body.reset_torques(false);
        body.add_force((j_lin / dt).as_vec3(), true);
        body.add_torque((j_ang / dt).as_vec3(), true);

        // AFTER the wheel forces, deliberately: it damps the chassis without entering this tick's slip calculation.
        self.update_impact_damping(world, handle, dt, up, gravity, w_now, inv_inertia);

        self.update_tires(dt, v_now.length());

        self.write_telemetry(dt, basis, up, fwd, right, com, v_now, w_now);

        // Step cost: measured around everything above; the readout is smoothed, with the worst tick kept separately
        // because the average is exactly what hides a frame drop.
        let us = ticks_usec() - t_start;
        self.step_us_avg =
            if self.step_us_avg <= 0.0 { us } else { self.step_us_avg + (us - self.step_us_avg) * STEP_US_SMOOTHING };
        // Read the peak back BEFORE folding this tick in: a reader can zero it through reset_physics_step_peak()
        // between ticks, and writing our own copy first would swallow that reset.
        let b = &mut self.body_telem;
        self.step_us_peak = b.physics_step_us_peak.max(us);
        b.physics_step_us = self.step_us_avg;
        b.physics_step_us_peak = self.step_us_peak;
        b.substeps = substeps;
    }

    /// Yaw damping for a few frames after a shunt. A side impact injects yaw straight into the rigid body, and the only
    /// thing resisting it is the tire solve, which answers a step in slip angle over a relaxation length: a car that is
    /// trivially pit-manoeuvred. It sits after the substep loop, a torque on the body, so the stabiliser and the tire do
    /// not fight each other in the same tick's slip. YAW ONLY: roll and pitch are load transfer.
    #[allow(clippy::too_many_arguments)]
    fn update_impact_damping(
        &mut self,
        world: &mut PhysicsWorld,
        handle: RigidBodyHandle,
        dt: f64,
        up: DVec3,
        gravity: DVec3,
        w_now: DVec3,
        inv_inertia: DMat3,
    ) {
        self.last_impact_torque = 0.0;
        if !self.suspension.impact_damping_enabled {
            self.impact_timer = 0.0;
            return;
        }
        let decay = self.suspension.impact_decay_time.max(1e-3);

        // --- Arm. Sum only the contacts that are NOT the ground: a bottomed-out chassis or a kerb strike is not a
        // shunt. The last step's contact
        // manifolds of the body's colliders and the normal impulse the solver applied at each of their active points.
        // The normal is classified against TRUE up (from gravity), not the body's up, so the answer does not depend
        // on the car's attitude.
        let ground_dot = self.suspension.impact_ground_normal_dot;
        let world_up = if gravity.length_squared() > 1e-6 { -gravity.normalize() } else { DVec3::Y };
        let mut count = 0;
        let mut impulse_sum = 0.0;
        for &collider in world.bodies[handle].colliders() {
            for pair in world.contact_pairs_with(collider) {
                for m in pair.solver_manifolds() {
                    let n = m.data.normal.as_dvec3();
                    for contact in &m.data.solver_contacts {
                        count += 1;
                        if n.dot(world_up).abs() >= ground_dot {
                            continue; // ground or kerb, not a shunt
                        }
                        if let Some(point) = m.points.get(contact.contact_indices()[0] as usize) {
                            impulse_sum += (point.data.impulse as f64).abs();
                        }
                    }
                }
            }
        }
        if count > 0 && impulse_sum >= self.suspension.impact_impulse_threshold {
            self.impact_timer = decay;
        }

        if self.impact_timer <= 0.0 {
            return;
        }
        self.impact_timer = (self.impact_timer - dt).max(0.0);

        // --- Damp, ramping out with the timer so it fades rather than switching off, about the BODY's up axis: yaw is
        // rotation about the car's own vertical.
        let ramp = self.impact_timer / decay;
        let w_yaw = w_now.dot(up);
        if w_yaw.abs() < 1e-6 || dt <= 0.0 {
            return;
        }
        // Yaw inertia about the CURRENT up axis: the intensity is relative to it (1/s), so one number means the same
        // thing on every car regardless of mass.
        let inv_i_yaw = (inv_inertia * up).dot(up);
        if inv_i_yaw <= 1e-9 {
            return;
        }
        let i_yaw = 1.0 / inv_i_yaw;
        let mut torque = w_yaw * self.suspension.impact_yaw_damping * ramp * i_yaw;
        // Never reverse the rotation it is damping, however large the intensity or the step.
        let t_max = w_yaw.abs() * i_yaw / dt;
        torque = clamp(torque, -t_max, t_max);
        self.last_impact_torque = torque;
        world.bodies[handle].add_torque((-up * torque).as_vec3(), true);
    }

    /// The slipstream cut (the suspension's slipstream_*): two rays from the centre of mass along the velocity, half a
    /// metre either side; each that hits another vehicle counts (1 - distance / range) times that car's speed along
    /// our path over the full speed (at most 1), and the mean of the two times the largest cut is the cut. Off below
    /// SLIPSTREAM_MIN_SPEED, so a parked car casts nothing.
    fn probe_slipstream(&self, world: &PhysicsWorld, body: RigidBodyHandle, com: DVec3, right: DVec3, v: DVec3) -> f64 {
        let range = self.suspension.slipstream_range();
        let cut = self.suspension.slipstream_drag_cut();
        let speed = v.length();
        if range <= 0.0 || cut <= 0.0 || speed < SLIPSTREAM_MIN_SPEED {
            return 0.0;
        }
        let dir = v / speed;
        let full_speed = self.suspension.slipstream_full_speed();
        let query = world.query_pipeline_with_filter(ray_filter(body, self.suspension.slipstream_layer_mask));
        let mut sum = 0.0;
        for side in [-1.0, 1.0] {
            let from = com + right * (SLIPSTREAM_RAY_OFFSET * side);
            let ray = Ray::new(from.as_vec3(), (dir * range).as_vec3());
            let Some((collider, toi)) = query.cast_ray(&ray, 1.0, false) else {
                continue;
            };
            // Only another vehicle counts: a collider on a body spawn made.
            let Some(other) = world.colliders[collider].parent().map(|p| &world.bodies[p]) else {
                continue;
            };
            if other.user_data != RACER_VEHICLE_USER_DATA {
                continue;
            }
            let dist = (dir * range * toi as f64).length();
            let lead_speed = other.linvel().as_dvec3().dot(dir);
            if lead_speed <= 0.0 {
                continue;
            }
            sum += clamp01(1.0 - dist / range) * (lead_speed / full_speed).min(1.0);
        }
        cut * sum * 0.5
    }

    #[allow(clippy::too_many_arguments)]
    fn write_telemetry(
        &mut self,
        dt: f64,
        basis: DMat3,
        up: DVec3,
        fwd: DVec3,
        right: DVec3,
        com: DVec3,
        v: DVec3,
        w_body: DVec3,
    ) {
        let mut total_load = 0.0;
        let mut grounded_count = 0;

        for (i, ax) in self.axles.iter_mut().enumerate() {
            let cfg = &self.suspension.axles[i];
            let travel = cfg.travel;
            let radius = cfg.wheel_radius;
            for w in &mut ax.wheel {
                let t = &mut w.telem;
                t.grounded = w.grounded;
                t.bottomed_out = w.bottomed;
                t.travel_used = w.x;
                t.compression_ratio = if travel > 0.0 { w.x / travel } else { 0.0 };
                t.spring_force = w.f_spring;
                t.damper_force = w.f_damper;
                t.anti_roll_force = w.f_arb;
                t.normal_load = w.fz;
                t.damper_velocity = w.v_damper;
                t.contact_point = w.contact_point;
                t.contact_normal = w.contact_normal;
                t.suspension_axis = -up;
                t.hub_position = w.anchor_world - up * (travel - w.x);

                t.steer_angle_deg = w.steer_rad.to_degrees();
                t.omega = w.omega;
                t.surface_speed = w.omega * radius;
                t.slip_ratio = w.kappa;
                t.slip_angle_deg = w.tan_alpha.atan().to_degrees();
                t.slip_angle_lagged_deg = w.alpha_lag.atan().to_degrees();
                t.sigma = w.sigma_len;
                t.mu = w.mu;
                t.surface = w.surface;
                t.surface_grip = w.surface_grip;
                t.friction_force_long = w.f_long;
                t.friction_force_lat = w.f_lat;
                t.friction_force = w.f_fric;
                // Saturation against the ELLIPTICAL limit surface, not a circle: with long_grip_scale > 1 the
                // longitudinal cap is k * mu * Fz while the lateral cap is mu * Fz.
                let f_cap = w.mu * w.fz;
                t.saturation = if f_cap > 1.0 {
                    let nx = w.f_long / (f_cap * w.k_long);
                    let ny = w.f_lat / f_cap;
                    (nx * nx + ny * ny).sqrt()
                } else {
                    0.0
                };
                t.slipping = w.sigma_len > 1.0;

                t.tire_temperature = w.tire_temp;
                t.tire_pressure = w.tire_pressure;
                t.tire_condition = w.tire_condition;
                t.tire_grip = w.tire_grip;

                t.drive_torque = w.t_drive;
                t.brake_torque = w.t_brake;
                t.diff_torque = w.t_diff;
                t.effective_inertia = w.i_eff;
                t.driven = w.driven;

                total_load += w.fz;
                if w.grounded {
                    grounded_count += 1;
                }
            }
        }

        let b = &mut self.body_telem;
        b.speed = v.length();
        b.velocity = v;
        let inv_basis = basis.transpose();
        b.local_velocity = inv_basis * v;
        b.yaw_rate = w_body.dot(up);
        let accel = (v - self.prev_velocity) / dt;
        let accel_local = inv_basis * accel;
        b.accel_long_g = -accel_local.z / GRAVITY_G;
        b.accel_lat_g = accel_local.x / GRAVITY_G;
        b.accel_vert_g = accel_local.y / GRAVITY_G;
        b.com_world = com;
        b.total_load = total_load;
        b.roll_deg = clamp(right.y, -1.0, 1.0).asin().to_degrees();
        b.pitch_deg = clamp(fwd.y, -1.0, 1.0).asin().to_degrees();
        b.wheels_grounded = grounded_count;
        b.impact_damping_active = self.impact_timer > 0.0;
        b.impact_yaw_torque = self.last_impact_torque;

        // Reported as if there were no drivetrain at all in trailer mode: a trailer's drivetrain is kept for its
        // brakes, and its gear count and ratios describe hardware the solve never touches.
        let dtr = if self.trailer_mode { None } else { self.drivetrain.as_ref() };
        let d = &mut self.drive_telem;
        d.engine_rpm = self.engine_omega * RADS_TO_RPM;
        d.engine_torque = self.last_engine_torque;
        d.engine_power_kw = self.last_engine_torque * self.engine_omega / 1000.0;
        d.throttle_input = self.in_throttle;
        d.throttle_effective = self.pedal_throttle * (1.0 - self.tc_cut) * (1.0 - self.esc_cut);
        d.gear = self.gear;
        d.gear_count = dtr.map_or(0, |d| d.gear_count());
        d.total_ratio = dtr.map_or(0.0, |d| d.total_ratio(self.gear));
        d.clutch_engagement = self.clutch_engagement;
        d.clutch_slip_rpm = (self.engine_omega - self.last_driveline_omega) * RADS_TO_RPM;
        d.clutch_locked = self.clutch_locked;
        d.driveline_rpm = self.last_driveline_omega * RADS_TO_RPM;
        d.shifting = self.shift_timer > 0.0;
        d.automatic = dtr.is_some_and(|d| d.automatic) && !self.manual_mode;
        d.steer_assist_scale = self.last_steer_assist;
        let engine_rpm = d.engine_rpm;
        d.rev_limiting = dtr.and_then(|d| d.engine.as_ref()).is_some_and(|e| e.limiter_scale(engine_rpm) < 0.999);
        self.prev_velocity = v;
    }
}

/// The query of the vehicle's rays (shared by the wheel and slipstream rays): this body excluded, and only the
/// colliders `mask` selects. No sensors: a ray never hits one.
fn ray_filter<'a>(body: RigidBodyHandle, mask: u32) -> QueryFilter<'a> {
    let groups = InteractionGroups::new(Group::ALL, Group::from_bits_truncate(mask), InteractionTestMode::And);
    QueryFilter::default().exclude_rigid_body(body).exclude_sensors().groups(groups)
}

/// The kind of surface a wheel is standing on, through the vehicle's surface cache: the steady state is one
/// lookup; only the first time a given collider is seen is its tag read, then remembered, an untagged collider too.
fn surface_kind_for(
    cache: &mut HashMap<ColliderHandle, SurfaceKind>,
    colliders: &ColliderSet,
    collider: ColliderHandle,
) -> SurfaceKind {
    if let Some(&kind) = cache.get(&collider) {
        return kind;
    }
    let kind = colliders.get(collider).map_or(SurfaceKind::None, racer_surface::kind);
    cache.insert(collider, kind);
    kind
}

fn couple_axles(axles: &mut [AxleState], a: usize, b: usize, lock_torque: f64, h: f64) {
    if lock_torque <= 0.0 {
        return;
    }
    let w_a = (axles[a].wheel[0].omega + axles[a].wheel[1].omega) * 0.5;
    let w_b = (axles[b].wheel[0].omega + axles[b].wheel[1].omega) * 0.5;
    let d = w_a - w_b;
    if d.abs() < 1e-9 {
        return;
    }
    // Carrier inertia: both wheels turn together, so they add.
    let i_a = axles[a].wheel[0].i_eff + axles[a].wheel[1].i_eff;
    let i_b = axles[b].wheel[0].i_eff + axles[b].wheel[1].i_eff;
    if i_a <= 0.0 || i_b <= 0.0 {
        return;
    }
    let i_red = i_a * i_b / (i_a + i_b);
    // The cap is exactly the impulse that equalizes the two carriers, so a LOCKED centre diff converges in one
    // substep and can never overshoot.
    let j = limited_impulse(-sign_of(d) * lock_torque * h, i_red * d.abs());
    let dw_a = j / i_a;
    let dw_b = -j / i_b;
    axles[a].wheel[0].omega += dw_a;
    axles[a].wheel[1].omega += dw_a;
    axles[b].wheel[0].omega += dw_b;
    axles[b].wheel[1].omega += dw_b;
}

fn couple_wheels(ax: &mut AxleState, lock_torque: f64, h: f64) {
    let [l, r] = &mut ax.wheel;
    l.t_diff = 0.0;
    r.t_diff = 0.0;
    if lock_torque <= 0.0 || l.i_eff <= 0.0 || r.i_eff <= 0.0 {
        return;
    }
    let d = l.omega - r.omega;
    if d.abs() < 1e-9 {
        return;
    }
    let i_red = l.i_eff * r.i_eff / (l.i_eff + r.i_eff);
    let j = limited_impulse(-sign_of(d) * lock_torque * h, i_red * d.abs());
    l.omega += j / l.i_eff;
    r.omega -= j / r.i_eff;
    // Equal and opposite by construction.
    l.t_diff = j / h;
    r.t_diff = -j / h;
}

#[cfg(test)]
mod tests {
    use super::super::hatch;
    use super::*;
    use crate::DEFAULT_TICK_RATE;

    /// A world at `rate` ticks per second with a ground slab whose top face is the plane y = 0.
    fn world(rate: f32) -> PhysicsWorld {
        let mut world = PhysicsWorld::new();
        world.integration_parameters.dt = 1.0 / rate;
        let ground = world.insert_body(RigidBodyBuilder::fixed().translation(Vector::new(0.0, -0.5, 0.0)));
        world.insert_collider(ColliderBuilder::cuboid(1000.0, 0.5, 1000.0), Some(ground));
        world
    }

    /// The hatch, its wheels 0.1 m above the ground.
    fn spawn_hatch(world: &mut PhysicsWorld) -> RacerVehicle {
        hatch::spawn(world, Pose::from_translation(Vector::new(0.0, 0.6, 0.0)))
    }

    /// The hatch at `at`, its settings changed by `tune` first.
    fn spawn_hatch_tuned(
        world: &mut PhysicsWorld,
        at: Vector,
        tune: impl FnOnce(&mut RacerSuspension, &mut RacerAssists),
    ) -> RacerVehicle {
        hatch::spawn_tuned(world, Pose::from_translation(at), tune)
    }

    fn tick(car: &mut RacerVehicle, world: &mut PhysicsWorld, seconds: f64) {
        let ticks = (seconds / world.integration_parameters.dt as f64).round() as usize;
        for _ in 0..ticks {
            car.integrate_forces(world);
            world.step();
        }
    }

    fn rb<'a>(car: &RacerVehicle, world: &'a PhysicsWorld) -> &'a RigidBody {
        &world.bodies[car.body().unwrap()]
    }

    fn position(car: &RacerVehicle, world: &PhysicsWorld) -> DVec3 {
        rb(car, world).translation().as_dvec3()
    }

    fn velocity(car: &RacerVehicle, world: &PhysicsWorld) -> DVec3 {
        rb(car, world).linvel().as_dvec3()
    }

    /// The car's forward axis (-Z) in world space.
    fn forward(car: &RacerVehicle, world: &PhysicsWorld) -> DVec3 {
        -(rb(car, world).rotation().as_dquat() * DVec3::Z)
    }

    fn grounded_wheels(car: &RacerVehicle) -> usize {
        car.axles.iter().flat_map(|a| &a.wheel).filter(|w| w.grounded).count()
    }

    #[test]
    fn hatch_settles_on_its_suspension_and_stays_still() {
        for rate in [DEFAULT_TICK_RATE, 120.0] {
            let mut world = world(rate);
            let mut car = spawn_hatch(&mut world);
            tick(&mut car, &mut world, 3.0);
            let p0 = position(&car, &world);
            tick(&mut car, &mut world, 2.0);
            let p1 = position(&car, &world);
            let v = velocity(&car, &world).length();
            let x: Vec<f64> = car.axles.iter().flat_map(|a| &a.wheel).map(|w| w.x).collect();
            println!(
                "settle @{rate} Hz: body y {:.4} m, drift over 2 s {:.5} m, speed {:.5} m/s, \
                 strokes {:.4?} m, rpm {:.0}",
                p1.y,
                (p1 - p0).length(),
                v,
                x,
                car.engine_rpm()
            );
            assert_eq!(grounded_wheels(&car), 4);
            assert!(x.iter().all(|&x| x > 0.02 && x < 0.15), "strokes {x:?}");
            assert!((p1 - p0).length() < 0.005, "drift {}", (p1 - p0).length());
            assert!(v < 0.01, "speed {v}");
        }
    }

    #[test]
    fn throttle_accelerates_forward() {
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch(&mut world);
        tick(&mut car, &mut world, 2.0);
        let p0 = position(&car, &world);
        car.set_input(1.0, 0.0, 0.0, 0.0);
        let mut v_at = Vec::new();
        for _ in 0..8 {
            tick(&mut car, &mut world, 1.0);
            v_at.push(velocity(&car, &world).dot(forward(&car, &world)));
        }
        let p1 = position(&car, &world);
        println!(
            "throttle: forward speed after 1..8 s {:.2?} m/s, moved {:.2?} m, gear {}, rpm {:.0}",
            v_at,
            p1 - p0,
            car.gear(),
            car.engine_rpm()
        );
        assert!(v_at[0] > 3.0, "{v_at:?}");
        assert!(v_at.windows(2).all(|w| w[1] > w[0]), "{v_at:?}");
        assert!(v_at[7] > 25.0, "{v_at:?}");
        assert!(car.gear() >= 3, "gear {}", car.gear());
        // Forward is -Z, and the car stays on its line.
        assert!(p1.z - p0.z < -100.0 && (p1.x - p0.x).abs() < 1.0, "{:?}", p1 - p0);
    }

    #[test]
    fn brake_stops_the_car() {
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch(&mut world);
        tick(&mut car, &mut world, 2.0);
        car.set_input(1.0, 0.0, 0.0, 0.0);
        tick(&mut car, &mut world, 4.0);
        let v0 = velocity(&car, &world).dot(forward(&car, &world));
        let p0 = position(&car, &world);
        // Full brake down to the standstill speed: below it the same pedal selects reverse
        // (brake-to-reverse), so the car is then held at half pedal, which does not.
        car.set_input(0.0, 1.0, 0.0, 0.0);
        let mut t = 0.0;
        while velocity(&car, &world).dot(forward(&car, &world)) >= STANDSTILL_SPEED {
            tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
            t += 1.0 / DEFAULT_TICK_RATE as f64;
            assert!(t < 10.0, "not stopped");
        }
        let d = (position(&car, &world) - p0).length();
        car.set_input(0.0, 0.5, 0.0, 0.0);
        tick(&mut car, &mut world, 2.0);
        let v = velocity(&car, &world).length();
        println!(
            "brake: from {v0:.2} m/s to {STANDSTILL_SPEED} m/s in {t:.3} s over {d:.2} m ({:.2} m/s^2), \
             then {v:.5} m/s after 2 s held, gear {}",
            (v0 - STANDSTILL_SPEED) / t,
            car.gear()
        );
        assert!(v0 > 15.0);
        assert!(t < 4.0, "{t}");
        assert!(v < 0.01, "{v}");
        assert_eq!(car.gear(), 1);
    }

    #[test]
    fn steering_turns_to_the_correct_side() {
        for (steer, side) in [(1.0, "left"), (-1.0, "right")] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch(&mut world);
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            tick(&mut car, &mut world, 2.0);
            let v0 = velocity(&car, &world).dot(forward(&car, &world));
            car.set_input(0.3, 0.0, steer, 0.0);
            tick(&mut car, &mut world, 1.0);
            let yaw_rate = rb(&car, &world).angvel().y as f64;
            let fwd = forward(&car, &world);
            let heading_deg = (-fwd.x).atan2(-fwd.z).to_degrees();
            println!(
                "steer {steer:+} at {v0:.2} m/s: after 1 s yaw rate {yaw_rate:+.3} rad/s, \
                 heading {heading_deg:+.1} deg (+ = left), front left wheel steer {:+.2} deg",
                car.axles[0].wheel[0].steer_rad.to_degrees()
            );
            // + steer is a LEFT turn: positive yaw about +Y, the heading swinging from -Z toward -X.
            assert!(yaw_rate * steer > 0.2, "{side}: yaw rate {yaw_rate}");
            assert!(heading_deg * steer > 10.0, "{side}: heading {heading_deg}");
        }
    }

    #[test]
    fn wheel_rays_ignore_sensors() {
        // A sensor slab across the wheel rays, its top at y = 0.4 (the rays of the car spawned 0.1 m up end above the
        // ground at y = 0): the wheel rays never hit a sensor.
        let mut world = world(DEFAULT_TICK_RATE);
        let slab = world.insert_body(RigidBodyBuilder::fixed().translation(Vector::new(0.0, -0.1, 0.0)));
        world.insert_collider(ColliderBuilder::cuboid(1000.0, 0.5, 1000.0).sensor(true), Some(slab));
        let mut car = spawn_hatch(&mut world);
        // The broad phase knows the colliders after a step.
        world.step();
        car.integrate_forces(&mut world);
        assert_eq!(grounded_wheels(&car), 0);
    }

    #[test]
    fn reset_puts_the_car_back_at_rest() {
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch(&mut world);
        tick(&mut car, &mut world, 2.0);
        car.set_input(1.0, 0.0, 0.5, 0.0);
        tick(&mut car, &mut world, 4.0);
        let moved = position(&car, &world);
        let target = Pose::from_parts(Vector::new(10.0, 0.6, -5.0), Rotation::from_rotation_y(0.5));
        car.reset_to(target);
        car.set_input(0.0, 0.0, 0.0, 0.0);
        // The reset happens on the next tick, before the step.
        car.integrate_forces(&mut world);
        let p = position(&car, &world);
        let v = velocity(&car, &world).length();
        let omegas: Vec<f64> = car.axles.iter().flat_map(|a| &a.wheel).map(|w| w.omega).collect();
        assert_eq!(p, target.translation.as_dvec3());
        assert_eq!(v, 0.0);
        assert!(omegas.iter().all(|&w| w == 0.0));
        assert_eq!((car.gear(), car.axles[0].steer_rad), (1, 0.0));
        assert!((car.engine_rpm() - 850.0).abs() < 1e-9);
        world.step();
        tick(&mut car, &mut world, 3.0);
        let p1 = position(&car, &world);
        let fwd = forward(&car, &world);
        println!(
            "reset: from {moved:.2?} to {:.2?}; 3 s later at {p1:.3?}, speed {:.5} m/s, heading {:.3} rad",
            target.translation,
            velocity(&car, &world).length(),
            (-fwd.x).atan2(-fwd.z)
        );
        assert_eq!(grounded_wheels(&car), 4);
        assert!((p1.x - 10.0).abs() < 0.05 && (p1.z + 5.0).abs() < 0.05, "{p1:?}");
        assert!(velocity(&car, &world).length() < 0.01);
        assert!(((-fwd.x).atan2(-fwd.z) - 0.5).abs() < 0.01);
    }

    fn forward_speed(car: &RacerVehicle, world: &PhysicsWorld) -> f64 {
        velocity(car, world).dot(forward(car, world))
    }

    /// Driving slip velocity of the front (driven) wheels, m/s: omega * r - v_long, the mean of the two.
    fn front_drive_slip(car: &RacerVehicle) -> f64 {
        let r = car.suspension.axles[0].wheel_radius;
        car.axles[0].wheel.iter().map(|w| w.omega * r - w.v_long).sum::<f64>() / 2.0
    }

    #[test]
    fn traction_control_limits_wheelspin_on_a_hard_launch() {
        // Low grip (grip scale 0.4, a wet road) so a full-throttle launch spins the front wheels.
        let mut out = Vec::new();
        for tc in [Level::Low, Level::Off] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |_, a| a.traction_control = tc);
            car.set_grip_scale(0.4);
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            let (mut sum, mut peak, mut tc_seen) = (0.0, 0.0_f64, false);
            let n = 120;
            for _ in 0..n {
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
                let s = front_drive_slip(&car);
                sum += s;
                peak = peak.max(s);
                tc_seen |= car.drivetrain_telemetry().is_tc_active();
            }
            let v = forward_speed(&car, &world);
            println!(
                "TC {tc:?}: over the first 2 s mean front slip {:.2} m/s, peak {peak:.2} m/s, speed {v:.2} m/s, \
                 TC seen active {tc_seen}",
                sum / n as f64
            );
            out.push((sum / n as f64, peak, tc_seen));
        }
        let (on, off) = (out[0], out[1]);
        assert!(on.2 && !off.2);
        assert!(on.0 < 0.5 * off.0, "mean slip {} vs {}", on.0, off.0);
        assert!(on.1 < off.1, "peak slip {} vs {}", on.1, off.1);
    }

    #[test]
    fn abs_keeps_the_wheels_from_locking_under_full_brake() {
        // Low grip (grip scale 0.4) so the full pedal locks the front wheels without ABS.
        let mut out = Vec::new();
        for abs in [Level::Low, Level::Off] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |_, a| a.abs_control = abs);
            car.set_grip_scale(0.4);
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            tick(&mut car, &mut world, 6.0);
            let v0 = forward_speed(&car, &world);
            car.set_input(0.0, 1.0, 0.0, 0.0);
            // One second of full brake: count the ticks a front wheel turns at under 10 % of the road speed.
            let (mut locked, mut abs_seen) = (0, false);
            let r = car.suspension.axles[0].wheel_radius;
            for _ in 0..60 {
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
                let v = forward_speed(&car, &world);
                if car.axles[0].wheel.iter().any(|w| w.omega * r < 0.1 * v) {
                    locked += 1;
                }
                abs_seen |= car.drivetrain_telemetry().is_abs_active();
            }
            let v1 = forward_speed(&car, &world);
            println!(
                "ABS {abs:?}: braking from {v0:.2} m/s, a front wheel locked on {locked} of 60 ticks, {v1:.2} m/s after \
                 1 s, ABS seen active {abs_seen}"
            );
            out.push((locked, abs_seen, v0 - v1));
        }
        let (on, off) = (out[0], out[1]);
        assert!(on.1 && !off.1);
        assert!(off.0 >= 10, "without ABS locked {} ticks", off.0);
        assert_eq!(on.0, 0, "with ABS locked {} ticks", on.0);
    }

    #[test]
    fn esc_acts_in_an_induced_slide() {
        // At speed, full lock with the handbrake pulled for half a second (the rear lets go), then the handbrake off
        // and the lock held: the ESC brakes a wheel against the rotation.
        let mut out = Vec::new();
        for esc in [Level::Low, Level::Off] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |_, a| a.stability_control = esc);
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            tick(&mut car, &mut world, 5.0);
            let v0 = forward_speed(&car, &world);
            let (mut peak_yaw, mut peak_beta, mut esc_seen, mut esc_brake) = (0.0_f64, 0.0_f64, false, 0.0_f64);
            for k in 0..120 {
                car.set_input(0.3, 0.0, 1.0, if k < 30 { 1.0 } else { 0.0 });
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
                let b = car.body_telemetry();
                let lv = b.local_velocity();
                peak_yaw = peak_yaw.max(b.yaw_rate().abs());
                peak_beta = peak_beta.max(lv.x.atan2((-lv.z).abs().max(1.0)).to_degrees().abs());
                esc_seen |= car.drivetrain_telemetry().is_esc_active();
                esc_brake = esc_brake.max(car.esc_torque);
            }
            println!(
                "ESC {esc:?}: slide from {v0:.2} m/s: peak yaw rate {peak_yaw:.3} rad/s, peak body slip angle \
                 {peak_beta:.1} deg, ESC seen active {esc_seen}, peak ESC brake {esc_brake:.0} N*m"
            );
            out.push((peak_yaw, peak_beta, esc_seen, esc_brake));
        }
        let (on, off) = (out[0], out[1]);
        assert!(on.2 && !off.2 && on.3 > 100.0 && off.3 == 0.0);
        assert!(on.1 < off.1, "peak slip angle {} vs {}", on.1, off.1);
    }

    #[test]
    fn aero_drag_and_downforce() {
        // The body drag lowers the speed a full-throttle run reaches, and while coasting it takes the speed it should:
        // aero_drag_coef * v^2 / mass per second more than without it.
        let mut runs = Vec::new();
        for coef in [0.0, 0.3] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car =
                spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |s, _| s.set_aero_drag_coef(coef));
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            tick(&mut car, &mut world, 8.0);
            let v_top = forward_speed(&car, &world);
            // Coasting in neutral, so no engine braking: what is left is rolling resistance and the drag.
            car.set_input(0.0, 0.0, 0.0, 0.0);
            car.set_gear(0);
            // The drag's own share of the coasting loss, by the formula, from this run's speeds. The rolling wheels
            // slow with the car, so the mass it decelerates is the body's plus each wheel's inertia / r^2.
            let wheels: f64 =
                car.suspension.axles.iter().map(|a| 2.0 * a.wheel_inertia() / (a.wheel_radius * a.wheel_radius)).sum();
            let m_eff = 1050.0 + wheels;
            let mut drag_dv = 0.0;
            for _ in 0..(2.0 * DEFAULT_TICK_RATE) as usize {
                let v = velocity(&car, &world).length();
                drag_dv += coef * v * v / m_eff / DEFAULT_TICK_RATE as f64;
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
            }
            let v_coast = forward_speed(&car, &world);
            println!(
                "aero drag coef {coef}: {v_top:.3} m/s after 8 s at full throttle, then {v_coast:.3} m/s after 2 s \
                 coasting in neutral (lost {:.3} m/s; the formula's drag share {drag_dv:.3} m/s)",
                v_top - v_coast
            );
            runs.push((v_top, v_top - v_coast, drag_dv));
        }
        let (none, drag) = (runs[0], runs[1]);
        assert!(drag.0 < none.0 - 0.5, "{runs:?}");
        let extra = drag.1 - none.1;
        assert!((extra - drag.2).abs() < 0.05 * drag.2, "extra loss {extra} vs {}", drag.2);

        // A wing of 1 m^2 at 7 deg: downforce 0.5 * rho * u^2 * cl * A at the speed along the car.
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |s, _| {
            let mut wing = RacerAeroElement::default();
            wing.position = [0.0, 0.8, 1.6];
            wing.set_area(1.0);
            wing.angle_deg = 7.0;
            s.aero_elements = vec![wing];
        });
        tick(&mut car, &mut world, 2.0);
        assert_eq!(car.aero_downforce(), 0.0);
        car.set_input(1.0, 0.0, 0.0, 0.0);
        tick(&mut car, &mut world, 8.0);
        let u = forward_speed(&car, &world);
        let (cl, _) = RacerAeroElement::coefficients(7.0);
        let expected = 0.5 * AIR_DENSITY * u * u * cl;
        let load = car.body_telemetry().total_load();
        let weight = 1050.0 * 9.81;
        println!(
            "wing: at {u:.2} m/s downforce {:.1} N (expected {expected:.1} N), wheel loads {load:.0} N = weight \
             {weight:.0} N + {:.0} N",
            car.aero_downforce(),
            load - weight
        );
        assert!((car.aero_downforce() - expected).abs() < 0.02 * expected);
        assert!(expected > 200.0);
        assert!((load - weight - expected).abs() < 0.25 * expected);
    }

    #[test]
    fn slipstream_behind_another_car() {
        // Two cars on one line, the leader 8 m ahead, both at full throttle: the follower's rays hit the leader.
        let mut world = world(DEFAULT_TICK_RATE);
        let mut leader = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, -8.0), |_, _| {});
        let mut follower = spawn_hatch(&mut world);
        for car in [&mut leader, &mut follower] {
            car.set_input(1.0, 0.0, 0.0, 0.0);
        }
        let mut peak = 0.0_f64;
        for _ in 0..(5.0 * DEFAULT_TICK_RATE) as usize {
            leader.integrate_forces(&mut world);
            follower.integrate_forces(&mut world);
            world.step();
            peak = peak.max(follower.slipstream());
            assert_eq!(leader.slipstream(), 0.0);
        }
        let gap = (position(&leader, &world) - position(&follower, &world)).length();
        println!(
            "slipstream: follower {:.2} m/s, gap {gap:.2} m, cut {:.3} (peak {peak:.3}), leader {:.3}",
            forward_speed(&follower, &world),
            follower.slipstream(),
            leader.slipstream()
        );
        assert!(follower.slipstream() > 0.05 && follower.slipstream() <= 0.4);
    }

    #[test]
    fn a_low_grip_surface_lengthens_the_braking_distance() {
        let mut out = Vec::new();
        for kind in [SurfaceKind::Asphalt, SurfaceKind::Grass] {
            let mut world = world(DEFAULT_TICK_RATE);
            let ground = world.colliders.iter().next().unwrap().0;
            racer_surface::set_kind(&mut world.colliders[ground], kind);
            let mut car = spawn_hatch(&mut world);
            tick(&mut car, &mut world, 2.0);
            car.set_input(1.0, 0.0, 0.0, 0.0);
            while forward_speed(&car, &world) < 15.0 {
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
            }
            let fl = car.wheel_telemetry(0, 0).unwrap();
            assert_eq!((fl.surface(), fl.surface_grip()), (kind, if kind == SurfaceKind::Grass { 0.5 } else { 1.0 }));
            let v0 = forward_speed(&car, &world);
            let p0 = position(&car, &world);
            car.set_input(0.0, 1.0, 0.0, 0.0);
            while forward_speed(&car, &world) >= STANDSTILL_SPEED {
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
            }
            let d = (position(&car, &world) - p0).length();
            println!("surface {kind:?}: braking from {v0:.2} m/s to {STANDSTILL_SPEED} m/s over {d:.2} m");
            out.push(d);
        }
        assert!(out[1] > 1.1 * out[0], "{out:?}");
    }

    #[test]
    fn tire_state_evolves_only_when_its_switches_are_on() {
        let mut out = Vec::new();
        for auto in [false, true] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |_, a| {
                a.traction_control = Level::Off;
                a.abs_control = Level::Off;
            });
            car.set_tire_temperature_auto(auto);
            car.set_tire_wear_auto(auto);
            let start = (car.tire_temperatures(), car.tire_pressures(), car.tire_conditions());
            tick(&mut car, &mut world, 1.0);
            // Wheelspin off the line, then a locked-wheel stop.
            car.set_input(1.0, 0.0, 0.0, 0.0);
            tick(&mut car, &mut world, 4.0);
            car.set_input(0.0, 1.0, 0.0, 0.0);
            tick(&mut car, &mut world, 1.5);
            let end = (car.tire_temperatures(), car.tire_pressures(), car.tire_conditions());
            let grip = car.wheel_telemetry(0, 0).unwrap().tire_grip();
            println!(
                "tire auto {auto}: temps {:.3?} -> {:.3?} deg C, pressures {:.4?} -> {:.4?} bar, conditions {:.7?}, \
                 front left grip {grip:.5}",
                start.0, end.0, start.1, end.1, end.2
            );
            out.push((start, end, grip));
        }
        let (off, on) = (&out[0], &out[1]);
        // Off: the start state, untouched (90 deg C, the optimum pressure, new), and the grip exactly 1.
        assert_eq!(off.0, off.1);
        assert!(off.1.0.iter().all(|&t| t == 90.0) && off.1.2.iter().all(|&c| c == 1.0) && off.2 == 1.0);
        // On: every wheel's temperature and pressure moved, the driven wheels heated, every tire wore a little.
        assert!(on.1.0.iter().zip(&on.0.0).all(|(a, b)| a != b));
        assert!(on.1.1.iter().zip(&on.0.1).all(|(a, b)| a != b));
        assert!(on.1.0[0] > 90.0 && on.1.0[1] > 90.0);
        assert!(on.1.2.iter().all(|&c| c < 1.0 && c > 0.99));
        assert!(on.2 < 1.0);

        // Set by hand, the state stays where it was put with the switches off, and its grip follows.
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch(&mut world);
        car.set_tire_temperatures(&[115.0, 115.0]);
        car.set_tire_conditions(&[1.0, 1.0, 0.5]);
        tick(&mut car, &mut world, 1.0);
        assert_eq!(car.tire_temperatures(), [115.0, 115.0, 90.0, 90.0]);
        assert_eq!(car.tire_conditions(), [1.0, 1.0, 0.5, 1.0]);
        let g: Vec<f64> = (0..4).map(|i| car.wheel_telemetry(i / 2, i % 2).unwrap().tire_grip()).collect();
        println!("tire set by hand: grips {g:.4?}");
        assert!(g[0] < 1.0 && g[2] < 1.0 && g[3] == 1.0);
        // A reset puts the start state back.
        car.reset_to(Pose::from_translation(Vector::new(0.0, 0.6, 0.0)));
        car.integrate_forces(&mut world);
        assert_eq!(car.tire_temperatures(), [90.0; 4]);
        assert_eq!(car.tire_conditions(), [1.0; 4]);
    }

    #[test]
    fn telemetry_reports_sensible_values() {
        let mut world = world(DEFAULT_TICK_RATE);
        let mut car = spawn_hatch(&mut world);
        tick(&mut car, &mut world, 3.0);
        let weight = 1050.0 * 9.81;
        {
            let b = car.body_telemetry();
            let d = car.drivetrain_telemetry();
            let fl = car.wheel_telemetry(0, 0).unwrap();
            println!(
                "telemetry at rest: load {:.1} N (weight {weight:.1} N), grounded {}, speed {:.5} m/s, roll {:.3} deg, \
                 pitch {:.3} deg, substeps {}, step {:.1} us (peak {:.1} us), rpm {:.0}, gear {}/{}, front left travel \
                 {:.4} m, load {:.1} N",
                b.total_load(),
                b.wheels_grounded(),
                b.speed(),
                b.roll_deg(),
                b.pitch_deg(),
                b.substeps(),
                b.physics_step_us(),
                b.physics_step_us_peak(),
                d.engine_rpm(),
                d.gear(),
                d.gear_count(),
                fl.travel_used(),
                fl.normal_load()
            );
            assert!((b.total_load() - weight).abs() < 0.01 * weight);
            assert_eq!((b.wheels_grounded(), b.substeps(), d.gear(), d.gear_count()), (4, 4, 1, 5));
            assert!(b.speed() < 0.01 && b.roll_deg().abs() < 0.1 && b.pitch_deg().abs() < 1.0);
            assert!(b.physics_step_us() > 0.0 && b.physics_step_us_peak() >= b.physics_step_us());
            assert!((d.engine_rpm() - car.engine_rpm()).abs() < 1e-9);
            assert!(fl.is_grounded() && fl.contact_normal().y > 0.99 && fl.suspension_axis().y < -0.99);
            assert!(!d.is_tc_active() && !d.is_abs_active() && !d.is_esc_active() && !b.is_impact_damping_active());
        }
        car.body_telemetry_mut().reset_physics_step_peak();
        assert_eq!(car.body_telemetry().physics_step_us_peak(), 0.0);

        car.set_input(1.0, 0.0, 0.0, 0.0);
        tick(&mut car, &mut world, 1.0);
        {
            let b = car.body_telemetry();
            let d = car.drivetrain_telemetry();
            let fl = car.wheel_telemetry(0, 0).unwrap();
            let rl = car.wheel_telemetry(1, 0).unwrap();
            println!(
                "telemetry on throttle: {:.2} m/s, accel {:.3} g, pitch {:.3} deg, rpm {:.0}, torque {:.1} N*m, \
                 {:.1} kW, throttle {} -> {:.3}, gear {} ratio {:.3}, clutch {:.2} locked {}, front left drive \
                 {:.1} N*m slip {:.4} omega {:.2} rad/s, rear left drive {:.1} N*m",
                b.speed(),
                b.accel_long_g(),
                b.pitch_deg(),
                d.engine_rpm(),
                d.engine_torque(),
                d.engine_power_kw(),
                d.throttle_input(),
                d.throttle_effective(),
                d.gear(),
                d.total_ratio(),
                d.clutch_engagement(),
                d.is_clutch_locked(),
                fl.drive_torque(),
                fl.slip_ratio(),
                fl.omega(),
                rl.drive_torque()
            );
            assert!(b.accel_long_g() > 0.2 && b.local_velocity().z < -3.0);
            assert!(d.engine_torque() > 0.0 && d.engine_power_kw() > 0.0 && d.throttle_input() == 1.0);
            assert!(fl.is_driven() && fl.drive_torque() > 0.0 && fl.slip_ratio() > 0.0 && fl.surface_speed() > 0.0);
            assert!(!rl.is_driven() && rl.drive_torque() == 0.0);
            // Squat: the car pitches nose up under acceleration.
            assert!(b.pitch_deg() > 0.0);
        }

        car.set_input(0.0, 1.0, 0.0, 0.0);
        tick(&mut car, &mut world, 0.5);
        let b = car.body_telemetry();
        let fl = car.wheel_telemetry(0, 0).unwrap();
        println!(
            "telemetry on brake: accel {:.3} g, pitch {:.3} deg, front left brake {:.0} N*m load {:.0} N, rear left \
             load {:.0} N",
            b.accel_long_g(),
            b.pitch_deg(),
            fl.brake_torque(),
            fl.normal_load(),
            car.wheel_telemetry(1, 0).unwrap().normal_load()
        );
        assert!(b.accel_long_g() < -0.5 && b.pitch_deg() < 0.0);
        assert!(fl.brake_torque() > 1000.0 && fl.normal_load() > car.wheel_telemetry(1, 0).unwrap().normal_load());
        assert!(car.wheel_telemetry(2, 0).is_none() && car.wheel_telemetry(0, 2).is_none());
    }

    #[test]
    fn impact_damping_after_a_side_hit() {
        // A 300 kg box at 15 m/s into the car's right side behind the rear axle: the hit yaws the car. With impact
        // damping the yaw rate it leaves is damped for impact_decay_time.
        let mut out = Vec::new();
        for enabled in [true, false] {
            let mut world = world(DEFAULT_TICK_RATE);
            let mut car = spawn_hatch_tuned(&mut world, Vector::new(0.0, 0.6, 0.0), |s, _| {
                s.impact_damping_enabled = enabled;
            });
            tick(&mut car, &mut world, 2.0);
            let box_body =
                RigidBodyBuilder::dynamic().translation(Vector::new(3.0, 0.6, 1.3)).linvel(Vector::new(-15.0, 0.0, 0.0));
            world.insert(box_body, ColliderBuilder::cuboid(0.4, 0.4, 0.4).mass(300.0));
            let (mut active, mut peak_torque, mut yaw_at_hit) = (false, 0.0_f64, 0.0);
            let mut yaw = Vec::new();
            for _ in 0..60 {
                tick(&mut car, &mut world, 1.0 / DEFAULT_TICK_RATE as f64);
                let b = car.body_telemetry();
                if b.is_impact_damping_active() && !active {
                    yaw_at_hit = rb(&car, &world).angvel().y as f64;
                }
                active |= b.is_impact_damping_active();
                peak_torque = peak_torque.max(b.impact_yaw_torque().abs());
                yaw.push(rb(&car, &world).angvel().y as f64);
            }
            let peak_yaw = yaw.iter().fold(0.0_f64, |m, y| m.max(y.abs()));
            let mean_yaw = yaw.iter().map(|y| y.abs()).sum::<f64>() / yaw.len() as f64;
            println!(
                "impact damping {enabled}: armed {active}, peak torque {peak_torque:.0} N*m, yaw rate when armed \
                 {yaw_at_hit:+.3}, peak {peak_yaw:.3} rad/s, mean |yaw rate| over 1 s {mean_yaw:.3} rad/s, after 0.5 s \
                 {:+.3} rad/s, after 1 s {:+.3} rad/s",
                yaw[29], yaw[59]
            );
            out.push((active, peak_torque, peak_yaw, mean_yaw));
        }
        let (on, off) = (out[0], out[1]);
        assert!(on.0 && on.1 > 0.0 && !off.0 && off.1 == 0.0);
        assert!(off.2 > 0.5, "the hit does not yaw the car: {}", off.2);
        assert!(on.3 < 0.85 * off.3, "mean yaw rate {} vs {}", on.3, off.3);
    }

    #[test]
    fn wheel_rays_ignore_a_collider_they_start_inside() {
        // A thin solid slab, y 0.8..1.0, around the wheel rays' origins (about 0.94 for the car spawned 0.45 m up, the
        // rays ending 5 cm under the ground): its far face is not ground, and the rays find the ground under it. The
        // car has no hull, so the slab does not push it.
        let mut world = world(DEFAULT_TICK_RATE);
        let slab = world.insert_body(RigidBodyBuilder::fixed().translation(Vector::new(0.0, 0.9, 0.0)));
        world.insert_collider(ColliderBuilder::cuboid(1000.0, 0.1, 1000.0), Some(slab));
        let (suspension, drivetrain, assists) = hatch::settings();
        let mut car = RacerVehicle::new(suspension, Some(drivetrain), Some(assists));
        car.set_inertia_box(&mut world, DVec3::new(2.273969, 1.5928974, 3.2959895));
        car.spawn(
            &mut world,
            Pose::from_translation(Vector::new(0.0, 0.45, 0.0)),
            1050.0,
            DVec3::new(0.0, 0.0, -0.34171495),
        );
        // The broad phase knows the colliders after a step.
        world.step();
        car.integrate_forces(&mut world);
        let hits: Vec<(f64, f64)> =
            car.axles.iter().flat_map(|a| &a.wheel).map(|w| (w.contact_point.y, w.contact_normal.y)).collect();
        println!("rays from inside a slab: contact y and normal y per wheel {hits:.4?}");
        assert_eq!(grounded_wheels(&car), 4);
        assert!(hits.iter().all(|&(y, ny)| y.abs() < 1e-4 && ny > 0.999), "{hits:?}");
    }
}
