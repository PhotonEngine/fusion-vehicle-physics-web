//! The simulation: a Rapier world that the page creates and steps through wasm-bindgen, with the vehicles in it.

mod setup;
pub mod vehicle;

use rapier3d::prelude::*;
use wasm_bindgen::prelude::*;

pub use setup::VehicleSetup;
use vehicle::racer_settings::{SURFACE_KIND_MAX, SurfaceKind};
use vehicle::racer_telemetry::RacerWheelTelemetry;
use vehicle::racer_vehicle::{RacerVehicle, STEP_US_SMOOTHING, ticks_usec};

/// The default physics ticks per second, which is also Rapier's own default (`IntegrationParameters::dt` is
/// 1/60).
pub const DEFAULT_TICK_RATE: f32 = 60.0;

/// A Rapier world with the fixed colliders the page adds (the track) and the vehicles.
///
/// A vehicle is an index, from `add_vehicle`, in the order they were added. A bad index is a bug: it panics, so the
/// call throws. The wheel arrays go axle by axle, left then right: FL, FR, RL, RR. Axes are Rapier's and
/// three.js's: Y up, forward is -Z, right is +X.
#[wasm_bindgen]
pub struct Sim {
    world: PhysicsWorld,
    vehicles: Vec<RacerVehicle>,
    /// The world step's cost, µs, smoothed like the vehicle's (`step_us_avg`).
    world_step_us_avg: f64,
}

#[wasm_bindgen]
impl Sim {
    /// An empty world: no ground until the page adds one (`add_mesh_collider`, `add_box_collider`).
    #[wasm_bindgen(constructor)]
    pub fn new() -> Sim {
        let mut world = PhysicsWorld::new();
        world.integration_parameters.dt = 1.0 / DEFAULT_TICK_RATE;
        Sim { world, vehicles: Vec::new(), world_step_us_avg: 0.0 }
    }

    // The fixed colliders: the track, built from the mesh data the page's loader has. Each is placed by a glTF
    // node's transform: scaled by `(sx, sy, sz)`, rotated by the quaternion, then moved to `(x, y, z)`. A value that
    // is not finite, or a scale that is not above 0, is refused with an error (it throws) and adds nothing.

    /// Adds a fixed triangle-mesh collider: `vertices` `[x, y, z, ...]` in the mesh's own space, `indices` three per
    /// triangle (a `Uint32Array`), wound counter-clockwise seen from the side the car meets (glTF's
    /// front face: up for a road, outward for an obstacle). The car's hull collides with that side only; the wheel rays
    /// hit either side. `kind` is the surface kind the wheels read (`SurfaceKind`: 0 none, 1 asphalt, 2 gravel,
    /// 3 grass, 4 sand).
    pub fn add_mesh_collider(
        &mut self,
        vertices: &[f32],
        indices: &[u32],
        kind: u32,
        x: f32,
        y: f32,
        z: f32,
        qx: f32,
        qy: f32,
        qz: f32,
        qw: f32,
        sx: f32,
        sy: f32,
        sz: f32,
    ) -> Result<(), String> {
        if kind as usize >= SURFACE_KIND_MAX {
            return Err(format!("surface kind {kind} is not one of 0..{}", SURFACE_KIND_MAX - 1));
        }
        if vertices.len() % 3 != 0 || indices.len() % 3 != 0 || indices.is_empty() {
            return Err(format!(
                "{} vertex numbers and {} indices: both must be whole triangles' worth, and there must be one",
                vertices.len(),
                indices.len()
            ));
        }
        let pose = checked_pose(&[x, y, z, qx, qy, qz, qw], [sx, sy, sz])?;
        if vertices.iter().any(|v| !v.is_finite()) {
            return Err("a vertex is not finite".into());
        }
        let count = vertices.len() / 3;
        if let Some(i) = indices.iter().find(|&&i| i as usize >= count) {
            return Err(format!("index {i} is past the {count} vertices"));
        }
        let scale = Vector::new(sx, sy, sz);
        let vertices = vertices.chunks(3).map(|v| Vector::new(v[0], v[1], v[2]) * scale).collect();
        let indices = indices.chunks(3).map(|t| [t[0], t[1], t[2]]).collect();
        // FIX_INTERNAL_EDGES (with the duplicate vertices it merges, so neighbours share their edges) keeps a box
        // sliding across the mesh from catching on the edges between flat triangles; it makes contacts one-sided. A
        // triangle of zero area is never hit by a ray and gets no normal cone, so the hull can still touch it, as a
        // segment, from either side.
        let collider = ColliderBuilder::trimesh_with_flags(vertices, indices, TriMeshFlags::FIX_INTERNAL_EDGES)
            .map_err(|e| e.to_string())?
            .position(pose)
            .build();
        self.insert_fixed(collider, kind);
        Ok(())
    }

    /// Adds a fixed box collider of half-sizes `(hx, hy, hz)`, centred at the pose (the scale already in the
    /// half-sizes), with no surface kind. A flat test ground is one: `add_box_collider(1000, 0.5, 1000, 0, -0.5, 0,
    /// 0, 0, 0, 1)` has its top face at y = 0.
    pub fn add_box_collider(
        &mut self,
        hx: f32,
        hy: f32,
        hz: f32,
        x: f32,
        y: f32,
        z: f32,
        qx: f32,
        qy: f32,
        qz: f32,
        qw: f32,
    ) -> Result<(), String> {
        let pose = checked_pose(&[x, y, z, qx, qy, qz, qw], [hx, hy, hz])?;
        self.insert_fixed(ColliderBuilder::cuboid(hx, hy, hz).position(pose).build(), SurfaceKind::None as u32);
        Ok(())
    }

    /// Physics ticks per second.
    pub fn tick_rate(&self) -> f32 {
        1.0 / self.world.integration_parameters.dt
    }

    /// Sets the physics ticks per second.
    pub fn set_tick_rate(&mut self, ticks_per_second: f32) {
        self.world.integration_parameters.dt = 1.0 / ticks_per_second;
    }

    /// Advances the world by one tick: each vehicle's tick (none for a remote one), then the world step.
    pub fn step(&mut self) {
        for car in &mut self.vehicles {
            car.integrate_forces(&mut self.world);
        }
        let t_start = ticks_usec();
        self.world.step();
        let us = ticks_usec() - t_start;
        let avg = self.world_step_us_avg;
        self.world_step_us_avg = if avg <= 0.0 { us } else { avg + (us - avg) * STEP_US_SMOOTHING };
    }

    /// The world step's cost (Rapier's `step`, the vehicles' ticks left out), µs, smoothed like `vehicle_step_us`.
    pub fn world_step_us(&self) -> f32 {
        self.world_step_us_avg as f32
    }

    /// Adds a car made from `setup` (a copy of it: changing the setup later does not change the car) at this pose
    /// and returns its index.
    pub fn add_vehicle(
        &mut self,
        setup: &VehicleSetup,
        x: f32,
        y: f32,
        z: f32,
        qx: f32,
        qy: f32,
        qz: f32,
        qw: f32,
    ) -> usize {
        let car = RacerVehicle::new(setup.suspension.clone(), setup.drivetrain.clone(), setup.assists.clone());
        let car = setup.body.spawn(&mut self.world, pose(x, y, z, qx, qy, qz, qw), car);
        self.vehicles.push(car);
        self.vehicles.len() - 1
    }

    pub fn vehicle_count(&self) -> usize {
        self.vehicles.len()
    }

    /// Removes the vehicle, its body and its colliders from the world. The vehicles after it move down one index
    /// (the order is kept), so an index the page holds past `v` is one less from now on.
    pub fn remove_vehicle(&mut self, v: usize) {
        let car = self.vehicles.remove(v);
        if let Some(body) = car.body() {
            self.world.remove_body(body);
        }
    }

    /// A remote vehicle is another player's car, driven on their machine: it runs no tick of its own, and its body is
    /// kinematic (position based), so it is moved only by `set_vehicle_pose`, and gravity and contacts do not move
    /// it. What hits it is pushed with the speed the poses set give it, as by a wall of infinite mass. Its wheel steer
    /// and speed, tires, inputs and gear are only what is set, for its visuals. `false` makes it a car with its own
    /// tick and a dynamic body again.
    pub fn set_vehicle_remote(&mut self, v: usize, remote: bool) {
        let kind = if remote { RigidBodyType::KinematicPositionBased } else { RigidBodyType::Dynamic };
        self.vehicle_body_mut(v).set_body_type(kind, true);
    }

    pub fn vehicle_remote(&self, v: usize) -> bool {
        self.vehicle_body(v).is_kinematic()
    }

    // The vehicle's rigid body.

    /// The vehicle body's pose as `[x, y, z, qx, qy, qz, qw]`.
    pub fn vehicle_pose(&self, v: usize) -> Vec<f32> {
        pose_array(self.vehicle_body(v).position())
    }

    /// Sets the vehicle body's pose. The quaternion is normalized. A remote vehicle is not put there at once: it moves
    /// there over the next step, with the velocity that takes, which is what the cars it touches feel.
    pub fn set_vehicle_pose(&mut self, v: usize, x: f32, y: f32, z: f32, qx: f32, qy: f32, qz: f32, qw: f32) {
        let body = self.vehicle_body_mut(v);
        if body.is_kinematic() {
            body.set_next_kinematic_position(pose(x, y, z, qx, qy, qz, qw));
        } else {
            body.set_position(pose(x, y, z, qx, qy, qz, qw), true);
        }
    }

    /// Puts the vehicle at this pose at rest (`reset_to`): the body is there now with no velocity, the tires at their
    /// start state, and its next tick clears the rest (1st gear, the engine at idle, the clutch and the assists, the
    /// wheels' spin and steer) and applies no force. A remote vehicle, which runs no tick, is only put there: at once, unlike
    /// `set_vehicle_pose`, so what it touches there feels no sweep from where it was.
    pub fn reset_vehicle(&mut self, v: usize, x: f32, y: f32, z: f32, qx: f32, qy: f32, qz: f32, qw: f32) {
        let at = pose(x, y, z, qx, qy, qz, qw);
        if !self.vehicle_remote(v) {
            self.vehicles[v].reset_to(at);
        }
        let body = self.vehicle_body_mut(v);
        body.set_position(at, true);
        body.set_linvel(Vector::ZERO, true);
        body.set_angvel(Vector::ZERO, true);
    }

    /// The vehicle body's linear velocity `[x, y, z]`, m/s. A remote vehicle's comes from the poses set, and setting
    /// it (or its angular velocity) does nothing.
    pub fn vehicle_linvel(&self, v: usize) -> Vec<f32> {
        self.vehicle_body(v).linvel().to_array().to_vec()
    }

    pub fn set_vehicle_linvel(&mut self, v: usize, x: f32, y: f32, z: f32) {
        self.vehicle_body_mut(v).set_linvel(Vector::new(x, y, z), true);
    }

    /// The vehicle body's angular velocity `[x, y, z]`, rad/s.
    pub fn vehicle_angvel(&self, v: usize) -> Vec<f32> {
        self.vehicle_body(v).angvel().to_array().to_vec()
    }

    pub fn set_vehicle_angvel(&mut self, v: usize, x: f32, y: f32, z: f32) {
        self.vehicle_body_mut(v).set_angvel(Vector::new(x, y, z), true);
    }

    // The wheels.

    /// Each wheel's steer angle, rad (+ = left turn). On a steering axle the next tick works it out again from the
    /// steer input.
    pub fn vehicle_wheel_steers(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].wheel_steers())
    }

    /// A shorter array sets the first wheels only.
    pub fn set_vehicle_wheel_steers(&mut self, v: usize, steers: &[f32]) {
        self.vehicles[v].set_wheel_steers(&to_f64(steers));
    }

    /// Each wheel's rotational speed, rad/s (+ = rolling forward).
    pub fn vehicle_wheel_omegas(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].wheel_omegas())
    }

    /// A shorter array sets the first wheels only.
    pub fn set_vehicle_wheel_omegas(&mut self, v: usize, omegas: &[f32]) {
        self.vehicles[v].set_wheel_omegas(&to_f64(omegas));
    }

    /// Each wheel's hub in the body's space, `[x, y, z]` per wheel, m: where the page draws the wheel (its
    /// full-droop place raised by the suspension stroke used while on the ground).
    pub fn vehicle_wheel_hubs(&self, v: usize) -> Vec<f32> {
        self.vehicles[v].wheel_hubs().iter().flat_map(|h| h.as_vec3().to_array()).collect()
    }

    /// Each wheel's radius, m.
    pub fn vehicle_wheel_radii(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].wheel_radii())
    }

    // The tires, FL, FR, RL, RR. A new vehicle's start where its settings put them (`tire_start_temp`, the pressure
    // that gives, new), and a reset (`reset_vehicle`) puts them back there.

    /// Whether the tires heat as they work and cool toward the ambient temperature as the car drives, their pressure
    /// following the temperature. Off by default: they stay as set.
    pub fn set_vehicle_tire_temperature_auto(&mut self, v: usize, auto: bool) {
        self.vehicles[v].set_tire_temperature_auto(auto);
    }

    pub fn vehicle_tire_temperature_auto(&self, v: usize) -> bool {
        self.vehicles[v].tire_temperature_auto()
    }

    /// Whether the tires wear as they slide. Off by default.
    pub fn set_vehicle_tire_wear_auto(&mut self, v: usize, auto: bool) {
        self.vehicles[v].set_tire_wear_auto(auto);
    }

    pub fn vehicle_tire_wear_auto(&self, v: usize) -> bool {
        self.vehicles[v].tire_wear_auto()
    }

    /// Each tire's temperature, deg C.
    pub fn vehicle_tire_temperatures(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].tire_temperatures())
    }

    /// Sets the temperatures, and every tire's pressure to the one its temperature gives, as the automatic
    /// temperature does each tick: what a remote car, which runs no tick, needs for its tires to be whole. A shorter
    /// array sets the first wheels only.
    pub fn set_vehicle_tire_temperatures(&mut self, v: usize, temperatures: &[f32]) {
        self.vehicles[v].set_tire_temperatures_with_pressures(&to_f64(temperatures));
    }

    /// Each tire's optimum temperature, deg C, from its axle's settings (`tire_optimum_temp`).
    pub fn vehicle_tire_optimum_temperatures(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].tire_optimum_temps())
    }

    /// Each tire's temperature window, deg C, from its axle's settings (`tire_temp_window`): the width of the grip's
    /// bell around the optimum temperature (`tire_grip`).
    pub fn vehicle_tire_temperature_windows(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].tire_temp_windows())
    }

    /// Each tire's pressure, bar (gauge).
    pub fn vehicle_tire_pressures(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].tire_pressures())
    }

    /// Each tire's condition, 1 new .. 0 worn out.
    pub fn vehicle_tire_conditions(&self, v: usize) -> Vec<f32> {
        to_f32(&self.vehicles[v].tire_conditions())
    }

    /// A shorter array sets the first wheels only.
    pub fn set_vehicle_tire_conditions(&mut self, v: usize, conditions: &[f32]) {
        self.vehicles[v].set_tire_conditions(&to_f64(conditions));
    }

    // The driver inputs.

    /// `[throttle, brake, steer, handbrake]`: throttle, brake and handbrake 0..1, steer -1..1 (+ = left turn), as
    /// set (before the reverse gear swaps the pedals).
    pub fn vehicle_input(&self, v: usize) -> Vec<f32> {
        let car = &self.vehicles[v];
        to_f32(&[car.throttle(), car.brake(), car.steer(), car.handbrake()])
    }

    /// Clamped to the ranges above.
    pub fn set_vehicle_input(&mut self, v: usize, throttle: f32, brake: f32, steer: f32, handbrake: f32) {
        self.vehicles[v].set_input(throttle as f64, brake as f64, steer as f64, handbrake as f64);
    }

    /// -1 reverse, 0 neutral, 1.. forward.
    pub fn vehicle_gear(&self, v: usize) -> i32 {
        self.vehicles[v].gear()
    }

    /// Forces the gear (clamped to the gearbox) and nothing else. An automatic box shifts away from it on its own,
    /// so a car told its gear wants manual mode too.
    pub fn set_vehicle_gear(&mut self, v: usize, gear: i32) {
        self.vehicles[v].set_gear(gear);
    }

    pub fn vehicle_manual_mode(&self, v: usize) -> bool {
        self.vehicles[v].manual_mode()
    }

    pub fn set_vehicle_manual_mode(&mut self, v: usize, manual: bool) {
        self.vehicles[v].set_manual_mode(manual);
    }

    // Read only, from the vehicle's last tick.

    /// The body's speed, m/s.
    pub fn vehicle_speed(&self, v: usize) -> f32 {
        self.vehicles[v].body_telemetry().speed() as f32
    }

    pub fn vehicle_engine_rpm(&self, v: usize) -> f32 {
        self.vehicles[v].engine_rpm() as f32
    }

    /// The engine's rpm range, `[idle, redline]`; empty for a car with no engine.
    pub fn vehicle_engine_rpm_range(&self, v: usize) -> Vec<f32> {
        self.vehicles[v].engine().map_or(vec![], |e| to_f32(&[e.idle_rpm, e.redline_rpm]))
    }

    /// The engine's net crank torque at full throttle at `rpm`, N*m: its own `net_torque`, limiter and friction
    /// included; 0 for a car with no engine.
    pub fn vehicle_engine_full_torque(&self, v: usize, rpm: f32) -> f32 {
        self.vehicles[v].engine().map_or(0.0, |e| e.net_torque(rpm as f64, 1.0) as f32)
    }

    /// The engine's net crank torque now, N*m (the drivetrain telemetry's `engine_torque`).
    pub fn vehicle_engine_torque(&self, v: usize) -> f32 {
        self.vehicles[v].drivetrain_telemetry().engine_torque() as f32
    }

    /// Whether a gear shift is under way (the drivetrain telemetry's `is_shifting`).
    pub fn vehicle_shifting(&self, v: usize) -> bool {
        self.vehicles[v].drivetrain_telemetry().is_shifting()
    }

    // What the page's sounds read of each wheel (`web/sound.js`), from its telemetry: whether it touches the
    // ground, its slip (`sigma`, 1 at the tyre's grip limit) and the kind of surface under it (`SurfaceKind`: 0 none,
    // also in the air, 1 asphalt, 2 gravel, 3 grass, 4 sand).

    /// 1 for a wheel on the ground, 0 for one in the air.
    pub fn vehicle_wheel_grounded(&self, v: usize) -> Vec<u8> {
        self.wheel_telemetry(v, |t| t.is_grounded() as u8)
    }

    pub fn vehicle_wheel_slips(&self, v: usize) -> Vec<f32> {
        self.wheel_telemetry(v, |t| t.sigma() as f32)
    }

    pub fn vehicle_wheel_surfaces(&self, v: usize) -> Vec<u8> {
        self.wheel_telemetry(v, |t| t.surface() as u8)
    }

    /// Each wheel's suspension compression, a share of its travel: 0 at full droop (also in the air), 1 at full
    /// compression.
    pub fn vehicle_wheel_compressions(&self, v: usize) -> Vec<f32> {
        self.wheel_telemetry(v, |t| t.compression_ratio() as f32)
    }

    /// The vehicle's own tick cost, µs, smoothed.
    pub fn vehicle_step_us(&self, v: usize) -> f32 {
        self.vehicles[v].body_telemetry().physics_step_us() as f32
    }

    /// The highest tick cost so far, µs.
    pub fn vehicle_step_us_peak(&self, v: usize) -> f32 {
        self.vehicles[v].body_telemetry().physics_step_us_peak() as f32
    }
}

impl Sim {
    /// A collider with no body is fixed. Its surface kind's number goes in its `user_data`, where the vehicle reads
    /// it (`racer_surface`).
    fn insert_fixed(&mut self, mut collider: Collider, kind: u32) {
        collider.user_data = kind as u128;
        self.world.insert_collider(collider, None);
    }

    fn vehicle_body(&self, v: usize) -> &RigidBody {
        &self.world.bodies[self.vehicles[v].body().expect("a vehicle in the Sim is spawned")]
    }

    fn vehicle_body_mut(&mut self, v: usize) -> &mut RigidBody {
        &mut self.world.bodies[self.vehicles[v].body().expect("a vehicle in the Sim is spawned")]
    }

    /// One value of each wheel's telemetry, FL, FR, RL, RR.
    fn wheel_telemetry<T>(&self, v: usize, value: impl Fn(&RacerWheelTelemetry) -> T) -> Vec<T> {
        let car = &self.vehicles[v];
        (0..car.axle_count()).flat_map(|a| (0..2).filter_map(move |s| car.wheel_telemetry(a, s))).map(value).collect()
    }
}

fn pose(x: f32, y: f32, z: f32, qx: f32, qy: f32, qz: f32, qw: f32) -> Pose {
    Pose::from_parts(Vector::new(x, y, z), Rotation::from_xyzw(qx, qy, qz, qw).normalize())
}

/// `pose(...)` of `[x, y, z, qx, qy, qz, qw]`, refused if a number is not finite, the quaternion is zero, or one of
/// `sizes` (a scale or half-sizes) is not above 0.
fn checked_pose(p: &[f32; 7], sizes: [f32; 3]) -> Result<Pose, String> {
    if p.iter().chain(&sizes).any(|v| !v.is_finite()) {
        return Err("a pose, scale or size number is not finite".into());
    }
    if sizes.iter().any(|&s| s <= 0.0) {
        return Err(format!("scale or size {sizes:?} is not above 0"));
    }
    if p[3..].iter().all(|&q| q == 0.0) {
        return Err("the rotation quaternion is zero".into());
    }
    Ok(pose(p[0], p[1], p[2], p[3], p[4], p[5], p[6]))
}

fn pose_array(pose: &Pose) -> Vec<f32> {
    let (t, r) = (pose.translation, pose.rotation);
    vec![t.x, t.y, t.z, r.x, r.y, r.z, r.w]
}

fn to_f32(values: &[f64]) -> Vec<f32> {
    values.iter().map(|&v| v as f32).collect()
}

fn to_f64(values: &[f32]) -> Vec<f64> {
    values.iter().map(|&v| v as f64).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use std::fmt::Debug;
    use vehicle::racer_settings::RacerAxleSettings;
    use vehicle::{hatch, racer_surface};

    impl Sim {
        /// The hatch as `hatch.rs` builds it, added as `add_vehicle` adds a car.
        fn add_hatch(&mut self, x: f32, y: f32, z: f32, qx: f32, qy: f32, qz: f32, qw: f32) -> usize {
            self.vehicles.push(hatch::spawn(&mut self.world, pose(x, y, z, qx, qy, qz, qw)));
            self.vehicles.len() - 1
        }
    }

    /// Half the flat test ground's side, m.
    const GROUND_HALF_SIZE: f32 = 1000.0;

    /// A world with the flat test ground the page had before the track: a fixed box whose top face is y = 0.
    fn flat_sim() -> Sim {
        let mut sim = Sim::new();
        sim.add_box_collider(GROUND_HALF_SIZE, 0.5, GROUND_HALF_SIZE, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0, 1.0).unwrap();
        sim
    }

    type Values<'a> = &'a [(&'a str, &'a [f64])];

    fn fill(mut set: impl FnMut(&str, &[f64]) -> Result<(), String>, values: Values) {
        for (name, v) in values {
            set(name, v).unwrap_or_else(|e| panic!("{name}: {e}"));
        }
    }

    /// The hatch defined value by value through the API the page calls, with the numbers of `hatch.rs` (and of
    /// `web/hatch.js`).
    fn hatch_setup() -> VehicleSetup {
        let mut s = VehicleSetup::new();
        fill(|n, v| s.set_body(n, v), &[
            ("mass", &[1050.0]),
            ("center_of_mass", &[0.0, 0.0, -0.34171495]),
            ("inertia_box", &[2.273969, 1.5928974, 3.2959895]),
            ("friction", &[0.02]),
        ]);
        for (size, position) in [
            ([2.2765799, 0.9158829, 3.2960482], [0.0, 0.1998545, -0.1578628]),
            ([1.7917085, 0.6769431, 2.0161712], [0.0, 0.9962674, 0.2905635]),
        ] {
            let i = s.add_hull_box();
            fill(|n, v| s.set_hull_box(i, n, v), &[("size", &size), ("position", &position)]);
        }
        let front = s.add_axle();
        fill(|n, v| s.set_axle(front, n, v), &[
            ("offset_z", &[-1.2018897542953493]),
            ("height_y", &[-0.1988]),
            ("half_track", &[0.895334858417511]),
            ("wheel_radius", &[0.30321234157681465]),
            ("wheel_mass", &[71.78416200000001]),
            ("spring_rate", &[49740.0]),
            ("travel", &[0.19]),
            ("bump_stop_rate", &[313752.74998975045]),
            ("damper_bump", &[3960.0]),
            ("damper_rebound", &[6330.0]),
            ("anti_roll_rate", &[9360.0]),
            ("steer_enabled", &[1.0]),
            ("steer_rate_deg_s", &[170.0]),
            ("mu_peak", &[1.22]),
            ("mu_slide", &[1.15]),
            ("load_sensitivity", &[0.08]),
            ("fz_nominal", &[3086.999999999999]),
            ("friction_scale", &[0.99]),
            ("long_grip_scale", &[1.45]),
            ("camber_deg", &[-2.0]),
        ]);
        let rear = s.add_axle();
        fill(|n, v| s.set_axle(rear, n, v), &[
            ("offset_z", &[0.9485472539961338]),
            ("height_y", &[-0.1837]),
            ("half_track", &[0.895334858417511]),
            ("wheel_radius", &[0.30321234157681465]),
            ("wheel_mass", &[71.78416200000001]),
            ("spring_rate", &[43860.0]),
            ("travel", &[0.19]),
            ("bump_stop_rate", &[209168.499993167]),
            ("damper_bump", &[3035.0]),
            ("damper_rebound", &[4855.0]),
            ("anti_roll_rate", &[6080.0]),
            ("steer_rate_deg_s", &[170.0]),
            ("mu_peak", &[1.22]),
            ("mu_slide", &[1.15]),
            ("peak_slip_angle_deg", &[7.6]),
            ("load_sensitivity", &[0.08]),
            ("fz_nominal", &[2058.0]),
            ("friction_scale", &[0.99]),
            ("long_grip_scale", &[1.45]),
            ("camber_deg", &[-1.5]),
        ]);
        s.add_drivetrain().unwrap();
        fill(|n, v| s.set_drivetrain(n, v), &[
            (
                "gear_ratios",
                &[2.925676980149608, 2.1156424754200716, 1.5298828661435773, 1.1063029842293937, 0.8000000000000003],
            ),
            ("reverse_ratio", &[3.6]),
            ("final_drive", &[4.596526636376919]),
            ("upshift_rpm", &[5824.0]),
            ("downshift_rpm", &[3450.0]),
            ("shift_time", &[0.15]),
            ("power_downshift", &[1.0]),
            ("clutch_torque_max", &[587.5]),
            ("clutch_stiffness", &[120.0]),
            ("clutch_lock_slip_rads", &[10.0]),
        ]);
        s.add_engine().unwrap();
        fill(|n, v| s.set_engine(n, v), &[
            ("peak_torque_nm", &[235.0]),
            ("peak_torque_rpm", &[4600.0]),
            ("idle_rpm", &[850.0]),
            ("redline_rpm", &[6400.0]),
            ("inertia", &[0.2]),
            ("friction_nm", &[10.0]),
            ("friction_nm_per_rads", &[0.024]),
        ]);
        let front = s.add_axle_drive().unwrap();
        fill(|n, v| s.set_axle_drive(front, n, v), &[
            ("driven", &[1.0]),
            ("diff_preload_nm", &[30.0]),
            ("diff_power_lock", &[0.2]),
            ("diff_coast_lock", &[0.1]),
            ("brake_torque_max", &[1300.0]),
        ]);
        let rear = s.add_axle_drive().unwrap();
        fill(|n, v| s.set_axle_drive(rear, n, v), &[
            ("diff_type", &[0.0]),
            ("diff_preload_nm", &[0.0]),
            ("brake_torque_max", &[420.0]),
            ("handbrake_torque", &[2600.0]),
        ]);
        s.add_assists().unwrap();
        fill(|n, v| s.set_assists(n, v), &[
            ("tc_slip_target_low", &[0.08]),
            ("tc_slip_target_high", &[0.06]),
            ("abs_slip_target_low", &[0.13]),
            ("abs_slip_target_high", &[0.1]),
            ("steer_assist_min_scale", &[0.14]),
            ("steer_assist_start_speed", &[7.0]),
            ("steer_assist_end_speed", &[23.0]),
        ]);
        s
    }

    #[test]
    fn the_hatch_set_value_by_value_is_the_hatch_of_hatch_rs() {
        // The same settings, every number bit for bit (`{:?}` prints an f64 so that it reads back to the same bits).
        let setup = hatch_setup();
        let (suspension, drivetrain, assists) = hatch::settings();
        assert_eq!(format!("{:?}", setup.suspension), format!("{suspension:?}"));
        assert_eq!(format!("{:?}", setup.drivetrain), format!("{:?}", Some(drivetrain)));
        assert_eq!(format!("{:?}", setup.assists), format!("{:?}", Some(assists)));
        assert_eq!(format!("{:?}", setup.body), format!("{:?}", hatch::body()));

        // The same car: driven through the same inputs, the same state after every tick, bit for bit.
        let (mut a, mut b) = (flat_sim(), flat_sim());
        let car = a.add_vehicle(&setup, 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        b.add_hatch(0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        for (seconds, input) in [
            (1.0, [0.0; 4]),
            (3.0, [1.0, 0.0, 0.0, 0.0]),
            (1.0, [1.0, 0.0, 1.0, 0.0]),
            (1.0, [0.3, 0.0, -1.0, 0.0]),
            (4.0, [0.0, 1.0, 0.0, 0.0]),
            (1.0, [0.0, 0.0, 0.0, 1.0]),
        ] {
            for _ in 0..(seconds * a.tick_rate()) as usize {
                for sim in [&mut a, &mut b] {
                    sim.set_vehicle_input(car, input[0], input[1], input[2], input[3]);
                    sim.step();
                }
                let state = |sim: &Sim| {
                    let v = &sim.vehicles[car];
                    let body = [sim.vehicle_pose(car), sim.vehicle_linvel(car), sim.vehicle_angvel(car)].concat();
                    let wheels = [v.wheel_steers(), v.wheel_omegas(), v.tire_temperatures(), v.tire_pressures()];
                    (body, wheels.concat(), v.engine_rpm(), v.gear())
                };
                assert_eq!(state(&a), state(&b));
            }
        }
        // It did drive, turn and stop.
        let p = a.vehicle_pose(car);
        println!("after the sequence: at {:.2?}, gear {}", &p[..3], a.vehicle_gear(car));
        assert!(p[2] < -20.0 && p[0].abs() > 1.0, "{p:?}");
    }

    /// A struct's fields as `{:?}` prints them, top level only: `name: value` pairs.
    fn debug_fields(value: &impl Debug) -> Vec<(String, String)> {
        let s = format!("{value:?}");
        let inner = &s[s.find('{').unwrap() + 1..s.rfind('}').unwrap()];
        let (mut parts, mut depth, mut start) = (Vec::new(), 0, 0);
        for (i, c) in inner.char_indices() {
            match c {
                '{' | '[' | '(' => depth += 1,
                '}' | ']' | ')' => depth -= 1,
                ',' if depth == 0 => {
                    parts.push(&inner[start..i]);
                    start = i + 1;
                }
                _ => {}
            }
        }
        parts.push(&inner[start..]);
        parts
            .iter()
            .map(|p| {
                let (name, value) = p.trim().split_once(": ").unwrap();
                (name.to_string(), value.to_string())
            })
            .collect()
    }

    /// Every group added once.
    fn full_setup() -> VehicleSetup {
        let mut s = VehicleSetup::new();
        s.add_hull_box();
        s.add_axle();
        s.add_aero_element("AERO_REAR_WING");
        s.add_drivetrain().unwrap();
        s.add_engine().unwrap();
        s.add_axle_drive().unwrap();
        s.add_assists().unwrap();
        s
    }

    /// Sets each value on its own on a fresh `full_setup` and checks that it changed exactly the struct field of
    /// that name (as the compiler's `{:?}` names and prints it) to the value expected (`""`: the one number as
    /// `{:?}` prints it), and that the values cover every field of the struct but `skip`.
    fn check_group<T: Debug>(
        target: impl Fn(&VehicleSetup) -> &T,
        set: impl Fn(&mut VehicleSetup, &str, &[f64]) -> Result<(), String>,
        values: &[(&str, &[f64], &str)],
        skip: &[&str],
    ) {
        let skipped = |field: &String| skip.contains(&field.as_str());
        let all: BTreeSet<String> =
            debug_fields(target(&full_setup())).into_iter().map(|(f, _)| f).filter(|f| !skipped(f)).collect();
        let mut covered = BTreeSet::new();
        for &(name, v, expected) in values {
            let mut s = full_setup();
            let before = debug_fields(target(&s));
            set(&mut s, name, v).unwrap_or_else(|e| panic!("{name}: {e}"));
            let after = debug_fields(target(&s));
            let changed: Vec<_> =
                before.iter().zip(&after).filter(|(b, a)| b != a && !skipped(&a.0)).map(|(_, a)| a).collect();
            // The one setup name that is not its field's name.
            let field = if name == "spring_preload" { "preload" } else { name };
            let expected = if expected.is_empty() { format!("{:?}", v[0]) } else { expected.to_string() };
            assert_eq!(changed, [&(field.to_string(), expected)], "setting {name} to {v:?}");
            covered.insert(field.to_string());
        }
        assert_eq!(covered, all, "fields with no value set");
    }

    #[test]
    fn every_setup_value_lands_in_its_field() {
        check_group(
            |s| &s.body,
            |s, n, v| s.set_body(n, v),
            &[
                ("mass", &[1234.5], ""),
                ("center_of_mass", &[0.1, -0.2, 0.3], "DVec3(0.1, -0.2, 0.3)"),
                ("inertia_box", &[1.5, 2.5, 3.5], "DVec3(1.5, 2.5, 3.5)"),
                ("inertia_scale", &[1.7], ""),
                ("friction", &[0.33], ""),
            ],
            &["hull"],
        );
        check_group(
            |s| &s.body.hull[0],
            |s, n, v| s.set_hull_box(0, n, v),
            &[
                ("size", &[2.0, 1.0, 4.0], "DVec3(2.0, 1.0, 4.0)"),
                ("position", &[0.0, 0.5, -0.25], "DVec3(0.0, 0.5, -0.25)"),
            ],
            &[],
        );
        check_group(
            |s| &s.suspension,
            |s, n, v| s.set_suspension(n, v),
            &[
                ("ground_layer_mask", &[5.0], "5"),
                ("substeps", &[7.0], "7"),
                ("force_mode", &[2.0], "StrutAnchor"),
                ("force_offset_down", &[0.05], ""),
                ("roll_moment_scale", &[0.6], ""),
                ("ray_origin_offset", &[0.75], ""),
                ("aero_drag_coef", &[0.42], ""),
                ("slipstream_range", &[30.5], ""),
                ("slipstream_drag_cut", &[0.25], ""),
                ("slipstream_full_speed", &[44.0], ""),
                ("slipstream_layer_mask", &[12.0], "12"),
                ("relaxation_enabled", &[0.0], "false"),
                ("impact_damping_enabled", &[0.0], "false"),
                ("impact_yaw_damping", &[3.5], ""),
                ("impact_impulse_threshold", &[510.0], ""),
                ("impact_decay_time", &[0.4], ""),
                ("impact_ground_normal_dot", &[0.8], ""),
                ("surface_affects_slip_angle", &[0.0], "false"),
                ("ambient_temp", &[12.5], ""),
            ],
            &["axles", "aero_elements"],
        );
        check_group(
            |s| &s.suspension.axles[0],
            |s, n, v| s.set_axle(0, n, v),
            &[
                ("offset_z", &[-1.25], ""),
                ("height_y", &[-0.21], ""),
                ("half_track", &[0.91], ""),
                ("wheel_radius", &[0.31], ""),
                ("wheel_mass", &[22.5], ""),
                ("wheel_inertia_override", &[1.1], ""),
                ("spring_rate", &[41000.0], ""),
                ("progression", &[0.3], ""),
                ("travel", &[0.2], ""),
                ("spring_preload", &[150.0], ""),
                ("bump_stop_rate", &[350000.0], ""),
                ("bump_stop_range", &[0.04], ""),
                ("damper_bump", &[2700.0], ""),
                ("damper_rebound", &[3900.0], ""),
                ("anti_roll_rate", &[9100.0], ""),
                ("steer_enabled", &[1.0], "true"),
                ("invert_steer", &[1.0], "true"),
                ("max_steer_deg", &[33.0], ""),
                ("steer_rate_deg_s", &[200.0], ""),
                ("ackermann_factor", &[0.7], ""),
                ("mu_peak", &[1.12], ""),
                ("mu_slide", &[0.93], ""),
                ("peak_slip_ratio", &[0.11], ""),
                ("peak_slip_angle_deg", &[7.25], ""),
                ("load_sensitivity", &[0.09], ""),
                ("fz_nominal", &[3100.0], ""),
                ("friction_scale", &[0.97], ""),
                ("rolling_resistance_coeff", &[0.014], ""),
                ("long_grip_scale", &[1.3], ""),
                ("relax_length_lat", &[0.35], ""),
                ("pneumatic_trail", &[0.045], ""),
                ("surface_grip", &[0.9, 0.0, 0.6], "[0.9, 0.0, 0.6]"),
                ("camber_deg", &[-1.75], ""),
                ("camber_roll_factor", &[0.2], ""),
                ("camber_optimum_deg", &[-2.5], ""),
                ("camber_lat_loss", &[0.006], ""),
                ("camber_long_loss", &[0.0045], ""),
                ("tire_start_temp", &[60.0], ""),
                ("tire_optimum_temp", &[85.0], ""),
                ("tire_temp_window", &[30.0], ""),
                ("tire_temp_grip_loss", &[0.12], ""),
                ("tire_heat_rate", &[0.35], ""),
                ("tire_cool_rate", &[0.015], ""),
                ("tire_cool_rate_speed", &[0.0006], ""),
                ("tire_pressure_cold", &[1.9], ""),
                ("tire_pressure_optimum", &[2.3], ""),
                ("tire_pressure_window", &[0.45], ""),
                ("tire_pressure_grip_loss", &[0.05], ""),
                ("tire_wear_rate", &[0.06], ""),
                ("tire_wear_grip_loss", &[0.25], ""),
            ],
            // Worked out from `surface_grip`, checked in racer_settings.rs.
            &["surface_grip_by_kind"],
        );
        check_group(
            |s| &s.suspension.aero_elements[0],
            |s, n, v| s.set_aero_element(0, n, v),
            &[
                ("position", &[0.0, 1.25, 1.5], "[0.0, 1.25, 1.5]"),
                ("area", &[0.45], ""),
                ("angle_deg", &[6.5], ""),
                ("adjustable", &[1.0], "true"),
                ("angle_min_deg", &[2.0], ""),
                ("angle_max_deg", &[12.0], ""),
            ],
            &["label"],
        );
        assert_eq!(full_setup().suspension.aero_elements[0].label, "AERO_REAR_WING");
        check_group(
            |s| s.drivetrain.as_ref().unwrap(),
            |s, n, v| s.set_drivetrain(n, v),
            &[
                ("gear_ratios", &[3.1, 1.9, 1.2], "[3.1, 1.9, 1.2]"),
                ("reverse_ratio", &[3.4], ""),
                ("final_drive", &[4.1], ""),
                ("automatic", &[0.0], "false"),
                ("upshift_rpm", &[6000.0], ""),
                ("downshift_rpm", &[2500.0], ""),
                ("shift_hysteresis_rpm", &[450.0], ""),
                ("shift_time", &[0.18], ""),
                ("power_downshift", &[1.0], "true"),
                ("power_downshift_throttle", &[0.7], ""),
                ("power_downshift_margin", &[0.12], ""),
                ("downshift_brake_factor", &[0.4], ""),
                ("upshift_spin_factor", &[0.25], ""),
                ("clutch_torque_max", &[650.0], ""),
                ("clutch_stiffness", &[60.0], ""),
                ("clutch_engage_rpm_lo", &[1100.0], ""),
                ("clutch_engage_rpm_hi", &[2200.0], ""),
                ("clutch_lock_slip_rads", &[9.0], ""),
                ("centre_diff_type", &[2.0], "Locked"),
                ("centre_diff_preload_nm", &[35.0], ""),
                ("centre_diff_power_lock", &[0.32], ""),
                ("centre_diff_coast_lock", &[0.17], ""),
            ],
            &["engine", "axles"],
        );
        check_group(
            |s| s.drivetrain.as_ref().unwrap().engine.as_ref().unwrap(),
            |s, n, v| s.set_engine(n, v),
            &[
                ("peak_torque_nm", &[250.0], ""),
                ("peak_torque_rpm", &[4500.0], ""),
                ("idle_rpm", &[800.0], ""),
                ("stall_rpm", &[400.0], ""),
                ("redline_rpm", &[7000.0], ""),
                ("limiter_band_rpm", &[300.0], ""),
                ("inertia", &[0.18], ""),
                ("friction_nm", &[12.0], ""),
                ("friction_nm_per_rads", &[0.03], ""),
            ],
            &[],
        );
        check_group(
            |s| &s.drivetrain.as_ref().unwrap().axles[0],
            |s, n, v| s.set_axle_drive(0, n, v),
            &[
                ("driven", &[1.0], "true"),
                ("torque_share", &[0.6], ""),
                ("diff_type", &[0.0], "Open"),
                ("diff_preload_nm", &[45.0], ""),
                ("diff_power_lock", &[0.4], ""),
                ("diff_coast_lock", &[0.2], ""),
                ("brake_torque_max", &[1500.0], ""),
                ("handbrake_torque", &[2500.0], ""),
            ],
            &[],
        );
        check_group(
            |s| s.assists.as_ref().unwrap(),
            |s, n, v| s.set_assists(n, v),
            &[
                ("traction_control", &[2.0], "High"),
                ("tc_slip_target_low", &[0.1], ""),
                ("tc_slip_target_high", &[0.07], ""),
                ("tc_gain", &[3.5], ""),
                ("tc_attack_per_s", &[15.0], ""),
                ("tc_release_per_s", &[9.0], ""),
                ("tc_brake_gain", &[2300.0], ""),
                ("tc_brake_max_nm", &[450.0], ""),
                ("abs_control", &[0.0], "Off"),
                ("abs_slip_target_low", &[0.2], ""),
                ("abs_slip_target_high", &[0.12], ""),
                ("abs_gain", &[4.5], ""),
                ("abs_attack_per_s", &[26.0], ""),
                ("abs_release_per_s", &[11.0], ""),
                ("stability_control", &[2.0], "High"),
                ("esc_yaw_deadband_low", &[0.2], ""),
                ("esc_yaw_deadband_high", &[0.1], ""),
                ("esc_brake_gain", &[2700.0], ""),
                ("esc_brake_max_nm", &[1100.0], ""),
                ("esc_understeer_gradient", &[0.003], ""),
                ("esc_sideslip_deg", &[11.0], ""),
                ("esc_sideslip_gain", &[55.0], ""),
                ("esc_throttle_cut", &[0.45], ""),
                ("esc_rate_per_s", &[22.0], ""),
                ("steer_assist_min_scale", &[0.5], ""),
                ("steer_assist_start_speed", &[14.0], ""),
                ("steer_assist_end_speed", &[28.0], ""),
            ],
            &[],
        );
    }

    #[test]
    fn a_wrong_setup_value_is_refused_and_changes_nothing() {
        let mut s = VehicleSetup::new();
        // A group that is not there yet.
        assert!(s.set_axle(0, "travel", &[0.2]).is_err());
        assert!(s.set_hull_box(0, "size", &[1.0, 1.0, 1.0]).is_err());
        assert!(s.set_aero_element(0, "area", &[0.2]).is_err());
        assert!(s.set_drivetrain("final_drive", &[4.0]).is_err());
        assert!(s.add_engine().is_err());
        assert!(s.add_axle_drive().is_err());
        assert!(s.set_assists("tc_gain", &[2.0]).is_err());
        let mut s = full_setup();
        assert!(s.set_engine("inertia", &[0.3]).is_ok());
        assert!(s.set_axle(1, "travel", &[0.2]).is_err());
        assert!(s.set_axle_drive(1, "driven", &[1.0]).is_err());
        // Added twice.
        assert!(s.add_drivetrain().is_err() && s.add_engine().is_err() && s.add_assists().is_err());

        let before = format!("{:?}", (&s.suspension, &s.drivetrain, &s.assists, &s.body));
        for (result, why) in [
            (s.set_axle(0, "spring_rat", &[1.0]), "unknown name"),
            (s.set_axle(0, "preload", &[1.0]), "the field's name, not the setup name"),
            (s.set_axle(0, "travel", &[]), "no number"),
            (s.set_axle(0, "travel", &[0.2, 0.3]), "two numbers"),
            (s.set_axle(0, "travel", &[f64::NAN]), "NaN (a JavaScript string)"),
            (s.set_axle(0, "travel", &[f64::INFINITY]), "infinite"),
            (s.set_axle(0, "steer_enabled", &[2.0]), "a flag of 2"),
            (s.set_axle(0, "surface_grip", &[1.0, f64::NAN]), "NaN in a list"),
            (s.set_body("inertia_box", &[1.0, 2.0]), "two numbers for a vector"),
            (s.set_suspension("substeps", &[2.5]), "not whole"),
            (s.set_suspension("ground_layer_mask", &[-1.0]), "negative mask"),
            (s.set_suspension("force_mode", &[3.0]), "enum out of range"),
            (s.set_axle_drive(0, "diff_type", &[-1.0]), "enum out of range"),
            (s.set_assists("abs_control", &[3.0]), "enum out of range"),
            (s.set_engine("torque_curve", &[1.0]), "not supported"),
        ] {
            assert!(result.is_err(), "{why}");
        }
        assert_eq!(format!("{:?}", (&s.suspension, &s.drivetrain, &s.assists, &s.body)), before);
    }

    #[test]
    fn a_setup_is_copied_into_the_car() {
        let mut setup = hatch_setup();
        let mut sim = flat_sim();
        let a = sim.add_vehicle(&setup, 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // Changing the setup after does not change the car added; a second car takes the change.
        setup.set_axle(0, "wheel_radius", &[0.4]).unwrap();
        let b = sim.add_vehicle(&setup, 5.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert_close(&sim.vehicle_wheel_radii(a), &[0.30321234, 0.30321234, 0.30321234, 0.30321234]);
        assert_close(&sim.vehicle_wheel_radii(b), &[0.4, 0.4, 0.30321234, 0.30321234]);
    }

    fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * sim.tick_rate()).round() as usize {
            sim.step();
        }
    }

    fn assert_close(a: &[f32], b: &[f32]) {
        assert_eq!(a.len(), b.len(), "{a:?} vs {b:?}");
        assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5), "{a:?} vs {b:?}");
    }

    #[test]
    fn a_hatch_settles_drives_and_steers_through_the_api() {
        let mut sim = flat_sim();
        // Its wheels 0.1 m above the ground.
        let car = sim.add_hatch(10.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert_eq!((car, sim.vehicle_count()), (0, 1));
        assert_eq!(sim.vehicle_wheel_radii(car).len(), 4);

        run(&mut sim, 3.0);
        assert!(sim.vehicle_speed(car) < 0.01, "speed at rest {}", sim.vehicle_speed(car));
        assert!(sim.vehicle_engine_rpm(car) > 800.0, "idle rpm {}", sim.vehicle_engine_rpm(car));
        assert!(sim.vehicle_step_us(car) > 0.0 && sim.vehicle_step_us_peak(car) >= sim.vehicle_step_us(car));
        // Hubs: FL, FR, RL, RR, each raised from full droop by a stroke inside the travel (0.19 m).
        let hubs = sim.vehicle_wheel_hubs(car);
        assert_eq!(hubs.len(), 12);
        for (i, hub) in hubs.chunks(3).enumerate() {
            let (droop_y, z) = if i < 2 { (-0.1988, -1.20189) } else { (-0.1837, 0.94855) };
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            assert!((hub[0] - side * 0.89533).abs() < 1e-4 && (hub[2] - z).abs() < 1e-4, "hub {i} {hub:?}");
            assert!(hub[1] > droop_y + 0.01 && hub[1] < droop_y + 0.19, "hub {i} {hub:?}");
        }

        sim.set_vehicle_input(car, 1.0, 0.0, 0.0, 0.0);
        assert_close(&sim.vehicle_input(car), &[1.0, 0.0, 0.0, 0.0]);
        run(&mut sim, 3.0);
        let pose = sim.vehicle_pose(car);
        let speed = sim.vehicle_speed(car);
        let omegas = sim.vehicle_wheel_omegas(car);
        let gear = sim.vehicle_gear(car);
        println!("after 3 s of throttle: z {:.2} m, {speed:.2} m/s, gear {gear}, omegas {omegas:?}", pose[2]);
        // Forward is -Z.
        assert!(speed > 10.0 && pose[2] < -10.0 && sim.vehicle_linvel(car)[2] < -10.0);
        assert!(omegas.iter().all(|&w| w > 20.0), "{omegas:?}");
        assert!(gear >= 2);

        sim.set_vehicle_input(car, 0.5, 0.0, 1.0, 0.0);
        run(&mut sim, 0.5);
        let steers = sim.vehicle_wheel_steers(car);
        // Full left lock: the front wheels steer left, the rear ones not at all; the car yaws left (+Y).
        assert!(steers[0] > 0.05 && steers[1] > 0.05 && steers[2] == 0.0 && steers[3] == 0.0, "{steers:?}");
        assert!(sim.vehicle_angvel(car)[1] > 0.05, "yaw rate {:?}", sim.vehicle_angvel(car));
    }

    #[test]
    fn the_world_step_is_timed() {
        let mut sim = flat_sim();
        assert_eq!(sim.world_step_us(), 0.0);
        let car = sim.add_hatch(0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        run(&mut sim, 1.0);
        let (world, vehicle) = (sim.world_step_us(), sim.vehicle_step_us(car));
        println!("world step {world:.1} us, vehicle step {vehicle:.1} us");
        assert!(world > 0.0 && world < 100_000.0, "{world}");
    }

    /// The car's forward speed, m/s: its velocity along its heading (-Z in its own space).
    fn forward_speed(sim: &Sim, car: usize) -> f32 {
        let p = sim.vehicle_pose(car);
        let fwd = Rotation::from_xyzw(p[3], p[4], p[5], p[6]) * Vector::new(0.0, 0.0, -1.0);
        let v = sim.vehicle_linvel(car);
        Vector::new(v[0], v[1], v[2]).dot(fwd)
    }

    /// What the page does: the keys' input `[throttle, brake, steer, handbrake]` before every tick, and after the
    /// ticks of a frame everything it draws and shows read back.
    fn hold_keys(sim: &mut Sim, car: usize, seconds: f32, input: [f32; 4]) {
        for _ in 0..(seconds * sim.tick_rate()).round() as usize {
            sim.set_vehicle_input(car, input[0], input[1], input[2], input[3]);
            sim.step();
        }
        let pose = sim.vehicle_pose(car);
        let (hubs, radii) = (sim.vehicle_wheel_hubs(car), sim.vehicle_wheel_radii(car));
        let (steers, omegas) = (sim.vehicle_wheel_steers(car), sim.vehicle_wheel_omegas(car));
        let shown = [sim.vehicle_speed(car), sim.vehicle_engine_rpm(car), sim.vehicle_step_us(car), sim.world_step_us()];
        assert_eq!((pose.len(), hubs.len(), radii.len(), steers.len(), omegas.len()), (7, 12, 4, 4, 4));
        let all = pose.iter().chain(&hubs).chain(&radii).chain(&steers).chain(&omegas).chain(&shown);
        assert!(all.into_iter().all(|v| v.is_finite()));
        println!(
            "{input:?} {seconds} s: at {:.1?}, forward {:.2} m/s, speed {:.2}, rpm {:.0}, gear {}, steers {steers:.3?}, \
             omegas {omegas:.1?}, yaw rate {:.3}",
            &pose[..3],
            forward_speed(sim, car),
            shown[0],
            shown[1],
            sim.vehicle_gear(car),
            sim.vehicle_angvel(car)[1],
        );
    }

    #[test]
    fn the_page_drives_a_hatch_with_the_keys() {
        for rate in [DEFAULT_TICK_RATE, 120.0] {
            println!("{rate} ticks/s");
            let mut sim = flat_sim();
            sim.set_tick_rate(rate);
            let car = sim.add_vehicle(&hatch_setup(), 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);

            // No key: the car settles and stays.
            hold_keys(&mut sim, car, 2.0, [0.0; 4]);
            assert!(sim.vehicle_speed(car) < 0.01 && sim.vehicle_gear(car) >= 0);

            // W: forward, along -Z.
            hold_keys(&mut sim, car, 4.0, [1.0, 0.0, 0.0, 0.0]);
            assert!(forward_speed(&sim, car) > 15.0 && sim.vehicle_pose(car)[2] < -30.0);

            // W and A: the front wheels steer left and the car turns left (+Y).
            hold_keys(&mut sim, car, 1.0, [1.0, 0.0, 1.0, 0.0]);
            let steers = sim.vehicle_wheel_steers(car);
            assert!(steers[0] > 0.0 && steers[1] > 0.0 && sim.vehicle_angvel(car)[1] > 0.05, "{steers:?}");
            // D: right.
            hold_keys(&mut sim, car, 1.0, [1.0, 0.0, -1.0, 0.0]);
            assert!(sim.vehicle_wheel_steers(car)[0] < 0.0 && sim.vehicle_angvel(car)[1] < -0.05);

            // S: the car brakes to a stop, then the same key backs it up (brake-to-reverse).
            hold_keys(&mut sim, car, 5.0, [0.0, 1.0, 0.0, 0.0]);
            assert!(sim.vehicle_gear(car) == -1 && forward_speed(&sim, car) < -1.0);

            // W again, then Space: the handbrake slows the car.
            hold_keys(&mut sim, car, 3.0, [1.0, 0.0, 0.0, 0.0]);
            let before = forward_speed(&sim, car);
            assert!(sim.vehicle_gear(car) >= 1 && before > 3.0);
            hold_keys(&mut sim, car, 1.0, [0.0, 0.0, 0.0, 1.0]);
            assert!(forward_speed(&sim, car) < before - 1.0);
        }
    }

    #[test]
    fn vehicle_state_set_from_javascript_reads_back() {
        let mut sim = flat_sim();
        let car = sim.add_hatch(10.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        run(&mut sim, 1.0);

        // A quarter turn about Y, given unnormalized.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        sim.set_vehicle_pose(car, 1.0, 2.0, 3.0, 0.0, 2.0 * h, 0.0, 2.0 * h);
        assert_close(&sim.vehicle_pose(car), &[1.0, 2.0, 3.0, 0.0, h, 0.0, h]);
        sim.set_vehicle_linvel(car, 4.0, 5.0, 6.0);
        assert_close(&sim.vehicle_linvel(car), &[4.0, 5.0, 6.0]);
        sim.set_vehicle_angvel(car, 0.1, 0.2, 0.3);
        assert_close(&sim.vehicle_angvel(car), &[0.1, 0.2, 0.3]);

        sim.set_vehicle_wheel_steers(car, &[0.1, 0.2, 0.3, 0.4]);
        assert_close(&sim.vehicle_wheel_steers(car), &[0.1, 0.2, 0.3, 0.4]);
        sim.set_vehicle_wheel_omegas(car, &[10.0, 11.0, 12.0, 13.0]);
        assert_close(&sim.vehicle_wheel_omegas(car), &[10.0, 11.0, 12.0, 13.0]);
        // A shorter array sets the first wheels only.
        sim.set_vehicle_wheel_omegas(car, &[1.0]);
        assert_close(&sim.vehicle_wheel_omegas(car), &[1.0, 11.0, 12.0, 13.0]);

        // Inputs are clamped.
        sim.set_vehicle_input(car, 0.25, 2.0, -3.0, 0.5);
        assert_close(&sim.vehicle_input(car), &[0.25, 1.0, -1.0, 0.5]);
        sim.set_vehicle_manual_mode(car, true);
        sim.set_vehicle_gear(car, 3);
        assert!(sim.vehicle_manual_mode(car));
        assert_eq!(sim.vehicle_gear(car), 3);
        sim.set_vehicle_gear(car, 99);
        assert_eq!(sim.vehicle_gear(car), 5);

        // The body state set is the one the next tick starts from: the car moves on from where it was put.
        sim.set_vehicle_input(car, 0.0, 0.0, 0.0, 0.0);
        sim.set_vehicle_pose(car, 20.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        sim.set_vehicle_linvel(car, 0.0, 0.0, -10.0);
        sim.set_vehicle_angvel(car, 0.0, 0.0, 0.0);
        sim.step();
        let pose = sim.vehicle_pose(car);
        assert!((pose[0] - 20.0).abs() < 0.01 && pose[2] < -0.1 && pose[2] > -0.2, "{pose:?}");
        // In manual mode the box holds the gear it was given.
        assert_eq!(sim.vehicle_gear(car), 5);
    }

    #[test]
    fn a_reset_vehicle_is_put_there_at_rest_and_drives_again() {
        let mut sim = flat_sim();
        let car = sim.add_vehicle(&hatch_setup(), 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // Flat out and turning: speed, a high gear, revs, spinning and steered wheels.
        hold_keys(&mut sim, car, 4.0, [1.0, 0.0, 0.0, 0.0]);
        hold_keys(&mut sim, car, 0.5, [1.0, 0.0, 1.0, 0.0]);
        assert!(sim.vehicle_speed(car) > 10.0 && sim.vehicle_gear(car) >= 2 && sim.vehicle_engine_rpm(car) > 2000.0);

        // A quarter turn about Y, 50 m away: there at once, with no velocity.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        sim.reset_vehicle(car, 50.0, 0.6, 20.0, 0.0, h, 0.0, h);
        assert_close(&sim.vehicle_pose(car), &[50.0, 0.6, 20.0, 0.0, h, 0.0, h]);
        assert_close(&sim.vehicle_linvel(car), &[0.0; 3]);
        assert_close(&sim.vehicle_angvel(car), &[0.0; 3]);

        // Its next tick clears the rest, with the key still held: 1st gear, the engine at idle, the wheels still and
        // straight; the body falls one tick's gravity and nothing more.
        sim.set_vehicle_input(car, 1.0, 0.0, 1.0, 0.0);
        sim.step();
        assert_eq!(sim.vehicle_gear(car), 1);
        assert!((sim.vehicle_engine_rpm(car) - 850.0).abs() < 1e-3, "rpm {}", sim.vehicle_engine_rpm(car));
        assert_close(&sim.vehicle_wheel_omegas(car), &[0.0; 4]);
        assert_close(&sim.vehicle_wheel_steers(car), &[0.0; 4]);
        let (pose, linvel) = (sim.vehicle_pose(car), sim.vehicle_linvel(car));
        assert!((pose[0] - 50.0).abs() < 1e-4 && (pose[2] - 20.0).abs() < 1e-4 && pose[1] < 0.6 && pose[1] > 0.59, "{pose:?}");
        assert!(linvel[0].abs() < 1e-4 && linvel[2].abs() < 1e-4 && linvel[1] < 0.0 && linvel[1] > -0.2, "{linvel:?}");

        // It settles where it was put and drives off along its new heading (-Z turned a quarter left: -X).
        hold_keys(&mut sim, car, 2.0, [0.0; 4]);
        let pose = sim.vehicle_pose(car);
        assert!(sim.vehicle_speed(car) < 0.01 && (pose[0] - 50.0).abs() < 0.05 && (pose[2] - 20.0).abs() < 0.05, "{pose:?}");
        hold_keys(&mut sim, car, 3.0, [1.0, 0.0, 0.0, 0.0]);
        let pose = sim.vehicle_pose(car);
        assert!(pose[0] < 40.0 && (pose[2] - 20.0).abs() < 0.5 && sim.vehicle_speed(car) > 10.0, "{pose:?}");
    }

    #[test]
    fn two_vehicles_are_independent() {
        let mut sim = flat_sim();
        let a = sim.add_hatch(10.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // The second faces +X (a quarter turn right, about -Y), clear of the first.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let b = sim.add_hatch(-10.0, 0.6, 10.0, 0.0, -h, 0.0, h);
        assert_eq!((a, b, sim.vehicle_count()), (0, 1, 2));

        run(&mut sim, 2.0);
        sim.set_vehicle_input(b, 1.0, 0.0, 0.0, 0.0);
        run(&mut sim, 2.0);
        let (pa, pb) = (sim.vehicle_pose(a), sim.vehicle_pose(b));
        println!("a at {pa:?}, b at {pb:?}");
        assert!(sim.vehicle_speed(a) < 0.01 && (pa[0] - 10.0).abs() < 0.01 && pa[2].abs() < 0.01);
        assert_close(&sim.vehicle_input(a), &[0.0, 0.0, 0.0, 0.0]);
        assert!(sim.vehicle_speed(b) > 5.0 && pb[0] > -7.0 && (pb[2] - 10.0).abs() < 0.5);
        assert!(sim.vehicle_wheel_omegas(a).iter().all(|w| w.abs() < 0.1));
        assert!(sim.vehicle_step_us(a) > 0.0 && sim.vehicle_step_us(b) > 0.0);
    }

    fn assert_near(a: &[f32], b: &[f32], tolerance: f32) {
        assert_eq!(a.len(), b.len(), "{a:?} vs {b:?}");
        assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < tolerance), "{a:?} vs {b:?}");
    }

    #[test]
    fn a_remote_vehicle_is_moved_only_by_what_is_set() {
        let mut sim = flat_sim();
        // 3 m up: a car with its own tick would fall.
        let car = sim.add_hatch(0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert!(!sim.vehicle_remote(car));
        sim.set_vehicle_remote(car, true);
        assert!(sim.vehicle_remote(car));

        // What a remote car is told: throttle and full left lock, a gear, its wheels' steer and speed. Its tick would
        // steer the wheels from the input and drive the car; none of that happens, and the values stay as set.
        sim.set_vehicle_input(car, 1.0, 0.0, 1.0, 0.0);
        sim.set_vehicle_manual_mode(car, true);
        sim.set_vehicle_gear(car, 2);
        sim.set_vehicle_wheel_steers(car, &[0.3, 0.25, 0.0, 0.0]);
        sim.set_vehicle_wheel_omegas(car, &[20.0, 21.0, 22.0, 23.0]);
        sim.set_vehicle_linvel(car, 0.0, 0.0, -10.0);
        run(&mut sim, 1.0);
        assert_close(&sim.vehicle_pose(car), &[0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        assert_near(&sim.vehicle_linvel(car), &[0.0, 0.0, 0.0], 1e-3);
        assert_close(&sim.vehicle_wheel_steers(car), &[0.3, 0.25, 0.0, 0.0]);
        assert_close(&sim.vehicle_wheel_omegas(car), &[20.0, 21.0, 22.0, 23.0]);
        assert_close(&sim.vehicle_input(car), &[1.0, 0.0, 1.0, 0.0]);
        assert_eq!(sim.vehicle_gear(car), 2);

        // A pose set moves it there over the next step, one pose per tick: 10 m/s along -Z, then a turn on the spot at
        // 1 rad/s about Y. Its velocities are those the poses make.
        let dt = 1.0 / sim.tick_rate();
        let mut z = 0.0;
        for _ in 0..30 {
            z -= 10.0 * dt;
            sim.set_vehicle_pose(car, 0.0, 3.0, z, 0.0, 0.0, 0.0, 1.0);
            sim.step();
            assert_near(&sim.vehicle_pose(car), &[0.0, 3.0, z, 0.0, 0.0, 0.0, 1.0], 1e-4);
        }
        assert_near(&sim.vehicle_linvel(car), &[0.0, 0.0, -10.0], 1e-2);
        assert_near(&sim.vehicle_angvel(car), &[0.0, 0.0, 0.0], 1e-4);
        for i in 1..=30 {
            let yaw = dt * i as f32;
            sim.set_vehicle_pose(car, 0.0, 3.0, z, 0.0, (yaw / 2.0).sin(), 0.0, (yaw / 2.0).cos());
            sim.step();
        }
        assert_near(&sim.vehicle_angvel(car), &[0.0, 1.0, 0.0], 1e-2);
        // With no pose set it stays where the last one put it.
        let p = sim.vehicle_pose(car);
        run(&mut sim, 0.5);
        assert_close(&sim.vehicle_pose(car), &p);
        assert_near(&sim.vehicle_linvel(car), &[0.0, 0.0, 0.0], 1e-3);

        // Reset 100 m away (a teleport): there at once and through the next step, with no velocity from the jump.
        sim.reset_vehicle(car, 100.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert_close(&sim.vehicle_pose(car), &[100.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        sim.step();
        assert_close(&sim.vehicle_pose(car), &[100.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        assert_near(&sim.vehicle_linvel(car), &[0.0, 0.0, 0.0], 1e-3);
        assert_near(&sim.vehicle_angvel(car), &[0.0, 0.0, 0.0], 1e-3);
        // Its wheels keep what was set: a remote car's reset is its place only.
        assert_close(&sim.vehicle_wheel_omegas(car), &[20.0, 21.0, 22.0, 23.0]);

        // Made local again, it runs its own tick: it falls to the ground.
        sim.set_vehicle_remote(car, false);
        assert!(!sim.vehicle_remote(car));
        run(&mut sim, 2.0);
        assert!(sim.vehicle_pose(car)[1] < 1.0, "{:?}", sim.vehicle_pose(car));
    }

    #[test]
    fn the_tires_evolve_reset_and_are_set_on_a_remote_car_through_the_api() {
        let mut sim = flat_sim();
        let car = sim.add_vehicle(&hatch_setup(), 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // Another player's copy, 10 m to the side and 3 m up.
        let remote = sim.add_vehicle(&hatch_setup(), 10.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        sim.set_vehicle_remote(remote, true);
        let tires = |sim: &Sim, v| {
            (sim.vehicle_tire_temperatures(v), sim.vehicle_tire_pressures(v), sim.vehicle_tire_conditions(v))
        };

        // Off by default; on, as the page turns them on for its own car.
        assert!(!sim.vehicle_tire_temperature_auto(car) && !sim.vehicle_tire_wear_auto(car));
        sim.set_vehicle_tire_temperature_auto(car, true);
        sim.set_vehicle_tire_wear_auto(car, true);
        assert!(sim.vehicle_tire_temperature_auto(car) && sim.vehicle_tire_wear_auto(car));
        let start = tires(&sim, car);
        assert_eq!(start, tires(&sim, remote));
        assert!(start.2.iter().all(|&c| c == 1.0), "{start:?}");

        // Off the line, through a turn, then a stop: every tire's temperature and pressure moved, every tire wore.
        hold_keys(&mut sim, car, 4.0, [1.0, 0.0, 0.0, 0.0]);
        hold_keys(&mut sim, car, 1.0, [1.0, 0.0, 1.0, 0.0]);
        hold_keys(&mut sim, car, 2.0, [0.0, 1.0, 0.0, 0.0]);
        let driven = tires(&sim, car);
        println!("tires driven: {driven:.4?}, from {start:.4?}");
        assert!(driven.0.iter().zip(&start.0).all(|(a, b)| a != b), "{driven:?}");
        assert!(driven.1.iter().zip(&start.1).all(|(a, b)| a != b), "{driven:?}");
        assert!(driven.2.iter().all(|&c| c < 1.0 && c > 0.9), "{driven:?}");

        // The remote car runs no tick: its tires are what is set, and the temperatures bring the pressures they give,
        // the same as the driven car's own.
        assert_eq!(tires(&sim, remote), start);
        sim.set_vehicle_tire_temperatures(remote, &driven.0);
        sim.set_vehicle_tire_conditions(remote, &driven.2);
        run(&mut sim, 1.0);
        let copy = tires(&sim, remote);
        assert_eq!((&copy.0, &copy.2), (&driven.0, &driven.2));
        assert_near(&copy.1, &driven.1, 1e-5);
        // A shorter array sets the first wheels only.
        sim.set_vehicle_tire_conditions(remote, &[0.5]);
        assert_eq!(sim.vehicle_tire_conditions(remote), [0.5, driven.2[1], driven.2[2], driven.2[3]]);

        // A reset puts the tires back to their start state at once, before the next tick (the state the network sends
        // in between has them), the tick keeps them there, and they evolve again from there.
        sim.reset_vehicle(car, 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert_eq!(tires(&sim, car), start);
        sim.step();
        assert_eq!(tires(&sim, car), start);
        hold_keys(&mut sim, car, 2.0, [1.0, 0.0, 0.0, 0.0]);
        assert_ne!(tires(&sim, car).0, start.0);
    }

    #[test]
    fn a_local_car_collides_with_a_remote_one() {
        let mut sim = flat_sim();
        let local = sim.add_hatch(0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // 20 m ahead (-Z), facing the same way, settled on its wheels before it is made remote.
        let remote = sim.add_hatch(0.0, 0.6, -20.0, 0.0, 0.0, 0.0, 1.0);
        run(&mut sim, 2.0);
        sim.set_vehicle_remote(remote, true);
        let parked = sim.vehicle_pose(remote);

        // Driven into its back. The hull reaches 1.81 m ahead of the body's origin and 1.49 m behind it, so the local
        // car's origin stops 3.3 m behind the remote one's.
        let mut nearest = f32::MAX;
        for (seconds, input) in [(4.0, [1.0, 0.0, 0.0, 0.0]), (1.0, [0.0; 4])] {
            for _ in 0..(seconds * sim.tick_rate()) as usize {
                sim.set_vehicle_input(local, input[0], input[1], input[2], input[3]);
                sim.step();
                nearest = nearest.min(sim.vehicle_pose(local)[2]);
            }
        }
        let p = sim.vehicle_pose(local);
        println!("into a parked remote car at z {:.2}: nearest body z {nearest:.3}, rests at {:.2?}", parked[2], &p[..3]);
        assert!(nearest > parked[2] + 3.3 - 0.2 && nearest < parked[2] + 3.3 + 0.3, "{nearest}");
        // It is not pushed: it stays where its pose was set.
        assert_close(&sim.vehicle_pose(remote), &parked);

        // The remote car backing up at 2 m/s for 2 s pushes the local one along.
        let dt = 1.0 / sim.tick_rate();
        let start = p[2];
        for i in 1..=(2.0 * sim.tick_rate()) as usize {
            let z = parked[2] + 2.0 * dt * i as f32;
            sim.set_vehicle_pose(remote, parked[0], parked[1], z, parked[3], parked[4], parked[5], parked[6]);
            sim.set_vehicle_input(local, 0.0, 0.0, 0.0, 0.0);
            sim.step();
            let gap = sim.vehicle_pose(local)[2] - z;
            assert!(gap > 3.3 - 0.2, "the remote car went into the local one: gap {gap}");
        }
        let pushed = sim.vehicle_pose(local)[2] - start;
        println!("pushed {pushed:.2} m by the remote car backing up 4 m");
        assert!(pushed > 3.0, "{pushed}");
    }

    #[test]
    fn a_removed_vehicle_leaves_the_world_and_the_later_ones_move_down() {
        let mut sim = flat_sim();
        let a = sim.add_hatch(0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        let b = sim.add_hatch(10.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        let c = sim.add_hatch(20.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        sim.set_vehicle_remote(c, true);
        run(&mut sim, 1.0);
        let (bodies, colliders) = (sim.world.bodies.len(), sim.world.colliders.len());
        assert_eq!((bodies, colliders), (3, 1 + 3 * 2));

        sim.remove_vehicle(b);
        assert_eq!(sim.vehicle_count(), 2);
        assert_eq!((sim.world.bodies.len(), sim.world.colliders.len()), (2, 1 + 2 * 2));
        // a keeps its index; c is index 1 now.
        assert!(sim.vehicle_pose(a)[0].abs() < 0.01 && !sim.vehicle_remote(a));
        assert!((sim.vehicle_pose(1)[0] - 20.0).abs() < 0.01 && sim.vehicle_remote(1));
        // Nothing is left where b was: a ray down there meets the ground.
        run(&mut sim, 1.0);
        let ray = Ray::new(Vector::new(10.0, 5.0, 0.0), Vector::new(0.0, -1.0, 0.0));
        let toi = sim.world.cast_ray(&ray, 100.0, true, QueryFilter::default()).unwrap().1;
        assert!((toi - 5.0).abs() < 1e-4, "{toi}");

        sim.remove_vehicle(1);
        sim.remove_vehicle(a);
        assert_eq!((sim.vehicle_count(), sim.world.bodies.len(), sim.world.colliders.len()), (0, 0, 1));
        run(&mut sim, 0.5);
    }

    /// A flat grid on y = 0 of `nx` by `nz` square cells of `cell` m from (x0, z0), as the ground of
    /// `web/simple-track.glb` is: each triangle with its own three vertices, wound counter-clockwise seen from above,
    /// and one triangle of zero area (three points along one edge).
    fn grid_mesh(x0: f32, z0: f32, nx: usize, nz: usize, cell: f32) -> (Vec<f32>, Vec<u32>) {
        let mut v = Vec::new();
        let mut tri = |points: [[f32; 2]; 3]| points.iter().for_each(|p| v.extend([p[0], 0.0, p[1]]));
        for i in 0..nx {
            for k in 0..nz {
                let (xa, za) = (x0 + i as f32 * cell, z0 + k as f32 * cell);
                let (xb, zb) = (xa + cell, za + cell);
                tri([[xa, za], [xa, zb], [xb, za]]);
                tri([[xb, za], [xa, zb], [xb, zb]]);
            }
        }
        tri([[x0, z0], [x0 + cell / 2.0, z0], [x0 + cell, z0]]);
        let indices = (0..v.len() as u32 / 3).collect();
        (v, indices)
    }

    /// A cube of side 1 about the origin, its 8 corners shared, wound counter-clockwise seen from outside.
    fn cube_mesh() -> (Vec<f32>, Vec<u32>) {
        // Corner i: x, y, z at +0.5 where bits 1, 2, 4 of i are set.
        let bit = |i: u32, b: u32| if i & b == 0 { -0.5 } else { 0.5 };
        let vertices = (0..8).flat_map(|i| [bit(i, 1), bit(i, 2), bit(i, 4)]).collect();
        let faces = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
        let indices = faces.iter().flat_map(|[a, b, c, d]| [*a, *b, *c, *a, *c, *d]).collect();
        (vertices, indices)
    }

    #[test]
    fn a_hatch_settles_on_a_mesh_collider_and_reads_its_surface_kind() {
        // Where the hatch rests on the flat box ground.
        let mut flat = flat_sim();
        let car = flat.add_vehicle(&hatch_setup(), 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        run(&mut flat, 2.0);
        let rest_y = flat.vehicle_pose(car)[1];

        let mut braking = Vec::new();
        for (kind, surface, grip) in [(1, SurfaceKind::Asphalt, 1.0), (3, SurfaceKind::Grass, 0.5)] {
            let mut sim = Sim::new();
            // A strip 20 m wide from z 20 to -220, its node 0.5 m up as the track's ground is.
            let (vertices, indices) = grid_mesh(-10.0, -220.0, 10, 120, 2.0);
            sim.add_mesh_collider(&vertices, &indices, kind, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0).unwrap();
            let car = sim.add_vehicle(&hatch_setup(), 0.0, 1.1, 0.0, 0.0, 0.0, 0.0, 1.0);
            run(&mut sim, 2.0);
            let y = sim.vehicle_pose(car)[1];
            assert!(sim.vehicle_speed(car) < 0.01, "speed at rest {}", sim.vehicle_speed(car));
            assert!((y - 0.5 - rest_y).abs() < 1e-3, "rests at y {y}; on the box at {rest_y}, 0.5 lower");
            let fl = sim.vehicles[car].wheel_telemetry(0, 0).unwrap();
            assert_eq!((fl.surface(), fl.surface_grip()), (surface, grip));

            // The grip is measured as the braking distance from 15 m/s.
            while forward_speed(&sim, car) < 15.0 {
                sim.set_vehicle_input(car, 1.0, 0.0, 0.0, 0.0);
                sim.step();
            }
            let p0 = sim.vehicle_pose(car);
            while forward_speed(&sim, car) >= 0.5 {
                sim.set_vehicle_input(car, 0.0, 1.0, 0.0, 0.0);
                sim.step();
            }
            let p = sim.vehicle_pose(car);
            let d = Vector::new(p[0] - p0[0], 0.0, p[2] - p0[2]).length();
            println!("{surface:?} mesh: rests at y {y:.4} (box {rest_y:.4} + 0.5), brakes from 15 m/s over {d:.2} m");
            braking.push(d);
        }
        assert!(braking[1] > 1.1 * braking[0], "{braking:?}");
    }

    #[test]
    fn the_wheels_and_the_shift_read_back_for_the_sounds() {
        let mut sim = Sim::new();
        let (vertices, indices) = grid_mesh(-10.0, -220.0, 10, 120, 2.0);
        sim.add_mesh_collider(&vertices, &indices, 3, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0).unwrap();
        let car = sim.add_vehicle(&hatch_setup(), 0.0, 1.1, 0.0, 0.0, 0.0, 0.0, 1.0);
        // Each getter is the wheels' telemetry, FL, FR, RL, RR.
        let telemetry = |sim: &Sim| -> Vec<(u8, f32, u8)> {
            (0..2)
                .flat_map(|a| (0..2).map(move |s| (a, s)))
                .map(|(a, s)| sim.vehicles[car].wheel_telemetry(a, s).unwrap())
                .map(|t| (t.is_grounded() as u8, t.sigma() as f32, t.surface() as u8))
                .collect()
        };
        let read = |sim: &Sim| -> Vec<(u8, f32, u8)> {
            let (g, s, k) = (sim.vehicle_wheel_grounded(car), sim.vehicle_wheel_slips(car), sim.vehicle_wheel_surfaces(car));
            (0..4).map(|i| (g[i], s[i], k[i])).collect()
        };
        run(&mut sim, 2.0);
        assert_eq!(read(&sim), telemetry(&sim));
        assert!(read(&sim).iter().all(|&(g, s, k)| g == 1 && s < 0.1 && k == 3), "{:?}", read(&sim));

        // Full throttle: a shift is under way on some ticks, and the getter says so on exactly those.
        let mut shifting = 0;
        for _ in 0..(6.0 * sim.tick_rate()) as usize {
            sim.set_vehicle_input(car, 1.0, 0.0, 0.0, 0.0);
            sim.step();
            assert_eq!(sim.vehicle_shifting(car), sim.vehicles[car].drivetrain_telemetry().is_shifting());
            shifting += sim.vehicle_shifting(car) as usize;
        }
        assert!(shifting > 0);
        // The handbrake at speed: the rear wheels slide past their grip limit.
        for _ in 0..(0.5 * sim.tick_rate()) as usize {
            sim.set_vehicle_input(car, 0.0, 0.0, 0.0, 1.0);
            sim.step();
        }
        assert_eq!(read(&sim), telemetry(&sim));
        assert!(read(&sim)[2].1 > 1.0 && read(&sim)[3].1 > 1.0, "{:?}", read(&sim));

        // In the air: no wheel grounded, no surface.
        sim.set_vehicle_pose(car, 0.0, 30.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        sim.step();
        assert_eq!(read(&sim), telemetry(&sim));
        assert!(read(&sim).iter().all(|&(g, _, k)| g == 0 && k == 0), "{:?}", read(&sim));
    }

    #[test]
    fn the_suspension_and_the_tire_temperature_range_read_back_for_the_telemetry_panel() {
        let mut sim = flat_sim();
        // The rear axle's tires their own optimum and window, so each axle is seen to give its own wheels theirs.
        let mut setup = hatch_setup();
        setup.set_axle(1, "tire_optimum_temp", &[100.0]).unwrap();
        setup.set_axle(1, "tire_temp_window", &[30.0]).unwrap();
        let car = sim.add_vehicle(&setup, 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        let front = RacerAxleSettings::default();
        let (optimum, window) = (front.tire_optimum_temp as f32, front.tire_temp_window as f32);
        assert_eq!(sim.vehicle_tire_optimum_temperatures(car), [optimum, optimum, 100.0, 100.0]);
        assert_eq!(sim.vehicle_tire_temperature_windows(car), [window, window, 30.0, 30.0]);

        // At rest, FL, FR, RL, RR: each spring compressed by its wheel's share of the weight (from the centre of mass
        // between the axles) over its rate, as a share of its travel (hatch_setup: 1050 kg, centre of mass z -0.3417,
        // axles at z -1.2019 and 0.9485, rates 49740 and 43860 N/m, travel 0.19 m).
        let (com, front_z, rear_z) = (-0.34171495, -1.2018897542953493, 0.9485472539961338);
        let front_load = 1050.0 * 9.81 * (rear_z - com) / (rear_z - front_z) / 2.0;
        let rear_load = 1050.0 * 9.81 * (com - front_z) / (rear_z - front_z) / 2.0;
        let (front_rest, rear_rest) = (front_load / 49740.0 / 0.19, rear_load / 43860.0 / 0.19);
        run(&mut sim, 2.0);
        let rest = sim.vehicle_wheel_compressions(car);
        let expected = [front_rest, front_rest, rear_rest, rear_rest];
        assert!(rest.iter().zip(expected).all(|(&c, e)| (c as f64 - e).abs() < 1e-3), "{rest:?} vs {expected:?}");

        // In the air: every wheel at full droop.
        sim.set_vehicle_pose(car, 0.0, 30.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        sim.step();
        assert_eq!(sim.vehicle_wheel_compressions(car), [0.0; 4]);
    }

    #[test]
    fn the_engine_torque_reads_back_for_the_engine_panel() {
        let mut sim = flat_sim();
        let car = sim.add_vehicle(&hatch_setup(), 0.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        // hatch_setup's engine: idle 850, redline 6400, peak 235 N*m at 4600 rpm, friction 10 N*m + 0.024 N*m per
        // rad/s, the limiter band the default 250 rpm.
        assert_eq!(sim.vehicle_engine_rpm_range(car), [850.0, 6400.0]);
        let friction = |rpm: f64| 10.0 + 0.024 * rpm * std::f64::consts::TAU / 60.0;
        let full = |rpm: f32| sim.vehicle_engine_full_torque(car, rpm) as f64;
        // At the peak, the peak less friction; at redline, the limiter has cut it all: friction only.
        assert!((full(4600.0) - (235.0 - friction(4600.0))).abs() < 1e-3, "{}", full(4600.0));
        assert!((full(6400.0) + friction(6400.0)).abs() < 1e-3, "{}", full(6400.0));
        // Under the peak, less: the curve rises to it from idle.
        assert!(full(850.0) < full(3000.0) && full(3000.0) < full(4600.0), "{} {}", full(850.0), full(3000.0));

        // Driving: the getter is the telemetry's. At full throttle, from second gear (first is held back by the
        // traction control) and 0.3 s past a shift, it is the full-throttle torque at the rpm, within 1 N*m (the
        // telemetry is the last substep's, the rpm after it).
        run(&mut sim, 2.0);
        let (mut since_shift, mut checked) = (0, 0);
        for _ in 0..(6.0 * sim.tick_rate()) as usize {
            sim.set_vehicle_input(car, 1.0, 0.0, 0.0, 0.0);
            sim.step();
            let now = sim.vehicle_engine_torque(car);
            assert_eq!(now, sim.vehicles[car].drivetrain_telemetry().engine_torque() as f32);
            since_shift = if sim.vehicle_shifting(car) { 0 } else { since_shift + 1 };
            if sim.vehicle_gear(car) >= 2 && since_shift as f32 >= 0.3 * sim.tick_rate() {
                let at_rpm = sim.vehicle_engine_full_torque(car, sim.vehicle_engine_rpm(car));
                assert!((now - at_rpm).abs() < 1.0, "{now} vs {at_rpm} at {} rpm", sim.vehicle_engine_rpm(car));
                checked += 1;
            }
        }
        assert!(checked as f32 > 2.0 * sim.tick_rate(), "{checked}");
    }

    #[test]
    fn a_scaled_mesh_collider_sits_where_its_node_puts_it() {
        let mut sim = flat_sim();
        let (vertices, indices) = cube_mesh();
        // An obstacle: scaled 4 (a 4 m cube), turned 30 degrees left about Y, standing on the ground at (10, 0, -20).
        let (s, c) = (15f32.to_radians().sin(), 15f32.to_radians().cos());
        sim.add_mesh_collider(&vertices, &indices, 0, 10.0, 2.0, -20.0, 0.0, s, 0.0, c, 4.0, 4.0, 4.0).unwrap();
        // The scale goes on before the turn: 6 x 4 x 8 in the mesh's space, a quarter turn left, so 8 x 4 x 6 in the
        // world, x -14..-6, z -23..-17.
        let h = std::f32::consts::FRAC_1_SQRT_2;
        sim.add_mesh_collider(&vertices, &indices, 0, -10.0, 2.0, -20.0, 0.0, h, 0.0, h, 6.0, 4.0, 8.0).unwrap();
        // The broad phase takes new colliders in on a step.
        sim.step();
        let hit = |origin: [f32; 3], dir: [f32; 3]| {
            let ray = Ray::new(Vector::from_array(origin), Vector::from_array(dir));
            sim.world.cast_ray(&ray, 100.0, true, QueryFilter::default()).unwrap().1
        };
        // The top face at 4 m; the face the car meets, 30 degrees off square, 2 / cos 30 from the centre.
        assert!((10.0 - hit([10.0, 10.0, -20.0], [0.0, -1.0, 0.0]) - 4.0).abs() < 1e-4);
        let front = -hit([10.0, 2.0, 0.0], [0.0, 0.0, -1.0]);
        assert!((front - (-20.0 + 2.0 / 30f32.to_radians().cos())).abs() < 1e-4, "{front}");
        assert!((hit([-10.0, 2.0, 0.0], [0.0, 0.0, -1.0]) - 17.0).abs() < 1e-4);
        assert!((-20.0 + hit([-20.0, 2.0, -20.0], [1.0, 0.0, 0.0]) - -14.0).abs() < 1e-4);

        // The hatch driven head on into the second one stops at its face, z -17: the hull's front is 1.81 m ahead of
        // the body's origin.
        let car = sim.add_vehicle(&hatch_setup(), -10.0, 0.6, 0.0, 0.0, 0.0, 0.0, 1.0);
        let mut nearest = f32::MAX;
        for (seconds, input) in [(1.0, [0.0; 4]), (5.0, [1.0, 0.0, 0.0, 0.0]), (2.0, [0.0; 4])] {
            for _ in 0..(seconds * sim.tick_rate()) as usize {
                sim.set_vehicle_input(car, input[0], input[1], input[2], input[3]);
                sim.step();
                nearest = nearest.min(sim.vehicle_pose(car)[2]);
            }
        }
        let p = sim.vehicle_pose(car);
        println!("into the obstacle: nearest body z {nearest:.3}, rests at {:.2?}, {:.3} m/s", &p[..3], sim.vehicle_speed(car));
        assert!(nearest > -17.0 + 1.81 - 0.2 && nearest < -17.0 + 1.81 + 0.2, "{nearest}");
        assert!(sim.vehicle_speed(car) < 0.5 && p[2] > -17.0 && (p[0] + 10.0).abs() < 4.0, "{p:?}");
    }

    #[test]
    fn a_wrong_collider_is_refused_and_adds_nothing() {
        let mut sim = Sim::new();
        let (v, i) = cube_mesh();
        let id = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        let mesh = |sim: &mut Sim, v: &[f32], i: &[u32], kind: u32, p: [f32; 7], s: [f32; 3]| {
            sim.add_mesh_collider(v, i, kind, p[0], p[1], p[2], p[3], p[4], p[5], p[6], s[0], s[1], s[2])
        };
        let mut nan = v.clone();
        nan[4] = f32::NAN;
        for (result, why) in [
            (mesh(&mut sim, &v, &i, 5, id, [1.0; 3]), "kind 5"),
            (mesh(&mut sim, &v, &i[..35], 0, id, [1.0; 3]), "35 indices"),
            (mesh(&mut sim, &v[..23], &i, 0, id, [1.0; 3]), "23 vertex numbers"),
            (mesh(&mut sim, &v, &[], 0, id, [1.0; 3]), "no triangle"),
            (mesh(&mut sim, &v, &[0, 1, 8], 0, id, [1.0; 3]), "index past the vertices"),
            (mesh(&mut sim, &nan, &i, 0, id, [1.0; 3]), "NaN vertex"),
            (mesh(&mut sim, &v, &i, 0, id, [1.0, 0.0, 1.0]), "zero scale"),
            (mesh(&mut sim, &v, &i, 0, id, [1.0, -1.0, 1.0]), "negative scale"),
            (mesh(&mut sim, &v, &i, 0, [0.0; 7], [1.0; 3]), "zero quaternion"),
            (mesh(&mut sim, &v, &i, 0, [f32::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [1.0; 3]), "infinite position"),
            (sim.add_box_collider(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0), "zero half-size"),
            (sim.add_box_collider(1.0, 1.0, 1.0, 0.0, f32::NAN, 0.0, 0.0, 0.0, 0.0, 1.0), "NaN position"),
        ] {
            assert!(result.is_err(), "{why}");
        }
        assert_eq!(sim.world.colliders.len(), 0);
        mesh(&mut sim, &v, &i, 4, id, [1.0; 3]).unwrap();
        sim.add_box_collider(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0).unwrap();
        let kinds: Vec<_> = sim.world.colliders.iter().map(|(_, c)| racer_surface::kind(c)).collect();
        assert_eq!(kinds, [SurfaceKind::Sand, SurfaceKind::None]);
    }
}
