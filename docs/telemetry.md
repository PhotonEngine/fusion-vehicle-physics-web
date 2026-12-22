# Telemetry

`sim/src/vehicle/racer_telemetry.rs`.

Three structs with getters only: `RacerBodyTelemetry`, `RacerWheelTelemetry` and
`RacerDrivetrainTelemetry`. Only the vehicle writes them. Values are SI unless the name says otherwise.

## How to read them

The vehicle owns them and updates them in place at the end of every tick (`RacerVehicle::integrate_forces`). So:

- `body_telemetry()`, `wheel_telemetry(axle, side)` and `drivetrain_telemetry()` on `RacerVehicle` borrow the
  vehicle's own copy, which always shows the latest tick. To keep a value from an earlier tick, copy the number out.
- While the body is not dynamic (a remote vehicle, which runs no tick) the tick is skipped and the values stay as
  they were.

```rust
let body = car.body_telemetry();
let fl = car.wheel_telemetry(0, 0).unwrap(); // axle index, side (0 = left, 1 = right)
if body.speed() > 30.0 && fl.is_slipping() {
    // ...
}
```

`wheel_telemetry(axle, side)` returns `None` for an axle or side that does not exist; `axle_count()` bounds
the loop. The axle index is the order of the suspension's `axles` list: on every car prefab, 0 is the front.

JavaScript sees a few of these through `Sim` (`sim/src/lib.rs`): `vehicle_speed`, `vehicle_engine_rpm`,
`vehicle_gear`, `vehicle_shifting`, `vehicle_wheel_grounded`, `vehicle_wheel_slips` (sigma),
`vehicle_wheel_surfaces`, `vehicle_step_us` and `vehicle_step_us_peak`. The page's sounds (`web/sound.js`) read them.

## RacerBodyTelemetry

**Motion**: `speed()`, `velocity()` (world), `local_velocity()` (body frame, -Z forward),
`yaw_rate()` (rad/s), `accel_long_g()`, `accel_lat_g()`, `accel_vert_g()`.

**Attitude and load**: `roll_deg()`, `pitch_deg()`, `com_world()`, `total_load()` (sum of the
wheels' normal loads), `wheels_grounded()`.

**Solver cost**: `physics_step_us()` (smoothed), `physics_step_us_peak()` (worst since the last
`reset_physics_step_peak()`, which is on this struct), `substeps()`. The peak is the number to
watch: it is what drops frames.

**Impact damping**: `is_impact_damping_active()`, `impact_yaw_torque()`.

## RacerWheelTelemetry

**Suspension**: `is_grounded()`, `is_bottomed_out()`, `travel_used()` (0 = full droop),
`compression_ratio()`, `spring_force()`, `damper_force()`, `damper_velocity()`,
`anti_roll_force()`, `normal_load()`.

`normal_load()` is the corner load Fz, damper and anti-roll included. At rest the corners sum to the car's weight,
and each wheel's `travel_used()` is `(Fz - spring_preload) / spring_rate` for its axle.
`damper_velocity()` is the change in `travel_used()` since the last tick, per second (+ = compressing); 0 off
the ground and on the first tick after a spawn or a reset.

**Contact**: `contact_point()`, `contact_normal()`, `suspension_axis()` (world strut axis, body down),
`hub_position()`, `steer_angle_deg()`.

**Tire**: `omega()` (rad/s), `surface_speed()` (ω·r), `slip_ratio()`, `slip_angle_deg()`,
`slip_angle_lagged_deg()`, `sigma()` (normalized combined slip), `mu()`, `surface()` (the kind of
surface under the wheel, a `SurfaceKind`: `None` in the air or on an untagged collider), `surface_grip()`
(the tire's grip on that kind, its multiplier on mu; see Surface kinds in [vehicle-setup.md](vehicle-setup.md)).

**Tire state**: `tire_temperature()` (°C), `tire_pressure()` (bar), `tire_condition()` (1 new, 0 worn
out), `tire_grip()` (their multiplier on mu this tick). See the tire state in [vehicle-setup.md](vehicle-setup.md);
the state itself is set on the vehicle (`set_tire_temperatures` and the others).

`slip_angle_deg()` is instantaneous; `slip_angle_lagged_deg()` is after the relaxation filter and is the one
that made the force. They match in steady state and separate during a transition.

**Forces**: `friction_force_long()`, `friction_force_lat()`, `friction_force()` (world vector),
`saturation()`, `is_slipping()` (sigma above 1).

`saturation()` is the tire force over its limit, 1.0 at the limit. The limit is the friction ellipse, so it
stays right with `long_grip_scale` above 1. Use it for any grip-based logic.

**Drive**: `drive_torque()`, `brake_torque()` (applied, assists included), `diff_torque()`,
`effective_inertia()` (wheel plus the engine reflected through the gears), `is_driven()`.

## RacerDrivetrainTelemetry

**Engine**: `engine_rpm()`, `engine_torque()` (net at the crank), `engine_power_kw()`,
`is_rev_limiting()`.

**Throttle**: `throttle_input()` is the raw throttle input, before the brake-to-reverse swap.
`throttle_effective()` is the throttle pedal after the swap and after traction and stability control.

**Gearbox**: `gear()` (-1 reverse, 0 neutral, 1..N), `gear_count()`, `total_ratio()`, `is_shifting()`,
`is_automatic()` (false once manual mode is on).

**Clutch**: `clutch_engagement()` (0 open to 1 closed), `clutch_slip_rpm()`, `is_clutch_locked()`,
`driveline_rpm()`. Test `is_clutch_locked()` rather than comparing the engagement to 1.

**Assists**: `is_tc_active()`, `tc_cut()`, `is_abs_active()`, `is_esc_active()`, `esc_yaw_error()`,
`esc_yaw_reference()`, `steer_assist_scale()`. See [assists.md](assists.md).
