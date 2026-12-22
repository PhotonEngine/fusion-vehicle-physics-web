# Driver assists

`sim/src/vehicle/racer_assists.rs`, run inside the vehicle's tick (`racer_vehicle.rs`).

`RacerAssists` produces two things per tick: a throttle scale, and a per-wheel brake torque. It
never steers the car and never touches the tire model — it only ever moves those two outputs, which
is what keeps it separable from the sim.

## The three levelled systems

Traction control, ABS and stability control are each an independent `Level`: `Off` (0),
`Low` (1, permissive — lets the car move around) or `High` (2, protective — holds slip
near the peak). The steering assist has **no** level; see its own section below.

All three default to `Low`, and no car prefab (`web/hatch.js`, `web/coupe.js`, `web/muscle.js`) sets them, so every
car runs them at `Low`. A prefab sets them in its `assists` group by number, like any other setup value
(`docs/vehicle-setup.md`):

```js
assists: {
  traction_control: 2,   // High
  abs_control: 2,
  stability_control: 0,  // Off
},
```

A car with no `assists` group has no assists at all.

The LOW/HIGH split is why most numbers below come in `_low` / `_high` pairs — one target for each
level, rather than one target scaled by a single "strength" dial.

## Traction control — `traction_control`

Cuts throttle, and optionally brakes a spinning wheel, to hold driven-wheel slip ratio near a
target.

`tc_slip_target_low`, `tc_slip_target_high`, `tc_gain`, `tc_attack_per_s`, `tc_release_per_s`,
`tc_brake_gain`, `tc_brake_max_nm`.

Attack and release are separate rates: cutting must be fast and restoring must be slow, or the car
oscillates between wheelspin and bogging. Read back with the drivetrain telemetry's `is_tc_active()` and `tc_cut()`.

## ABS — `abs_control`

Releases brake torque on a wheel about to lock, targeting a slip ratio rather than detecting lockup
after the fact.

`abs_slip_target_low`, `abs_slip_target_high`, `abs_gain`, `abs_attack_per_s`,
`abs_release_per_s`.

The test `abs_keeps_the_wheels_from_locking_under_full_brake` brakes from speed and checks the front wheels do not
lock with ABS on. Read back with `is_abs_active()`.

## Stability control — `stability_control`

Compares the yaw rate the steering asks for against the yaw rate the car has, and brakes
individual wheels to close the gap.

`esc_yaw_deadband_low`, `esc_yaw_deadband_high`, `esc_brake_gain`, `esc_brake_max_nm`,
`esc_throttle_cut`, `esc_rate_per_s`, `esc_sideslip_deg`, `esc_sideslip_gain`,
`esc_understeer_gradient`.

The deadband exists because a reference yaw rate is always slightly wrong — without it ESC fights
the driver in every ordinary corner. `esc_understeer_gradient` is what makes that target yaw rate
speed-dependent rather than pure kinematics. Read back with `is_esc_active()`,
`esc_yaw_error()`, `esc_yaw_reference()`.

## Steering assist — three numbers, no level

Scales max steering angle down as speed rises, so full lock at 200 km/h is not full lock at
walking pace. Full lock below `steer_assist_start_speed` (default 15 m/s, the cars 7),
tapering linearly to `steer_assist_min_scale` of lock at `steer_assist_end_speed` (default
30 m/s, the cars 23) and staying there above it.

**`steer_assist_min_scale` = 1.0 is the off switch** — it leaves the whole lock at every speed,
which falls out of the taper as a constant 1.0. There is no enable flag and no OFF/LOW/HIGH level:
only the one min scale. Every car prefab sets 0.14.

**The end speed is the number that bites.** At 48 m/s (173 km/h) it would put ordinary
cornering speeds in the first tenth of the ramp: at 70 km/h the scale would be 0.90 — full lock for any
practical purpose — and moving the min scale would change nothing you could feel.

This is a **scale on the steering limit**, not a filter on the input, so it never fights the
player's input. Read back with `steer_assist_scale()`; the test `steer_scale_tapers_with_speed` checks the taper and
that 1.0 really is off.

**Note:** steering wheels are not supported yet. A steering wheel input should ignore the steering assist.
