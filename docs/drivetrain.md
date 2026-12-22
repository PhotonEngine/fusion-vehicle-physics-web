# Drivetrain

`sim/src/vehicle/racer_drivetrain.rs`, `racer_engine.rs`.

Three structs nest: `RacerDrivetrain` holds one `RacerEngine` and a list of `RacerAxleDrive`,
one per axle. A car prefab sets them in its `drivetrain` group, with the engine in `drivetrain.engine` and the axles in
`drivetrain.axles` (`docs/vehicle-setup.md`). The driveline is **lumped** — engine, clutch, gearbox and driven wheels
are solved as one inertia rather than as separate bodies, so engine rpm follows driven-wheel speed × total ratio
(the test `total_ratio_per_gear`).

## RacerEngine

There is no torque curve: the engine uses a built-in shape around `peak_torque_rpm` that peaks at
`peak_torque_nm`.

- `peak_torque_nm`, `peak_torque_rpm`, `redline_rpm`, `idle_rpm`, `stall_rpm`
- `limiter_band_rpm` — the band below redline where the limiter starts cutting, rather than a hard
  wall at one rpm
- `inertia` — crank inertia; it is part of the lumped driveline, so this changes how fast the car
  picks up revs *and* its effective mass in gear
- `friction_nm`, `friction_nm_per_rads` — the two engine-braking terms, constant and
  speed-proportional. Off-throttle crank torque must go negative (the test `friction_is_coulomb_plus_viscous`).

## RacerAxleDrive

One per axle, and the list must match the suspension's axle order.

- `driven` — whether this axle receives torque at all. FWD, RWD and AWD are just which axles have
  it set.
- `torque_share` — relative weight among driven axles, normalized at runtime. Two driven axles at
  1/1 is a 50/50 split.
- `diff_type` — `Open` (0: equal torque, speeds free), `Lsd` (1: preload plus
  torque-proportional locking), `Locked` (2: a spool, speeds forced together)
- `diff_preload_nm`, `diff_power_lock`, `diff_coast_lock` — the LSD's three numbers; power and
  coast lock separately, which is what makes lift-off behaviour tunable
- `brake_torque_max` — this axle's share of braking

Differential coupling must sum to zero across an axle.

## Trailer mode

`trailer_mode` on `RacerVehicle` (`set_trailer_mode`, Rust only) is the switch for an unpowered vehicle. The engine, the gearbox
and the clutch stop existing as far as the solve is concerned, and the gearbox is held in neutral —
that last part is what keeps a brake input a brake, because the standstill brake-to-reverse selector
would otherwise pick reverse and the reverse pedal swap would hand the brake pedal to the throttle.

What keeps working: the per-axle brakes and handbrake, the cross-axle differential, ABS, and
everything outside the drivetrain. So an unpowered vehicle still needs a `RacerDrivetrain` for its
`RacerAxleDrive` entries; the engine, ratios and clutch numbers in it are never read and can be
anything — `engine` may be `None` and `gear_ratios` empty. Telemetry reports it as a car with no drivetrain: zero rpm, zero ratio,
neutral.

**Set `diff_preload_nm = 0` on a trailer's axles.** The default is `Lsd` with 40 N·m, the
cross-axle coupling runs on every axle whether or not it is driven, and `lock_torque()` honours
preload whatever the diff type — so the default ties the two wheels of an axle together on a
vehicle that owns no differential at all, and it scrubs its way round every corner fighting one.
`couple_wheels` bails at `lock_torque <= 0`, so zero is genuinely inert rather than merely small.

The flag can be toggled at runtime and the drive shares and gear follow it in both directions.

## RacerDrivetrain

**Gearbox** — `gear_ratios` (a list), `final_drive`, `reverse_ratio`, `automatic`,
`shift_time`, `upshift_rpm`, `downshift_rpm`, `shift_hysteresis_rpm`, `downshift_brake_factor`,
`upshift_spin_factor`. The hysteresis is what stops
the box hunting between two gears at a steady speed.

`downshift_rpm` is the lugging rule: under it the box drops one gear. A downshift is refused when the rpm it lands
on is not below `upshift_rpm - shift_hysteresis_rpm`, so `downshift_rpm` has a per-car ceiling of
`(upshift_rpm - shift_hysteresis_rpm) / widest ratio step`; above it the box stops downshifting into that gear. The
cars sit about 10 % under their ceiling, so they leave a braking zone in a gear that pulls. `shift_time` is the time
with the clutch open and no drive per shift; the cars use a quick track-day shift, 0.15 s.

`power_downshift`, `power_downshift_margin`, `power_downshift_throttle` — kickdown: a downshift
under throttle when it would actually gain torque, rather than only on an rpm threshold. On every car prefab. The box
goes straight to the best gear in one shift: the lowest gear that repeating the downshift rules would reach, where
each step must still lug under `downshift_rpm` or pull harder by `power_downshift_margin`, and land under the
hysteresis guard. A two-gear kickdown is one
`shift_time`, not two. The lugging rule on its own and the upshift stay one gear at a time; manual shifts are
unchanged.

The automatic box also drives like a race car's, on every car:

- **Downshift under braking** — `downshift_brake_factor` (0..1, default 0.5). With the brake pedal above it the box
  drops one gear at a time, with the normal `shift_time`, as soon as the lower gear would land under a limit that
  rises with the pedal: at the factor, where the lugging rule would land it (`downshift_rpm` in the gear it leaves);
  at full brake, the hysteresis guard itself. So the harder the braking, the earlier each shift, and 5-4-3-2 happens
  through the braking zone instead of all at once at the end.
- **The landing rpm** of every downshift but a kickdown is the higher of the engine's and the road's (the car's
  speed through the driven wheels' radius and the ratio), so wheels locked under braking, or an engine still coming
  back after a shift, cannot make the box drop gear after gear into one that over-revs.
- **No upshift on wheelspin** — `upshift_spin_factor` (0..1, default 0.2). No upshift while the driven wheels' surface
  speed is above the car's by more than this fraction of the car's speed (floored at 1 m/s), nor while the engine
  turns above its wheels on a slipping clutch (just after a spin hooks up); either way the next gear would land low
  and shift straight back. 0.2 is well above the 1-4 % the driven wheels slip when they hook up, so a normal upshift
  is never held.
- **Rev-match blip** — through a shift of the automatic box the engine gets full throttle while it turns slower than
  the new gear's driveline (a downshift; an upshift starts above it), unless the pedal is past
  `power_downshift_throttle`, so the clutch closes on matched speeds instead of dragging the driven wheels.
- Kickdown keeps its own rules (above), and coasting keeps the lugging rule.

**Clutch** — `clutch_torque_max`, `clutch_stiffness`, `clutch_engage_rpm_lo`,
`clutch_engage_rpm_hi`, `clutch_lock_slip_rads`. Auto-clutch: it slips off idle, then **locks** once
slip falls under `clutch_lock_slip_rads`, and locked is a genuinely different solve — read
`is_clutch_locked()` rather than inferring it from engagement.

**Centre diff** — `centre_diff_type`, `centre_diff_preload_nm`, `centre_diff_power_lock`,
`centre_diff_coast_lock`. Same three numbers as an axle diff, between axles. Only meaningful with
two driven axles.

**Brakes** — `brake_torque_max`, `handbrake_torque`.

## Manual shifting

From JavaScript:

```js
sim.set_vehicle_manual_mode(car, true);
sim.set_vehicle_gear(car, 3);
```

Manual mode is on the vehicle, not in its setup, because it is a per-session choice rather
than part of the car's tune. In Rust, `RacerVehicle::shift_up()` and `shift_down()` switch the box to manual mode until
`set_manual_mode(false)`.

Read the state back with `RacerDrivetrainTelemetry` — `gear()`, `engine_rpm()`,
`total_ratio()`, `is_shifting()`, `is_clutch_locked()`, `clutch_engagement()`,
`is_rev_limiting()` — or from JavaScript with `vehicle_gear`, `vehicle_engine_rpm` and `vehicle_shifting`. See
[telemetry.md](telemetry.md).
