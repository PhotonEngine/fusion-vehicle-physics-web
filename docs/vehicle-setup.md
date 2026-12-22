# Vehicle setup

The sim is the Rust crate in `sim/`: `sim/src/vehicle/racer_vehicle.rs` (the vehicle and its tick),
`racer_settings.rs` (the suspension, axle and aero settings), `racer_body.rs` (the rigid body), and `sim/src/setup.rs`
(`VehicleSetup`, the car's definition as JavaScript fills it). The page (`web/index.html`) builds each car from a
prefab, a plain JavaScript object.

## The three cars

Each car is one prefab in `web/`, drawn with one of Quaternius's cars (`web/cars/`, see `web/cars/README.md`).

| Prefab | Model | Drive | Mass | Engine peak | Gears |
|---|---|---|---|---|---|
| `hatch.js` (`hatch`, "Renard 5") | `cars/NormalCar2.glb` | FWD | 1050 kg | 235 N·m | 5 |
| `coupe.js` (`coupe`, "Bavarian 333") | `cars/NormalCar1.glb` | RWD | 1250 kg | 295 N·m | 5 |
| `muscle.js` (`muscle`, "Dodgy Chugger") | `cars/Cop.glb` | RWD | 1450 kg | 525 N·m | 4 |

All three have two axles and steer with the front one. To make a new car, copy one. `sim/src/vehicle/hatch.rs` builds
the hatch in Rust for the tests, with the same numbers as `hatch.js` except the axles' geometry, which `hatch.js` fits
to its model (see the comment at the top of `hatch.js`).

## The shape of a prefab

A prefab is the groups of a `VehicleSetup` (`vehicleSetup` in `web/index.html` fills one from it), each value under
its setup name: a number, `true` or `false`, an enum's number, or an array for a vector or a list. A value left out
keeps its default; a `drivetrain`, `engine` or `assists` left out is not there. The crate refuses an unknown name, a
wrong count, a number that is not finite, or a flag or enum out of its values, and changes nothing; the page's error
says where in the prefab.

- `body`: `mass`, `center_of_mass` (body-local), `inertia_box`, `inertia_scale`, `friction`, and `hull`, a list of
  boxes (`size`, then `position`, in the body's space) that are the body's colliders.
- `suspension`: the whole-car settings (RacerSuspension below), `axles` (one RacerAxleSettings each, front first) and
  `aero_elements` (Aero below).
- `drivetrain`: the gearbox, clutch, centre diff and brakes, with `engine` and `axles` (one drive per axle, in the
  suspension's order). See [drivetrain.md](drivetrain.md).
- `assists`: see [assists.md](assists.md).
- `name`, `model` and `fx`, which are the page's, not the `VehicleSetup`'s: the name on the engine panel, the model
  (`.glb`) whose wheels the axles are fitted to at the page's `CAR_SCALE`, and the engine samples (`fx.samples`), the
  rpm they were rendered at (`idle_sample_rpm`, `sample_rpm`) and `aim`, where the audio listener sits when the car is
  driven.

Body settings shared by all three:

- `friction` 0.02, so a body scraping a wall or another car slides instead of grabbing. The tires do not use it;
  their grip is in the axles.
- `center_of_mass` set per car.
- `inertia_box`: see [Inertia box](#inertia-box).
- No collision layer or mask: the body, its wheel rays and its slipstream rays touch every collider.

### Axles and wheels

Each axle's `offset_z` (body-local Z of the axle line, forward is -Z), `height_y` and `half_track` place its wheels.

- `height_y` is the **wheel hub at full droop**. The parked car's hub sits higher by the static travel,
  `(Fz - spring_preload) / spring_rate`, and the strut anchor is `height_y + travel`.
- The page draws each wheel at its hub (`Sim::vehicle_wheel_hubs`: the full-droop place raised by the stroke used
  while on the ground), steered and spun from `vehicle_wheel_steers` and `vehicle_wheel_omegas`.
- The axle index used everywhere (telemetry, drivetrain) is the order of the suspension's `axles` list. On all three
  cars, 0 is the front and 1 the rear. The wheel arrays the `Sim` returns go axle by axle, left then right: FL, FR,
  RL, RR.

## The three groups

| Group | Struct | Doc |
|---|---|---|
| `suspension` | `RacerSuspension` | this file |
| `drivetrain` | `RacerDrivetrain` | [drivetrain.md](drivetrain.md) |
| `assists` | `RacerAssists` | [assists.md](assists.md) |

`Sim::add_vehicle` copies the setup into the new car, so a car owns its settings; the same setup can make any number
of cars.

`trailer_mode` (on `RacerVehicle`, Rust only) cuts the engine, gearbox and clutch and holds the box in neutral;
suspension, tires, steering and brakes still work. No car uses it.

## RacerSuspension

The `axles` list (one `RacerAxleSettings` per axle) plus settings for the whole car:

- `ground_layer_mask`: what the suspension rays hit (default 1).
- `substeps`: solver substeps per physics tick (1 to 16, default 4).
- `force_mode`: where the suspension force is applied: Contact Patch (0, default), Wheel Hub (1), Strut Anchor (2).
  It changes the roll and pitch couple, not just the numbers.
- `force_offset_down`, `roll_moment_scale`: move the force point down; scale friction's vertical lever arm (less body
  roll from tire force, yaw untouched).
- `ray_origin_offset`: starts the ray this far above the strut anchor so a heavily rolled car does not start it
  under the road. It does not change the measured compression.
- `aero_drag_coef`: the body's drag force is `aero_drag_coef * |v| * v` at the centre of mass (default 0.3, set by no
  car). The aero elements add theirs on top, see Aero below.
- `relaxation_enabled`: the global switch for tire relaxation; the length is per axle.
- `impact_damping_enabled`, `impact_yaw_damping`, `impact_impulse_threshold`, `impact_decay_time`,
  `impact_ground_normal_dot`: after a hit that is not the ground, damp the body's yaw for a short time.
- `surface_affects_slip_angle` (on): each wheel's grip multiplier is its tire's grip on the kind of surface it stands
  on (see Surface kinds below); with this on, that grip also widens the tire's slip peaks by its inverse, so a
  low-grip surface peaks later as well as lower.
- `ambient_temp` (25 °C): the air the tires cool toward and their cold pressure is set at (tire state).

None of the three cars changes these from their defaults; the coupe adds aero elements.

### Aero

`aero_elements` is a list of `RacerAeroElement`s, empty by default; a car with none has only the body drag. Each one
is a wing, spoiler or splitter:

- `label`: its name, a strings key (`AERO_REAR_WING`, `AERO_FRONT_SPOILER`).
- `position` (m, car-local): where its force acts. `area` (m², plan area). `angle_deg`: its angle of attack, positive
  pushes down (leading edge down), negative lifts.
- `adjustable`, `angle_min_deg`, `angle_max_deg`: an adjustable element's angle stays inside that range; a fixed one's
  is never changed.

The force, per substep next to the body drag, from the air speed `u` along the car (forward only):
`q = 0.5 × 1.225 × u²`, downforce `q × area × cl` along the car's down and drag `q × area × cd` along its back, applied
at `position` (so it pitches the body, and the load reaches the wheels through the springs). One relation for every
element (`RacerAeroElement::coefficients`): `cl = 4 × angle` (radians, held at the stall, 16°), `cd = 0.04 + cl² / 8`.
No airflow between elements. `RacerVehicle::aero_downforce()` is the last tick's sum (N).

| Car | Element | Position | Area | Angle |
|---|---|---|---|---|
| coupe | front spoiler | (0, −0.25, −1.65) | 0.18 m² | 5° |
| coupe | rear wing, adjustable 0–14° | (0, 0.59, 1.72) | 0.32 m² | 7° |

**Slipstream** (defaulted here and set by no car, so every car has it): once per tick, above 5 m/s, two
rays from the centre of mass along the car's velocity, half a metre either side of the centre line,
`slipstream_range` long (25 m) on `slipstream_layer_mask` (2). A ray that hits another vehicle counts
`(1 − distance / range) × min(that car's speed along our path / slipstream_full_speed, 1)` (30 m/s): a slow or stopped
car makes none. The mean of the two rays times `slipstream_drag_cut` (0.4) is the cut: the body drag and every
element's drag and downforce are multiplied by `1 − cut`, so a car with no elements only loses drag.
`RacerVehicle::slipstream()` is the last tick's cut. The test `slipstream_behind_another_car` checks it.

## RacerAxleSettings

One per axle. Units are SI.

- **Geometry**: `offset_z`, `height_y`, `half_track`.
- **Wheel**: `wheel_radius`, `wheel_mass`, `wheel_inertia_override` (0 = solid disc).
- **Spring**: `spring_rate`, `progression`, `travel`, `spring_preload`, `bump_stop_rate`, `bump_stop_range`.
- **Damper**: `damper_bump`, `damper_rebound`. The damper's speed is the change in the ray-measured stroke since
  the last physics tick; the stroke, and so the spring and damper forces, hold across the tick's substeps.
- **Anti-roll**: `anti_roll_rate`.
- **Steering**: `steer_enabled`, `invert_steer`, `max_steer_deg`, `steer_rate_deg_s`, `ackermann_factor`.
- **Tire**: `mu_peak`, `mu_slide`, `peak_slip_ratio`, `peak_slip_angle_deg`, `load_sensitivity`, `fz_nominal`,
  `friction_scale`, `rolling_resistance_coeff`, `relax_length_lat`, `long_grip_scale`, `pneumatic_trail`,
  `surface_grip` (the grip on each surface kind; see Surface kinds below).
- **Camber**: `camber_deg`, `camber_roll_factor`, `camber_optimum_deg`, `camber_lat_loss`, `camber_long_loss`.
- **Tire state**: `tire_start_temp`, `tire_optimum_temp`, `tire_temp_window`, `tire_temp_grip_loss`, `tire_heat_rate`,
  `tire_cool_rate`, `tire_cool_rate_speed`, `tire_pressure_cold`, `tire_pressure_optimum`, `tire_pressure_window`,
  `tire_pressure_grip_loss`, `tire_wear_rate`, `tire_wear_grip_loss`.

`long_grip_scale` stretches the friction limit along the tire's length only: above 1 the tire brakes and
accelerates harder with cornering grip unchanged. `relax_length_lat` lags the slip angle over distance travelled
(0 turns it off for that axle). `pneumatic_trail` (m, 0.04) is only the lever of the self-aligning torque: the
steering axle's tires each give `−pneumatic_trail × (1 − |lateral slip / peak slip|) × side force`, N·m with the steer
input's sign (+ = left), so the steering pulls back to centre harder with cornering load and goes light as the tires
reach their peak slip angle. The handling never reads it.

**Camber** is the wheel's tilt from the surface, in degrees, negative leaning the top of the wheel in. It scales grip
by two multipliers, both exactly 1 at 0° (no camber thrust): lateral
`1 − camber_lat_loss × ((g − camber_optimum_deg)² − camber_optimum_deg²)`, peaking at the optimum, and longitudinal
`1 − camber_long_loss × g²`, clamped to 0.5–1.5. `g` is `camber_deg` plus `camber_roll_factor` times the angle between
the body's axle line and the contact surface (body roll and the surface's own tilt, kerbs and banks); 1 is a wheel
rigid with the body. Defaults: optimum −2°, losses 0.005 and 0.004 per degree², roll factor 0, so a car at 0° drives
exactly as without camber, and −2° gives +2 % lateral and −1.6 % longitudinal grip, +3° −10.5 % and −3.6 %. With the
roll factor at 1, roll costs a car at 0° grip in corners and negative camber wins it back.

**Tire state** is per wheel on the vehicle: a temperature (°C), a pressure (bar, gauge) and a condition (1 new, 0
worn out). Its grip multiplier goes on `mu` with the others: a bell around `tire_optimum_temp`,
`1 − tire_temp_grip_loss × (1 − exp(−((T − optimum) / tire_temp_window)²))`, the same bell around
`tire_pressure_optimum`, and `1 − tire_wear_grip_loss × (1 − condition)`. At start and on `reset_to()` each wheel is at
`tire_start_temp`, the pressure the gas law gives `tire_pressure_cold` (set at `ambient_temp`) there, and condition 1.
With the defaults that is the optimum (90 °C, 2.413 bar), where the multiplier is exactly 1, so a car whose state
stays there drives exactly as without it.

The state changes only when the vehicle is told to compute it: `set_tire_temperature_auto` and `set_tire_wear_auto`
on `RacerVehicle` (`set_vehicle_tire_temperature_auto` and `set_vehicle_tire_wear_auto` on the `Sim`), both off by
default; the page turns both on for the car it drives. With temperature on, each tick the tire cools toward
`ambient_temp` at `tire_cool_rate` + `tire_cool_rate_speed` × the car's speed (per second), heats by
`tire_heat_rate` °C per kJ of its work (friction force times slip speed, plus rolling resistance; its own heating
stops at 300 °C), and its pressure follows the temperature by the gas law. With
wear on, it loses `tire_wear_rate` of its condition per MJ of sliding work. Either way the state is readable and
settable as three lists over the wheels (axle by axle, left then right: FL, FR, RL, RR): `tire_temperatures`,
`tire_pressures`, `tire_conditions` (on the `Sim`: `vehicle_tire_temperatures` and the others, with setters for the
temperatures and conditions; a temperature set there brings the pressure the gas law gives, so a remote car, which runs
no tick, has its whole state from the two lists the network carries). Locked, a set value stays; with temperature on,
a set pressure is replaced by the gas law's on the next tick. A reset puts the start state back at once.

**Grip scale** (`set_grip_scale` on `RacerVehicle`, Rust only, 1 by default) is one more multiplier on every tire's
friction limit (`mu` and the low-speed impulse cap), on whatever surface, and on the ESC's yaw ceiling (the grip it
assumes the tires have). Unlike the surface grip it leaves the slip peaks, the tire state and the loose-surface test
alone. At 1 the car drives exactly as without it.

| Setting | Default |
|---|---|
| `tire_start_temp`, `tire_optimum_temp` | 90 °C |
| `tire_temp_window`, `tire_temp_grip_loss` | 25 °C, 0.1 (a cold or overheated tire keeps 90 % of its grip) |
| `tire_heat_rate` | 0.3 °C per kJ |
| `tire_cool_rate`, `tire_cool_rate_speed` | 0.01 /s, 0.0005 /s per m/s |
| `tire_pressure_cold`, `tire_pressure_optimum` | 1.8 bar, 2.413 bar (what 1.8 bar at 25 °C gives at 90 °C) |
| `tire_pressure_window`, `tire_pressure_grip_loss` | 0.4 bar, 0.04 |
| `tire_wear_rate`, `tire_wear_grip_loss` | 0.05 per MJ, 0.2 (a worn-out tire keeps 80 %) |

**Static hold** has no settings. Below a contact-patch speed of 0.25 m/s each tire holds like static friction,
up to its peak grip, instead of using the slip law, blending back into the slip law by 0.5 m/s. That is what keeps a
braked car still on a slope.

## Inertia box

`inertia_box` is (width, height, length) in metres. At spawn the vehicle sets the body's inertia to that of a
solid box of the car's mass, times `inertia_scale`, so the colliders' shape does not decide how the car rolls and
pitches. Zero on any axis means unset: the car then has no inertia from it, so every car sets one. In Rust,
`set_inertia_box` and `set_inertia_scale` re-apply the tensor on a running car.

## Driving it

From JavaScript, on the `Sim` (`sim/src/lib.rs`), with `car` the index `add_vehicle` returned:

```js
sim.set_vehicle_input(car, throttle, brake, steer, handbrake); // 0..1, steer -1..1 (positive = left)
sim.reset_vehicle(car, x, y, z, qx, qy, qz, qw);              // teleport, clearing velocity, gear and wheel state
sim.set_vehicle_manual_mode(car, true);                        // the box shifts only when told
sim.set_vehicle_gear(car, 2);
sim.step();                                                    // one physics tick for every car
```

The page drives the car with the keys (W / Up throttle, S / Down brake, A / Left and D / Right steer, Space
handbrake, R back to the start, V the next car, T the telemetry panels on or off). The automatic box shifts down under
braking, holds the upshift through wheelspin and blips the throttle on a downshift (`downshift_brake_factor`,
`upshift_spin_factor`; see [drivetrain.md](drivetrain.md)).

- Inputs are clamped to their ranges; `vehicle_input` returns the raw inputs.
- Brake to reverse: at a standstill, holding the brake (throttle released) selects reverse, and in reverse the brake
  is the accelerator and the throttle brakes. Throttle at a standstill selects first again.
- `set_input_enabled(false)` (Rust only) zeroes the pedals and locks every wheel with a fixed brake torque.
- `reset_vehicle` puts the body there at once with no velocity and the tires at their start state; its next tick
  clears the rest (1st gear, the engine at idle, the clutch and the assists, the wheels' spin and steer). A remote
  vehicle runs no tick, so it is only put there.

Read everything back through the telemetry, see [telemetry.md](telemetry.md).

## Surface kinds

A surface carries only its kind; all grip lives on the tires. The kind is a number on the collider (its `user_data`,
`sim/src/vehicle/racer_surface.rs`), given to `Sim::add_mesh_collider`: None 0, Asphalt 1, Gravel 2, Grass 3, Sand 4
(`SurfaceKind` in `racer_settings.rs`, the one list). The tires' lists are in that order, so a new kind goes at the
end. Each wheel's ray reads the kind of the collider it hits (cached per collider), and the tire's grip on that kind
multiplies its `mu` (and, with the suspension's `surface_affects_slip_angle`, widens its slip peaks by its inverse),
per wheel: two wheels on the grass lose grip on those two only. A collider with no kind, or one left at None, takes
the tire's default. `racer_surface::is_loose(kind)` (Gravel, Grass, Sand) marks the loose surfaces; the page's skid
sound plays its loose loop on them. Telemetry reports each wheel's `surface()` and `surface_grip()`.

Where the kinds are set: the page tags the track's road (`road_asphalt`) Asphalt and its ground (`ground_grass`)
Grass; the distance boards have no kind.

Each axle's `surface_grip` is a list in the kinds' order. The first entry (None) is the tire's default, used on an
untagged surface and for every kind left at 0. The default list, a road tire's, is:

| None (default) | Asphalt | Gravel | Grass | Sand |
|---|---|---|---|---|
| 1 | – | 0.65 | 0.5 | 0.5 |
