// The hatch, "Renard 5", as a prefab: the same numbers as sim/src/vehicle/hatch.rs, whose tests check that this car
// is that one, except each axle's offset_z, half_track, wheel_radius and height_y, which fit the car drawn for it,
// Quaternius's white hatch (cars/NormalCar2.glb) at the page's CAR_SCALE (1.1; 3.64 m long): wheelbase 2.1953
// (hatch.rs's 2.1504), half track 0.7240 (0.8953), wheel radius 0.2723 (0.3032). The axles keep hatch.rs's front share
// of the weight (0.6000) about its centre of mass, so each spring carries its load (front 3090 N, rear 2060 N), and the
// ground at rest stays 0.4399 below the body's origin: height_y is hatch.rs's lowered by its wheel radius less the
// model's.
//
// A prefab is the groups of a VehicleSetup (see vehicleSetup in index.html), each value under its setup name
// (sim/src/setup.rs): a number, true or false, the enum's number, or an array for a vector or a list. A value left out
// keeps its default; a drivetrain, engine or assists left out is not there. `name`, `model` and `fx` are what the page
// shows, draws and plays for the car, not part of the VehicleSetup: the name on the engine panel; the model, whose
// wheels the axles are fitted to at the page's CAR_SCALE; and the engine samples (engine_idle, engine_lifted and
// engine_throttle .wav), the rpm they were rendered at (idle_sample_rpm, sample_rpm; 800 and 3780 by default), and
// aim, the place in the body's space where the audio listener is when this car is driven.
export const hatch = {
  name: 'Hatch',
  model: 'cars/NormalCar2.glb',
  fx: { samples: 'audio/vehicle/hatch/', idle_sample_rpm: 840, sample_rpm: 3600, aim: [-0.38, 1.09, 0.31] },
  body: {
    mass: 1050,
    center_of_mass: [0, 0, -0.34171495],
    inertia_box: [2.273969, 1.5928974, 3.2959895],
    // The shell's friction.
    friction: 0.02,
    // Size, then centre, in the body's space.
    hull: [
      { size: [2.2765799, 0.9158829, 3.2960482], position: [0, 0.1998545, -0.1578628] },
      { size: [1.7917085, 0.6769431, 2.0161712], position: [0, 0.9962674, 0.2905635] },
    ],
  },
  suspension: {
    // Front, then rear.
    axles: [
      {
        offset_z: -1.2198481549824973,
        height_y: -0.2297,
        half_track: 0.724,
        wheel_radius: 0.2723,
        wheel_mass: 71.78416200000001,
        spring_rate: 49740,
        travel: 0.19,
        bump_stop_rate: 313752.74998975045,
        damper_bump: 3960,
        damper_rebound: 6330,
        anti_roll_rate: 9360,
        steer_enabled: true,
        steer_rate_deg_s: 170,
        mu_peak: 1.22,
        mu_slide: 1.15,
        load_sensitivity: 0.08,
        fz_nominal: 3086.999999999999,
        friction_scale: 0.99,
        long_grip_scale: 1.45,
        camber_deg: -2,
      },
      {
        offset_z: 0.97548485497577,
        height_y: -0.2146,
        half_track: 0.724,
        wheel_radius: 0.2723,
        wheel_mass: 71.78416200000001,
        spring_rate: 43860,
        travel: 0.19,
        bump_stop_rate: 209168.499993167,
        damper_bump: 3035,
        damper_rebound: 4855,
        anti_roll_rate: 6080,
        steer_rate_deg_s: 170,
        mu_peak: 1.22,
        mu_slide: 1.15,
        peak_slip_angle_deg: 7.6,
        load_sensitivity: 0.08,
        fz_nominal: 2058,
        friction_scale: 0.99,
        long_grip_scale: 1.45,
        camber_deg: -1.5,
      },
    ],
  },
  drivetrain: {
    gear_ratios: [2.925676980149608, 2.1156424754200716, 1.5298828661435773, 1.1063029842293937, 0.8000000000000003],
    reverse_ratio: 3.6,
    final_drive: 4.596526636376919,
    upshift_rpm: 5824,
    downshift_rpm: 3450,
    shift_time: 0.15,
    power_downshift: true,
    clutch_torque_max: 587.5,
    clutch_stiffness: 120,
    clutch_lock_slip_rads: 10,
    engine: {
      peak_torque_nm: 235,
      peak_torque_rpm: 4600,
      idle_rpm: 850,
      redline_rpm: 6400,
      inertia: 0.2,
      friction_nm: 10,
      friction_nm_per_rads: 0.024,
    },
    // One per axle, in the same order.
    axles: [
      { driven: true, diff_preload_nm: 30, diff_power_lock: 0.2, diff_coast_lock: 0.1, brake_torque_max: 1300 },
      // diff_type 0: open.
      { diff_type: 0, diff_preload_nm: 0, brake_torque_max: 420, handbrake_torque: 2600 },
    ],
  },
  assists: {
    tc_slip_target_low: 0.08,
    tc_slip_target_high: 0.06,
    abs_slip_target_low: 0.13,
    abs_slip_target_high: 0.1,
    steer_assist_min_scale: 0.14,
    steer_assist_start_speed: 7,
    steer_assist_end_speed: 23,
  },
};
