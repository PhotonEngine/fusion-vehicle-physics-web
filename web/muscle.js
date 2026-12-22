// The muscle car, "Dodgy Chugger", as a prefab, in the form of hatch.js: every value is the car's tune, except each
// axle's offset_z, half_track, wheel_radius and height_y, which fit the car drawn for it, Quaternius's police sedan
// (cars/Cop.glb) at the page's CAR_SCALE (1.1; 4.10 m long): wheelbase 2.5252 (the tune's 2.1749), half track 0.7830
// front and 0.7575 rear (0.8674), wheel radius 0.3028 (0.3202). The axles keep the tune's front share of the weight
// (0.5000) about its centre of mass, so each spring carries its load (3556 N), and the ground at rest stays 0.4798
// below the body's origin: height_y is the tune's lowered by its wheel radius less the model's.
//
// Left out, so at their defaults as in hatch.js: each axle's camber_deg (0).
export const muscle = {
  name: 'Muscle',
  model: 'cars/Cop.glb',
  fx: { samples: 'audio/vehicle/muscle/', idle_sample_rpm: 700, sample_rpm: 3150, aim: [-0.38, 0.91, 0.53] },
  body: {
    mass: 1450,
    center_of_mass: [0, 0, 0.041733336],
    inertia_box: [2.332697, 1.4600918, 3.9592664],
    // The shell's friction.
    friction: 0.02,
    // Size, then centre, in the body's space.
    hull: [
      { size: [2.3328614, 0.876025, 3.9592712], position: [0, 0.1290817, 0.0749947] },
      { size: [1.7971112, 0.5840093, 1.7919331], position: [0, 0.8590988, 0.3943909] },
    ],
  },
  suspension: {
    // Front, then rear.
    axles: [
      {
        offset_z: -1.2208686944979745,
        height_y: -0.2953,
        half_track: 0.783,
        wheel_radius: 0.3028,
        wheel_mass: 53.62336799999999,
        spring_rate: 22750,
        travel: 0.22,
        spring_preload: 866,
        bump_stop_rate: 361064.67260725255,
        damper_bump: 2300,
        damper_rebound: 3730,
        anti_roll_rate: 17200,
        steer_enabled: true,
        steer_rate_deg_s: 160,
        mu_peak: 1.2,
        mu_slide: 1.189,
        peak_slip_angle_deg: 9,
        load_sensitivity: 0.08,
        fz_nominal: 3552.5000000000005,
        friction_scale: 0.99,
        long_grip_scale: 1.465625,
      },
      {
        offset_z: 1.3043353620034144,
        height_y: -0.2953,
        half_track: 0.7575,
        wheel_radius: 0.3028,
        wheel_mass: 53.62336799999999,
        spring_rate: 30088.722717271045,
        travel: 0.22,
        bump_stop_rate: 361064.67260725255,
        damper_bump: 2640,
        damper_rebound: 4290,
        anti_roll_rate: 8330,
        steer_rate_deg_s: 160,
        mu_peak: 1.2,
        mu_slide: 1.189,
        peak_slip_angle_deg: 8.6,
        load_sensitivity: 0.08,
        fz_nominal: 3552.5000000000005,
        friction_scale: 0.99,
        long_grip_scale: 1.465625,
      },
    ],
  },
  drivetrain: {
    gear_ratios: [2.5941817629056643, 1.7526569941162888, 1.184113843890456, 0.8],
    reverse_ratio: 3.6,
    final_drive: 3.4899736505620083,
    upshift_rpm: 5096,
    downshift_rpm: 2800,
    shift_time: 0.15,
    power_downshift: true,
    clutch_torque_max: 1312.5,
    clutch_stiffness: 120,
    clutch_lock_slip_rads: 10,
    engine: {
      peak_torque_nm: 525,
      peak_torque_rpm: 3800,
      idle_rpm: 700,
      redline_rpm: 5600,
      inertia: 0.42,
      friction_nm: 18,
      friction_nm_per_rads: 0.032,
    },
    // One per axle, in the same order. diff_type 0: open.
    axles: [
      { diff_type: 0, diff_preload_nm: 0, brake_torque_max: 1650 },
      {
        driven: true,
        diff_preload_nm: 60,
        diff_power_lock: 0.2,
        diff_coast_lock: 0.125,
        brake_torque_max: 850,
        handbrake_torque: 3400,
      },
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
