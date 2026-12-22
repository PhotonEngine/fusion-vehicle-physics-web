// The "Bavarian 333" as a prefab, in the form of hatch.js: every value is the car's tune, except each axle's
// offset_z, half_track, wheel_radius and height_y, which fit the car drawn for it, Quaternius's light blue sedan
// (cars/NormalCar1.glb) at the page's CAR_SCALE (1.1; 4.64 m long): wheelbase 2.6830 (the tune's 2.1505), half track
// 0.7587 front and 0.7568 rear (0.8584), wheel radius 0.2881 (0.2947). The axles keep the tune's front share of the
// weight (0.5200) about its centre of mass, so each spring carries its load (front 3188 N, rear 2943 N), and the ground
// at rest stays 0.4299 below the body's origin: height_y is the tune's lowered by its wheel radius less the model's.
//
// Left out, so at their defaults as in hatch.js: the engine's inertia (0.22), each axle's travel (0.18), camber_deg
// (0) and the rear axle's peak_slip_angle_deg (8).
export const coupe = {
  name: 'Sedan',
  model: 'cars/NormalCar1.glb',
  // The samples were rendered at the default rpm.
  fx: { samples: 'audio/vehicle/coupe/', idle_sample_rpm: 800, sample_rpm: 3780, aim: [-0.4, 0.95, 0.45] },
  body: {
    mass: 1250,
    center_of_mass: [0, 0, -0.021106679],
    inertia_box: [2.2348478, 1.510397, 3.7163677],
    // The shell's friction.
    friction: 0.02,
    // Size, then centre, in the body's space.
    hull: [
      { size: [2.2347622, 0.8685195, 3.716393], position: [0, 0.1135131, 0.07713] },
      { size: [1.868591, 0.6419438, 2.0602372], position: [0, 0.8687448, 0.4578014] },
    ],
  },
  suspension: {
    // Front, then rear.
    axles: [
      {
        offset_z: -1.3089648998290766,
        height_y: -0.1887,
        half_track: 0.7587,
        wheel_radius: 0.2881,
        wheel_mass: 54.936162,
        spring_rate: 39000,
        spring_preload: 1358.3,
        bump_stop_rate: 346423.11447823653,
        damper_bump: 3560,
        damper_rebound: 5700,
        anti_roll_rate: 17000,
        steer_enabled: true,
        steer_rate_deg_s: 160,
        mu_peak: 1.18,
        mu_slide: 1.12,
        peak_slip_angle_deg: 8.4,
        load_sensitivity: 0.08,
        fz_nominal: 3185.000000000001,
        friction_scale: 0.99,
        long_grip_scale: 1.45,
      },
      {
        offset_z: 1.3740730607002511,
        height_y: -0.2038,
        half_track: 0.7568,
        wheel_radius: 0.2881,
        wheel_mass: 54.936162,
        spring_rate: 47500,
        bump_stop_rate: 319775.1825952952,
        damper_bump: 3800,
        damper_rebound: 6000,
        anti_roll_rate: 3800,
        steer_rate_deg_s: 160,
        mu_peak: 1.18,
        mu_slide: 1.12,
        load_sensitivity: 0.08,
        fz_nominal: 2940,
        friction_scale: 0.99,
        long_grip_scale: 1.45,
      },
    ],
    aero_elements: [
      { label: 'AERO_FRONT_SPOILER', position: [0, -0.25, -1.65], area: 0.18, angle_deg: 5 },
      { label: 'AERO_REAR_WING', position: [0, 0.59, 1.72], area: 0.32, angle_deg: 7, adjustable: true, angle_max_deg: 14 },
    ],
  },
  drivetrain: {
    gear_ratios: [4.2, 2.49, 1.66, 1.24, 1],
    reverse_ratio: 3.6,
    final_drive: 3.63,
    upshift_rpm: 6650,
    downshift_rpm: 3250,
    shift_time: 0.15,
    power_downshift: true,
    clutch_torque_max: 825,
    clutch_stiffness: 120,
    clutch_lock_slip_rads: 10,
    engine: {
      peak_torque_nm: 295,
      peak_torque_rpm: 4600,
      idle_rpm: 800,
      redline_rpm: 7000,
      friction_nm: 12,
      friction_nm_per_rads: 0.026,
    },
    // One per axle, in the same order. diff_type 0: open.
    axles: [
      { diff_type: 0, diff_preload_nm: 0, brake_torque_max: 1300 },
      {
        driven: true,
        diff_preload_nm: 50,
        diff_power_lock: 0.125,
        diff_coast_lock: 0.125,
        brake_torque_max: 700,
        handbrake_torque: 3200,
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
