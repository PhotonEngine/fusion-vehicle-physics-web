//! A car's definition, filled from JavaScript value by value and then added with `Sim::add_vehicle`.
//!
//! Every value is set by its name, the field's name in `racer_settings`, `racer_engine`, `racer_drivetrain` or
//! `racer_assists` (but `spring_preload` for an axle's `preload`), with its numbers as an array: one number for a
//! scalar, 0 or 1 for a flag, the enum's number for an enum, three for a vector, any count for a list. Numbers are
//! `f64` all the way, so a JavaScript number lands unchanged. An unknown name, a wrong count, a number that is not
//! finite, or a flag or enum out of its values is refused with an error (it throws in JavaScript) and changes nothing.
//! A value never set keeps its default; the setters' clamps apply.

use rapier3d::glamx::DVec3;
use wasm_bindgen::prelude::*;

use crate::vehicle::racer_assists::{Level, RacerAssists};
use crate::vehicle::racer_body::{HullBox, RacerBody};
use crate::vehicle::racer_drivetrain::{DiffType, RacerAxleDrive, RacerDrivetrain};
use crate::vehicle::racer_engine::RacerEngine;
use crate::vehicle::racer_settings::{ForceMode, RacerAeroElement, RacerAxleSettings, RacerSuspension};

/// A car before it is added: its suspension (with its axles, which hold the tires, and its aero elements), its
/// optional drivetrain (with its optional engine and its axle drives), its optional assists, and its body. A group
/// is there from its `add_*` call on; the `set_*` of a group that is not there is refused. Axles, aero elements,
/// axle drives and hull boxes are indices in the order they were added; drive `i` goes with axle `i`.
#[wasm_bindgen]
#[derive(Clone, Default)]
pub struct VehicleSetup {
    pub(crate) suspension: RacerSuspension,
    pub(crate) drivetrain: Option<RacerDrivetrain>,
    pub(crate) assists: Option<RacerAssists>,
    pub(crate) body: RacerBody,
}

#[wasm_bindgen]
impl VehicleSetup {
    /// A suspension with no axle, no drivetrain, no assists, and a body of the defaults with no hull.
    #[wasm_bindgen(constructor)]
    pub fn new() -> VehicleSetup {
        VehicleSetup::default()
    }

    /// `mass`, `inertia_scale`, `friction` (the hull's); `center_of_mass` and `inertia_box` `[x, y, z]`.
    pub fn set_body(&mut self, name: &str, values: &[f64]) -> Result<(), String> {
        let b = &mut self.body;
        match name {
            "mass" => b.mass = number(name, values)?,
            "center_of_mass" => b.center_of_mass = vec3(name, values)?,
            "inertia_box" => b.inertia_box = vec3(name, values)?,
            "inertia_scale" => b.inertia_scale = number(name, values)?,
            "friction" => b.friction = number(name, values)?,
            _ => return Err(unknown("body", name)),
        }
        Ok(())
    }

    pub fn add_hull_box(&mut self) -> usize {
        self.body.hull.push(HullBox::default());
        self.body.hull.len() - 1
    }

    /// `size` and `position` (its centre), `[x, y, z]`, body-local.
    pub fn set_hull_box(&mut self, i: usize, name: &str, values: &[f64]) -> Result<(), String> {
        let h = self.body.hull.get_mut(i).ok_or_else(|| missing("hull box", i))?;
        match name {
            "size" => h.size = vec3(name, values)?,
            "position" => h.position = vec3(name, values)?,
            _ => return Err(unknown("hull box", name)),
        }
        Ok(())
    }

    /// The whole-car values of `RacerSuspension`.
    pub fn set_suspension(&mut self, name: &str, values: &[f64]) -> Result<(), String> {
        let s = &mut self.suspension;
        match name {
            "ground_layer_mask" => s.ground_layer_mask = integer(name, values, u32::MAX as f64)? as u32,
            "substeps" => s.set_substeps(integer(name, values, i32::MAX as f64)? as i32),
            "force_mode" => {
                s.force_mode = match choice(name, values, 3)? {
                    0 => ForceMode::ContactPatch,
                    1 => ForceMode::WheelHub,
                    _ => ForceMode::StrutAnchor,
                }
            }
            "force_offset_down" => s.force_offset_down = number(name, values)?,
            "roll_moment_scale" => s.roll_moment_scale = number(name, values)?,
            "ray_origin_offset" => s.set_ray_origin_offset(number(name, values)?),
            "aero_drag_coef" => s.set_aero_drag_coef(number(name, values)?),
            "slipstream_range" => s.set_slipstream_range(number(name, values)?),
            "slipstream_drag_cut" => s.set_slipstream_drag_cut(number(name, values)?),
            "slipstream_full_speed" => s.set_slipstream_full_speed(number(name, values)?),
            "slipstream_layer_mask" => s.slipstream_layer_mask = integer(name, values, u32::MAX as f64)? as u32,
            "relaxation_enabled" => s.relaxation_enabled = flag(name, values)?,
            "impact_damping_enabled" => s.impact_damping_enabled = flag(name, values)?,
            "impact_yaw_damping" => s.impact_yaw_damping = number(name, values)?,
            "impact_impulse_threshold" => s.impact_impulse_threshold = number(name, values)?,
            "impact_decay_time" => s.impact_decay_time = number(name, values)?,
            "impact_ground_normal_dot" => s.impact_ground_normal_dot = number(name, values)?,
            "surface_affects_slip_angle" => s.surface_affects_slip_angle = flag(name, values)?,
            "ambient_temp" => s.ambient_temp = number(name, values)?,
            _ => return Err(unknown("suspension", name)),
        }
        Ok(())
    }

    pub fn add_axle(&mut self) -> usize {
        self.suspension.axles.push(RacerAxleSettings::default());
        self.suspension.axles.len() - 1
    }

    /// The values of `RacerAxleSettings`: geometry, wheel, spring, damper, anti-roll bar, steering and tire;
    /// `surface_grip` is a list, one grip per surface kind.
    pub fn set_axle(&mut self, i: usize, name: &str, values: &[f64]) -> Result<(), String> {
        let a = self.suspension.axles.get_mut(i).ok_or_else(|| missing("axle", i))?;
        let v = values;
        match name {
            "offset_z" => a.offset_z = number(name, v)?,
            "height_y" => a.height_y = number(name, v)?,
            "half_track" => a.half_track = number(name, v)?,
            "wheel_radius" => a.wheel_radius = number(name, v)?,
            "wheel_mass" => a.wheel_mass = number(name, v)?,
            "wheel_inertia_override" => a.wheel_inertia_override = number(name, v)?,
            "spring_rate" => a.spring_rate = number(name, v)?,
            "progression" => a.progression = number(name, v)?,
            "travel" => a.travel = number(name, v)?,
            "spring_preload" => a.preload = number(name, v)?,
            "bump_stop_rate" => a.bump_stop_rate = number(name, v)?,
            "bump_stop_range" => a.bump_stop_range = number(name, v)?,
            "damper_bump" => a.damper_bump = number(name, v)?,
            "damper_rebound" => a.damper_rebound = number(name, v)?,
            "anti_roll_rate" => a.anti_roll_rate = number(name, v)?,
            "steer_enabled" => a.steer_enabled = flag(name, v)?,
            "invert_steer" => a.invert_steer = flag(name, v)?,
            "max_steer_deg" => a.max_steer_deg = number(name, v)?,
            "steer_rate_deg_s" => a.steer_rate_deg_s = number(name, v)?,
            "ackermann_factor" => a.ackermann_factor = number(name, v)?,
            "mu_peak" => a.mu_peak = number(name, v)?,
            "mu_slide" => a.mu_slide = number(name, v)?,
            "peak_slip_ratio" => a.peak_slip_ratio = number(name, v)?,
            "peak_slip_angle_deg" => a.peak_slip_angle_deg = number(name, v)?,
            "load_sensitivity" => a.load_sensitivity = number(name, v)?,
            "fz_nominal" => a.fz_nominal = number(name, v)?,
            "friction_scale" => a.friction_scale = number(name, v)?,
            "rolling_resistance_coeff" => a.rolling_resistance_coeff = number(name, v)?,
            "long_grip_scale" => a.long_grip_scale = number(name, v)?,
            "relax_length_lat" => a.relax_length_lat = number(name, v)?,
            "pneumatic_trail" => a.pneumatic_trail = number(name, v)?,
            "surface_grip" => a.set_surface_grip(list(name, v)?),
            "camber_deg" => a.camber_deg = number(name, v)?,
            "camber_roll_factor" => a.camber_roll_factor = number(name, v)?,
            "camber_optimum_deg" => a.camber_optimum_deg = number(name, v)?,
            "camber_lat_loss" => a.camber_lat_loss = number(name, v)?,
            "camber_long_loss" => a.camber_long_loss = number(name, v)?,
            "tire_start_temp" => a.tire_start_temp = number(name, v)?,
            "tire_optimum_temp" => a.tire_optimum_temp = number(name, v)?,
            "tire_temp_window" => a.tire_temp_window = number(name, v)?,
            "tire_temp_grip_loss" => a.tire_temp_grip_loss = number(name, v)?,
            "tire_heat_rate" => a.tire_heat_rate = number(name, v)?,
            "tire_cool_rate" => a.tire_cool_rate = number(name, v)?,
            "tire_cool_rate_speed" => a.tire_cool_rate_speed = number(name, v)?,
            "tire_pressure_cold" => a.tire_pressure_cold = number(name, v)?,
            "tire_pressure_optimum" => a.tire_pressure_optimum = number(name, v)?,
            "tire_pressure_window" => a.tire_pressure_window = number(name, v)?,
            "tire_pressure_grip_loss" => a.tire_pressure_grip_loss = number(name, v)?,
            "tire_wear_rate" => a.tire_wear_rate = number(name, v)?,
            "tire_wear_grip_loss" => a.tire_wear_grip_loss = number(name, v)?,
            _ => return Err(unknown("axle", name)),
        }
        Ok(())
    }

    /// `label` is the element's name (a strings key).
    pub fn add_aero_element(&mut self, label: &str) -> usize {
        let mut element = RacerAeroElement::default();
        element.label = label.to_string();
        self.suspension.aero_elements.push(element);
        self.suspension.aero_elements.len() - 1
    }

    /// `position` `[x, y, z]` (car-local), `area`, `angle_deg`, `adjustable`, `angle_min_deg`, `angle_max_deg`.
    pub fn set_aero_element(&mut self, i: usize, name: &str, values: &[f64]) -> Result<(), String> {
        let e = self.suspension.aero_elements.get_mut(i).ok_or_else(|| missing("aero element", i))?;
        match name {
            "position" => e.position = vec3(name, values)?.as_vec3().to_array(),
            "area" => e.set_area(number(name, values)?),
            "angle_deg" => e.angle_deg = number(name, values)?,
            "adjustable" => e.adjustable = flag(name, values)?,
            "angle_min_deg" => e.angle_min_deg = number(name, values)?,
            "angle_max_deg" => e.angle_max_deg = number(name, values)?,
            _ => return Err(unknown("aero element", name)),
        }
        Ok(())
    }

    /// A drivetrain of the defaults: no engine, no gear, no axle drive. Refused if there is one.
    pub fn add_drivetrain(&mut self) -> Result<(), String> {
        if self.drivetrain.is_some() {
            return Err("the setup already has a drivetrain".into());
        }
        self.drivetrain = Some(RacerDrivetrain::default());
        Ok(())
    }

    /// The values of `RacerDrivetrain` besides the engine and the axle drives; `gear_ratios` is a list, 1st first.
    pub fn set_drivetrain(&mut self, name: &str, values: &[f64]) -> Result<(), String> {
        let d = self.drivetrain.as_mut().ok_or("the setup has no drivetrain: add_drivetrain first")?;
        let v = values;
        match name {
            "gear_ratios" => d.gear_ratios = list(name, v)?,
            "reverse_ratio" => d.reverse_ratio = number(name, v)?,
            "final_drive" => d.final_drive = number(name, v)?,
            "automatic" => d.automatic = flag(name, v)?,
            "upshift_rpm" => d.upshift_rpm = number(name, v)?,
            "downshift_rpm" => d.downshift_rpm = number(name, v)?,
            "shift_hysteresis_rpm" => d.shift_hysteresis_rpm = number(name, v)?,
            "shift_time" => d.shift_time = number(name, v)?,
            "power_downshift" => d.power_downshift = flag(name, v)?,
            "power_downshift_throttle" => d.power_downshift_throttle = number(name, v)?,
            "power_downshift_margin" => d.power_downshift_margin = number(name, v)?,
            "downshift_brake_factor" => d.downshift_brake_factor = number(name, v)?,
            "upshift_spin_factor" => d.upshift_spin_factor = number(name, v)?,
            "clutch_torque_max" => d.clutch_torque_max = number(name, v)?,
            "clutch_stiffness" => d.clutch_stiffness = number(name, v)?,
            "clutch_engage_rpm_lo" => d.clutch_engage_rpm_lo = number(name, v)?,
            "clutch_engage_rpm_hi" => d.clutch_engage_rpm_hi = number(name, v)?,
            "clutch_lock_slip_rads" => d.clutch_lock_slip_rads = number(name, v)?,
            "centre_diff_type" => d.centre_diff_type = diff_type(name, v)?,
            "centre_diff_preload_nm" => d.centre_diff_preload_nm = number(name, v)?,
            "centre_diff_power_lock" => d.centre_diff_power_lock = number(name, v)?,
            "centre_diff_coast_lock" => d.centre_diff_coast_lock = number(name, v)?,
            _ => return Err(unknown("drivetrain", name)),
        }
        Ok(())
    }

    /// An engine of the defaults in the drivetrain. Refused without a drivetrain, or if there is one.
    pub fn add_engine(&mut self) -> Result<(), String> {
        let d = self.drivetrain.as_mut().ok_or("the setup has no drivetrain: add_drivetrain first")?;
        if d.engine.is_some() {
            return Err("the drivetrain already has an engine".into());
        }
        d.engine = Some(RacerEngine::default());
        Ok(())
    }

    /// The values of `RacerEngine`.
    pub fn set_engine(&mut self, name: &str, values: &[f64]) -> Result<(), String> {
        let engine = self.drivetrain.as_mut().and_then(|d| d.engine.as_mut());
        let e = engine.ok_or("the setup has no engine: add_engine first")?;
        match name {
            "peak_torque_nm" => e.peak_torque_nm = number(name, values)?,
            "peak_torque_rpm" => e.peak_torque_rpm = number(name, values)?,
            "idle_rpm" => e.idle_rpm = number(name, values)?,
            "stall_rpm" => e.stall_rpm = number(name, values)?,
            "redline_rpm" => e.redline_rpm = number(name, values)?,
            "limiter_band_rpm" => e.limiter_band_rpm = number(name, values)?,
            "inertia" => e.inertia = number(name, values)?,
            "friction_nm" => e.friction_nm = number(name, values)?,
            "friction_nm_per_rads" => e.friction_nm_per_rads = number(name, values)?,
            _ => return Err(unknown("engine", name)),
        }
        Ok(())
    }

    /// An axle drive of the defaults in the drivetrain. Refused without a drivetrain.
    pub fn add_axle_drive(&mut self) -> Result<usize, String> {
        let d = self.drivetrain.as_mut().ok_or("the setup has no drivetrain: add_drivetrain first")?;
        d.axles.push(RacerAxleDrive::default());
        Ok(d.axles.len() - 1)
    }

    /// The values of `RacerAxleDrive`; `diff_type` 0 open, 1 LSD, 2 locked.
    pub fn set_axle_drive(&mut self, i: usize, name: &str, values: &[f64]) -> Result<(), String> {
        let d = self.drivetrain.as_mut().ok_or("the setup has no drivetrain: add_drivetrain first")?;
        let a = d.axles.get_mut(i).ok_or_else(|| missing("axle drive", i))?;
        match name {
            "driven" => a.driven = flag(name, values)?,
            "torque_share" => a.torque_share = number(name, values)?,
            "diff_type" => a.diff_type = diff_type(name, values)?,
            "diff_preload_nm" => a.diff_preload_nm = number(name, values)?,
            "diff_power_lock" => a.diff_power_lock = number(name, values)?,
            "diff_coast_lock" => a.diff_coast_lock = number(name, values)?,
            "brake_torque_max" => a.brake_torque_max = number(name, values)?,
            "handbrake_torque" => a.handbrake_torque = number(name, values)?,
            _ => return Err(unknown("axle drive", name)),
        }
        Ok(())
    }

    /// Assists of the defaults. Refused if there are some.
    pub fn add_assists(&mut self) -> Result<(), String> {
        if self.assists.is_some() {
            return Err("the setup already has assists".into());
        }
        self.assists = Some(RacerAssists::default());
        Ok(())
    }

    /// The values of `RacerAssists`; `traction_control`, `abs_control` and `stability_control` 0 off, 1 low, 2 high.
    pub fn set_assists(&mut self, name: &str, values: &[f64]) -> Result<(), String> {
        let a = self.assists.as_mut().ok_or("the setup has no assists: add_assists first")?;
        let v = values;
        match name {
            "traction_control" => a.traction_control = level(name, v)?,
            "tc_slip_target_low" => a.tc_slip_target_low = number(name, v)?,
            "tc_slip_target_high" => a.tc_slip_target_high = number(name, v)?,
            "tc_gain" => a.tc_gain = number(name, v)?,
            "tc_attack_per_s" => a.tc_attack_per_s = number(name, v)?,
            "tc_release_per_s" => a.tc_release_per_s = number(name, v)?,
            "tc_brake_gain" => a.tc_brake_gain = number(name, v)?,
            "tc_brake_max_nm" => a.tc_brake_max_nm = number(name, v)?,
            "abs_control" => a.abs_control = level(name, v)?,
            "abs_slip_target_low" => a.abs_slip_target_low = number(name, v)?,
            "abs_slip_target_high" => a.abs_slip_target_high = number(name, v)?,
            "abs_gain" => a.abs_gain = number(name, v)?,
            "abs_attack_per_s" => a.abs_attack_per_s = number(name, v)?,
            "abs_release_per_s" => a.abs_release_per_s = number(name, v)?,
            "stability_control" => a.stability_control = level(name, v)?,
            "esc_yaw_deadband_low" => a.esc_yaw_deadband_low = number(name, v)?,
            "esc_yaw_deadband_high" => a.esc_yaw_deadband_high = number(name, v)?,
            "esc_brake_gain" => a.esc_brake_gain = number(name, v)?,
            "esc_brake_max_nm" => a.esc_brake_max_nm = number(name, v)?,
            "esc_understeer_gradient" => a.esc_understeer_gradient = number(name, v)?,
            "esc_sideslip_deg" => a.esc_sideslip_deg = number(name, v)?,
            "esc_sideslip_gain" => a.esc_sideslip_gain = number(name, v)?,
            "esc_throttle_cut" => a.esc_throttle_cut = number(name, v)?,
            "esc_rate_per_s" => a.esc_rate_per_s = number(name, v)?,
            "steer_assist_min_scale" => a.steer_assist_min_scale = number(name, v)?,
            "steer_assist_start_speed" => a.steer_assist_start_speed = number(name, v)?,
            "steer_assist_end_speed" => a.steer_assist_end_speed = number(name, v)?,
            _ => return Err(unknown("assists", name)),
        }
        Ok(())
    }
}

fn unknown(group: &str, name: &str) -> String {
    format!("no {group} value is called '{name}'")
}

fn missing(group: &str, i: usize) -> String {
    format!("the setup has no {group} {i}")
}

/// One finite number.
fn number(name: &str, values: &[f64]) -> Result<f64, String> {
    match values {
        [x] if x.is_finite() => Ok(*x),
        _ => Err(format!("'{name}' takes one finite number, not {values:?}")),
    }
}

/// A whole number, 0..=max.
fn integer(name: &str, values: &[f64], max: f64) -> Result<f64, String> {
    match number(name, values)? {
        x if x.fract() == 0.0 && (0.0..=max).contains(&x) => Ok(x),
        x => Err(format!("'{name}' takes a whole number 0..{max}, not {x}")),
    }
}

/// One of `count` choices, 0..count.
fn choice(name: &str, values: &[f64], count: u32) -> Result<u32, String> {
    integer(name, values, (count - 1) as f64).map(|x| x as u32)
}

/// 0 or 1 (JavaScript's false or true).
fn flag(name: &str, values: &[f64]) -> Result<bool, String> {
    Ok(choice(name, values, 2)? == 1)
}

fn diff_type(name: &str, values: &[f64]) -> Result<DiffType, String> {
    Ok(match choice(name, values, 3)? {
        0 => DiffType::Open,
        1 => DiffType::Lsd,
        _ => DiffType::Locked,
    })
}

fn level(name: &str, values: &[f64]) -> Result<Level, String> {
    Ok(match choice(name, values, 3)? {
        0 => Level::Off,
        1 => Level::Low,
        _ => Level::High,
    })
}

/// Three finite numbers, `[x, y, z]`.
fn vec3(name: &str, values: &[f64]) -> Result<DVec3, String> {
    match values {
        [x, y, z] if values.iter().all(|v| v.is_finite()) => Ok(DVec3::new(*x, *y, *z)),
        _ => Err(format!("'{name}' takes three finite numbers [x, y, z], not {values:?}")),
    }
}

/// Any count of finite numbers.
fn list(name: &str, values: &[f64]) -> Result<Vec<f64>, String> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(values.to_vec())
    } else {
        Err(format!("'{name}' takes finite numbers, not {values:?}"))
    }
}
