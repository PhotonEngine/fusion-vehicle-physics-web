//! The car's tuning: the axles, the aero elements and the whole-car solver settings; see
//! `docs/vehicle-setup.md`.

/// The air temperature a tune starts with, deg C (TIRE STATE).
pub const RACER_AMBIENT_TEMP_DEFAULT: f64 = 25.0;

/// The gas law at constant volume: the gauge pressure (bar) of a tire set to `cold_bar` at `ambient_c` once it is
/// at `temp_c`.
pub fn racer_tire_hot_pressure(cold_bar: f64, temp_c: f64, ambient_c: f64) -> f64 {
    const ATM_BAR: f64 = 1.01325;
    const ZERO_C_K: f64 = 273.15;
    (cold_bar + ATM_BAR) * (temp_c + ZERO_C_K) / (ambient_c + ZERO_C_K) - ATM_BAR
}

/// The surface kinds a tire's `surface_grip` is indexed by. Saved as their number:
/// append a new kind before `SURFACE_KIND_MAX`, never reorder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceKind {
    None = 0,
    Asphalt = 1,
    Gravel = 2,
    Grass = 3,
    Sand = 4,
}

/// The number of surface kinds (`RacerSurface::KIND_MAX`).
pub const SURFACE_KIND_MAX: usize = 5;

/// One axle: geometry, wheel, spring/damper, anti-roll bar, steering and tire. Uniform SI: N, N/m, N*s/m, m, kg,
/// deg where the name says so.
#[derive(Clone, Debug)]
pub struct RacerAxleSettings {
    // Geometry.
    /// Body-local Z of the axle line (forward is -Z).
    pub offset_z: f64,
    /// Body-local Y of the wheel hubs at full droop; the strut anchor is `height_y + travel`.
    pub height_y: f64,
    /// m, from the wheels' |local X|.
    pub half_track: f64,

    // Wheel.
    /// m
    pub wheel_radius: f64,
    /// kg
    pub wheel_mass: f64,
    /// kg*m^2; 0 = solid disc m*R^2/2.
    pub wheel_inertia_override: f64,

    // Spring.
    /// N/m
    pub spring_rate: f64,
    /// 0 = linear; F *= 1 + progression * (x/travel).
    pub progression: f64,
    /// m of suspension stroke.
    pub travel: f64,
    /// N at zero deflection (`spring_preload` in the setup).
    pub preload: f64,
    /// N/m, added inside the bump-stop range.
    pub bump_stop_rate: f64,
    /// m before full compression.
    pub bump_stop_range: f64,

    // Damper.
    /// N*s/m while compressing.
    pub damper_bump: f64,
    /// N*s/m while extending.
    pub damper_rebound: f64,

    /// Anti-roll bar, N/m of differential deflection, applied as an equal-and-opposite couple across the axle.
    pub anti_roll_rate: f64,

    // Steering.
    pub steer_enabled: bool,
    /// For counter-steering rear axles.
    pub invert_steer: bool,
    pub max_steer_deg: f64,
    /// Unconditional rate limit.
    pub steer_rate_deg_s: f64,
    /// 0 = parallel steering, 1 = full Ackermann.
    pub ackermann_factor: f64,

    // Tire: mu(s) with s = |sigma| (normalized combined slip), see `evaluate_mu`.
    pub mu_peak: f64,
    pub mu_slide: f64,
    /// kappa at |sigma_x| = 1.
    pub peak_slip_ratio: f64,
    /// Slip angle at |sigma_y| = 1.
    pub peak_slip_angle_deg: f64,
    /// mu *= 1 - ls * (Fz/fz_nominal - 1).
    pub load_sensitivity: f64,
    /// N
    pub fz_nominal: f64,
    /// Per-axle mu multiplier.
    pub friction_scale: f64,
    /// Torque = coeff * Fz * R.
    pub rolling_resistance_coeff: f64,
    /// Scales the longitudinal force only, turning the friction circle into an ellipse; 1 = the circle.
    pub long_grip_scale: f64,
    /// Lateral relaxation length, m; 0 turns the filter off for this axle.
    pub relax_length_lat: f64,
    /// Pneumatic trail, m: the lever of the self-aligning torque only; the handling never reads it.
    pub pneumatic_trail: f64,

    // Surface grip: what is authored, and it resolved per kind (see `set_surface_grip`).
    surface_grip: Vec<f64>,
    surface_grip_by_kind: [f64; SURFACE_KIND_MAX],

    // Camber, deg; negative leans the top of the wheel in. See `camber_lat_scale`, `camber_long_scale`.
    pub camber_deg: f64,
    pub camber_roll_factor: f64,
    pub camber_optimum_deg: f64,
    /// per deg^2
    pub camber_lat_loss: f64,
    /// per deg^2
    pub camber_long_loss: f64,

    // Tire state. See `tire_grip`.
    /// deg C, at start and on reset.
    pub tire_start_temp: f64,
    /// deg C
    pub tire_optimum_temp: f64,
    /// deg C
    pub tire_temp_window: f64,
    pub tire_temp_grip_loss: f64,
    /// deg C per kJ.
    pub tire_heat_rate: f64,
    /// 1/s
    pub tire_cool_rate: f64,
    /// 1/s per m/s.
    pub tire_cool_rate_speed: f64,
    /// bar (gauge) at the ambient temperature.
    pub tire_pressure_cold: f64,
    /// bar; the default is the hot pressure the default cold pressure gives at the default optimum temperature.
    pub tire_pressure_optimum: f64,
    /// bar
    pub tire_pressure_window: f64,
    pub tire_pressure_grip_loss: f64,
    /// Condition per MJ of sliding work.
    pub tire_wear_rate: f64,
    pub tire_wear_grip_loss: f64,
}

impl Default for RacerAxleSettings {
    fn default() -> Self {
        let mut s = RacerAxleSettings {
            offset_z: 0.0,
            height_y: -0.33,
            half_track: 0.8,
            wheel_radius: 0.32,
            wheel_mass: 18.0,
            wheel_inertia_override: 0.0,
            spring_rate: 36000.0,
            progression: 0.0,
            travel: 0.18,
            preload: 0.0,
            bump_stop_rate: 400000.0,
            bump_stop_range: 0.03,
            damper_bump: 2500.0,
            damper_rebound: 3500.0,
            anti_roll_rate: 8000.0,
            steer_enabled: false,
            invert_steer: false,
            max_steer_deg: 30.0,
            steer_rate_deg_s: 360.0,
            ackermann_factor: 1.0,
            mu_peak: 1.05,
            mu_slide: 0.85,
            peak_slip_ratio: 0.10,
            peak_slip_angle_deg: 8.0,
            load_sensitivity: 0.1,
            fz_nominal: 3000.0,
            friction_scale: 1.0,
            rolling_resistance_coeff: 0.012,
            long_grip_scale: 1.0,
            relax_length_lat: 0.30,
            pneumatic_trail: 0.04,
            surface_grip: Vec::new(),
            surface_grip_by_kind: [0.0; SURFACE_KIND_MAX],
            camber_deg: 0.0,
            camber_roll_factor: 0.0,
            camber_optimum_deg: -2.0,
            camber_lat_loss: 0.005,
            camber_long_loss: 0.004,
            tire_start_temp: 90.0,
            tire_optimum_temp: 90.0,
            tire_temp_window: 25.0,
            tire_temp_grip_loss: 0.1,
            tire_heat_rate: 0.3,
            tire_cool_rate: 0.01,
            tire_cool_rate_speed: 0.0005,
            tire_pressure_cold: 1.8,
            tire_pressure_optimum: racer_tire_hot_pressure(1.8, 90.0, RACER_AMBIENT_TEMP_DEFAULT),
            tire_pressure_window: 0.4,
            tire_pressure_grip_loss: 0.04,
            tire_wear_rate: 0.05,
            tire_wear_grip_loss: 0.2,
        };
        // A road tire: the default 1 (asphalt and untagged), gravel 0.65, grass and sand 0.5.
        let mut road = vec![0.0; SURFACE_KIND_MAX];
        road[SurfaceKind::None as usize] = 1.0;
        road[SurfaceKind::Gravel as usize] = 0.65;
        road[SurfaceKind::Grass as usize] = 0.5;
        road[SurfaceKind::Sand as usize] = 0.5;
        s.set_surface_grip(road);
        s
    }
}

impl RacerAxleSettings {
    /// The grip on each surface kind as authored: entry 0 (`SurfaceKind::None`) is the tire's default.
    pub fn surface_grip(&self) -> &[f64] {
        &self.surface_grip
    }

    /// Sets the authored grip per surface kind and resolves it: a kind whose entry is 0, negative or missing takes
    /// the default (entry 0), and a zero, negative or missing default is taken as 1.
    pub fn set_surface_grip(&mut self, v: Vec<f64>) {
        let fallback = if !v.is_empty() && v[0] > 0.0 { v[0] } else { 1.0 };
        for k in 0..SURFACE_KIND_MAX {
            self.surface_grip_by_kind[k] = if k < v.len() && v[k] > 0.0 { v[k] } else { fallback };
        }
        self.surface_grip = v;
    }

    /// The resolved grip on surface kind `k`; the default for a kind out of range.
    pub fn surface_grip_for(&self, k: i32) -> f64 {
        let i = if k >= 0 && (k as usize) < SURFACE_KIND_MAX { k as usize } else { SurfaceKind::None as usize };
        self.surface_grip_by_kind[i]
    }

    /// The wheel's rotational inertia, kg*m^2: the override, or a solid disc.
    pub fn wheel_inertia(&self) -> f64 {
        if self.wheel_inertia_override > 0.0 {
            return self.wheel_inertia_override;
        }
        0.5 * self.wheel_mass * self.wheel_radius * self.wheel_radius
    }

    /// The friction law at normalized combined slip `s`, with h(s) = 2s / (1 + s^2), which peaks at exactly s = 1:
    /// `mu_peak * h` up to 1, then `mu_slide + (mu_peak - mu_slide) * h` (C1 continuous at 1).
    pub fn evaluate_mu(&self, s: f64) -> f64 {
        if s <= 0.0 {
            return 0.0;
        }
        let h = 2.0 * s / (1.0 + s * s);
        if s <= 1.0 {
            return self.mu_peak * h;
        }
        self.mu_slide + (self.mu_peak - self.mu_slide) * h
    }

    /// The lateral camber grip multiplier at an effective camber of `g` deg, peaking at the optimum, 0.5..1.5.
    pub fn camber_lat_scale(&self, g: f64) -> f64 {
        let d = g - self.camber_optimum_deg;
        (1.0 - self.camber_lat_loss * (d * d - self.camber_optimum_deg * self.camber_optimum_deg)).clamp(0.5, 1.5)
    }

    /// The longitudinal camber grip multiplier at an effective camber of `g` deg, 0.5..1.5.
    pub fn camber_long_scale(&self, g: f64) -> f64 {
        (1.0 - self.camber_long_loss * g * g).clamp(0.5, 1.5)
    }

    /// The tire state's grip multiplier, at least 0.05: a bell around the optimum temperature, the same bell around
    /// the optimum pressure, and the wear loss. Each factor is exactly 1 at its optimum.
    pub fn tire_grip(&self, temp: f64, pressure: f64, condition: f64) -> f64 {
        let dt = (temp - self.tire_optimum_temp) / self.tire_temp_window.max(1e-3);
        let dp = (pressure - self.tire_pressure_optimum) / self.tire_pressure_window.max(1e-3);
        let g_temp = 1.0 - self.tire_temp_grip_loss * (1.0 - (-dt * dt).exp());
        let g_pressure = 1.0 - self.tire_pressure_grip_loss * (1.0 - (-dp * dp).exp());
        let g_condition = 1.0 - self.tire_wear_grip_loss * (1.0 - condition.clamp(0.0, 1.0));
        (g_temp * g_pressure * g_condition).max(0.05)
    }

    /// The pressure (bar) this axle's cold pressure gives at `temp` (deg C) on a day at `ambient` (deg C).
    pub fn tire_pressure_at(&self, temp: f64, ambient: f64) -> f64 {
        racer_tire_hot_pressure(self.tire_pressure_cold, temp, ambient)
    }
}

/// One wing, spoiler or splitter: downforce and drag from its area, its angle of attack and the square of the
/// air speed along the car, applied at its position. Positive angles push down.
#[derive(Clone, Debug)]
pub struct RacerAeroElement {
    /// Its name, a strings key (e.g. AERO_REAR_WING).
    pub label: String,
    /// m, car-local: where the force acts.
    pub position: [f32; 3],
    /// m^2, plan area; never negative.
    area: f64,
    /// Angle of attack, + = downforce.
    pub angle_deg: f64,
    pub adjustable: bool,
    pub angle_min_deg: f64,
    pub angle_max_deg: f64,
}

impl Default for RacerAeroElement {
    fn default() -> Self {
        RacerAeroElement {
            label: String::new(),
            position: [0.0; 3],
            area: 0.3,
            angle_deg: 0.0,
            adjustable: false,
            angle_min_deg: 0.0,
            angle_max_deg: 15.0,
        }
    }
}

impl RacerAeroElement {
    pub fn area(&self) -> f64 {
        self.area
    }

    pub fn set_area(&mut self, v: f64) {
        self.area = if v < 0.0 { 0.0 } else { v };
    }

    /// The relation every element shares, at `angle_deg`, as `(cl, cd)`: lift slope 4 per radian up to a stall at
    /// 16 deg, then flat; drag 0.04 plus the induced drag cl^2 / 8. cl is the downforce coefficient.
    pub fn coefficients(angle_deg: f64) -> (f64, f64) {
        const LIFT_SLOPE: f64 = 4.0; // per radian
        const STALL_DEG: f64 = 16.0;
        const DRAG_ZERO: f64 = 0.04;
        const INDUCED: f64 = 1.0 / 8.0; // 1 / (pi * aspect ratio 3 * efficiency 0.85)
        let cl = LIFT_SLOPE * angle_deg.clamp(-STALL_DEG, STALL_DEG).to_radians();
        let cd = DRAG_ZERO + INDUCED * cl * cl;
        (cl, cd)
    }
}

/// Where the suspension force is applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForceMode {
    ContactPatch = 0,
    WheelHub = 1,
    StrutAnchor = 2,
}

/// The per-car tuning: the axles plus the whole-car solver settings.
#[derive(Clone, Debug)]
pub struct RacerSuspension {
    pub axles: Vec<RacerAxleSettings>,
    /// What the suspension rays hit.
    pub ground_layer_mask: u32,
    /// Solver substeps per physics tick, 1..16.
    substeps: i32,
    pub force_mode: ForceMode,
    /// m, applied along body-down at the force point.
    pub force_offset_down: f64,
    /// Scales friction's vertical lever arm.
    pub roll_moment_scale: f64,
    /// m above the strut anchor the ray starts, so a rolled car does not start it under the road; never negative.
    ray_origin_offset: f64,
    /// Lumped body drag, N/(m/s)^2: the force is `aero_drag_coef * |v| * v`; never negative.
    aero_drag_coef: f64,
    /// The aero elements, on top of the body drag.
    pub aero_elements: Vec<RacerAeroElement>,
    /// Slipstream: ray length, m; never negative.
    slipstream_range: f64,
    /// The cut right behind a car at full speed, 0..1.
    slipstream_drag_cut: f64,
    /// m/s; at least 0.1.
    slipstream_full_speed: f64,
    pub slipstream_layer_mask: u32,
    /// Tire relaxation, global on/off (the length is per axle).
    pub relaxation_enabled: bool,
    /// Impact yaw damping after a non-ground hit.
    pub impact_damping_enabled: bool,
    /// 1/s, relative to the body's own yaw inertia.
    pub impact_yaw_damping: f64,
    /// N*s of summed non-ground contact impulse in one tick that arms the damper.
    pub impact_impulse_threshold: f64,
    /// s the damping takes to ramp back to nothing after the last qualifying hit.
    pub impact_decay_time: f64,
    /// |normal . up| at or above which a contact counts as ground rather than an impact.
    pub impact_ground_normal_dot: f64,
    /// Surface grip also widens the slip peaks by its inverse.
    pub surface_affects_slip_angle: bool,
    /// Air temperature, deg C.
    pub ambient_temp: f64,
}

impl Default for RacerSuspension {
    fn default() -> Self {
        RacerSuspension {
            axles: Vec::new(),
            ground_layer_mask: 1,
            substeps: 4,
            force_mode: ForceMode::ContactPatch,
            force_offset_down: 0.0,
            roll_moment_scale: 1.0,
            ray_origin_offset: 0.5,
            aero_drag_coef: 0.3,
            aero_elements: Vec::new(),
            slipstream_range: 25.0,
            slipstream_drag_cut: 0.4,
            slipstream_full_speed: 30.0,
            slipstream_layer_mask: 2,
            relaxation_enabled: true,
            impact_damping_enabled: true,
            impact_yaw_damping: 2.0,
            impact_impulse_threshold: 400.0,
            impact_decay_time: 0.25,
            impact_ground_normal_dot: 0.7,
            surface_affects_slip_angle: true,
            ambient_temp: RACER_AMBIENT_TEMP_DEFAULT,
        }
    }
}

impl RacerSuspension {
    pub fn substeps(&self) -> i32 {
        self.substeps
    }

    pub fn set_substeps(&mut self, v: i32) {
        self.substeps = v.clamp(1, 16);
    }

    pub fn ray_origin_offset(&self) -> f64 {
        self.ray_origin_offset
    }

    pub fn set_ray_origin_offset(&mut self, v: f64) {
        self.ray_origin_offset = if v < 0.0 { 0.0 } else { v };
    }

    pub fn aero_drag_coef(&self) -> f64 {
        self.aero_drag_coef
    }

    pub fn set_aero_drag_coef(&mut self, v: f64) {
        self.aero_drag_coef = if v < 0.0 { 0.0 } else { v };
    }

    pub fn slipstream_range(&self) -> f64 {
        self.slipstream_range
    }

    pub fn set_slipstream_range(&mut self, v: f64) {
        self.slipstream_range = if v < 0.0 { 0.0 } else { v };
    }

    pub fn slipstream_drag_cut(&self) -> f64 {
        self.slipstream_drag_cut
    }

    pub fn set_slipstream_drag_cut(&mut self, v: f64) {
        self.slipstream_drag_cut = v.clamp(0.0, 1.0);
    }

    pub fn slipstream_full_speed(&self) -> f64 {
        self.slipstream_full_speed
    }

    pub fn set_slipstream_full_speed(&mut self, v: f64) {
        self.slipstream_full_speed = if v < 0.1 { 0.1 } else { v };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn hot_pressure_follows_the_gas_law() {
        // docs/vehicle-setup.md: 1.8 bar at 25 deg C gives 2.413 bar at 90.
        let p = racer_tire_hot_pressure(1.8, 90.0, 25.0);
        assert!(close(p, 2.413319637766225), "{p}");
        assert!(close(racer_tire_hot_pressure(1.8, 25.0, 25.0), 1.8));
        let a = RacerAxleSettings::default();
        assert!(close(a.tire_pressure_optimum, p));
        assert!(close(a.tire_pressure_at(90.0, RACER_AMBIENT_TEMP_DEFAULT), p));
    }

    #[test]
    fn wheel_inertia_is_a_solid_disc_or_the_override() {
        let mut a = RacerAxleSettings::default();
        assert!(close(a.wheel_inertia(), 0.5 * 18.0 * 0.32 * 0.32));
        a.wheel_inertia_override = 1.5;
        assert!(close(a.wheel_inertia(), 1.5));
    }

    #[test]
    fn evaluate_mu_peaks_at_one_and_decays_toward_slide() {
        let a = RacerAxleSettings::default();
        assert_eq!(a.evaluate_mu(0.0), 0.0);
        assert_eq!(a.evaluate_mu(-1.0), 0.0);
        assert!(close(a.evaluate_mu(0.5), 1.05 * 0.8));
        assert!(close(a.evaluate_mu(1.0), 1.05));
        assert!(close(a.evaluate_mu(2.0), 0.85 + 0.2 * 0.8));
        assert!(close(a.evaluate_mu(3.0), 0.85 + 0.2 * 0.6));
    }

    #[test]
    fn camber_scales_match_the_documented_numbers() {
        let a = RacerAxleSettings::default();
        assert!(close(a.camber_lat_scale(0.0), 1.0));
        assert!(close(a.camber_long_scale(0.0), 1.0));
        // docs/vehicle-setup.md: -2 deg gives +2 % lateral and -1.6 % longitudinal, +3 deg -10.5 % and -3.6 %.
        assert!(close(a.camber_lat_scale(-2.0), 1.02));
        assert!(close(a.camber_long_scale(-2.0), 0.984));
        assert!(close(a.camber_lat_scale(3.0), 0.895));
        assert!(close(a.camber_long_scale(3.0), 0.964));
        // Clamped to 0.5..1.5.
        assert_eq!(a.camber_lat_scale(20.0), 0.5);
        let mut b = RacerAxleSettings::default();
        b.camber_long_loss = -0.1;
        assert_eq!(b.camber_long_scale(10.0), 1.5);
    }

    #[test]
    fn tire_grip_is_one_at_the_optimum_and_floored() {
        let mut a = RacerAxleSettings::default();
        let p = a.tire_pressure_optimum;
        assert_eq!(a.tire_grip(90.0, p, 1.0), 1.0);
        // One window off the optimum temperature, half worn: (1 - 0.1 * (1 - e^-1)) * (1 - 0.2 * 0.5).
        assert!(close(a.tire_grip(115.0, p, 0.5), 0.8431091497054298));
        // Condition is clamped to 0..1.
        assert!(close(a.tire_grip(90.0, p, -1.0), 0.8));
        assert_eq!(a.tire_grip(90.0, p, 2.0), 1.0);
        a.tire_wear_grip_loss = 1.0;
        assert_eq!(a.tire_grip(90.0, p, 0.0), 0.05);
    }

    #[test]
    fn surface_grip_resolves_per_kind() {
        let mut a = RacerAxleSettings::default();
        assert_eq!(a.surface_grip(), &[1.0, 0.0, 0.65, 0.5, 0.5]);
        assert_eq!(a.surface_grip_for(SurfaceKind::None as i32), 1.0);
        assert_eq!(a.surface_grip_for(SurfaceKind::Asphalt as i32), 1.0);
        assert_eq!(a.surface_grip_for(SurfaceKind::Gravel as i32), 0.65);
        assert_eq!(a.surface_grip_for(SurfaceKind::Grass as i32), 0.5);
        assert_eq!(a.surface_grip_for(SurfaceKind::Sand as i32), 0.5);
        assert_eq!(a.surface_grip_for(-1), 1.0);
        assert_eq!(a.surface_grip_for(SURFACE_KIND_MAX as i32), 1.0);

        a.set_surface_grip(vec![0.8, 0.0, -1.0, 0.3]);
        let resolved: Vec<f64> = (0..SURFACE_KIND_MAX as i32).map(|k| a.surface_grip_for(k)).collect();
        assert_eq!(resolved, [0.8, 0.8, 0.8, 0.3, 0.8]);

        a.set_surface_grip(vec![0.0, 0.7]);
        assert_eq!(a.surface_grip_for(0), 1.0);
        assert_eq!(a.surface_grip_for(1), 0.7);
        assert_eq!(a.surface_grip_for(2), 1.0);

        a.set_surface_grip(Vec::new());
        assert!((0..SURFACE_KIND_MAX as i32).all(|k| a.surface_grip_for(k) == 1.0));
    }

    #[test]
    fn aero_coefficients_and_area() {
        assert_eq!(RacerAeroElement::coefficients(0.0), (0.0, 0.04));
        let (cl, cd) = RacerAeroElement::coefficients(7.0);
        assert!(close(cl, 0.4886921905584123) && close(cd, 0.06985250713909744));
        // Held at the 16 deg stall either way.
        let (cl, cd) = RacerAeroElement::coefficients(20.0);
        assert!(close(cl, 1.117010721276371) && close(cd, 0.1959641189307948));
        let (cl, cd) = RacerAeroElement::coefficients(-30.0);
        assert!(close(cl, -1.117010721276371) && close(cd, 0.1959641189307948));

        let mut e = RacerAeroElement::default();
        assert_eq!(e.area(), 0.3);
        e.set_area(-1.0);
        assert_eq!(e.area(), 0.0);
    }

    #[test]
    fn suspension_setters_clamp() {
        let mut s = RacerSuspension::default();
        assert_eq!(s.substeps(), 4);
        s.set_substeps(0);
        assert_eq!(s.substeps(), 1);
        s.set_substeps(17);
        assert_eq!(s.substeps(), 16);
        s.set_substeps(8);
        assert_eq!(s.substeps(), 8);
        s.set_ray_origin_offset(-1.0);
        assert_eq!(s.ray_origin_offset(), 0.0);
        s.set_aero_drag_coef(-0.5);
        assert_eq!(s.aero_drag_coef(), 0.0);
        s.set_slipstream_range(-1.0);
        assert_eq!(s.slipstream_range(), 0.0);
        s.set_slipstream_drag_cut(1.5);
        assert_eq!(s.slipstream_drag_cut(), 1.0);
        s.set_slipstream_drag_cut(-0.2);
        assert_eq!(s.slipstream_drag_cut(), 0.0);
        s.set_slipstream_full_speed(0.0);
        assert_eq!(s.slipstream_full_speed(), 0.1);
    }
}
