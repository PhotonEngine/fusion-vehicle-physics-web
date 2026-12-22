//! The car's rigid body: its mass, centre of mass and friction, the vehicle's inertia box and scale, and the hull's
//! box colliders.

use rapier3d::glamx::DVec3;
use rapier3d::prelude::*;

use super::racer_vehicle::RacerVehicle;

/// One box of the hull, body-local, m.
#[derive(Clone, Debug, Default)]
pub struct HullBox {
    /// Full size (width, height, length).
    pub size: DVec3,
    /// Its centre.
    pub position: DVec3,
}

/// The body a car is spawned with.
#[derive(Clone, Debug)]
pub struct RacerBody {
    /// kg
    pub mass: f64,
    /// Body-local, m.
    pub center_of_mass: DVec3,
    /// `RacerVehicle::set_inertia_box`: zero on any axis means "unset".
    pub inertia_box: DVec3,
    /// `RacerVehicle::set_inertia_scale`.
    pub inertia_scale: f64,
    /// The hull's friction (the body's physics material).
    pub friction: f64,
    pub hull: Vec<HullBox>,
}

impl Default for RacerBody {
    fn default() -> Self {
        RacerBody {
            mass: 1.0,
            center_of_mass: DVec3::ZERO,
            inertia_box: DVec3::ZERO,
            inertia_scale: 1.0,
            friction: 0.02,
            hull: Vec::new(),
        }
    }
}

impl RacerBody {
    /// Spawns `car` in `world` at `xform` on this body, its hull attached with density 0 (the mass is the body's).
    pub fn spawn(&self, world: &mut PhysicsWorld, xform: Pose, mut car: RacerVehicle) -> RacerVehicle {
        car.set_inertia_box(world, self.inertia_box);
        car.set_inertia_scale(world, self.inertia_scale);
        let body = car.spawn(world, xform, self.mass, self.center_of_mass);
        for hull in &self.hull {
            let half = (hull.size / 2.0).as_vec3();
            let collider = ColliderBuilder::cuboid(half.x, half.y, half.z)
                .translation(hull.position.as_vec3())
                .density(0.0)
                .friction(self.friction as f32);
            world.insert_collider(collider, Some(body));
        }
        car
    }
}
