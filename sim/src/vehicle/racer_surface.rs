//! SURFACE KIND: a collider tagged with what its surface is.
//!
//! The tag carries no grip number: all grip lives on the tires, each axle holding one grip per kind
//! (`RacerAxleSettings::surface_grip_for`), so the per-wheel lookup is the collider's kind (cached per collider in
//! `RacerVehicle`) and an array index. A collider that is not tagged is `SurfaceKind::None`, which takes the tire's
//! default grip. The kinds themselves are `SurfaceKind` in `racer_settings.rs`.
//!
//! The tag is the collider's `user_data`, holding the kind's number: 0, every collider's default, is `None`.

use rapier3d::prelude::Collider;

use super::racer_settings::SurfaceKind;

/// Tags `collider` with `kind`.
pub fn set_kind(collider: &mut Collider, kind: SurfaceKind) {
    collider.user_data = kind as u128;
}

/// The kind `collider` is tagged with: `None` for an untagged collider and for any value that is not a kind.
pub fn kind(collider: &Collider) -> SurfaceKind {
    match collider.user_data {
        1 => SurfaceKind::Asphalt,
        2 => SurfaceKind::Gravel,
        3 => SurfaceKind::Grass,
        4 => SurfaceKind::Sand,
        _ => SurfaceKind::None,
    }
}

/// Grass, sand and gravel: the loose surfaces.
pub fn is_loose(k: SurfaceKind) -> bool {
    k == SurfaceKind::Gravel || k == SurfaceKind::Grass || k == SurfaceKind::Sand
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d::prelude::ColliderBuilder;

    #[test]
    fn a_collider_carries_its_kind() {
        let mut c = ColliderBuilder::cuboid(1.0, 1.0, 1.0).build();
        assert_eq!(kind(&c), SurfaceKind::None);
        for k in [SurfaceKind::Asphalt, SurfaceKind::Gravel, SurfaceKind::Grass, SurfaceKind::Sand, SurfaceKind::None] {
            set_kind(&mut c, k);
            assert_eq!(kind(&c), k);
        }
        c.user_data = 99;
        assert_eq!(kind(&c), SurfaceKind::None);
        assert!(!is_loose(SurfaceKind::None) && !is_loose(SurfaceKind::Asphalt));
        assert!(is_loose(SurfaceKind::Gravel) && is_loose(SurfaceKind::Grass) && is_loose(SurfaceKind::Sand));
    }
}
