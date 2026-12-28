//! Conversions between SceneDB's `Transform` and Rapier's types.

use std::collections::hash_map::DefaultHasher;
use std::collections::{HashMap, HashSet};
use std::hash::BuildHasherDefault;

use glam::{DMat3, DVec3};
use pulsar_solids::{Placement, Region};
use pulsar_world_registry::pulsar_scene_model::TransformValue;
use rapier3d::prelude::{Pose, Rotation, Vector};

/// A map for what is walked over to change the simulation or to say
/// something: with no seed of its own, the order of the walk comes from what
/// was put in and taken out alone, so the same run goes the same way. The
/// standard one differs from one map to the next.
pub type StableMap<K, V> = HashMap<K, V, BuildHasherDefault<DefaultHasher>>;
/// A [`StableMap`] of keys alone.
pub type StableSet<K> = HashSet<K, BuildHasherDefault<DefaultHasher>>;

/// A `Transform`'s rotation (degrees, applied Y then X then Z as the
/// renderer does) as a unit quaternion `[x, y, z, w]`.
pub fn quat_from_euler_degrees(rotation: [f32; 3]) -> [f32; 4] {
    let [x, y, z] = rotation.map(|d| d.to_radians() * 0.5);
    let (sx, cx) = x.sin_cos();
    let (sy, cy) = y.sin_cos();
    let (sz, cz) = z.sin_cos();
    // q = qy * qx * qz
    [
        cy * sx * cz + sy * cx * sz,
        sy * cx * cz - cy * sx * sz,
        cy * cx * sz - sy * sx * cz,
        cy * cx * cz + sy * sx * sz,
    ]
}

/// Inverse of [`quat_from_euler_degrees`].
pub fn euler_degrees_from_quat([x, y, z, w]: [f32; 4]) -> [f32; 3] {
    let sin_x = (2.0 * (w * x - y * z)).clamp(-1.0, 1.0);
    let pitch = sin_x.asin();
    let yaw = (2.0 * (x * z + w * y)).atan2(1.0 - 2.0 * (x * x + y * y));
    let roll = (2.0 * (x * y + w * z)).atan2(1.0 - 2.0 * (x * x + z * z));
    [pitch.to_degrees(), yaw.to_degrees(), roll.to_degrees()]
}

/// Something's pose in the world, exact anywhere. Rapier's own are in the
/// simulation, moved by what [`crate::space`] says.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct At {
    pub position: DVec3,
    pub rotation: Rotation,
}

impl At {
    /// Upright at `position`.
    pub fn upright(position: impl Into<DVec3>) -> Self {
        Self {
            position: position.into(),
            rotation: Rotation::IDENTITY,
        }
    }

    pub fn of(transform: &TransformValue) -> Self {
        Self {
            position: transform.position.into(),
            rotation: rotation(transform.rotation),
        }
    }

    /// `local`, seen from here.
    pub fn then(&self, local: &Pose) -> Self {
        Self {
            position: self.position + metres(self.rotation * local.translation),
            rotation: self.rotation * local.rotation,
        }
    }

    /// Where `other` is, seen from here.
    pub fn sees(&self, other: &Self) -> Pose {
        let back = self.rotation.inverse();
        Pose::from_parts(
            back * single(other.position - self.position),
            back * other.rotation,
        )
    }
}

impl From<At> for Placement {
    fn from(at: At) -> Self {
        Self {
            position: at.position,
            rotation: at.rotation.as_dquat(),
        }
    }
}

impl From<Placement> for At {
    fn from(at: Placement) -> Self {
        Self {
            position: at.position,
            rotation: at.rotation.as_quat(),
        }
    }
}

/// The box around `place`, which was fixed to what was at `from` and is at `to`.
pub fn carried(place: &Region, from: &At, to: &At) -> Region {
    let turn = to.rotation.as_dquat() * from.rotation.as_dquat().inverse();
    let middle = (place.min + place.max) * 0.5;
    let half = (place.max - place.min) * 0.5;
    let axes = DMat3::from_quat(turn);
    let half = axes.x_axis.abs() * half.x + axes.y_axis.abs() * half.y + axes.z_axis.abs() * half.z;
    Region::around(to.position + turn * (middle - from.position), half)
}

pub fn metres(v: Vector) -> DVec3 {
    v.as_dvec3()
}

pub fn single(v: DVec3) -> Vector {
    v.as_vec3()
}

/// A `Transform`'s rotation (degrees).
pub fn rotation(degrees: [f32; 3]) -> Rotation {
    let [x, y, z, w] = quat_from_euler_degrees(degrees);
    Rotation::from_xyzw(x, y, z, w)
}

/// A pose from a position and a rotation (degrees).
pub fn pose(position: [f32; 3], degrees: [f32; 3]) -> Pose {
    Pose::from_parts(vector(position), rotation(degrees))
}

pub fn vector(v: [f32; 3]) -> Vector {
    Vector::new(v[0], v[1], v[2])
}

pub fn array(v: Vector) -> [f32; 3] {
    [v.x, v.y, v.z]
}

/// Equal within float noise.
pub fn near(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(&b).all(|(a, b)| (a - b).abs() <= 1e-5)
}

pub fn length(v: [f32; 3]) -> f32 {
    vector(v).length()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_round_trips() {
        for r in [
            [0.0, 0.0, 0.0],
            [10.0, 20.0, 30.0],
            [-45.0, 170.0, 5.0],
            [80.0, -90.0, 0.0],
        ] {
            let back = euler_degrees_from_quat(quat_from_euler_degrees(r));
            let again = quat_from_euler_degrees(back);
            let q = quat_from_euler_degrees(r);
            // Same rotation (a quaternion and its negation are the same one).
            let dot: f32 = q.iter().zip(&again).map(|(a, b)| a * b).sum();
            assert!(dot.abs() > 0.9999, "{r:?} -> {back:?}");
        }
    }

    #[test]
    fn yaw_is_about_y() {
        let [x, y, z, w] = quat_from_euler_degrees([0.0, 90.0, 0.0]);
        let half = std::f32::consts::FRAC_1_SQRT_2;
        assert!((y - half).abs() < 1e-5 && (w - half).abs() < 1e-5);
        assert!(x.abs() < 1e-5 && z.abs() < 1e-5);
    }
}
