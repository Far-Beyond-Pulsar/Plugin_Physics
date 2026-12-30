//! Which shape a `ColliderComponent` stands for and where it is, for whoever
//! needs a level's colliders without a running simulation: a navmesh, an
//! outline in an editor.
//!
//! The class belongs to the physics plugin, so read it by name and let
//! [`placed`] make sense of it; which properties decide the shape, and how, is
//! nobody else's business:
//!
//! ```ignore
//! let class = instance_engine_class(world, instance)?.to_json().ok()?;
//! let collider = physics_api::collider::placed(&class)?;
//! let position = object.position + object.rotation * collider.position;
//! let rotation = object.rotation * collider.rotation;
//! ```
//!
//! The simulation places its colliders with the same [`Description`].

use glam::{EulerRot, Quat, Vec3};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::world::Shape;

/// A collider in the space of its object, whose place and turn (not its scale:
/// sizes are metres) bring it into the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub shape: ColliderShape,
    pub position: Vec3,
    pub rotation: Quat,
    /// It reports what overlaps it and blocks nothing.
    pub trigger: bool,
}

/// What a collider is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ColliderShape {
    /// This, around its centre.
    Is(Shape),
    /// The geometry its object shows, with everything under it; `hull` when it
    /// is the convex hull of that.
    Shown { hull: bool },
    /// The file [`Description::mesh`] names, as large as the object's scale
    /// makes it (`engine_backend::scene::asset_geometry` reads it); `hull`
    /// when it is the convex hull of that.
    File { hull: bool },
}

/// The collider that `class`, a `ColliderComponent` as JSON, describes. `None`
/// for one that is not simulated: turned off.
pub fn placed(class: &Value) -> Option<Placed> {
    Description::deserialize(class).ok()?.placed()
}

/// The properties of a `ColliderComponent` that decide its shape and place,
/// under the names it saves them by.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct Description {
    pub enabled: bool,
    pub shape: Kind,
    pub center: [f32; 3],
    pub rotation: [f32; 3],
    pub half_extents: [f32; 3],
    pub radius: f32,
    pub height: f32,
    pub axis: Axis,
    pub mesh: String,
    pub is_trigger: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Box,
    Sphere,
    Capsule,
    Cylinder,
    Cone,
    ConvexHull,
    TriangleMesh,
}

/// What a capsule, cylinder or cone runs along.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    X,
    #[default]
    Y,
    Z,
}

impl Default for Description {
    fn default() -> Self {
        Self {
            enabled: true,
            shape: Kind::Box,
            center: [0.0; 3],
            rotation: [0.0; 3],
            half_extents: [0.5; 3],
            radius: 0.5,
            height: 1.0,
            axis: Axis::Y,
            mesh: String::new(),
            is_trigger: false,
        }
    }
}

impl Description {
    pub fn placed(&self) -> Option<Placed> {
        if !self.enabled {
            return None;
        }
        let size = |v: f32| v.max(0.0);
        let (radius, height) = (size(self.radius), size(self.height));
        let shape = match self.shape {
            Kind::Box => ColliderShape::Is(Shape::Box {
                half_extents: Vec3::from_array(self.half_extents.map(size)),
            }),
            Kind::Sphere => ColliderShape::Is(Shape::Sphere { radius }),
            Kind::Capsule => ColliderShape::Is(Shape::Capsule { radius, height }),
            Kind::Cylinder => ColliderShape::Is(Shape::Cylinder { radius, height }),
            Kind::Cone => ColliderShape::Is(Shape::Cone { radius, height }),
            Kind::ConvexHull if !self.mesh.is_empty() => ColliderShape::File { hull: true },
            Kind::TriangleMesh if !self.mesh.is_empty() => ColliderShape::File { hull: false },
            Kind::ConvexHull => ColliderShape::Shown { hull: true },
            Kind::TriangleMesh => ColliderShape::Shown { hull: false },
        };
        Some(Placed {
            shape,
            position: Vec3::from_array(self.center),
            rotation: self.turn(),
            trigger: self.is_trigger,
        })
    }

    /// Takes the shape, which runs along Y if it runs along anything, to how it
    /// lies in its object's space.
    pub fn turn(&self) -> Quat {
        let quarter = std::f32::consts::FRAC_PI_2;
        let along = match (self.shape, self.axis) {
            (Kind::Capsule | Kind::Cylinder | Kind::Cone, Axis::X) => {
                Quat::from_rotation_z(-quarter)
            }
            (Kind::Capsule | Kind::Cylinder | Kind::Cone, Axis::Z) => {
                Quat::from_rotation_x(quarter)
            }
            _ => Quat::IDENTITY,
        };
        let [x, y, z] = self.rotation.map(f32::to_radians);
        Quat::from_euler(EulerRot::YXZ, y, x, z) * along
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn a_collider_is_turned_about_its_own_centre() {
        let class = json!({
            "shape": "Cone", "axis": "X", "radius": 0.5, "height": 2.0,
            "center": [3.0, 0.0, 0.0], "rotation": [0.0, 90.0, 0.0],
        });
        let cone = placed(&class).unwrap();
        let shape = Shape::Cone {
            radius: 0.5,
            height: 2.0,
        };
        assert_eq!(cone.shape, ColliderShape::Is(shape));
        assert_eq!(cone.position, Vec3::X * 3.0);
        // Its tip along X, and X turned about Y.
        let tip = cone.rotation * Vec3::Y;
        assert!((tip - Vec3::NEG_Z).length() < 1.0e-6, "{tip}");
    }

    #[test]
    fn what_is_not_simulated_has_no_shape() {
        let of = |class| placed(&class);
        assert!(of(json!({ "enabled": false })).is_none());
        let named = of(json!({ "shape": "ConvexHull", "mesh": "rock.mesh" })).unwrap();
        assert_eq!(named.shape, ColliderShape::File { hull: true });
        let shown = of(json!({ "shape": "TriangleMesh", "mesh": "" })).unwrap();
        assert_eq!(shown.shape, ColliderShape::Shown { hull: false });
        assert!(of(json!({ "is_trigger": true })).unwrap().trigger);
    }
}
