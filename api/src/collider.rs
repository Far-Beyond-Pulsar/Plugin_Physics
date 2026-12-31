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
//! let collider = physics_api::collider::placed(&class, object.scale)?;
//! let position = object.position + object.rotation * collider.position;
//! let rotation = object.rotation * collider.rotation;
//! ```
//!
//! The simulation places its colliders with the same [`Description`].

use glam::{EulerRot, Quat, Vec3};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::world::Shape;

/// A collider in the space of its object, whose place and turn bring it into
/// the world. Its sizes are metres: a scale it follows is in them already.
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

/// The collider that `class`, a `ColliderComponent` as JSON, describes on an
/// object of this scale. `None` for one that is not simulated: turned off.
pub fn placed(class: &Value, scale: [f32; 3]) -> Option<Placed> {
    Description::deserialize(class).ok()?.placed(scale)
}

impl Placed {
    /// As large as an object of `scale` makes it, with its centre as far away.
    /// Only a shape with sizes of its own changes: one made from a mesh takes
    /// the scale with its triangles.
    ///
    /// Every shape stays the kind it is, so an uneven scale does this:
    ///
    /// - a box grows along each of its edges by what the object grows in that
    ///   direction, exact unless it is turned by other than right angles;
    /// - a sphere grows by the largest of the three;
    /// - a capsule, cylinder or cone grows in length by what the object grows
    ///   along it, and in radius by the most it grows across it. A capsule's
    ///   length is counted from tip to tip, and is never less than its width.
    ///
    /// A negative scale mirrors the shape.
    #[must_use]
    pub fn scaled(self, scale: Vec3) -> Self {
        let ColliderShape::Is(shape) = self.shape else {
            return self;
        };
        if scale == Vec3::ONE || !scale.is_finite() {
            return self;
        }
        let along = self.rotation * Vec3::Y;
        // The direction of a round shape goes with the object, and with it the
        // tip of a cone.
        let lies = || {
            let now = (scale * along).try_normalize().unwrap_or(along);
            Quat::from_rotation_arc(along, now) * self.rotation
        };
        let (length, across) = ((scale * along).length(), most_across(scale, along));
        let (shape, rotation) = match shape {
            Shape::Box { half_extents } => {
                let grown = [Vec3::X, Vec3::Y, Vec3::Z]
                    .map(|edge| (scale * (self.rotation * edge)).length());
                let half_extents = half_extents * Vec3::from_array(grown);
                (Shape::Box { half_extents }, mirrored(self.rotation, scale))
            }
            Shape::Sphere { radius } => {
                let radius = radius * scale.abs().max_element();
                (Shape::Sphere { radius }, self.rotation)
            }
            Shape::Capsule { radius, height } => {
                let tip_to_tip = (height + 2.0 * radius) * length;
                let radius = radius * across;
                let height = (tip_to_tip - 2.0 * radius).max(0.0);
                (Shape::Capsule { radius, height }, lies())
            }
            Shape::Cylinder { radius, height } => {
                let (radius, height) = (radius * across, height * length);
                (Shape::Cylinder { radius, height }, lies())
            }
            Shape::Cone { radius, height } => {
                let (radius, height) = (radius * across, height * length);
                (Shape::Cone { radius, height }, lies())
            }
        };
        Self {
            shape: ColliderShape::Is(shape),
            position: self.position * scale,
            rotation,
            ..self
        }
    }
}

/// The most that `scale` stretches anything at right angles to `along`.
fn most_across(scale: Vec3, along: Vec3) -> f32 {
    // The larger singular value of the scale on the plane across `along`.
    let (u, v) = along.any_orthonormal_pair();
    let (u, v) = (scale * u, scale * v);
    let (a, b, c) = (u.length_squared(), v.length_squared(), u.dot(v));
    (0.5 * (a + b) + (0.5 * (a - b)).hypot(c)).sqrt()
}

/// `turn` as it is in a mirror across every axis that `scale` turns over.
fn mirrored(turn: Quat, scale: Vec3) -> Quat {
    // A mirror keeps the part of a turn's axis along its normal and turns over
    // the rest; two mirrors are half a turn, and three change nothing.
    let side = scale.signum();
    let over = side.x * side.y * side.z * side;
    Quat::from_xyzw(turn.x * over.x, turn.y * over.y, turn.z * over.z, turn.w)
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
    /// A box, sphere, capsule, cylinder or cone grows with its object.
    pub scale_with_object: bool,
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
            scale_with_object: false,
        }
    }
}

impl Description {
    /// Whether the numbers its shape and place are read from are all finite.
    /// Sizes its shape does not use do not count.
    pub fn is_finite(&self) -> bool {
        let all = |values: &[f32]| values.iter().all(|v| v.is_finite());
        let sizes = match self.shape {
            Kind::Box => all(&self.half_extents),
            Kind::Sphere => self.radius.is_finite(),
            Kind::Capsule | Kind::Cylinder | Kind::Cone => all(&[self.radius, self.height]),
            Kind::ConvexHull | Kind::TriangleMesh => true,
        };
        sizes && all(&self.center) && all(&self.rotation)
    }

    /// The collider on an object of this scale. `None` also for one that is
    /// not [finite](Self::is_finite).
    pub fn placed(&self, scale: [f32; 3]) -> Option<Placed> {
        if !(self.enabled && self.is_finite()) {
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
        let placed = Placed {
            shape,
            position: Vec3::from_array(self.center),
            rotation: self.turn(),
            trigger: self.is_trigger,
        };
        Some(if self.scale_with_object {
            placed.scaled(Vec3::from_array(scale))
        } else {
            placed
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
        let cone = placed(&class, [1.0; 3]).unwrap();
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
        let of = |class| placed(&class, [1.0; 3]);
        assert!(of(json!({ "enabled": false })).is_none());
        let named = of(json!({ "shape": "ConvexHull", "mesh": "rock.mesh" })).unwrap();
        assert_eq!(named.shape, ColliderShape::File { hull: true });
        let shown = of(json!({ "shape": "TriangleMesh", "mesh": "" })).unwrap();
        assert_eq!(shown.shape, ColliderShape::Shown { hull: false });
        assert!(of(json!({ "is_trigger": true })).unwrap().trigger);
    }

    /// Of a class that follows its object, and where its centre and the middle
    /// of its top are.
    fn on(mut class: Value, scale: [f32; 3]) -> (Shape, Vec3, Vec3) {
        class["scale_with_object"] = json!(true);
        let placed = placed(&class, scale).unwrap();
        let ColliderShape::Is(shape) = placed.shape else {
            panic!("it has sizes");
        };
        (shape, placed.position, placed.rotation * Vec3::Y)
    }

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).length() < 1.0e-4, "{a}, not {b}");
    }

    /// What every level saved before the setting has.
    #[test]
    fn scale_changes_nothing_unless_it_is_asked_for() {
        let class = json!({ "half_extents": [1.0, 2.0, 3.0], "center": [1.0, 0.0, 0.0] });
        assert_eq!(placed(&class, [0.005, 2.0, -7.0]), placed(&class, [1.0; 3]));
        let mut follows = class.clone();
        follows["scale_with_object"] = json!(true);
        assert_eq!(placed(&follows, [1.0; 3]), placed(&class, [1.0; 3]));
        // Its triangles take the scale, not its place.
        let file = json!({
            "shape": "ConvexHull", "mesh": "rock.mesh", "center": [1.0, 0.0, 0.0],
            "scale_with_object": true,
        });
        assert_eq!(placed(&file, [2.0; 3]), placed(&file, [1.0; 3]));
    }

    #[test]
    fn a_box_is_as_large_as_its_object_makes_it() {
        let class = json!({ "half_extents": [100.0, 100.0, 100.0], "center": [100.0, 0.0, 0.0] });
        let (shape, at, _) = on(class, [0.005, 0.01, -0.02]);
        let Shape::Box { half_extents } = shape else {
            panic!("a box");
        };
        near(half_extents, Vec3::new(0.5, 1.0, 2.0));
        near(at, Vec3::X * 0.5);
        // On its side, its own Y is the object's X.
        let class = json!({ "half_extents": [1.0, 2.0, 3.0], "rotation": [0.0, 0.0, 90.0] });
        let Shape::Box { half_extents } = on(class, [10.0, 1.0, 1.0]).0 else {
            panic!("a box");
        };
        near(half_extents, Vec3::new(1.0, 20.0, 3.0));
    }

    #[test]
    fn round_shapes_stay_round_on_an_uneven_scale() {
        let sizes = |shape: &str, axis: &str, scale| {
            let class = json!({ "shape": shape, "axis": axis, "radius": 1.0, "height": 2.0 });
            match on(class, scale).0 {
                Shape::Sphere { radius } => (radius, 0.0),
                Shape::Capsule { radius, height }
                | Shape::Cylinder { radius, height }
                | Shape::Cone { radius, height } => (radius, height),
                Shape::Box { .. } => panic!("it is round"),
            }
        };
        let close = |a: (f32, f32), b: (f32, f32)| {
            assert!(
                (a.0 - b.0).abs() < 1e-4 && (a.1 - b.1).abs() < 1e-4,
                "{a:?}, not {b:?}"
            );
        };
        close(sizes("Sphere", "Y", [2.0, -5.0, 3.0]), (5.0, 0.0));
        close(sizes("Cylinder", "Y", [2.0, 5.0, 3.0]), (3.0, 10.0));
        close(sizes("Cone", "X", [2.0, 5.0, 3.0]), (5.0, 4.0));
        close(sizes("Capsule", "Y", [3.0; 3]), (3.0, 6.0));
        // 4 m from tip to tip, five times that, less the caps.
        close(sizes("Capsule", "Z", [1.0, 2.0, 5.0]), (2.0, 16.0));
        // Too wide for its length: a ball.
        close(sizes("Capsule", "Y", [5.0, 1.0, 1.0]), (5.0, 0.0));
        close(sizes("Capsule", "Y", [0.0; 3]), (0.0, 0.0));
    }

    /// The ends of a leaning pole are where the object's scale takes them, and
    /// its turn about itself does not matter.
    #[test]
    fn a_leaning_shape_leans_as_its_object_does() {
        let scale = Vec3::new(3.0, 1.0, 1.0);
        for spin in [0.0, 30.0, 45.0] {
            let pole = Placed {
                shape: ColliderShape::Is(Shape::Cylinder {
                    radius: 1.0,
                    height: 2.0,
                }),
                position: Vec3::ZERO,
                rotation: Quat::from_rotation_z(-0.7) * Quat::from_rotation_y(spin),
                trigger: false,
            };
            let end = scale * (pole.rotation * Vec3::Y);
            let scaled = pole.scaled(scale);
            let ColliderShape::Is(Shape::Cylinder { radius, height }) = scaled.shape else {
                panic!("a cylinder");
            };
            near(scaled.rotation * Vec3::Y * (height * 0.5), end);
            // Across it the object grows most in its own plane.
            let across =
                (scale * (pole.rotation * Quat::from_rotation_y(-spin) * Vec3::X)).length();
            assert!((radius - across).abs() < 1.0e-4, "{radius}, not {across}");
        }
    }

    #[test]
    fn a_negative_scale_mirrors_the_shape() {
        let cone = json!({ "shape": "Cone", "center": [0.0, 1.0, 0.0] });
        let (_, at, tip) = on(cone, [1.0, -2.0, 1.0]);
        near(at, Vec3::Y * -2.0);
        near(tip, Vec3::NEG_Y);
        // The corners of a turned box, each in the mirror.
        for side in [
            [-1.0, 1.0, 1.0],
            [1.0, -1.0, -1.0],
            [-1.0; 3],
            [1.0, 1.0, -1.0],
        ] {
            let turn = Quat::from_euler(EulerRot::YXZ, 0.3, 0.8, -0.5);
            let side = Vec3::from_array(side);
            let there = mirrored(turn, side);
            for corner in [Vec3::ONE, Vec3::new(1.0, -2.0, 3.0)] {
                near(there * (side * corner), side * (turn * corner));
            }
        }
    }
}
