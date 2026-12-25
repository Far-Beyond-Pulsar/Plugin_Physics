//! The physics plugin's contracts, so a plugin uses them without depending on
//! the simulation.
//!
//! [`world`]: asking the simulated scene what is there (rays, sweeps,
//! overlaps) and pushing its bodies.
//!
//! [`drive`]: pushing bodies inside the simulation, before each fixed step.
//!
//! [`collider`]: the shape and place of a collider component, simulated or not.
//!
//! [`character`]: driving a character controller.
//!
//! [`body`]: a rigid body's weight and velocity, and whether it moves.
//!
//! The rest is the skeletal physics schema (`.physasset`): a rig's bodies,
//! shapes and joints for one skeletal mesh, and their skeleton-driven
//! defaults. The physics plugin simulates it and edits it; the animation
//! plugin's editor draws it and checks bone edits against it.

pub mod body;
pub mod character;
pub mod collider;
pub mod drive;
pub mod world;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};
use skeletal_assets::ids::SkeletalMeshId;
use skeletal_assets::math::Vec3;
use skeletal_assets::skeleton::{Bone, Skeleton};

/// A complete physics rig for one skeletal mesh.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SkeletalPhysicsAsset {
    pub version: u32,
    /// Stable mesh identity; paths and names can change independently.
    pub skeletal_mesh: SkeletalMeshId,
    pub bodies: Vec<SkeletalBody>,
    pub constraints: Vec<SkeletalConstraint>,
    /// Fields authored by newer versions survive saves from this version.
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl Default for SkeletalPhysicsAsset {
    fn default() -> Self {
        Self {
            version: 1,
            skeletal_mesh: SkeletalMeshId::new(),
            bodies: Vec::new(),
            constraints: Vec::new(),
            extra: Map::new(),
        }
    }
}

impl SkeletalPhysicsAsset {
    /// Build a usable first pass from a skeleton's bind hierarchy. Each bone
    /// gets a dynamic capsule and every non-root bone hangs where it is on its
    /// parent, by a limited ball joint. These values are authoring defaults,
    /// intended to be refined in the physics editor.
    pub fn from_skeleton(skeletal_mesh: SkeletalMeshId, skeleton: &Skeleton) -> Self {
        let mut bodies = Vec::with_capacity(skeleton.bones.len());
        let mut constraints = Vec::with_capacity(skeleton.bones.len().saturating_sub(1));

        for bone in &skeleton.bones {
            // A body has no scale: an offset is in the mesh's units.
            let offset = mesh_offset(skeleton, bone);
            let child_length = skeleton
                .children_of(&bone.id)
                .iter()
                .map(|child| mesh_offset(skeleton, child).length())
                .filter(|length| length.is_finite() && *length > 1e-4)
                .fold(f32::INFINITY, f32::min);
            let parent_length = offset.length();
            let length = if child_length.is_finite() {
                child_length
            } else if parent_length.is_finite() && parent_length > 1e-4 {
                parent_length
            } else {
                0.25
            };
            let radius = (length * 0.18).clamp(0.025, 0.25);
            let half_height = (length * 0.5 - radius).max(0.0);

            bodies.push(SkeletalBody {
                bone_id: bone.id.clone(),
                motion: SkeletalMotion::Dynamic,
                mass: 1.0,
                shape: SkeletalShape::Capsule,
                center: [0.0, length * 0.5, 0.0],
                dimensions: [radius, half_height, 0.0],
            });

            if let Some(parent_bone_id) = bone.parent.as_ref() {
                constraints.push(SkeletalConstraint {
                    bone_id: bone.id.clone(),
                    connected_bone_id: parent_bone_id.clone(),
                    kind: SkeletalJointKind::BallSocket,
                    anchor: [0.0; 3],
                    connected_anchor: offset.to_array(),
                    axis: [1.0, 0.0, 0.0],
                    limits_enabled: true,
                    limits_degrees: [-45.0, 45.0],
                });
            }
        }

        Self {
            version: 1,
            skeletal_mesh,
            bodies,
            constraints,
            extra: Map::new(),
        }
    }

    /// Remove entries that refer to bones no longer present in `skeleton`.
    pub fn retain_skeleton_bones(&mut self, skeleton: &Skeleton) {
        self.bodies
            .retain(|body| skeleton.bone(&body.bone_id).is_some());
        self.constraints.retain(|joint| {
            skeleton.bone(&joint.bone_id).is_some()
                && skeleton.bone(&joint.connected_bone_id).is_some()
        });
    }
}

/// Where `bone` rests on its parent, along the parent's axes, in the mesh's
/// units: an armature's root is often scaled.
fn mesh_offset(skeleton: &Skeleton, bone: &Bone) -> Vec3 {
    let mut offset = bone.bind_transform.translation;
    let mut above = bone.parent.as_deref();
    // A broken file's bones could be each other's parents.
    for _ in 0..skeleton.bones.len() {
        let Some(parent) = above.and_then(|id| skeleton.bone(id)) else {
            break;
        };
        let scale = parent.bind_transform.scale;
        offset = Vec3::new(offset.x * scale.x, offset.y * scale.y, offset.z * scale.z);
        above = parent.parent.as_deref();
    }
    offset
}

/// Motion mode used by a bone body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SkeletalMotion {
    #[default]
    Dynamic,
    Kinematic,
    Fixed,
}

/// Convex collider shape authored for a bone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SkeletalShape {
    Box,
    Sphere,
    #[default]
    Capsule,
    Cylinder,
}

/// One rigid body attached to a bone. `dimensions` is half-extents for boxes,
/// radius in `x` for spheres, and radius/half-height in `x`/`y` for round rods.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SkeletalBody {
    pub bone_id: String,
    pub motion: SkeletalMotion,
    pub mass: f32,
    pub shape: SkeletalShape,
    pub center: [f32; 3],
    pub dimensions: [f32; 3],
}

impl Default for SkeletalBody {
    fn default() -> Self {
        Self {
            bone_id: String::new(),
            motion: SkeletalMotion::Dynamic,
            mass: 1.0,
            shape: SkeletalShape::Capsule,
            center: [0.0; 3],
            dimensions: [0.15, 0.25, 0.0],
        }
    }
}

/// Joint type connecting this bone body to `connected_bone_id`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SkeletalJointKind {
    Fixed,
    Hinge,
    #[default]
    BallSocket,
}

/// Constraint between two bone bodies, which do not collide with each other.
/// `anchor` is where it holds `bone_id`'s bone and `connected_anchor` where it
/// holds the other, each from that bone's origin along its axes: a bone hangs
/// where it rests with `anchor` at zero and its bind translation as
/// `connected_anchor`. Angular limits are in degrees.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SkeletalConstraint {
    pub bone_id: String,
    pub connected_bone_id: String,
    pub kind: SkeletalJointKind,
    pub anchor: [f32; 3],
    pub connected_anchor: [f32; 3],
    pub axis: [f32; 3],
    pub limits_enabled: bool,
    pub limits_degrees: [f32; 2],
}

impl Default for SkeletalConstraint {
    fn default() -> Self {
        Self {
            bone_id: String::new(),
            connected_bone_id: String::new(),
            kind: SkeletalJointKind::BallSocket,
            anchor: [0.0; 3],
            connected_anchor: [0.0; 3],
            axis: [1.0, 0.0, 0.0],
            limits_enabled: true,
            limits_degrees: [-45.0, 45.0],
        }
    }
}

#[cfg(test)]
mod tests {
    use skeletal_assets::math::Transform;

    use super::*;

    #[test]
    fn a_first_pass_hangs_every_bone_where_it_rests() {
        let bone = |id: &str, parent: Option<&str>, at: [f32; 3], scale: f32| Bone {
            id: id.into(),
            name: id.into(),
            parent: parent.map(str::to_string),
            bind_transform: Transform {
                translation: Vec3::new(at[0], at[1], at[2]),
                scale: Vec3::new(scale, scale, scale),
                ..Transform::IDENTITY
            },
        };
        // An armature in centimetres.
        let skeleton = Skeleton {
            bones: vec![
                bone("root", None, [0.0; 3], 0.01),
                bone("hip", Some("root"), [0.0, 90.0, 0.0], 1.0),
                bone("knee", Some("hip"), [10.0, -40.0, 0.0], 1.0),
            ],
        };
        let rig = SkeletalPhysicsAsset::from_skeleton(SkeletalMeshId::new(), &skeleton);
        let joints: Vec<_> = (rig.constraints.iter())
            .map(|joint| {
                (
                    joint.anchor,
                    joint.connected_anchor.map(|x| (x * 100.0).round()),
                )
            })
            .collect();
        assert_eq!(
            joints,
            [([0.0; 3], [0.0, 90.0, 0.0]), ([0.0; 3], [10.0, -40.0, 0.0])]
        );
        // The hip's rod ends at the knee, 0.41 m away.
        let [radius, half_height, _] = rig.bodies[1].dimensions;
        assert!((2.0 * (radius + half_height) - 0.412).abs() < 0.001);
    }
}
