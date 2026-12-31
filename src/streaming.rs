//! Physics in a level that streams (`engine_backend::scene::level_streaming`).
//!
//! Scenery that stands still leaves the world with its colliders
//! ([`collider_reach`], [`body_reach`]), and comes back before anything that
//! moves could touch it: the engine keeps what is solid around the bodies that
//! [`bodies`] tells it of, wherever the viewer is.

use std::any::Any;

use engine_backend::scene::hierarchy_transform::world_transform_of;
use engine_backend::scene::level_streaming::{HowFar, StreamingBody};
use glam::Vec3;
use physics_api::collider::{ColliderShape as Placed, Description};
use physics_api::world::Shape;
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::{attachments, ComponentOwner};

use crate::components::collider_asset::reach;
use crate::components::{
    BodyType, CharacterControllerComponent, ColliderComponent, RigidBodyComponent,
};
use crate::math::quat_from_euler_degrees;

/// The size taken for a body whose own is not known (yet), in metres.
const UNKNOWN_SIZE: f64 = 2.0;

/// How far the collider goes from its object. None, which keeps the object in
/// the world, for
///
/// - a trigger: it tells of kinematic things too, which are no
///   [`bodies`], and does so wherever the viewer is;
/// - one made from a mesh that is not where that mesh is.
///
/// One that names a file has its shape in the first step after it is there. One
/// made of what its object shows has none before that is loaded, and bodies wait
/// for it. It reads the file: for a thread that may wait.
pub fn collider_reach(collider: &dyn Any) -> Option<HowFar> {
    let collider = collider.downcast_ref::<ColliderComponent>()?;
    if collider.is_trigger {
        return None;
    }
    let is_moved = collider.center != [0.0; 3];
    let is_turned = collider.rotation != [0.0; 3];
    match placed(collider, [1.0; 3])?.shape {
        Placed::File { .. } if !is_moved => reach(&collider.mesh.0).map(HowFar::Scaled),
        Placed::Shown { .. } if !is_moved && !is_turned => Some(HowFar::Shown),
        Placed::File { .. } | Placed::Shown { .. } => None,
        Placed::Is(_) => {
            // No scale makes it larger than its largest part.
            let of = [HowFar::Metres, HowFar::Scaled][usize::from(collider.scale_with_object)];
            extent_at(collider, [1.0; 3]).map(of)
        }
    }
}

/// The file that [`collider_reach`] is read from.
pub fn collider_assets(collider: &dyn Any) -> Vec<String> {
    let collider = collider.downcast_ref::<ColliderComponent>();
    let named = collider.filter(|it| {
        let placed = placed(it, [1.0; 3]);
        placed.is_some_and(|placed| matches!(placed.shape, Placed::File { .. }))
    });
    named.map(|it| it.mesh.0.clone()).into_iter().collect()
}

fn placed(collider: &ColliderComponent, scale: [f32; 3]) -> Option<physics_api::collider::Placed> {
    let description = Description {
        // One that is off may be turned on.
        enabled: true,
        ..collider.description()
    };
    description.placed(scale)
}

/// On an object of this scale. None for the shapes that are made from meshes.
fn extent_at(collider: &ColliderComponent, scale: [f32; 3]) -> Option<f32> {
    let placed = placed(collider, scale)?;
    let around_centre = match placed.shape {
        Placed::Is(Shape::Box { half_extents }) => half_extents.length(),
        Placed::Is(Shape::Sphere { radius }) => radius,
        Placed::Is(Shape::Capsule { radius, height }) => radius + height * 0.5,
        Placed::Is(Shape::Cylinder { radius, height } | Shape::Cone { radius, height }) => {
            radius.hypot(height * 0.5)
        }
        Placed::File { .. } | Placed::Shown { .. } => return None,
    };
    Some(placed.position.length() + around_centre)
}

/// A body that never moves is part of the scenery and reaches no further than
/// its colliders. One that moves stays, with its colliders.
pub fn body_reach(body: &dyn Any) -> Option<f32> {
    let body = body.downcast_ref::<RigidBodyComponent>()?;
    (body.body_type == BodyType::Static).then_some(0.0)
}

/// Whatever falls or walks: the dynamic bodies, the characters and what fell
/// off other plugins' things. A kinematic body goes through what is solid and
/// needs none of it.
pub fn bodies(world: &World, out: &mut Vec<StreamingBody>) {
    for (instance, body) in world.query::<&RigidBodyComponent>() {
        if !body.enabled || body.body_type != BodyType::Dynamic {
            continue;
        }
        let Some(object) = world.get::<ComponentOwner>(instance).map(|of| of.entity()) else {
            continue;
        };
        let Some(at) = world_transform_of(world, object) else {
            continue;
        };
        out.push(StreamingBody {
            position: at.position,
            velocity: body.linear_velocity.map(f64::from),
            radius: size(world, object),
        });
    }
    for (instance, character) in world.query::<&CharacterControllerComponent>() {
        let Some(object) = world.get::<ComponentOwner>(instance).map(|of| of.entity()) else {
            continue;
        };
        let Some(at) = world_transform_of(world, object) else {
            continue;
        };
        // It stands upright where it is, on a planet too.
        let [x, y, z, w] = quat_from_euler_degrees(at.rotation);
        let up = glam::Quat::from_xyzw(x, y, z, w) * Vec3::Y;
        let velocity = Vec3::from(character.desired_velocity) + up * character.vertical_velocity;
        out.push(StreamingBody {
            position: at.position,
            velocity: velocity.as_dvec3().to_array(),
            radius: Some(f64::from(character.height.max(character.radius * 2.0)))
                .filter(|size| size.is_finite())
                .unwrap_or(UNKNOWN_SIZE),
        });
    }
    let mut falling = Vec::new();
    for placed in pulsar_solids::loose::sources(world) {
        falling.clear();
        placed.source.falling(&mut falling);
        for body in falling.iter().filter_map(|id| placed.source.body(*id)) {
            let cells = body.cells.cells.iter();
            let furthest = cells
                .map(|cell| {
                    cell.as_vec3()
                        .abs()
                        .max((cell.as_vec3() + 1.0).abs())
                        .length()
                })
                .fold(0.0, f32::max);
            out.push(StreamingBody {
                position: body.at.position.to_array(),
                velocity: body.velocity.as_dvec3().to_array(),
                radius: f64::from(furthest * body.cell),
            });
        }
    }
}

/// How far the colliders of `object` go from it, in metres.
fn size(world: &World, object: Entity) -> f64 {
    let mut size: f64 = 0.0;
    // As the simulation reads it.
    let scale = world_transform_of(world, object).map_or([1.0; 3], |at| at.scale);
    for instance in attachments::instances(world, object) {
        let Some(collider) = world.get::<ColliderComponent>(instance) else {
            continue;
        };
        size = size.max(match extent_at(collider, scale) {
            Some(extent) => f64::from(extent),
            // As the simulation has it.
            None => physics_api::world::of(world)
                .and_then(|physics| physics.bulk(object))
                .map_or(UNKNOWN_SIZE, |bulk| bulk.size.as_dvec3().length()),
        });
    }
    size
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::ColliderShape;

    fn reach(edit: impl FnOnce(&mut ColliderComponent)) -> Option<HowFar> {
        let mut collider = ColliderComponent::default();
        edit(&mut collider);
        collider_reach(&collider)
    }

    #[test]
    fn a_collider_reaches_as_far_as_its_shape() {
        let near = |reach: Option<HowFar>, wanted: f32| {
            let Some(HowFar::Metres(reach)) = reach else {
                panic!("not in metres: {reach:?}");
            };
            assert!((reach - wanted).abs() < 1e-4, "{reach}, not {wanted}");
        };
        near(reach(|c| c.half_extents = [2.0, 3.0, 6.0]), 7.0);
        near(
            reach(|c| {
                c.half_extents = [2.0, 3.0, 6.0];
                c.center = [0.0, -10.0, 0.0];
                c.rotation = [0.0, 45.0, 0.0];
            }),
            17.0,
        );
        let round = |shape| {
            move |c: &mut ColliderComponent| {
                (c.shape, c.radius, c.height) = (shape, 3.0, 8.0);
            }
        };
        near(reach(round(ColliderShape::Sphere)), 3.0);
        near(reach(round(ColliderShape::Capsule)), 7.0);
        near(reach(round(ColliderShape::Cylinder)), 5.0);
        near(reach(round(ColliderShape::Cone)), 5.0);
    }

    #[test]
    fn a_collider_that_scales_reaches_further_on_a_larger_object() {
        let box_of = |c: &mut ColliderComponent| {
            c.scale_with_object = true;
            c.half_extents = [2.0, 3.0, 6.0];
        };
        assert_eq!(reach(box_of), Some(HowFar::Scaled(7.0)));
    }

    /// One that is somewhere else than what it is made of could be missed.
    #[test]
    fn a_collider_of_what_its_object_shows_reaches_as_far_as_that() {
        for shape in [ColliderShape::TriangleMesh, ColliderShape::ConvexHull] {
            assert_eq!(reach(|c| c.shape = shape), Some(HowFar::Shown));
            let moved = reach(|c| (c.shape, c.center) = (shape, [1.0, 0.0, 0.0]));
            let turned = reach(|c| (c.shape, c.rotation) = (shape, [1.0, 0.0, 0.0]));
            assert_eq!((moved, turned), (None, None));
        }
    }

    #[test]
    fn what_could_be_missed_stays_in_the_world() {
        assert_eq!(reach(|c| c.is_trigger = true), None);
        // A file that is not there.
        let named = |c: &mut ColliderComponent| {
            c.shape = ColliderShape::ConvexHull;
            c.mesh.0 = "none.mesh".into();
        };
        assert_eq!(reach(named), None);
        let body = |body_type| {
            body_reach(&RigidBodyComponent {
                body_type,
                ..RigidBodyComponent::default()
            })
        };
        assert_eq!(body(BodyType::Static), Some(0.0));
        assert_eq!(body(BodyType::Dynamic), None);
        assert_eq!(body(BodyType::Kinematic), None);
    }
}
