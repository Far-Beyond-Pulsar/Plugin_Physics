//! Physics in a level that streams (`engine_backend::scene::level_streaming`).
//!
//! Scenery that stands still leaves the world with its colliders
//! ([`collider_reach`], [`body_reach`]), and comes back before anything that
//! moves could touch it: the engine keeps what is solid around the bodies that
//! [`bodies`] tells it of, wherever the viewer is.

use std::any::Any;

use engine_backend::scene::hierarchy_transform::world_transform_of;
use engine_backend::scene::level_streaming::StreamingBody;
use glam::{DVec3, Vec3};
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::{attachments, ComponentOwner};

use crate::components::{
    BodyType, CharacterControllerComponent, ColliderComponent, ColliderShapeData,
    RigidBodyComponent,
};
use crate::math::quat_from_euler_degrees;

/// The size taken for a body whose own is not known (yet), in metres.
const UNKNOWN_SIZE: f64 = 2.0;

/// How far the collider goes from its object, in metres: an object's scale
/// does not change it. None, which keeps the object in the world, for
///
/// - a trigger: it tells of kinematic things too, which are no
///   [`bodies`], and does so wherever the viewer is;
/// - a convex hull or triangle mesh that is not where the geometry it is made
///   from is.
///
/// One that is goes as far as its object is seen to, which the engine knows.
/// Its meshes are still loading when the object arrives: until it is made,
/// bodies wait for it (`Sim::awaited`).
pub fn collider_reach(collider: &dyn Any) -> Option<f32> {
    let collider = collider.downcast_ref::<ColliderComponent>()?;
    if collider.is_trigger {
        return None;
    }
    if collider.uses_own_geometry() && collider.is_in_place() {
        return Some(f32::INFINITY);
    }
    extent(collider)
}

/// None for the shapes that are made from meshes.
fn extent(collider: &ColliderComponent) -> Option<f32> {
    let around_centre = match collider.shape() {
        ColliderShapeData::Box { half_extents } => Vec3::from(half_extents).length(),
        ColliderShapeData::Sphere { radius } => radius,
        ColliderShapeData::Capsule { radius, height, .. } => radius + height * 0.5,
        ColliderShapeData::Cylinder { radius, height, .. }
        | ColliderShapeData::Cone { radius, height, .. } => radius.hypot(height * 0.5),
        ColliderShapeData::ConvexHull { .. } | ColliderShapeData::TriangleMesh { .. } => {
            return None
        }
    };
    Some(Vec3::from(collider.center).length() + around_centre)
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
            radius: f64::from(character.height.max(character.radius * 2.0)),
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
                position: DVec3::from(body.at.position).to_array(),
                velocity: body.velocity.as_dvec3().to_array(),
                radius: f64::from(furthest * body.cell),
            });
        }
    }
}

/// How far the colliders of `object` go from it, in metres.
fn size(world: &World, object: Entity) -> f64 {
    let mut size: f64 = 0.0;
    for instance in attachments::instances(world, object) {
        let Some(collider) = world.get::<ColliderComponent>(instance) else {
            continue;
        };
        size = size.max(match extent(collider) {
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

    fn reach(edit: impl FnOnce(&mut ColliderComponent)) -> Option<f32> {
        let mut collider = ColliderComponent::default();
        edit(&mut collider);
        collider_reach(&collider)
    }

    #[test]
    fn a_collider_reaches_as_far_as_its_shape() {
        let near = |reach: Option<f32>, wanted: f32| {
            let reach = reach.expect("it streams");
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

    /// How far that is, the engine knows.
    #[test]
    fn a_collider_of_what_its_object_shows_goes_as_far() {
        for shape in [ColliderShape::TriangleMesh, ColliderShape::ConvexHull] {
            assert_eq!(reach(|c| c.shape = shape), Some(f32::INFINITY));
        }
    }

    #[test]
    fn what_could_be_missed_stays_in_the_world() {
        assert_eq!(reach(|c| c.is_trigger = true), None);
        for shape in [ColliderShape::TriangleMesh, ColliderShape::ConvexHull] {
            let elsewhere: [fn(&mut ColliderComponent); 4] = [
                |c| c.is_trigger = true,
                |c| c.center = [0.0, 1.0, 0.0],
                |c| c.rotation = [0.0, 90.0, 0.0],
                |c| c.mesh = "another.mesh".into(),
            ];
            for edit in elsewhere {
                let reach = reach(|c| {
                    c.shape = shape;
                    edit(c);
                });
                assert_eq!(reach, None, "{shape:?}");
            }
        }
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
