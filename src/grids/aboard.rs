//! What is in a physics grid, for whoever sends a ship elsewhere with all that
//! is in it ([`pulsar_scene_model::aboard`]).
//!
//! It is read from the scene and not from the simulation, which is on its way
//! while others ask. Like the simulation it goes by the place of what moves:
//! the dynamic bodies and the characters, in the smallest volume that holds
//! them.

use std::collections::BTreeMap;
use std::sync::Arc;

use glam::DVec3;
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::aboard::{Aboard, Rooms};
use pulsar_world_registry::pulsar_scene_model::attachments::{self, ComponentOwner};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;

use super::volume::Volume;
use crate::components::{
    BodyType, CharacterControllerComponent, PhysicsGridComponent, RigidBodyComponent,
};
use crate::math::At;
use crate::space::GridPlace;

/// The volume of one object with a grid.
struct Room {
    place: GridPlace,
    size: f64,
}

/// The grids of a scene, the smallest first.
struct Grids(Vec<Room>);

/// The rooms that the grids of `world` make.
pub(crate) fn rooms(world: &World) -> Option<Box<dyn Rooms>> {
    let mut grids: BTreeMap<u64, (Entity, Vec<&PhysicsGridComponent>)> = BTreeMap::new();
    for (_, (grid, link)) in world.query::<(&PhysicsGridComponent, &ComponentOwner)>() {
        if grid.enabled && link.is_enabled() {
            let object = link.entity();
            let (_, all) = grids.entry(object.bits()).or_insert((object, Vec::new()));
            all.push(grid);
        }
    }
    let rooms = grids.into_values().filter_map(|(object, grids)| {
        let at = At::of(&world_transform_of(world, object)?).into();
        let volume = Volume::of(grids);
        let size = volume.size();
        let volume = Arc::new(volume);
        Some(Room {
            place: GridPlace { object, at, volume },
            size,
        })
    });
    let mut rooms: Vec<Room> = rooms.collect();
    rooms.sort_by(|a, b| a.size.total_cmp(&b.size));
    (!rooms.is_empty()).then(|| Box::new(Grids(rooms)) as Box<dyn Rooms>)
}

/// Whether a grid takes `object` along: it falls or walks.
fn moves(world: &World, object: Entity) -> bool {
    attachments::instances(world, object).iter().any(|it| {
        let body = world.get::<RigidBodyComponent>(*it);
        body.is_some_and(|body| body.enabled && body.body_type == BodyType::Dynamic)
            || world.get::<CharacterControllerComponent>(*it).is_some()
    })
}

impl Rooms for Grids {
    fn around(&self, world: &World, object: Entity) -> Option<Aboard> {
        if !moves(world, object) {
            return None;
        }
        let at = DVec3::from(world_transform_of(world, object)?.position);
        // A grid's object goes into no grid that is not larger than its own.
        let own = self.0.iter().find(|room| room.place.object == object);
        let own = own.map_or(f64::NEG_INFINITY, |room| room.size);
        let holds = |leaving: bool| {
            let mut rooms = self.0.iter().filter(|room| room.size > own);
            rooms
                .find(|room| room.place.object != object && room.place.holds(at, leaving))
                .map(|room| Aboard {
                    of: room.place.object,
                    leaving,
                })
        };
        holds(false).or_else(|| holds(true))
    }

    fn all_aboard(&self, world: &World, out: &mut Vec<Entity>) {
        let bodies = world.query::<(&RigidBodyComponent, &ComponentOwner)>();
        let bodies = bodies.map(|(_, (_, link))| link.entity());
        let walkers = world.query::<(&CharacterControllerComponent, &ComponentOwner)>();
        let walkers = walkers.map(|(_, (_, link))| link.entity());
        out.extend(
            bodies
                .chain(walkers)
                .filter(|object| self.around(world, *object).is_some()),
        );
    }
}

#[cfg(test)]
mod tests {
    use pulsar_scenedb::Component;
    use pulsar_world_registry::pulsar_scene_model::attachments::NewInstance;
    use pulsar_world_registry::pulsar_scene_model::{Transform, TransformValue};

    use super::*;

    fn object(world: &mut World, x: f64) -> Entity {
        let object = world.spawn();
        let at = TransformValue {
            position: [x, 0.0, 0.0],
            ..TransformValue::default()
        };
        world.insert(object, Transform::new(at));
        object
    }

    fn attach<T: Component>(world: &mut World, object: Entity, value: T) {
        let part = attachments::spawn_instance(world, object, NewInstance::new("test"));
        world.insert(part.expect("a component"), value);
    }

    fn grid(world: &mut World, object: Entity, half: f32) {
        let grid = PhysicsGridComponent {
            half_extents: [half; 3],
            margin: 1.0,
            ..Default::default()
        };
        attach(world, object, grid);
    }

    fn body(world: &mut World, x: f64) -> Entity {
        let object = object(world, x);
        attach(world, object, RigidBodyComponent::default());
        object
    }

    fn within(world: &World, object: Entity) -> Option<(Entity, bool)> {
        let aboard = rooms(world)?.around(world, object)?;
        Some((aboard.of, aboard.leaving))
    }

    #[test]
    fn what_moves_is_in_the_smallest_grid_around_it() {
        let mut world = World::new();
        let falls = body(&mut world, 3.0);
        assert!(rooms(&world).is_none(), "there is no grid");

        let ship = body(&mut world, 0.0);
        grid(&mut world, ship, 10.0);
        let rover = body(&mut world, 3.0);
        grid(&mut world, rover, 1.0);
        let walks = object(&mut world, -5.0);
        attach(&mut world, walks, CharacterControllerComponent::default());
        let leaves = body(&mut world, 10.5);
        let outside = body(&mut world, 11.5);
        let still = object(&mut world, 1.0);
        let fixed = object(&mut world, 1.0);
        let post = RigidBodyComponent {
            body_type: BodyType::Static,
            ..Default::default()
        };
        attach(&mut world, fixed, post);

        assert_eq!(within(&world, falls), Some((rover, false)));
        assert_eq!(within(&world, rover), Some((ship, false)));
        assert_eq!(within(&world, walks), Some((ship, false)));
        assert_eq!(within(&world, leaves), Some((ship, true)));
        for stays in [ship, outside, still, fixed] {
            assert_eq!(within(&world, stays), None);
        }
        let mut all = Vec::new();
        rooms(&world)
            .expect("two grids")
            .all_aboard(&world, &mut all);
        let sorted = |mut all: Vec<Entity>| {
            all.sort_by_key(|it| it.bits());
            all
        };
        assert_eq!(sorted(all), sorted(vec![falls, rover, walks, leaves]));
    }

    #[test]
    fn two_grids_of_one_size_are_not_in_each_other() {
        let mut world = World::new();
        let ships = [0.0, 1.0].map(|x| body(&mut world, x));
        for ship in ships {
            grid(&mut world, ship, 5.0);
        }
        assert_eq!(ships.map(|ship| within(&world, ship)), [None, None]);
    }

    #[test]
    fn a_grid_that_is_off_has_nothing_in_it() {
        let mut world = World::new();
        let ship = body(&mut world, 0.0);
        let off = PhysicsGridComponent {
            enabled: false,
            ..Default::default()
        };
        attach(&mut world, ship, off);
        body(&mut world, 1.0);
        assert!(rooms(&world).is_none());
    }
}
