//! A physics grid: a volume on an object (a ship, a train, a lift) in which
//! things are simulated as if the object stood still. See [`crate::grids`].

use engine_class_derive::{engine_class, world_component};
use glam::DVec3;
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::attachments::ComponentOwner;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::{
    world_transform_of, MAX_DEPTH,
};
use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, TransformValue};
use rapier3d::prelude::Pose;
use serde::{Deserialize, Serialize};

use crate::behavior::{read_rows_with, Part, PhysicsBehavior, Rows, Touched};
use crate::declare_events;
use crate::grids;
use crate::math::At;
use crate::sim::Sim;

/// The class name scripts and level files use.
pub const PHYSICS_GRID_CLASS_NAME: &str = "PhysicsGridComponent";

/// Which way things fall in a grid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum GridGravity {
    /// `gravity_vector`, in the object's axes: a ship with gravity of its own.
    #[default]
    Own,
    /// What pulls where the object is, turned into its axes: a train, a lift.
    Outer,
    /// Nothing falls.
    Weightless,
}

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
#[category("Volume", category_color = "#FF6B6B")]
#[category("Gravity", category_color = "#4ECDC4")]
#[serde(default)]
pub struct PhysicsGridComponent {
    /// Off: what is inside is simulated in the world like anything else.
    #[property(category = "Volume")]
    pub enabled: bool,
    /// The middle of the box that is inside, in the object's axes, metres.
    #[property(step = 0.1, category = "Volume")]
    pub center: [f32; 3],
    /// Half the size of that box, metres.
    #[property(min = 0.0, max = 100000.0, step = 0.1, category = "Volume")]
    pub half_extents: [f32; 3],
    /// How far outside the box something must be before it leaves, metres. It
    /// enters at the box itself, so nothing flickers in a doorway.
    #[property(min = 0.0, max = 100.0, step = 0.05, category = "Volume")]
    pub margin: f32,
    #[property(category = "Gravity")]
    pub gravity: GridGravity,
    /// m/s² in the object's axes, with `gravity` set to `Own`.
    #[property(step = 0.1, category = "Gravity")]
    pub gravity_vector: [f32; 3],
}

impl Default for PhysicsGridComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            center: [0.0; 3],
            half_extents: [5.0, 3.0, 10.0],
            margin: 0.25,
            gravity: GridGravity::Own,
            gravity_vector: [0.0, -9.81, 0.0],
        }
    }
}

#[world_component]
impl PhysicsGridComponent {}

declare_events! {
    /// Something came into the grid (`other`).
    pub const GRID_ENTERED = (PHYSICS_GRID_CLASS_NAME, "entered");
    /// Something left the grid (`other`).
    pub const GRID_LEFT = (PHYSICS_GRID_CLASS_NAME, "left");
}

/// The object of the grid whose box holds `point` (world), other than
/// `except`. The box itself: the simulation lets what is inside go a margin
/// further.
pub(crate) fn grid_at(world: &World, point: DVec3, except: Option<Entity>) -> Option<Entity> {
    let mut grids: Vec<(Entity, Entity, &PhysicsGridComponent)> = world
        .query::<(&PhysicsGridComponent, &ComponentOwner)>()
        .filter(|(_, (grid, link))| grid.enabled && link.is_enabled())
        .map(|(instance, (grid, link))| (instance, link.entity(), grid))
        .collect();
    // As the simulation chooses where boxes meet.
    grids.sort_unstable_by_key(|(instance, ..)| instance.bits());
    grids.into_iter().find_map(|(_, object, cfg)| {
        let at = At::of(&world_transform_of(world, object)?);
        let holds = Some(object) != except && grids::place_of(object, cfg, at).holds(point, 0.0);
        holds.then_some(object)
    })
}

/// The object of the grid `object` is in: the one it is under, or else the one
/// whose box holds it.
pub(crate) fn grid_of(world: &World, object: Entity) -> Option<Entity> {
    let is_grid = |object: Entity| {
        world
            .query::<(&PhysicsGridComponent, &ComponentOwner)>()
            .any(|(_, (grid, link))| grid.enabled && link.is_enabled() && link.entity() == object)
    };
    let mut at = object;
    for _ in 0..MAX_DEPTH {
        let Some(parent) = world.parent_of(at) else {
            break;
        };
        if is_grid(parent) {
            return Some(parent);
        }
        at = parent;
    }
    let position = DVec3::from(world_transform_of(world, object)?.position);
    grid_at(world, position, Some(object))
}

/// Where `object` is and how it is turned.
pub(crate) fn frame_of_object(world: &World, object: Entity) -> Option<At> {
    Some(At::of(&world_transform_of(world, object)?))
}

/// What the simulation is told about one grid.
struct Input {
    cfg: PhysicsGridComponent,
    /// What every machine calls the grid ([`grids::frame_id`]).
    frame: u64,
    /// The object's pose in the world.
    at: TransformValue,
}

struct News {
    rows: Option<Rows<Input>>,
    /// Every object under a grid's object, when that may have changed: the
    /// object, the grid's object and the pose in its axes.
    interior: Option<Vec<(Entity, Entity, Pose)>>,
    /// Those of them that alone were moved, when nothing else changed.
    updated: Vec<(Entity, Entity, Pose)>,
    /// Objects that were moved and are under no grid's object.
    detached: Vec<Entity>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    // A level without a grid does no more than this.
    let any = world.query::<&PhysicsGridComponent>().next().is_some();
    if !any && !touched.rescan && touched.removed.is_empty() {
        return None;
    }
    let rows = read_rows_with(
        world,
        touched,
        component_id::<PhysicsGridComponent>(),
        |world, instance| {
            let cfg = world.get::<PhysicsGridComponent>(instance)?;
            if !cfg.enabled {
                return None;
            }
            let object = world.get::<ComponentOwner>(instance)?.entity();
            Some(Input {
                cfg: cfg.clone(),
                frame: grids::frame_id(world.stable_id_of(object).unwrap_or_default()),
                at: world_transform_of(world, object).unwrap_or_default(),
            })
        },
    );
    let ships: Vec<Entity> = world
        .query::<(&PhysicsGridComponent, &ComponentOwner)>()
        .filter(|(_, (grid, link))| grid.enabled && link.is_enabled())
        .map(|(_, (_, link))| link.entity())
        .collect();
    // The grid's object that `at` is under.
    let ship_of = |mut at: Entity| -> Option<Entity> {
        for _ in 0..MAX_DEPTH {
            let parent = world.parent_of(at)?;
            if ships.contains(&parent) {
                return Some(parent);
            }
            at = parent;
        }
        None
    };
    // Where `object` is in the axes of `ship`, which is at `at`.
    let seen = |at: &At, object: Entity| -> Option<Pose> {
        let child = world_transform_of(world, object)?;
        Some(at.sees(&At::of(&child)))
    };
    let everything = touched.rescan
        || !touched.changed.is_empty()
        || !touched.removed.is_empty()
        || !touched.relinked.is_empty()
        || !touched.reparented.is_empty();
    let (mut interior, mut updated, mut detached) = (None, Vec::new(), Vec::new());
    if everything {
        let mut all = Vec::new();
        for &ship in &ships {
            let Some(at) = world_transform_of(world, ship) else {
                continue;
            };
            let at = At::of(&at);
            for object in world.descendants_of(Some(ship)) {
                all.extend(seen(&at, object).map(|local| (object, ship, local)));
            }
        }
        interior = Some(all);
    } else {
        // A door that swings is all that is read again. The grid's object
        // moving leaves what is under it where it is in it.
        for &moved in touched.moved {
            let Some(ship) = ship_of(moved) else {
                detached.push(moved);
                continue;
            };
            let Some(at) = world_transform_of(world, ship) else {
                continue;
            };
            let at = At::of(&at);
            let below = world.descendants_of(Some(moved));
            for object in std::iter::once(moved).chain(below) {
                updated.extend(seen(&at, object).map(|local| (object, ship, local)));
            }
        }
    }
    if rows.is_none() && interior.is_none() && updated.is_empty() && detached.is_empty() {
        return None;
    }
    Some(Box::new(News {
        rows,
        interior,
        updated,
        detached,
    }))
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(news) = part.downcast::<News>() else {
        return;
    };
    let News {
        rows,
        interior,
        updated,
        detached,
    } = *news;
    if let Some(rows) = rows {
        if rows.replace {
            for instance in sim.grids.instances() {
                if rows.upsert.iter().all(|row| row.instance != instance) {
                    grids::remove(sim, instance);
                }
            }
        }
        for instance in rows.remove {
            grids::remove(sim, instance);
        }
        for row in rows.upsert {
            let at = At::of(&row.cfg.at);
            let Input { cfg, frame, .. } = row.cfg;
            grids::upsert(sim, row.instance, row.owner, cfg, at, frame);
        }
    }
    match interior {
        Some(interior) => grids::set_interior(sim, interior),
        None => {
            grids::update_interior(sim, updated);
            grids::detach(sim, &detached);
        }
    }
}

const NAME: &str = "physics_grid";

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        // After the bodies, before the colliders that are placed in a grid.
        order: 8,
        component: component_id::<PhysicsGridComponent>,
        read,
        apply,
        settle: None,
        before_step: None,
        after_steps: None,
        every_run: None,
        write_back: None,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
    use pulsar_world_registry::pulsar_scene_model::SpawnObject;

    use super::*;

    #[test]
    fn a_script_is_told_which_grid_something_is_in() {
        let mut world = World::new();
        let ship = world
            .spawn_object(SpawnObject::new("ship").with_id("ship".to_string()))
            .unwrap();
        let instance =
            attachments::spawn_instance(&mut world, ship, NewInstance::new("test")).unwrap();
        world.insert(instance, PhysicsGridComponent::default());
        let crew = world
            .spawn_object(SpawnObject::new("crew").with_id("crew".to_string()))
            .unwrap();
        assert_eq!(grid_of(&world, crew), Some(ship));
        assert_eq!(grid_at(&world, DVec3::new(4.0, 0.0, 9.0), None), Some(ship));
        assert_eq!(grid_at(&world, DVec3::new(6.0, 0.0, 0.0), None), None);
        // The grid's own object is not in it.
        assert_eq!(grid_of(&world, ship), None);
    }

    #[test]
    fn a_level_without_a_grid_is_told_nothing() {
        let mut world = World::new();
        let object = world.spawn();
        let moved = HashSet::from([object]);
        let touched = Touched {
            rescan: false,
            changed: Vec::new(),
            removed: Vec::new(),
            relinked: &[object],
            reparented: &[object],
            moved: &moved,
        };
        assert!(read(&mut world, &touched).is_none());
    }
}
