//! What the objects of colliders and bodies are under, read on the game thread.
//!
//! A collider goes where its object is in the world, so also where anything
//! above that object goes. What is above is told to the simulation once
//! ([`Above`]), and from then on only what moved is: a parent that moves costs
//! the same with one collider under it as with thousands.
//!
//! Who takes a collider along is decided in the simulation
//! ([`crate::carriers::holder`]): the nearest body above it, or else the nearest
//! object above it that something moves, which has a [carrier](crate::carriers).
//! Under a physics grid's object the grid says where things are
//! ([`crate::grids`]).
//!
//! A kinematic or static body goes where its object goes too, each by itself:
//! [`Under`] finds those below what moved. So does a force field. A dynamic body
//! and a character go their own way ([`crate::apart`]).

use std::collections::{HashMap, HashSet};

use glam::{DMat4, DQuat, DVec3};
use physics_api::body::BodyType;
use pulsar_scenedb::change_journal::{ChangeCursor, ChangeRead};
use pulsar_scenedb::component::component_id;
use pulsar_scenedb::{Entity, World};
use pulsar_solids::Placement;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::{local_matrix_of, MAX_DEPTH};
use pulsar_world_registry::pulsar_scene_model::{
    attachments, SceneWorldExt, Transform, TransformValue,
};

use crate::behavior::Touched;
use crate::components::{CharacterControllerComponent, PhysicsGridComponent, RigidBodyComponent};
use crate::math::{euler_degrees_from_quat, StableMap, StableSet};

/// Something above an object in the hierarchy.
#[derive(Clone, Copy, Debug)]
pub struct Above {
    pub object: Entity,
    /// Where the lower object is, in the axes of this one and in metres.
    pub seen: Placement,
}

/// What of the hierarchy the simulation is told in a frame.
#[derive(Default)]
pub struct Moves {
    /// Objects whose colliders are to be read again and put where they are.
    pub reread: HashSet<Entity>,
    /// Objects that something moves, and where they are now.
    pub carriers: Vec<(Entity, Placement)>,
    /// Those that carry nothing any more.
    pub dropped: Vec<Entity>,
}

/// Things on objects, by what those objects are under.
#[derive(Default)]
pub struct Under {
    /// What is above each thing's object, the nearest first.
    chains: HashMap<Entity, Vec<Entity>>,
    /// The things under each object, and whose they are.
    under: HashMap<Entity, StableMap<Entity, Entity>>,
}

impl Under {
    pub fn clear(&mut self) {
        self.chains.clear();
        self.under.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.chains.is_empty()
    }

    /// `thing`, on `owner`, is under these, the nearest first, and under
    /// nothing else. Returns what has nothing under it any more.
    pub fn note(&mut self, thing: Entity, owner: Entity, above: Vec<Entity>) -> Vec<Entity> {
        if self.chains.get(&thing) == Some(&above) {
            // One that was given to another object is that one's.
            for object in &above {
                if let Some(under) = self.under.get_mut(object) {
                    under.insert(thing, owner);
                }
            }
            return Vec::new();
        }
        let mut emptied = self.forget(thing);
        if above.is_empty() {
            return emptied;
        }
        for &object in &above {
            self.under.entry(object).or_default().insert(thing, owner);
        }
        emptied.retain(|object| !self.has(*object));
        self.chains.insert(thing, above);
        emptied
    }

    /// Returns what has nothing under it any more.
    pub fn forget(&mut self, thing: Entity) -> Vec<Entity> {
        let mut emptied = Vec::new();
        for object in self.chains.remove(&thing).into_iter().flatten() {
            let Some(under) = self.under.get_mut(&object) else {
                continue;
            };
            under.remove(&thing);
            if under.is_empty() {
                self.under.remove(&object);
                emptied.push(object);
            }
        }
        emptied
    }

    /// Whether anything is under `object`.
    pub fn has(&self, object: Entity) -> bool {
        self.under.contains_key(&object)
    }

    /// The objects of what is under `object`.
    pub fn of(&self, object: Entity) -> impl Iterator<Item = Entity> + '_ {
        let under = self.under.get(&object);
        under.into_iter().flat_map(|under| under.values().copied())
    }
}

/// What goes where its object goes, by the objects that take it there.
#[derive(Default)]
pub struct Followers {
    /// The kinematic and static bodies.
    pub bodies: Under,
    /// The force fields, which their own object takes along too.
    pub fields: Under,
}

impl Followers {
    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty() && self.fields.is_empty()
    }
}

/// The colliders by what is above them.
#[derive(Default)]
pub struct Hierarchy {
    under: Under,
    /// The scale in the world of what moved, when what is under it was read.
    scales: HashMap<Entity, [f32; 3]>,
    /// The objects that something moves and that have colliders under them, by
    /// themselves and by what is above them.
    carriers: Under,
    /// What has lost all that was under it, or may have: looked at next.
    due: StableSet<Entity>,
    /// Everything was read again, so what is under what is only known next.
    recheck: bool,
    holders: Holders,
    /// How many carriers were looked at, ever.
    #[cfg(test)]
    pub(crate) looked: usize,
}

/// The components that make [`holds`] true of their object, followed by their
/// changes, so that what nothing happened to is not asked again.
#[derive(Default)]
struct Holders {
    cursors: Option<[ChangeCursor; 3]>,
    /// The object of each instance that holds.
    of: HashMap<Entity, Entity>,
}

impl Holders {
    /// The objects that hold, or do not, other than at the last look. `None`:
    /// any may.
    fn changed(&mut self, world: &World, relinked: &[Entity], rescan: bool) -> Option<Vec<Entity>> {
        let mut all = rescan || self.cursors.is_none();
        let cursors = self.cursors.get_or_insert_with(|| {
            [
                world.open_change_cursor_id(component_id::<RigidBodyComponent>()),
                world.open_change_cursor_id(component_id::<CharacterControllerComponent>()),
                world.open_change_cursor_id(component_id::<PhysicsGridComponent>()),
            ]
        });
        let mut changes = Vec::new();
        for cursor in cursors {
            all |= matches!(
                world.read_changes(cursor, &mut changes),
                ChangeRead::Overflowed
            );
        }
        if all {
            let bodies = world.query::<&RigidBodyComponent>().map(|(at, _)| at);
            let walkers = world.query::<&CharacterControllerComponent>();
            let grids = world.query::<&PhysicsGridComponent>().map(|(at, _)| at);
            let instances = bodies.chain(walkers.map(|(at, _)| at)).chain(grids);
            self.of = instances
                .filter_map(|at| Some((at, holding(world, at)?)))
                .collect();
            return None;
        }
        let mut owners = Vec::new();
        let changed = changes.iter().map(|change| change.entity);
        for instance in changed.chain(relinked.iter().copied()) {
            let now = holding(world, instance);
            let before = match now {
                Some(owner) => self.of.insert(instance, owner),
                None => self.of.remove(&instance),
            };
            if now != before {
                owners.extend(now.into_iter().chain(before));
            }
        }
        Some(owners)
    }
}

/// The object `instance` makes hold what is under it.
fn holding(world: &World, instance: Entity) -> Option<Entity> {
    let owner = attachments::owner_of(world, instance)?;
    let holds = attachments::is_enabled(world, instance)
        && (world
            .get::<RigidBodyComponent>(instance)
            .is_some_and(|body| body.enabled)
            || world
                .get::<CharacterControllerComponent>(instance)
                .is_some()
            || world
                .get::<PhysicsGridComponent>(instance)
                .is_some_and(|grid| grid.enabled));
    holds.then_some(owner)
}

/// What `object` is under, the nearest first.
pub fn above(world: &World, object: Entity) -> impl Iterator<Item = Entity> + '_ {
    std::iter::successors(world.parent_of(object), |&at| world.parent_of(at)).take(MAX_DEPTH)
}

/// Whether the `Transform` of `object` and of all that is above it are finite
/// throughout, and nothing above it has a scale of zero (or too small to divide
/// by), which would leave no way back from the world to the object. One that is
/// not is not taken into the simulation.
pub fn placed_finitely(world: &World, object: Entity) -> bool {
    let finite = |at: Entity| {
        let held = world.get::<Transform>(at).map(|t| t.load());
        held.is_none_or(|at| {
            at.position.iter().all(|v| v.is_finite())
                && at.rotation.iter().chain(&at.scale).all(|v| v.is_finite())
        })
    };
    let divisible = |at: Entity| {
        let held = world.get::<Transform>(at).map(|t| t.load());
        held.is_none_or(|at| at.scale.iter().all(|v| v.is_normal()))
    };
    finite(object) && above(world, object).all(|at| finite(at) && divisible(at))
}

/// Where a matrix puts things, and how large. An axis that `like` mirrors is
/// mirrored in the scale and not turned.
fn parts(matrix: DMat4, like: [f32; 3]) -> (Placement, DVec3) {
    let signs = DVec3::from_array(like.map(|s| if s < 0.0 { -1.0 } else { 1.0 }));
    let (scale, rotation, position) =
        (matrix * DMat4::from_scale(signs)).to_scale_rotation_translation();
    let finite = rotation.is_finite();
    let rotation = if finite { rotation } else { DQuat::IDENTITY };
    (Placement { position, rotation }, scale * signs)
}

/// Where `object` is in the world and how large, and all that is above it, the
/// nearest first. `None` for one that is under nothing: its `Transform` says it.
pub fn place_of(world: &World, object: Entity) -> Option<(TransformValue, Vec<Above>)> {
    world.parent_of(object)?;
    let scale = |object| Some(world.get::<Transform>(object)?.load().scale);
    let mut chain = vec![(object, local_matrix_of(world, object)?)];
    for object in above(world, object) {
        // As the renderer has it: what is above one without a place does not count.
        let Some(local) = local_matrix_of(world, object) else {
            break;
        };
        chain.push((object, local));
    }
    let mut matrix = DMat4::IDENTITY;
    let mut places = Vec::with_capacity(chain.len());
    for &(object, local) in chain.iter().rev() {
        matrix *= local;
        places.push((object, parts(matrix, scale(object).unwrap_or([1.0; 3]))));
    }
    let (_, (own, scale)) = places.pop()?;
    let above = places.iter().rev().map(|&(object, (at, _))| Above {
        object,
        seen: at.sees(&own),
    });
    let place = TransformValue {
        position: own.position.to_array(),
        rotation: euler_degrees_from_quat(own.rotation.as_quat().to_array()),
        scale: scale.as_vec3().to_array(),
    };
    Some((place, above.collect()))
}

/// Where `object` is in the world, and how large.
fn stands(world: &World, object: Entity) -> Option<(Placement, [f32; 3])> {
    let own = world.get::<Transform>(object)?.load().scale;
    let mut matrix = local_matrix_of(world, object)?;
    for object in above(world, object) {
        let Some(local) = local_matrix_of(world, object) else {
            break;
        };
        matrix = local * matrix;
    }
    let (at, scale) = parts(matrix, own);
    Some((at, scale.as_vec3().to_array()))
}

/// Whether what is under `object` goes with a body or a physics grid of its.
fn holds(world: &World, object: Entity) -> bool {
    has_body(world, object) || has_grid(world, object)
}

fn has_grid(world: &World, object: Entity) -> bool {
    on(world, object).any(|instance| {
        let grid = world.get::<PhysicsGridComponent>(instance);
        grid.is_some_and(|grid| grid.enabled)
    })
}

/// Whether a physics grid says where `object` is, being on something above it.
pub fn in_grid(world: &World, object: Entity) -> bool {
    // Most levels have none.
    world.query::<&PhysicsGridComponent>().next().is_some()
        && above(world, object).any(|above| has_grid(world, above))
}

/// The components on `object` that are not switched off there.
fn on(world: &World, object: Entity) -> impl Iterator<Item = Entity> + '_ {
    attachments::instances(world, object)
        .into_iter()
        .filter(|&instance| attachments::is_enabled(world, instance))
}

/// Whether `object` itself has a body.
pub fn has_body(world: &World, object: Entity) -> bool {
    has_rigid_body(world, object) || walks(world, object)
}

/// Whether `object` has a rigid body component.
pub fn has_rigid_body(world: &World, object: Entity) -> bool {
    on(world, object).any(|instance| {
        let body = world.get::<RigidBodyComponent>(instance);
        body.is_some_and(|body| body.enabled)
    })
}

/// Whether moving ground takes `object` along: a body that nothing holds, or a
/// character.
pub fn goes_with_ground(world: &World, object: Entity) -> bool {
    let dynamic = on(world, object).any(|instance| {
        let body = world.get::<RigidBodyComponent>(instance);
        body.is_some_and(|body| body.enabled && body.body_type == BodyType::Dynamic)
    });
    dynamic || walks(world, object)
}

/// Whether `object` has a character controller.
pub fn walks(world: &World, object: Entity) -> bool {
    on(world, object).any(|instance| {
        let walker = world.get::<CharacterControllerComponent>(instance);
        walker.is_some()
    })
}

impl Hierarchy {
    /// What moved in the hierarchy since the last frame.
    pub fn follow(&mut self, world: &World, touched: &Touched) -> Moves {
        let mut moves = Moves::default();
        if touched.rescan {
            // Everything is read again. What moves has its carrier still.
            self.under.clear();
            self.scales.clear();
        }
        for &object in touched.reparented {
            moves.reread.insert(object);
            self.reread(object, &mut moves);
        }
        for &object in touched.moved {
            // What is under one that is nowhere stays where it was.
            if !self.under.has(object) || !placed_finitely(world, object) {
                continue;
            }
            let Some((_, scale)) = stands(world, object) else {
                continue;
            };
            // Its sizes are in the shapes, and in how far away they are.
            let resized = self.scales.insert(object, scale) != Some(scale);
            if resized {
                self.reread(object, &mut moves);
            }
            if holds(world, object) {
                continue;
            }
            if above(world, object).any(|above| holds(world, above)) {
                // It moves on that body, or in that grid.
                self.reread(object, &mut moves);
            } else {
                self.carry(world, object);
            }
        }
        self.follow_carriers(world, touched, &mut moves);
        moves
    }

    /// `object` is one that something moves.
    fn carry(&mut self, world: &World, object: Entity) {
        let chain = std::iter::once(object)
            .chain(above(world, object))
            .collect();
        self.carriers.note(object, object, chain);
    }

    /// Looks at the carriers that something happened to: it or what is above it
    /// moved or got or lost what holds, or nothing is under it any more. A
    /// change of parents, or reading everything again, looks at all of them.
    fn follow_carriers(&mut self, world: &World, touched: &Touched, moves: &mut Moves) {
        let due = std::mem::take(&mut self.due);
        let recheck = std::mem::replace(&mut self.recheck, touched.rescan);
        // Nothing moves in most levels, and none of this is followed there.
        if self.carriers.is_empty() {
            self.holders = Holders::default();
            return;
        }
        let held_anew = self
            .holders
            .changed(world, touched.relinked, touched.rescan);
        let relinked = !touched.reparented.is_empty();
        let all = touched.rescan || relinked || recheck || held_anew.is_none();
        let mut look: Vec<Entity> = if all {
            self.carriers.chains.keys().copied().collect()
        } else {
            let changed = touched.moved.iter().copied();
            let changed = changed.chain(held_anew.into_iter().flatten());
            let under = changed.flat_map(|object| self.carriers.of(object));
            let due = due.into_iter();
            under
                .chain(due.filter(|at| self.carriers.chains.contains_key(at)))
                .collect()
        };
        // The simulation takes them in this order, on every machine.
        look.sort_unstable_by_key(|object| object.bits());
        look.dedup();
        for object in look {
            #[cfg(test)]
            {
                self.looked += 1;
            }
            if relinked {
                self.carry(world, object);
            }
            let gone = !self.under.has(object) && !touched.rescan;
            // One that got a body, or was put on one, goes with that.
            let held = holds(world, object) || above(world, object).any(|at| holds(world, at));
            if !gone && !held && !placed_finitely(world, object) {
                continue;
            }
            let now = (!gone && !held).then(|| stands(world, object)).flatten();
            let Some((now, _)) = now else {
                moves.dropped.push(object);
                self.reread(object, moves);
                self.carriers.forget(object);
                continue;
            };
            let moved = touched.moved.contains(&object)
                || relinked
                || above(world, object).any(|above| touched.moved.contains(&above));
            if moved || touched.rescan {
                moves.carriers.push((object, now));
            }
        }
    }

    fn reread(&self, object: Entity, moves: &mut Moves) {
        moves.reread.extend(self.under.of(object));
    }

    /// `collider`, on `owner`, was read and is under these.
    pub fn note(&mut self, collider: Entity, owner: Entity, above: &[Above]) {
        let above = above.iter().map(|one| one.object).collect();
        let emptied = self.under.note(collider, owner, above);
        self.emptied(emptied);
    }

    pub fn forget(&mut self, collider: Entity) {
        let emptied = self.under.forget(collider);
        self.emptied(emptied);
    }

    fn emptied(&mut self, objects: Vec<Entity>) {
        for object in objects {
            self.scales.remove(&object);
            if self.carriers.chains.contains_key(&object) {
                self.due.insert(object);
            }
        }
    }
}
