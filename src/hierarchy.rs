//! What each collider's object is under, read on the game thread.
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

use std::collections::{HashMap, HashSet};

use glam::{DMat4, DQuat, DVec3};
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

/// The colliders by what is above them.
#[derive(Default)]
pub struct Hierarchy {
    /// What is above each collider's object.
    chains: HashMap<Entity, Vec<Entity>>,
    /// The colliders under each object, and whose they are.
    under: HashMap<Entity, StableMap<Entity, Entity>>,
    /// The scale in the world of what moved, when what is under it was read.
    scales: HashMap<Entity, [f32; 3]>,
    /// The objects that something moves and that have colliders under them.
    carriers: StableSet<Entity>,
}

fn above(world: &World, object: Entity) -> impl Iterator<Item = Entity> + '_ {
    std::iter::successors(world.parent_of(object), |&at| world.parent_of(at)).take(MAX_DEPTH)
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
    has_body(world, object)
        || on(world, object).any(|instance| {
            let grid = world.get::<PhysicsGridComponent>(instance);
            grid.is_some_and(|grid| grid.enabled)
        })
}

/// The components on `object` that are not switched off there.
fn on(world: &World, object: Entity) -> impl Iterator<Item = Entity> + '_ {
    attachments::instances(world, object)
        .into_iter()
        .filter(|&instance| attachments::is_enabled(world, instance))
}

/// Whether `object` itself has a body.
pub fn has_body(world: &World, object: Entity) -> bool {
    on(world, object).any(|instance| {
        let walks = world.get::<CharacterControllerComponent>(instance);
        world
            .get::<RigidBodyComponent>(instance)
            .is_some_and(|body| body.enabled)
            || walks.is_some()
    })
}

impl Hierarchy {
    /// What moved in the hierarchy since the last frame.
    pub fn follow(&mut self, world: &World, touched: &Touched) -> Moves {
        let mut moves = Moves::default();
        if touched.rescan {
            // Everything is read again. What moves has its carrier still.
            self.chains.clear();
            self.under.clear();
            self.scales.clear();
        }
        for &object in touched.reparented {
            moves.reread.insert(object);
            self.reread(object, &mut moves);
        }
        for &object in touched.moved {
            if !self.under.contains_key(&object) {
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
                self.carriers.insert(object);
            }
        }
        self.follow_carriers(world, touched, &mut moves);
        moves
    }

    fn follow_carriers(&mut self, world: &World, touched: &Touched, moves: &mut Moves) {
        // Nothing moves in most levels.
        let known = std::mem::take(&mut self.carriers);
        for object in known {
            let gone = !self.under.contains_key(&object) && !touched.rescan;
            // One that got a body, or was put on one, goes with that.
            let held = holds(world, object) || above(world, object).any(|at| holds(world, at));
            let now = (!gone && !held).then(|| stands(world, object)).flatten();
            let Some((now, _)) = now else {
                moves.dropped.push(object);
                self.reread(object, moves);
                continue;
            };
            let moved = touched.moved.contains(&object)
                || !touched.reparented.is_empty()
                || above(world, object).any(|above| touched.moved.contains(&above));
            if moved || touched.rescan {
                moves.carriers.push((object, now));
            }
            self.carriers.insert(object);
        }
    }

    fn reread(&self, object: Entity, moves: &mut Moves) {
        if let Some(under) = self.under.get(&object) {
            moves.reread.extend(under.values());
        }
    }

    /// `collider`, on `owner`, was read and is under these.
    pub fn note(&mut self, collider: Entity, owner: Entity, above: &[Above]) {
        self.forget(collider);
        if above.is_empty() {
            return;
        }
        for one in above {
            let under = self.under.entry(one.object).or_default();
            under.insert(collider, owner);
        }
        let chain = above.iter().map(|one| one.object).collect();
        self.chains.insert(collider, chain);
    }

    pub fn forget(&mut self, collider: Entity) {
        for object in self.chains.remove(&collider).into_iter().flatten() {
            let Some(under) = self.under.get_mut(&object) else {
                continue;
            };
            under.remove(&collider);
            if under.is_empty() {
                self.under.remove(&object);
                self.scales.remove(&object);
            }
        }
    }
}
