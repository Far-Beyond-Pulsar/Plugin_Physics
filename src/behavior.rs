//! How a physics component plugs into the simulation.
//!
//! Each component's file declares its own [`PhysicsBehavior`] (with
//! `inventory::submit!`) next to the component: how a changed row becomes
//! Rapier state, what the step does for it each tick, and what it writes
//! back to SceneDB. The driver in `crate::runtime` knows no component by
//! name; it only calls the registered behaviors in `order`.
//!
//! # Updates come from SceneDB's change journals
//!
//! SceneDB's sanctioned way for a system that derives state from a
//! component (a physics proxy, a spatial index) to follow it is a journal
//! cursor per component type; the engine's own voxel and script watchers
//! read the same journals. The driver keeps one per behavior plus one on
//! `ComponentOwner` and one on `Transform`, and each frame hands a behavior
//! a [`Touched`]: the instances inserted, mutated or removed since last
//! frame, the ones whose owner link changed, and the objects someone else
//! moved. Reading an empty journal is an atomic load, so a frame in which
//! nothing changed costs nothing; [`read_rows`] turns a `Touched` into a
//! [`Rows`] message of just the affected rows. The first read and any
//! journal overflow ask for a full `replace`.
//!
//! # Two sides
//!
//! * `read` runs on the game thread with the `World` and produces a typed
//!   message ([`Part`]) the simulation thread owns afterwards.
//! * `apply`, `settle`, `before_step` and `after_steps` run on the
//!   simulation thread with the [`Sim`]; they never see the `World`. What
//!   they want written back they push to [`Output`] as one batch per run,
//!   and `write_back` applies it on the game thread.

use std::any::Any;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::{Mutex, PoisonError};

use pulsar_events::contacts::ContactChange;
use pulsar_scenedb::{component_id, Component, ComponentId, Entity, World};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;
use pulsar_world_registry::pulsar_scene_model::{
    attachments, ComponentOwner, Name, SceneWorldExt, Transform, TransformValue,
};

use crate::apart::{Apart, Places};
use crate::ground::Ride;
use crate::hierarchy::placed_finitely;
use crate::math::StableMap;
use crate::physics_events::EventSpec;
use crate::sim::Sim;

/// A message passed between the two sides of a behavior.
pub type Part = Box<dyn Any + Send>;

/// What the behaviors produced during a run.
#[derive(Default)]
pub struct Output {
    /// At most one batch per behavior, for its `write_back`.
    pub batches: Vec<(&'static str, Part)>,
    pub events: Vec<PhysEvent>,
    /// What started and stopped touching, for the engine's contact events.
    pub contacts: Vec<ContactChange>,
    /// What went through a passage, for who is told of that.
    pub crossings: Vec<pulsar_solids::Crossing>,
}

/// One physics event: `owner` is the object whose component raised it,
/// `component` that component's entity, `other` the other party if any.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PhysEvent {
    pub spec: EventSpec,
    pub owner: Entity,
    pub component: Entity,
    pub other: Option<Entity>,
}

/// Registered next to a component with `inventory::submit!`.
pub struct PhysicsBehavior {
    pub name: &'static str,
    /// Lower runs first: bodies before the colliders that attach to them,
    /// colliders before the joints that connect bodies.
    pub order: i32,
    pub component: fn() -> ComponentId,
    /// Game thread: turn what changed into a message, or `None`.
    pub read: fn(&mut World, &Touched) -> Option<Part>,
    /// Simulation thread: apply a message made by `read`.
    pub apply: fn(&mut Sim, Part),
    /// Simulation thread, once after all messages were applied. `sim.dirty`
    /// names the objects whose body appeared or disappeared this run.
    pub settle: Option<fn(&mut Sim)>,
    /// Simulation thread, before every fixed step.
    pub before_step: Option<fn(&mut Sim, &mut Output)>,
    /// Simulation thread, after the steps of a run; the seconds simulated.
    pub after_steps: Option<fn(&mut Sim, f32, &mut Output)>,
    /// Simulation thread, at the end of every run that may step, after
    /// [`Self::after_steps`], whether or not a step was taken. The number is
    /// how far the time not yet stepped reaches into the next step, 0 to 1.
    pub every_run: Option<fn(&mut Sim, f32, &mut Output)>,
    /// Game thread: apply a batch this behavior pushed to [`Output`].
    pub write_back: Option<fn(&mut World, Part, &mut WriteCtx)>,
}

inventory::collect!(PhysicsBehavior);

/// The registered behaviors, in `order`.
pub fn behaviors() -> &'static [&'static PhysicsBehavior] {
    static ALL: std::sync::LazyLock<Vec<&'static PhysicsBehavior>> =
        std::sync::LazyLock::new(|| {
            let mut all: Vec<_> = inventory::iter::<PhysicsBehavior>.into_iter().collect();
            all.sort_by_key(|b| (b.order, b.name));
            all
        });
    &ALL
}

/// Something on ground that moves.
pub struct Riding {
    pub ride: Ride,
    /// The ground turns it: its rotation is the simulation's.
    pub turns: bool,
}

/// What a `write_back` may touch: results for an object that someone else
/// moved since the run began are stale and must be skipped.
pub struct WriteCtx<'a> {
    pub(crate) stale: &'a dyn Fn(Entity) -> bool,
    pub(crate) written: &'a mut HashMap<Entity, TransformValue>,
    /// What is on ground that moves, and where on it.
    pub(crate) rides: &'a mut StableMap<Entity, Riding>,
    /// What does not go with the objects it is under.
    pub(crate) apart: &'a mut Places,
    /// Component writes made this frame by behavior and instance (see
    /// [`WriteCtx::wrote_component`]).
    pub(crate) component_writes: &'a mut Vec<(&'static str, Entity)>,
}

impl WriteCtx<'_> {
    /// Edit `owner`'s `Transform` unless the result is stale. Returns
    /// whether it was written. The new value is remembered so it is not
    /// mistaken for someone else's move.
    pub fn write_transform(
        &mut self,
        world: &mut World,
        owner: Entity,
        edit: impl FnOnce(&mut TransformValue),
    ) -> bool {
        if (self.stale)(owner) {
            return false;
        }
        let Some(mut transform) = world.get_mut::<Transform>(owner) else {
            return false;
        };
        let value = transform.get_mut();
        edit(value);
        self.written.insert(owner, *value);
        self.apart.remove(owner);
        true
    }

    /// Say where `owner` is in the world, unless the result is stale. Its
    /// object is under another, which may move without it, so its `Transform`
    /// is written once what is above it has been ([`crate::apart`]). Returns whether it was taken.
    pub fn place_apart(&mut self, owner: Entity, place: Apart) -> bool {
        if (self.stale)(owner) {
            return false;
        }
        self.apart.insert(owner, place);
        true
    }

    /// Put `owner`, which `component` moves and nothing turns, at `position` in
    /// the world, unless the result is stale. Returns whether it was taken.
    pub fn place_unturned(
        &mut self,
        world: &mut World,
        owner: Entity,
        component: Entity,
        position: [f64; 3],
    ) -> bool {
        if world.parent_of(owner).is_none() {
            return self.write_transform(world, owner, |t| t.position = position);
        }
        let known = self.apart.rotation(owner);
        let turn = || Some(world_transform_of(world, owner)?.rotation);
        let Some(rotation) = known.or_else(turn) else {
            return false;
        };
        let place = Apart {
            component,
            position,
            rotation,
        };
        self.place_apart(owner, place)
    }

    /// `owner`, whose `Transform` was just written, is on ground that moves,
    /// or on none. It goes with it in every frame until the next result,
    /// turned by it when `turns`.
    pub fn ride(&mut self, owner: Entity, ride: Option<Ride>, turns: bool) {
        match ride {
            Some(ride) => drop(self.rides.insert(owner, Riding { ride, turns })),
            None => drop(self.rides.remove(&owner)),
        }
    }

    /// Record that this frame's write-back changed `behavior`'s component
    /// `instance` (one call per `get_mut` guard that was written through).
    /// SceneDB journals that write like anyone's; the driver uses the count to
    /// recognise the entries physics made itself and not send the component
    /// back to the simulation it came from (`crate::runtime::read_parts`).
    pub fn wrote_component(&mut self, behavior: &'static str, instance: Entity) {
        self.component_writes.push((behavior, instance));
    }
}

/// What changed in SceneDB since the previous frame, for one behavior.
pub struct Touched<'a> {
    /// First read, or a journal overflowed: everything must be re-sent.
    pub rescan: bool,
    /// Instances of the behavior's component inserted or mutated.
    pub changed: Vec<Entity>,
    /// Instances removed (or despawned).
    pub removed: Vec<Entity>,
    /// Entities whose `ComponentOwner` changed (enabled, disabled, moved).
    pub relinked: &'a [Entity],
    /// Objects given another parent.
    pub reparented: &'a [Entity],
    /// Objects whose `Transform` something other than physics changed.
    pub moved: &'a HashSet<Entity>,
    /// Every object whose `Transform` or parent anything changed since the
    /// last frame, physics too: what is under it is elsewhere. Some may be in
    /// it twice.
    pub carried: &'a [Entity],
}

impl Touched<'_> {
    pub fn is_empty(&self) -> bool {
        !self.rescan
            && self.changed.is_empty()
            && self.removed.is_empty()
            && self.relinked.is_empty()
            && self.reparented.is_empty()
            && self.moved.is_empty()
    }
}

/// A component row with the object it belongs to and that object's
/// `Transform` when it was read.
#[derive(Clone)]
pub struct Row<C> {
    pub instance: Entity,
    pub owner: Entity,
    pub transform: TransformValue,
    /// Something other than physics changed the object's `Transform` (or
    /// this is the first read): put the simulated body there. Otherwise
    /// `transform` may be a frame behind the simulation and must not be used
    /// to move anything that already exists.
    pub moved: bool,
    pub cfg: C,
}

/// The affected rows of one component type.
pub struct Rows<C> {
    /// The upserts are the whole truth: forget instances not listed.
    pub replace: bool,
    pub upsert: Vec<Row<C>>,
    pub remove: Vec<Entity>,
}

impl<C> Rows<C> {
    /// Leave out the rows whose object, or something above it, has a
    /// `Transform` that cannot be used ([`placed_finitely`]). What the
    /// simulation already has of them stays as it was; what it does not have yet
    /// waits until the object is moved to a place.
    pub fn reject_unplaceable(&mut self, world: &World) {
        self.upsert.retain(|row| {
            let placed = placed_finitely(world, row.owner);
            if !placed {
                say_rejected(
                    world,
                    row.owner,
                    "its Transform, or one above it, is not finite, or one above it has a scale of zero",
                );
            }
            placed
        });
    }
}

/// What [`say_rejected`] has said of a world.
#[derive(Default)]
pub struct Rejected(Mutex<BTreeSet<String>>);

impl Rejected {
    #[cfg(test)]
    pub fn said(&self) -> Vec<String> {
        let said = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        said.iter().cloned().collect()
    }
}

/// Log that physics does not take something of `object`, once for each object
/// and `why`.
pub fn say_rejected(world: &World, object: Entity, why: &str) {
    let name = world.get::<Name>(object).map(|name| name.0.clone());
    let message = format!(
        "physics: object `{}` (entity {}): {why}; it is ignored until corrected",
        name.as_deref().unwrap_or("unnamed"),
        object.bits(),
    );
    let said = world.extension::<Rejected>();
    let mut said = said.0.lock().unwrap_or_else(PoisonError::into_inner);
    if !said.contains(&message) {
        tracing::warn!("{message}");
        said.insert(message);
    }
}

fn row_of<T>(
    world: &World,
    touched: &Touched,
    instance: Entity,
    read: &impl Fn(&World, Entity) -> Option<T>,
) -> Option<Row<T>> {
    let link = world.get::<ComponentOwner>(instance)?;
    let owner = link.entity();
    if !link.is_enabled() {
        return None;
    }
    let cfg = read(world, instance)?;
    Some(Row {
        instance,
        owner,
        transform: world
            .get::<Transform>(owner)
            .map(|t| t.load())
            .unwrap_or_default(),
        moved: touched.rescan || touched.moved.contains(&owner),
        cfg,
    })
}

/// The rows of component `C` that `touched` affects. `keep` filters out
/// instances that should not be simulated (a disabled component).
///
/// Cost follows the changes: journal entries, plus the instances of each
/// moved object. Only a rescan walks every row.
pub fn read_rows<C: Component + Clone>(
    world: &mut World,
    touched: &Touched,
    keep: impl Fn(&C) -> bool,
) -> Option<Rows<C>> {
    read_rows_with(world, touched, component_id::<C>(), |world, instance| {
        world.get::<C>(instance).filter(|cfg| keep(cfg)).cloned()
    })
}

/// [`read_rows`] of the component with id `id`, each row's data read by
/// `read` (`None`: filtered out): a component another plugin owns, read
/// through its api.
pub fn read_rows_with<T>(
    world: &mut World,
    touched: &Touched,
    id: pulsar_scenedb::ComponentId,
    read: impl Fn(&World, Entity) -> Option<T>,
) -> Option<Rows<T>> {
    if touched.is_empty() {
        return None;
    }
    let mut candidates = touched.changed.clone();
    candidates.extend(
        touched
            .relinked
            .iter()
            .copied()
            .filter(|e| world.has_component(*e, id)),
    );
    for &owner in touched.moved {
        candidates.extend(
            attachments::instances(world, owner)
                .into_iter()
                .filter(|e| world.has_component(*e, id)),
        );
    }
    if touched.rescan {
        candidates.extend(
            world
                .query::<&ComponentOwner>()
                .map(|(instance, _)| instance)
                .filter(|instance| world.has_component(*instance, id)),
        );
    }

    // Once each, and in the same order in every run: what goes is taken out of
    // the simulation in it.
    candidates.sort_unstable_by_key(|instance| instance.bits());
    candidates.dedup();

    let mut upsert = Vec::with_capacity(candidates.len());
    let mut remove = touched.removed.clone();
    for instance in candidates {
        match row_of(world, touched, instance, &read) {
            Some(row) => upsert.push(row),
            // Disabled, filtered out or gone: the sim must forget it.
            None if !touched.rescan => remove.push(instance),
            None => {}
        }
    }
    Some(Rows {
        replace: touched.rescan,
        upsert,
        remove,
    })
}
