//! Physics grids: what is in the volume of a grid's object is simulated as if
//! that object stood still.
//!
//! A grid has a group of the simulation to itself ([`crate::space`]), whose
//! place turns and moves with the object. Bodies and characters in it are
//! stepped in the object's axes, so nothing the object does (speed, turns,
//! jumps across the world) reaches them: poses, velocities and gravity in there
//! are the grid's. Whoever reads the simulation is told of the world, through
//! [`crate::space::Space`].
//!
//! Who is in which grid is looked at after the steps of a run, when the grid's
//! object and what is around it stand at the same time, and before them for
//! what was just put somewhere. Crossing converts pose,
//! velocity and spin in one go. The colliders under a grid's object in the
//! hierarchy are its interior, and the object's own colliders its hull, which
//! stays outside. A rigid body under the grid's object belongs to the grid
//! wherever its volume ends, and goes where the hierarchy has it
//! ([`seat_bodies`]): that is how a door or a lift works inside.

use std::collections::{HashMap, HashSet};

use glam::DVec3;
use pulsar_scenedb::Entity;
use rapier3d::prelude::*;

use crate::behavior::PhysEvent;
use crate::components::{
    character_crossed, rehome_colliders, GridGravity, PhysicsGridComponent, GRID_ENTERED, GRID_LEFT,
};
use crate::math::{metres, single, vector, At};
use crate::sim::Sim;
use crate::space::{dress, GridPlace, Group, FASTEST};

/// A grid's gravity changing by more than this wakes what rests in it, m/s².
const WAKES: f32 = 0.1;

struct Grid {
    instance: Entity,
    object: Entity,
    group: Group,
    /// What every machine calls it ([`frame_id`]).
    frame: u64,
    cfg: PhysicsGridComponent,
    /// The object's pose in the world as the scene last told it: what it is at
    /// when no body moves it.
    told: At,
    /// Where it was when last followed.
    at: At,
    /// How it moves, in the world: of `centre`, and about it.
    velocity: DVec3,
    spin: DVec3,
    centre: DVec3,
    /// In its own axes, m/s².
    gravity: Vector,
    /// The gravity what rests in it was last woken for.
    woken: Vector,
}

/// The grids of a simulation.
#[derive(Default)]
pub struct Grids {
    /// In the order of their instances, so that every run decides alike.
    list: Vec<Grid>,
    /// The objects under a grid's object: that object, and their pose in its
    /// axes.
    interior: HashMap<Entity, (Entity, Pose)>,
    /// The bodies that were looked at. One that is not was just put where it
    /// is, and its velocity is what was written for it there.
    settled: HashSet<RigidBodyHandle>,
    /// The characters that crossed after the steps of this run, and what each
    /// goes faster by in its new frame's axes, for their move of that run.
    pub(crate) crossed: HashMap<RigidBodyHandle, Vector>,
    /// What happened since the last run reported.
    pub events: Vec<PhysEvent>,
}

impl Grids {
    /// The gravity of the grid whose group `group` is, in its axes.
    pub fn gravity(&self, group: Group) -> Vector {
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map_or(Vector::ZERO, |grid| grid.gravity)
    }

    /// Where `owner` is when it is under a grid's object: that grid's group,
    /// and its pose in the world.
    pub fn seat(&self, owner: Entity) -> Option<(Group, At)> {
        let (ship, local) = self.interior.get(&owner)?;
        let grid = self.list.iter().find(|grid| grid.object == *ship)?;
        Some((grid.group, grid.at.then(local)))
    }

    /// The grid's object `owner` is under, when what is `owner`'s is simulated
    /// in that grid (`group`).
    pub fn ship_of(&self, owner: Entity, group: Group) -> Option<Entity> {
        let &(ship, _) = self.interior.get(&owner)?;
        let grid = self.list.iter().find(|grid| grid.object == ship)?;
        (grid.group == group).then_some(ship)
    }

    /// `body` was put somewhere by the scene: what it has for a velocity is
    /// meant where it is now.
    pub fn unsettle(&mut self, body: RigidBodyHandle) {
        self.settled.remove(&body);
    }

    /// What every machine calls the grid whose group `group` is.
    pub fn frame_of(&self, group: Group) -> Option<u64> {
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map(|grid| grid.frame)
    }

    /// The group here of the grid that is called `frame`.
    pub fn group_of_frame(&self, frame: u64) -> Option<Group> {
        let grid = self.list.iter().find(|grid| grid.frame == frame);
        grid.map(|grid| grid.group)
    }

    /// How fast the grid of `group` takes along what is at `at` (world);
    /// outside every grid, not at all.
    pub fn velocity_at(&self, group: Group, at: DVec3) -> DVec3 {
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map_or(DVec3::ZERO, |grid| {
            grid.velocity + grid.spin.cross(at - grid.centre)
        })
    }

    /// The instances of the grids there are.
    pub fn instances(&self) -> Vec<Entity> {
        self.list.iter().map(|grid| grid.instance).collect()
    }
}

/// Where the object of a grid is now, as far as the simulation knows.
fn pose_of(sim: &Sim, object: Entity, told: At) -> At {
    let body = sim
        .owner_body
        .get(&object)
        .and_then(|&handle| sim.bodies.get(handle));
    match body {
        Some(body) => {
            let group = Group::of(body.user_data);
            // A kinematic one is on its way to where it was put.
            let pose = if body.is_kinematic() {
                body.next_position()
            } else {
                body.position()
            };
            sim.space.at(group, pose)
        }
        None => told,
    }
}

pub(crate) fn place_of(object: Entity, cfg: &PhysicsGridComponent, at: At) -> GridPlace {
    let finite = |v: [f32; 3]| v.map(|v| if v.is_finite() { f64::from(v) } else { 0.0 });
    GridPlace {
        object,
        at: at.into(),
        center: DVec3::from(finite(cfg.center)),
        half: DVec3::from(finite(cfg.half_extents)).abs(),
    }
}

/// The gravity `cfg` asks for in a grid that is at `at`, in its axes.
fn pull_of(sim: &Sim, cfg: &PhysicsGridComponent, at: At) -> Vector {
    let pull = match cfg.gravity {
        GridGravity::Own => vector(cfg.gravity_vector),
        GridGravity::Outer => at.rotation.inverse() * single(sim.gravity.at(at.position)),
        GridGravity::Weightless => Vector::ZERO,
    };
    if pull.is_finite() {
        pull
    } else {
        Vector::ZERO
    }
}

/// What every machine calls the grid on the object with the id `stable_id`:
/// FNV-1a, which is the same everywhere.
pub fn frame_id(stable_id: &str) -> u64 {
    stable_id.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// The grid of `instance` is as `cfg` says, on `object`, which the scene has at
/// `told` and every machine calls `frame`.
pub fn upsert(
    sim: &mut Sim,
    instance: Entity,
    object: Entity,
    cfg: PhysicsGridComponent,
    told: At,
    frame: u64,
) {
    let known = sim.grids.list.iter().position(|g| g.instance == instance);
    if let Some(index) = known {
        if sim.grids.list[index].object == object {
            let grid = &mut sim.grids.list[index];
            (grid.cfg, grid.told, grid.frame) = (cfg, told, frame);
            let place = place_of(object, &grid.cfg, grid.at);
            let group = grid.group;
            sim.space.set_grid(group, place);
            return;
        }
        // It was put on another object.
        remove(sim, instance);
    }
    // One grid per object, and there are only so many groups for them.
    if sim.grids.list.iter().any(|g| g.object == object) {
        return;
    }
    let free = (0..Group::MOST_GRIDS)
        .map(Group::grid)
        .find(|&group| sim.grids.list.iter().all(|g| g.group != group));
    let Some(group) = free else {
        tracing::warn!("more than {} physics grids: one is off", Group::MOST_GRIDS);
        return;
    };
    let at = pose_of(sim, object, told);
    let gravity = pull_of(sim, &cfg, at);
    sim.space.set_grid(group, place_of(object, &cfg, at));
    sim.grids.list.push(Grid {
        instance,
        object,
        group,
        frame,
        cfg,
        told,
        at,
        velocity: DVec3::ZERO,
        spin: DVec3::ZERO,
        centre: at.position,
        gravity,
        woken: gravity,
    });
    sim.grids.list.sort_by_key(|grid| grid.instance.bits());
}

/// The grid of `instance` is gone: what was in it stays where it is in the
/// world, and goes on as fast as it went there.
pub fn remove(sim: &mut Sim, instance: Entity) {
    let Some(grid) = sim.grids.list.iter().find(|g| g.instance == instance) else {
        return;
    };
    let (group, object) = (grid.group, grid.object);
    let mut inside: Vec<(Entity, RigidBodyHandle)> = sim
        .owner_body
        .iter()
        .filter(|(_, &handle)| {
            sim.bodies
                .get(handle)
                .is_some_and(|body| Group::of(body.user_data) == group)
        })
        .map(|(&object, &handle)| (object, handle))
        .collect();
    inside.sort_unstable_by_key(|(object, _)| object.bits());
    for (inside, handle) in inside {
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        let at = sim.space.world(group, body.translation());
        let to = sim.space.group_at(at);
        transfer(sim, inside, handle, (group, to), false);
    }
    sim.bodies
        .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    sim.grids.interior.retain(|_, (ship, _)| *ship != object);
    // While its place is still known.
    rehome_colliders(sim);
    sim.grids.list.retain(|g| g.instance != instance);
    sim.space.drop_grid(group);
}

/// The objects under the grids' objects now.
pub fn set_interior(sim: &mut Sim, interior: Vec<(Entity, Entity, Pose)>) {
    sim.grids.interior = interior
        .into_iter()
        .map(|(object, ship, local)| (object, (ship, local)))
        .collect();
    rehome_colliders(sim);
}

/// These of them are somewhere else in their grid's object now.
pub fn update_interior(sim: &mut Sim, updated: Vec<(Entity, Entity, Pose)>) {
    if updated.is_empty() {
        return;
    }
    for (object, ship, local) in updated {
        sim.grids.interior.insert(object, (ship, local));
    }
    rehome_colliders(sim);
}

/// These are under no grid's object (any more).
pub fn detach(sim: &mut Sim, objects: &[Entity]) {
    let mut any = false;
    for object in objects {
        any |= sim.grids.interior.remove(object).is_some();
    }
    if any {
        rehome_colliders(sim);
    }
}

/// Bring each grid to where its object is now. `run` is the seconds since the
/// objects that no dynamic body moves were last looked at; 0: only those that
/// one does.
pub fn follow(sim: &mut Sim, run: f32) {
    for index in 0..sim.grids.list.len() {
        let grid = &sim.grids.list[index];
        let (object, told, before, group) = (grid.object, grid.told, grid.at, grid.group);
        let dynamic = sim
            .owner_body
            .get(&object)
            .and_then(|&handle| sim.bodies.get(handle))
            .filter(|body| body.is_dynamic());
        let (at, velocity, spin, centre) = if let Some(body) = dynamic {
            let outer = Group::of(body.user_data);
            (
                sim.space.at(outer, body.position()),
                metres(body.linvel()),
                metres(body.angvel()),
                sim.space.world(outer, body.center_of_mass()),
            )
        } else if run > 0.0 {
            let at = pose_of(sim, object, told);
            let seconds = f64::from(run);
            let mut turn = at.rotation.as_dquat() * before.rotation.as_dquat().inverse();
            // The short way round.
            if turn.w < 0.0 {
                turn = -turn;
            }
            let velocity = (at.position - before.position) / seconds;
            let spin = turn.normalize().to_scaled_axis() / seconds;
            // Put somewhere else at once: that is no speed.
            if velocity.length() > f64::from(FASTEST) || !(velocity + spin).is_finite() {
                (at, DVec3::ZERO, DVec3::ZERO, at.position)
            } else {
                (at, velocity, spin, at.position)
            }
        } else {
            continue;
        };
        let gravity = pull_of(sim, &sim.grids.list[index].cfg, at);
        let grid = &mut sim.grids.list[index];
        (grid.at, grid.velocity, grid.spin, grid.centre) = (at, velocity, spin, centre);
        grid.gravity = gravity;
        let wakes = (gravity - grid.woken).length() > WAKES;
        if wakes {
            grid.woken = gravity;
        }
        let place = place_of(object, &grid.cfg, at);
        sim.space.set_grid(group, place);
        if wakes {
            let resting: Vec<_> = sim
                .owner_body
                .values()
                .copied()
                .filter(|&handle| {
                    let body = sim.bodies.get(handle);
                    body.is_some_and(|body| Group::of(body.user_data) == group)
                })
                .collect();
            sim.wake(resting.into_iter());
        }
    }
}

/// Move what left a grid, or came into one; with `new_only`, only what was not
/// looked at since it was put where it is.
pub fn cross(sim: &mut Sim, new_only: bool) {
    sim.grids.crossed.clear();
    if sim.grids.list.is_empty() {
        sim.grids.settled.clear();
        return;
    }
    profiling::profile_scope!("Physics::Grids");
    let jointed = jointed(sim);
    let ships: HashSet<Entity> = sim.grids.list.iter().map(|grid| grid.object).collect();
    let mut bodies: Vec<(Entity, RigidBodyHandle)> = sim
        .owner_body
        .iter()
        .filter(|(object, _)| !ships.contains(object))
        .map(|(&object, &handle)| (object, handle))
        .collect();
    bodies.sort_unstable_by_key(|(object, _)| object.bits());
    let mut crossed = false;
    for (object, handle) in bodies {
        if new_only && sim.grids.settled.contains(&handle) {
            continue;
        }
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        let from = Group::of(body.user_data);
        let walks = sim.walking.contains_key(&handle);
        // It belongs to the grid it is under ([`seat_bodies`]).
        if !walks && sim.grids.interior.contains_key(&object) && !jointed.contains(&handle) {
            continue;
        }
        let moves = body.is_dynamic() || walks;
        let point = if walks {
            body.next_position().translation
        } else {
            body.center_of_mass()
        };
        let placed = sim.grids.settled.insert(handle);
        let at = sim.space.world(from, point);
        let into = if moves && !jointed.contains(&handle) {
            holder(sim, from, at)
        } else {
            None
        };
        let to = match into {
            Some(group) => group,
            None if from.is_grid() => sim.space.group_at(at),
            None => continue,
        };
        if to != from {
            let went = transfer(sim, object, handle, (from, to), placed);
            if let Some(went) = went.filter(|_| walks && !new_only) {
                sim.grids.crossed.insert(handle, went.added);
            }
            crossed = true;
        }
    }
    if crossed {
        sim.bodies
            .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    }
}

/// Joined bodies stay outside: a joint holds only within one group.
fn jointed(sim: &Sim) -> HashSet<RigidBodyHandle> {
    sim.impulse_joints
        .iter()
        .flat_map(|(_, joint)| [joint.body1(), joint.body2()])
        .collect()
}

/// The group of the grid that holds what is at `at` (world) and was in `from`.
/// Its own grid holds it a margin further than it took it in.
fn holder(sim: &Sim, from: Group, at: DVec3) -> Option<Group> {
    let holds = |grid: &&Grid, margin: f32| {
        let place = sim.space.grid(grid.group);
        place.is_some_and(|place| place.holds(at, f64::from(margin.max(0.0))))
    };
    let grids = &sim.grids.list;
    grids
        .iter()
        .find(|grid| grid.group == from && holds(grid, grid.cfg.margin))
        .or_else(|| grids.iter().find(|grid| holds(grid, 0.0)))
        .map(|grid| grid.group)
}

/// Put the bodies under a grid's object where the hierarchy has them in it.
/// One that a script moves goes there, and so does one that was just put in; a
/// dynamic one then moves as physics says.
pub fn seat_bodies(sim: &mut Sim) {
    if sim.grids.interior.is_empty() {
        return;
    }
    let jointed = jointed(sim);
    let mut objects: Vec<Entity> = sim
        .grids
        .interior
        .keys()
        .filter(|object| sim.owner_body.contains_key(object))
        .copied()
        .collect();
    objects.sort_unstable_by_key(|object| object.bits());
    let mut seated = false;
    for object in objects {
        let Some(&handle) = sim.owner_body.get(&object) else {
            continue;
        };
        // A character walks in and out by itself.
        if sim.walking.contains_key(&handle) || jointed.contains(&handle) {
            continue;
        }
        let Some(&(ship, local)) = sim.grids.interior.get(&object) else {
            continue;
        };
        let grid = sim.grids.list.iter().find(|grid| grid.object == ship);
        let Some(group) = grid.map(|grid| grid.group) else {
            continue;
        };
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        let (from, kinematic) = (Group::of(body.user_data), body.is_kinematic());
        let new = sim.grids.settled.insert(handle);
        if from != group {
            move_body(sim, handle, (from, group), new);
            report(sim, object, (from, group));
            seated = true;
        }
        if !new && !kinematic {
            continue;
        }
        // Taken from the hierarchy as it is: wherever the grid goes, this does
        // not change by a bit.
        let pose = Pose::from_parts(group.from_axes(metres(local.translation)), local.rotation);
        let Some(body) = sim.bodies.get_mut(handle) else {
            continue;
        };
        if new {
            body.set_position(pose, true);
        } else if *body.next_position() != pose {
            body.set_next_kinematic_position(pose);
        } else {
            continue;
        }
        sim.colliders.touch_body(body);
        seated = true;
    }
    if seated {
        sim.bodies
            .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    }
}

/// What changes for one that goes from one frame to another.
pub(crate) struct Crossed {
    /// Where it is now.
    pub to: Group,
    /// Takes a direction of the old frame to the new one.
    pub turn: Rotation,
    /// What it goes faster by there, in the new frame's axes, m/s.
    pub added: Vector,
}

/// Take the walking body `handle`, which stands at `position` of its group,
/// into the group `to`; `position` becomes the same spot there. Its
/// controller's own state is the caller's to turn.
pub(crate) fn bring(
    sim: &mut Sim,
    handle: RigidBodyHandle,
    to: Group,
    position: &mut Pose,
) -> Option<Crossed> {
    let body = sim.bodies.get_mut(handle)?;
    let from = Group::of(body.user_data);
    if from == to {
        return None;
    }
    body.set_position(*position, true);
    let crossed = move_body(sim, handle, (from, to), false)?;
    *position = *sim.bodies.get(handle)?.position();
    sim.bodies
        .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    Some(crossed)
}

/// [`bring`] it into the frame that holds it at `position`, if that is not the
/// one it is in.
pub(crate) fn board(
    sim: &mut Sim,
    object: Entity,
    handle: RigidBodyHandle,
    position: &mut Pose,
) -> Option<Crossed> {
    if sim.grids.list.is_empty() || sim.grids.list.iter().any(|g| g.object == object) {
        return None;
    }
    let from = Group::of(sim.bodies.get(handle)?.user_data);
    let at = sim.space.world(from, position.translation);
    let to = match holder(sim, from, at) {
        Some(group) => group,
        None if from.is_grid() => sim.space.group_at(at),
        None => return None,
    };
    bring(sim, handle, to, position)
}

/// Tell that `object` went from the grid of `from` into that of `to`.
pub(crate) fn report(sim: &mut Sim, object: Entity, (from, to): (Group, Group)) {
    for (group, spec) in [(from, GRID_LEFT), (to, GRID_ENTERED)] {
        if from == to {
            break;
        }
        if let Some(grid) = sim.grids.list.iter().find(|grid| grid.group == group) {
            sim.grids.events.push(PhysEvent {
                spec,
                owner: grid.object,
                component: grid.instance,
                other: Some(object),
            });
        }
    }
}

/// Move the body of `object` from one group to another, tell of it, and take a
/// character's state with it.
fn transfer(
    sim: &mut Sim,
    object: Entity,
    handle: RigidBodyHandle,
    (from, to): (Group, Group),
    placed: bool,
) -> Option<Crossed> {
    let crossed = move_body(sim, handle, (from, to), placed)?;
    if let Some(walking) = sim.walking.get_mut(&handle) {
        *walking = crossed.turn * *walking + crossed.added;
        character_crossed(sim, handle, to, crossed.turn, crossed.added, placed);
    }
    report(sim, object, (from, to));
    Some(crossed)
}

/// Move the body `handle` from one group to another: in the world it stays
/// where it is and goes as it went. One that was just `placed` keeps its
/// velocity as it is written instead.
fn move_body(
    sim: &mut Sim,
    handle: RigidBodyHandle,
    (from, to): (Group, Group),
    placed: bool,
) -> Option<Crossed> {
    let body = sim.bodies.get(handle)?;
    let centre = sim.space.world(from, body.center_of_mass());
    let now = sim.space.at(from, body.position());
    let next = sim.space.at(from, body.next_position());
    // What a frame adds to a velocity in it, here.
    let adds = |group: Group| {
        let grid = sim.grids.list.iter().find(|grid| grid.group == group);
        grid.map_or((DVec3::ZERO, DVec3::ZERO), |grid| {
            let at = grid.velocity + grid.spin.cross(centre - grid.centre);
            (at, grid.spin)
        })
    };
    let ((left, left_spin), (came, came_spin)) = (adds(from), adds(to));
    let back = sim.space.turn(to).inverse();
    let turn = back * sim.space.turn(from);
    let (added, spun) = if placed {
        (Vector::ZERO, Vector::ZERO)
    } else {
        (
            back * single(left - came),
            back * single(left_spin - came_spin),
        )
    };
    // Other plugins' ground is the outer world's.
    if !from.is_grid() {
        let mut ground = std::mem::take(&mut sim.ground);
        ground.forget(sim, handle);
        sim.ground = ground;
    }
    sim.wake_around(handle);
    let (now, next) = (sim.space.pose(to, &now), sim.space.pose(to, &next));
    let body = sim.bodies.get_mut(handle)?;
    body.user_data = to.tag(body.user_data);
    body.set_position(now, true);
    if body.is_kinematic() {
        body.set_next_kinematic_position(next);
    } else if body.is_dynamic() {
        let velocity = turn * body.linvel() + added;
        let spin = turn * body.angvel() + spun;
        body.set_linvel(velocity, true);
        body.set_angvel(spin, true);
        body.wake_up(true);
    }
    sim.colliders.touch_body(body);
    for &collider in body.colliders() {
        if let Some(collider) = sim.colliders.raw().get_mut(collider) {
            dress(collider, to);
        }
    }
    Some(Crossed { to, turn, added })
}

#[cfg(test)]
mod tests;
