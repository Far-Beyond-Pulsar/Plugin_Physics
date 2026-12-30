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
//!
//! What is joined crosses as one, a ragdoll as much as a chain of crates. A
//! joint from inside to the grid's own body holds on to a fixed post of the
//! grid instead ([`seen_from`]), since a joint holds only within one group.
//!
//! Grids nest: a grid whose object is in another grid moves in that one, and
//! what something is in is the smallest volume that holds it.

pub mod volume;

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use glam::DVec3;
use pulsar_scenedb::Entity;
use rapier3d::prelude::*;

use crate::behavior::PhysEvent;
use crate::components::{
    character_crossed, rehome_colliders, skeletal_rig, GridGravity, PhysicsGridComponent,
    GRID_ENTERED, GRID_LEFT,
};
use crate::math::{metres, single, vector, At};
use crate::sim::Sim;
use crate::space::{dress, GridPlace, Group, Space, FASTEST};
use volume::Volume;

/// A grid's gravity changing by more than this wakes what rests in it, m/s².
const WAKES: f32 = 0.1;
/// And so does its spin changing by more than this, rad/s, where it is felt.
const TURNS: f64 = 0.05;
/// The seconds over which the ship's acceleration is smoothed: it is read from
/// one step to the next, which rounding and hits make rough.
const SMOOTHING: f64 = 0.1;
/// Grids in grids past this many are not followed further out.
const DEEPEST: usize = 8;
/// What is aboard pushes back on the hull with no more inertia than this much
/// of the hull's own, so that the two cannot swing each other up.
const INERTIA: f32 = 0.5;

struct Grid {
    /// The first of `rooms`, which says how the grid is.
    instance: Entity,
    object: Entity,
    group: Group,
    /// What every machine calls it ([`frame_id`]).
    frame: u64,
    cfg: PhysicsGridComponent,
    /// Every grid component on the object, in the order of its instances: the
    /// room is all of theirs.
    rooms: Vec<(Entity, PhysicsGridComponent)>,
    volume: Arc<Volume>,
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
    /// The gravity and spin what rests in it was last woken for.
    woken: Vector,
    woken_spin: DVec3,
    /// How it moved when that was last measured, for how it speeds up.
    was: Option<(DVec3, DVec3)>,
    /// How fast its speed and its spin change, in the world.
    acceleration: DVec3,
    spin_rate: DVec3,
}

impl Grid {
    /// Take its setup from its rooms.
    fn rebuild(&mut self) {
        self.rooms.sort_by_key(|(instance, _)| instance.bits());
        if let Some((instance, cfg)) = self.rooms.first() {
            (self.instance, self.cfg) = (*instance, cfg.clone());
        }
        self.volume = Arc::new(Volume::of(self.rooms.iter().map(|(_, cfg)| cfg)));
    }

    fn place(&self) -> GridPlace {
        GridPlace {
            object: self.object,
            at: self.at.into(),
            volume: Arc::clone(&self.volume),
        }
    }

    /// How much of the motion of its object is felt inside.
    fn feel(&self) -> f32 {
        let feel = self.cfg.feel_motion;
        if feel.is_finite() {
            feel.clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    fn limited(&self, felt: Vector) -> Vector {
        let felt = felt.clamp_length_max(self.cfg.feel_limit.max(0.0));
        if felt.is_finite() {
            felt
        } else {
            Vector::ZERO
        }
    }

    /// What the object's motion does to what is at `at` (world) and stands
    /// still in the grid, in its axes, m/s^2.
    fn felt(&self, at: DVec3) -> Vector {
        let feel = self.feel();
        if feel == 0.0 {
            return Vector::ZERO;
        }
        let from = at - self.centre;
        let carried =
            self.acceleration + self.spin_rate.cross(from) + self.spin.cross(self.spin.cross(from));
        let felt = self.at.rotation.inverse() * single(-carried * f64::from(feel));
        self.limited(felt)
    }

    /// And what it does besides to what goes at `velocity` in the grid's axes.
    fn coriolis(&self, velocity: Vector) -> Vector {
        let feel = self.feel();
        if feel == 0.0 {
            return Vector::ZERO;
        }
        let spin = self.at.rotation.inverse() * single(self.spin);
        self.limited(spin.cross(velocity) * (-2.0 * feel))
    }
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
    /// The fixed bodies that joints to a grid's own body hold on to from
    /// inside, by grid.
    posts: HashMap<Group, RigidBodyHandle>,
    /// Something was given another frame since the joints last looked.
    moved: bool,
    /// How what pushes back on a hull went before the step.
    before: Vec<(RigidBodyHandle, Vector)>,
}

impl Grids {
    /// The gravity of the grid whose group `group` is, in its axes.
    pub fn gravity(&self, group: Group) -> Vector {
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map_or(Vector::ZERO, |grid| grid.gravity)
    }

    /// What pulls what stands at `point` of a grid's `group`: its gravity and
    /// what is felt there of its object's motion, in its axes.
    pub fn pull(&self, space: &Space, group: Group, point: Vector) -> Vector {
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map_or(Vector::ZERO, |grid| {
            grid.gravity + grid.felt(space.world(group, point))
        })
    }

    /// The acceleration of the free `body` in its grid, in the grid's axes.
    pub fn body_pull(&self, space: &Space, body: &RigidBody) -> Vector {
        let group = Group::of(body.user_data);
        let grid = self.list.iter().find(|grid| grid.group == group);
        grid.map_or(Vector::ZERO, |grid| {
            grid.gravity * body.gravity_scale()
                + grid.felt(space.world(group, body.center_of_mass()))
                + grid.coriolis(body.linvel())
        })
    }

    /// Where `owner` is in the simulation when it is under the object of the
    /// grid whose group `group` is.
    pub fn seat_pose(&self, owner: Entity, group: Group) -> Option<Pose> {
        let &(ship, local) = self.interior.get(&owner)?;
        self.list
            .iter()
            .any(|grid| grid.object == ship && grid.group == group)
            .then(|| {
                let at = group.from_axes(metres(local.translation));
                Pose::from_parts(at, local.rotation)
            })
    }

    /// Whether something was given another frame since this was last asked.
    pub fn take_moved(&mut self) -> bool {
        std::mem::take(&mut self.moved)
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

    /// The object of the grid that says where `owner` is.
    pub fn above(&self, owner: Entity) -> Option<Entity> {
        let &(ship, _) = self.interior.get(&owner)?;
        let known = self.list.iter().any(|grid| grid.object == ship);
        known.then_some(ship)
    }

    /// Whether `owner` is under a grid's object.
    pub fn is_under(&self, owner: Entity) -> bool {
        self.interior.contains_key(&owner)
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

    /// The instances of the grid components there are.
    pub fn instances(&self) -> Vec<Entity> {
        let rooms = self.list.iter().flat_map(|grid| &grid.rooms);
        rooms.map(|(instance, _)| *instance).collect()
    }
}

/// The group of the grid that the object of grid `index` is in.
fn outer_group(sim: &Sim, index: usize) -> Option<Group> {
    let grid = &sim.grids.list[index];
    let body = sim
        .owner_body
        .get(&grid.object)
        .and_then(|&handle| sim.bodies.get(handle));
    let by_body = body
        .map(|body| Group::of(body.user_data))
        .filter(|&group| group.is_grid() && group != grid.group);
    by_body.or_else(|| {
        let &(ship, _) = sim.grids.interior.get(&grid.object)?;
        let outer = sim.grids.list.iter().find(|outer| outer.object == ship);
        outer.map(|outer| outer.group)
    })
}

/// The grid that the object of grid `index` is in.
fn outer(sim: &Sim, index: usize) -> Option<usize> {
    let group = outer_group(sim, index)?;
    sim.grids.list.iter().position(|grid| grid.group == group)
}

/// Grid `index` and those around it, from the inside out.
fn around(sim: &Sim, index: usize) -> impl Iterator<Item = usize> + '_ {
    std::iter::successors(Some(index), move |&index| outer(sim, index)).take(DEEPEST)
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
        // Without a body of its own it goes with the grid it is under.
        None => sim.grids.seat(object).map_or(told, |(_, at)| at),
    }
}

/// The room that `cfg` alone makes on `object`.
pub(crate) fn place_of(object: Entity, cfg: &PhysicsGridComponent, at: At) -> GridPlace {
    GridPlace {
        object,
        at: at.into(),
        volume: Arc::new(Volume::of([cfg])),
    }
}

/// The gravity `cfg` asks for in a grid that is at `at`, in its axes. `outer`
/// is the grid it is in: where that is, and its gravity.
fn pull_of(sim: &Sim, cfg: &PhysicsGridComponent, at: At, outer: Option<(At, Vector)>) -> Vector {
    let pull = match cfg.gravity {
        GridGravity::Own => vector(cfg.gravity_vector),
        GridGravity::Outer => {
            let world = match outer {
                Some((around, gravity)) => around.rotation * gravity,
                None => single(sim.gravity.at(at.position)),
            };
            at.rotation.inverse() * world
        }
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
/// `told` and every machine calls `frame`. Several on one object are one grid.
pub fn upsert(
    sim: &mut Sim,
    instance: Entity,
    object: Entity,
    cfg: PhysicsGridComponent,
    told: At,
    frame: u64,
) {
    let has = |grid: &Grid| grid.rooms.iter().any(|(room, _)| *room == instance);
    let elsewhere = sim.grids.list.iter().any(|g| has(g) && g.object != object);
    if elsewhere {
        // It was put on another object.
        remove(sim, instance);
    }
    if let Some(index) = sim.grids.list.iter().position(|g| g.object == object) {
        let grid = &mut sim.grids.list[index];
        match grid.rooms.iter_mut().find(|(room, _)| *room == instance) {
            Some(room) => room.1 = cfg,
            None => grid.rooms.push((instance, cfg)),
        }
        (grid.told, grid.frame) = (told, frame);
        grid.rebuild();
        let (group, place) = (grid.group, grid.place());
        sim.space.set_grid(group, place);
        sim.grids.list.sort_by_key(|grid| grid.instance.bits());
        return;
    }
    // There are only so many groups for them.
    let free = (0..Group::MOST_GRIDS)
        .map(Group::grid)
        .find(|&group| sim.grids.list.iter().all(|g| g.group != group));
    let Some(group) = free else {
        tracing::warn!("more than {} physics grids: one is off", Group::MOST_GRIDS);
        return;
    };
    let at = pose_of(sim, object, told);
    let gravity = pull_of(sim, &cfg, at, None);
    let mut grid = Grid {
        instance,
        object,
        group,
        frame,
        cfg: cfg.clone(),
        rooms: vec![(instance, cfg)],
        volume: Arc::default(),
        told,
        at,
        velocity: DVec3::ZERO,
        spin: DVec3::ZERO,
        centre: at.position,
        gravity,
        woken: gravity,
        woken_spin: DVec3::ZERO,
        was: None,
        acceleration: DVec3::ZERO,
        spin_rate: DVec3::ZERO,
    };
    grid.rebuild();
    sim.space.set_grid(group, grid.place());
    sim.grids.list.push(grid);
    sim.grids.list.sort_by_key(|grid| grid.instance.bits());
}

/// The grid component of `instance` is gone. With the last one of its object
/// the grid is: what was in it stays where it is in the world, and goes on as
/// fast as it went there.
pub fn remove(sim: &mut Sim, instance: Entity) {
    let has = |grid: &Grid| grid.rooms.iter().any(|(room, _)| *room == instance);
    let Some(index) = sim.grids.list.iter().position(has) else {
        return;
    };
    let grid = &mut sim.grids.list[index];
    if grid.rooms.len() > 1 {
        grid.rooms.retain(|(room, _)| *room != instance);
        grid.rebuild();
        let (group, place) = (grid.group, grid.place());
        sim.space.set_grid(group, place);
        return;
    }
    let (group, object) = (grid.group, grid.object);
    let outer = outer_group(sim, index);
    let post = sim.grids.posts.remove(&group);
    let owners = owners(sim);
    let mut inside: Vec<RigidBodyHandle> = sim
        .bodies
        .iter()
        .filter(|(handle, body)| Group::of(body.user_data) == group && Some(*handle) != post)
        .map(|(handle, _)| handle)
        .collect();
    inside.sort_unstable_by_key(|handle| {
        let owner = owners.get(handle).map_or(u64::MAX, |owner| owner.bits());
        (owner, handle.into_raw_parts())
    });
    for handle in inside {
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        let at = sim.space.world(group, body.translation());
        // Into the grid around it, if it is in one.
        let to = outer.unwrap_or_else(|| sim.space.group_at(at));
        transfer(
            sim,
            owners.get(&handle).copied(),
            handle,
            (group, to),
            false,
        );
    }
    // With it go the joints that held on to it; they look again.
    if let Some(post) = post {
        sim.remove(post);
    }
    sim.grids.moved = true;
    sim.bodies
        .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    sim.grids.interior.retain(|_, (ship, _)| *ship != object);
    // While its place is still known.
    rehome_colliders(sim);
    sim.grids.list.retain(|g| g.object != object);
    sim.space.drop_grid(group);
}

/// Whose each body of an object is.
fn owners(sim: &Sim) -> HashMap<RigidBodyHandle, Entity> {
    let owned = sim.owner_body.iter();
    owned.map(|(&object, &handle)| (handle, object)).collect()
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
/// objects that no dynamic body moves were last looked at; 0, after a step:
/// only those that one does.
pub fn follow(sim: &mut Sim, run: f32) {
    // A grid in a grid goes by where the outer one is.
    let mut order: Vec<usize> = (0..sim.grids.list.len()).collect();
    order.sort_by_cached_key(|&index| around(sim, index).count());
    for index in order {
        let outer = outer(sim, index).map(|outer| &sim.grids.list[outer]);
        let outer = outer.map(|outer| (outer.at, outer.gravity));
        let grid = &sim.grids.list[index];
        let (object, told, before, group) = (grid.object, grid.told, grid.at, grid.group);
        let dynamic = sim
            .owner_body
            .get(&object)
            .and_then(|&handle| sim.bodies.get(handle))
            .filter(|body| body.is_dynamic());
        let moved_by_physics = dynamic.is_some();
        let mut jumped = false;
        let (at, velocity, spin, centre) = if let Some(body) = dynamic {
            let around = Group::of(body.user_data);
            let centre = sim.space.world(around, body.center_of_mass());
            let turn = sim.space.turn(around);
            // What it moves in a grid by comes on top of how that grid moves.
            let (carried, turned) = sim
                .grids
                .list
                .iter()
                .find(|grid| grid.group == around)
                .map_or((DVec3::ZERO, DVec3::ZERO), |grid| {
                    let carried = grid.velocity + grid.spin.cross(centre - grid.centre);
                    (carried, grid.spin)
                });
            (
                sim.space.at(around, body.position()),
                metres(turn * body.linvel()) + carried,
                metres(turn * body.angvel()) + turned,
                centre,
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
                jumped = true;
                (at, DVec3::ZERO, DVec3::ZERO, at.position)
            } else {
                (at, velocity, spin, at.position)
            }
        } else {
            // After a step, one in a grid that moved has moved with it: what
            // crosses is to be tested against where it is now. How fast it
            // goes is measured over the whole run, from where it was last.
            if outer.is_some() {
                let place = GridPlace {
                    at: pose_of(sim, object, told).into(),
                    ..sim.grids.list[index].place()
                };
                sim.space.set_grid(group, place);
            }
            continue;
        };
        let gravity = pull_of(sim, &sim.grids.list[index].cfg, at, outer);
        let step = sim.step_seconds();
        // A body's motion changes in the steps, anything else's between runs.
        let measured = if moved_by_physics {
            (run <= 0.0).then_some(step)
        } else {
            Some(run)
        };
        let grid = &mut sim.grids.list[index];
        (grid.at, grid.velocity, grid.spin, grid.centre) = (at, velocity, spin, centre);
        grid.gravity = gravity;
        if jumped {
            (grid.was, grid.acceleration, grid.spin_rate) = (None, DVec3::ZERO, DVec3::ZERO);
        } else if let Some(seconds) = measured.map(f64::from) {
            if let Some((was, spun)) = grid.was {
                let part = (seconds / SMOOTHING).min(1.0);
                let acceleration = (velocity - was) / seconds;
                grid.acceleration += (acceleration - grid.acceleration) * part;
                let spin_rate = (spin - spun) / seconds;
                grid.spin_rate += (spin_rate - grid.spin_rate) * part;
            }
            grid.was = Some((velocity, spin));
        }
        let pull = gravity + grid.felt(centre);
        let turns = grid.feel() > 0.0 && (spin - grid.woken_spin).length() > TURNS;
        let wakes = (pull - grid.woken).length() > WAKES || turns;
        if wakes {
            (grid.woken, grid.woken_spin) = (pull, spin);
        }
        let place = grid.place();
        sim.space.set_grid(group, place);
        if wakes {
            let resting: Vec<_> = sim
                .bodies
                .iter()
                .filter(|(_, body)| Group::of(body.user_data) == group)
                .map(|(handle, _)| handle)
                .collect();
            sim.wake(resting.into_iter());
        }
    }
}

/// Note how what is aboard a ship that it pushes back on goes, before a step.
pub fn weigh(sim: &mut Sim) {
    sim.grids.before.clear();
    let groups: Vec<Group> = sim
        .grids
        .list
        .iter()
        .filter(|grid| grid.cfg.push_back)
        .map(|grid| grid.group)
        .collect();
    if groups.is_empty() {
        return;
    }
    let aboard = sim
        .bodies
        .iter()
        .filter(|(_, body)| body.is_dynamic() && groups.contains(&Group::of(body.user_data)));
    let before: Vec<_> = aboard
        .map(|(handle, body)| (handle, body.linvel()))
        .collect();
    sim.grids.before = before;
}

/// Give a hull the weight of what is aboard and the blows it took in the step
/// of `seconds`: what changed their motion beyond what is felt of the ship's
/// came from the ship.
pub fn push_back(sim: &mut Sim, seconds: f32) {
    if sim.grids.before.is_empty() || seconds <= 0.0 {
        return;
    }
    let before = std::mem::take(&mut sim.grids.before);
    for index in 0..sim.grids.list.len() {
        let grid = &sim.grids.list[index];
        if !grid.cfg.push_back {
            continue;
        }
        let Some(&hull) = sim.owner_body.get(&grid.object) else {
            continue;
        };
        let Some(body) = sim.bodies.get(hull).filter(|body| body.is_dynamic()) else {
            continue;
        };
        let (around, ship) = (Group::of(body.user_data), body.mass());
        let aboard: Vec<(f32, Vector, Vector, f32, Vector)> = before
            .iter()
            .filter_map(|&(handle, was)| {
                let body = sim.bodies.get(handle)?;
                (Group::of(body.user_data) == grid.group).then(|| {
                    (
                        body.mass(),
                        body.center_of_mass(),
                        body.linvel() - was,
                        body.gravity_scale(),
                        // Nothing pushes back for this one either.
                        grid.coriolis(was),
                    )
                })
            })
            .collect();
        let felt_mass: f32 = aboard.iter().map(|(mass, ..)| mass * grid.feel()).sum();
        let share = if felt_mass > 0.0 {
            (INERTIA * ship / felt_mass).min(1.0)
        } else {
            1.0
        };
        let turn = sim.space.turn(grid.group);
        let mut total = Vector::ZERO;
        let blows: Vec<(Vector, DVec3)> = aboard
            .iter()
            .map(|&(mass, point, gained, scale, coriolis)| {
                let at = sim.space.world(grid.group, point);
                // What pulls where the ship is, not in it.
                let outside = if around.is_grid() {
                    sim.space.turn(around) * sim.grids.gravity(around)
                } else {
                    single(sim.gravity.at(at))
                };
                let inside = (grid.felt(at) + coriolis) * share - gained / seconds;
                // What nothing pulls down weighs nothing on the ship.
                let blow = (outside * scale + turn * inside) * (mass * seconds);
                total += blow;
                (blow, at)
            })
            .collect();
        let blows: Vec<_> = blows
            .into_iter()
            .map(|(blow, at)| {
                let blow = sim.space.into_axes(around, blow);
                (blow, sim.space.local(around, at))
            })
            .collect();
        let Some(body) = sim.bodies.get_mut(hull) else {
            continue;
        };
        // A ship at rest is not woken by what rests in it.
        let wakes = total.length() > ship * 0.05;
        if body.is_sleeping() && !wakes {
            continue;
        }
        for (blow, point) in blows {
            if blow.is_finite() {
                body.apply_impulse_at_point(blow, point, wakes);
            }
        }
    }
}

/// What the joint from `this` body to `other` is to hold on to in its place:
/// the post of a grid instead of that grid's own body, when `other` is in it.
pub(crate) fn seen_from(
    sim: &mut Sim,
    this: RigidBodyHandle,
    other: RigidBodyHandle,
) -> RigidBodyHandle {
    let group = |handle| sim.bodies.get(handle).map(|body| Group::of(body.user_data));
    let (Some(here), Some(there)) = (group(this), group(other)) else {
        return this;
    };
    if !there.is_grid() || here == there {
        return this;
    }
    let grid = sim.grids.list.iter().find(|grid| grid.group == there);
    let hull = grid.and_then(|grid| sim.owner_body.get(&grid.object));
    if hull != Some(&this) {
        return this;
    }
    if let Some(&post) = sim.grids.posts.get(&there) {
        return post;
    }
    // In the grid's axes its object stands at the middle, unturned.
    let mut post = RigidBodyBuilder::fixed()
        .translation(there.from_axes(DVec3::ZERO))
        .build();
    post.user_data = there.tag(post.user_data);
    let post = sim.bodies.insert(post);
    sim.grids.posts.insert(there, post);
    post
}

/// Bodies that one frame has to hold: a joint holds only within one.
struct Set {
    members: Vec<RigidBodyHandle>,
    home: Home,
}

/// Where a [`Set`] belongs.
enum Home {
    /// In the grid with this group, which it is joined to or under.
    Aboard(Group),
    /// In the world outside every grid, where this object stands.
    Standing(RigidBodyHandle),
    /// Where this end of a joint to the world is.
    Post(RigidBodyHandle),
    /// Where it is.
    Here,
    /// In what holds this place of the world. The grid is the largest whose
    /// object is among them.
    At(DVec3, Option<usize>),
}

/// Joined bodies on the way to a [`Set`]; `None` in [`Joined::parts`] when it
/// went into another.
#[derive(Default)]
struct Part {
    members: Vec<RigidBodyHandle>,
    /// The sum of the places in the world by mass, and the mass, of what moves.
    moment: DVec3,
    mass: f64,
    /// An object among them that stands outside every grid's object: it goes
    /// nowhere, so neither does what is joined to it.
    stands: Option<RigidBodyHandle>,
    /// The fixed end of a joint to the world, which is no object: it goes along
    /// with what is under a grid's object.
    post: Option<RigidBodyHandle>,
    /// The grid one of them is under the object of, and whether that one stands.
    under: Option<(usize, bool)>,
    /// The grids whose objects' bodies are among them.
    hulls: Vec<usize>,
    /// One of `hulls` is under no other grid's object.
    loose: bool,
    /// It is a rig on a grid's object that has no body to go with.
    bodiless: bool,
    /// The furthest out of the grids whose objects it is joined to, by size.
    reach: Option<usize>,
}

impl Part {
    fn add(&mut self, other: Self) {
        self.members.extend(other.members);
        self.moment += other.moment;
        self.mass += other.mass;
        self.stands = self.stands.or(other.stands);
        self.post = self.post.or(other.post);
        self.under = match (self.under, other.under) {
            // Where one of them stands is where the others go.
            (Some((_, false)), Some((grid, true))) => Some((grid, true)),
            (own, theirs) => own.or(theirs),
        };
        self.hulls.extend(other.hulls);
        self.loose |= other.loose;
        self.bodiless |= other.bodiless;
        self.reach = self.reach.max(other.reach);
    }

    fn centre(&self) -> Option<DVec3> {
        (self.mass > 0.0).then(|| self.moment / self.mass)
    }
}

/// The joined bodies of a simulation, in the order of their handles, which
/// every run finds alike.
struct Joined {
    parts: Vec<Option<Part>>,
    /// The part each was put into.
    up: Vec<usize>,
}

impl Joined {
    fn root(&self, mut part: usize) -> usize {
        while self.up[part] != part {
            part = self.up[part];
        }
        part
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        let (into, from) = (a.min(b), a.max(b));
        if into == from {
            return;
        }
        self.up[from] = into;
        if let (Some(from), Some(into)) = (self.parts[from].take(), &mut self.parts[into]) {
            into.add(from);
        }
    }
}

/// `handle` as a [`Part`] of its own.
fn part_of(
    sim: &Sim,
    handle: RigidBodyHandle,
    owner: Option<Entity>,
    rig: Option<Entity>,
    hull: Option<usize>,
) -> Part {
    let mut part = Part {
        members: vec![handle],
        hulls: hull.into_iter().collect(),
        ..Default::default()
    };
    let grids = &sim.grids.list;
    let index_of = |ship: Entity| grids.iter().position(|grid| grid.object == ship);
    let above = owner
        .or(rig)
        .and_then(|object| sim.grids.interior.get(&object))
        .and_then(|(ship, _)| index_of(*ship));
    part.loose = hull.is_some() && above.is_none();
    part.bodiless = above.is_none()
        && rig.is_some_and(|ship| index_of(ship).is_some() && !sim.owner_body.contains_key(&ship));
    let Some(body) = sim.bodies.get(handle) else {
        return part;
    };
    let walks = sim.walking.contains_key(&handle);
    // A kinematic bone goes where its animation has it: it does not stand.
    let animated = body.is_kinematic() && rig.is_some();
    let stands = !body.is_dynamic() && !walks && !animated;
    part.under = above.map(|grid| (grid, stands));
    if stands {
        if above.is_none() {
            let at = if owner.is_some() {
                &mut part.stands
            } else {
                &mut part.post
            };
            *at = Some(handle);
        }
        return part;
    }
    let (point, weight) = if walks {
        (body.next_position().translation, 1.0)
    } else {
        (body.center_of_mass(), f64::from(body.mass().max(1.0e-3)))
    };
    part.moment = sim.space.world(Group::of(body.user_data), point) * weight;
    part.mass = weight;
    part
}

/// The sets of joined bodies and the bones of rigs.
///
/// A joint to a grid's object is one to the grid when what it holds is aboard,
/// and then the two are in different frames ([`seen_from`]). Otherwise the
/// object is one of the set, and goes where the others go. Which it is, is
/// decided from the smallest grid to the largest: what a rover carries is known
/// before the rover is looked at as what a carrier may hold.
fn joined(
    sim: &Sim,
    owners: &HashMap<RigidBodyHandle, Entity>,
    bones: &HashMap<RigidBodyHandle, Entity>,
) -> Vec<Set> {
    let grids = &sim.grids.list;
    let mut order: Vec<usize> = (0..grids.len()).collect();
    order.sort_by(|&a, &b| {
        let by_size = grids[a].volume.size().total_cmp(&grids[b].volume.size());
        by_size.then(grids[a].object.bits().cmp(&grids[b].object.bits()))
    });
    let mut rank = vec![0; grids.len()];
    for (place, &grid) in order.iter().enumerate() {
        rank[grid] = place;
    }
    let mut hulls: HashMap<RigidBodyHandle, usize> = HashMap::new();
    let mut posts: HashMap<RigidBodyHandle, usize> = HashMap::new();
    for (index, grid) in grids.iter().enumerate() {
        hulls.extend(sim.owner_body.get(&grid.object).map(|&hull| (hull, index)));
        posts.extend(sim.grids.posts.get(&grid.group).map(|&post| (post, index)));
    }

    let mut bodies: BTreeMap<(u32, u32), RigidBodyHandle> = BTreeMap::new();
    let ends = sim.impulse_joints.iter();
    let ends = ends.flat_map(|(_, joint)| [joint.body1(), joint.body2()]);
    // A rig on a grid's own object is part of its hull.
    let rigged = bones.iter().flat_map(|(&bone, ship)| {
        let hull = sim.owner_body.get(ship).copied();
        [Some(bone), hull.filter(|hull| hulls.contains_key(hull))]
    });
    for handle in ends.chain(rigged.flatten()) {
        if !posts.contains_key(&handle) {
            bodies.insert(handle.into_raw_parts(), handle);
        }
    }
    let index: HashMap<RigidBodyHandle, usize> = bodies
        .values()
        .enumerate()
        .map(|(index, &handle)| (handle, index))
        .collect();
    let mut all = Joined {
        up: (0..bodies.len()).collect(),
        parts: bodies
            .values()
            .map(|handle| {
                let (owner, rig) = (owners.get(handle), bones.get(handle));
                let hull = hulls.get(handle).copied();
                Some(part_of(sim, *handle, owner.copied(), rig.copied(), hull))
            })
            .collect(),
    };
    for (bone, handle) in bodies.values().enumerate() {
        let hull = bones.get(handle).and_then(|ship| sim.owner_body.get(ship));
        let hull = hull.filter(|hull| hulls.contains_key(hull));
        if let Some(&hull) = hull.and_then(|hull| index.get(hull)) {
            all.join(bone, hull);
        }
    }
    // What is joined to a grid's object, by the larger of two of those.
    let mut ties: Vec<Vec<usize>> = vec![Vec::new(); grids.len()];
    for (_, joint) in sim.impulse_joints.iter() {
        let end = |handle: RigidBodyHandle| {
            let grid = hulls.get(&handle).or_else(|| posts.get(&handle)).copied();
            (index.get(&handle).copied(), grid)
        };
        let ((a, on_a), (b, on_b)) = (end(joint.body1()), end(joint.body2()));
        let tie = match (on_a, on_b) {
            (None, None) => {
                if let (Some(a), Some(b)) = (a, b) {
                    all.join(a, b);
                }
                continue;
            }
            (Some(grid), None) => (b, grid),
            (None, Some(grid)) => (a, grid),
            (Some(own), Some(other)) if rank[own] < rank[other] => (a, other),
            (Some(own), Some(_)) => (b, own),
        };
        if let (Some(part), grid) = tie {
            ties[grid].push(part);
        }
    }

    let mut under: Vec<Vec<usize>> = vec![Vec::new(); grids.len()];
    for index in 0..all.parts.len() {
        if let Some((above, _)) = all.parts[index].as_ref().and_then(|part| part.under) {
            under[above].push(index);
        }
    }
    for (grid, tied) in ties.iter().enumerate() {
        for &index in tied {
            let root = all.root(index);
            if let Some(part) = &mut all.parts[root] {
                part.reach = part.reach.max(Some(rank[grid]));
            }
        }
    }

    let mut sets = Vec::new();
    for (place, &grid) in order.iter().enumerate() {
        let ship = &grids[grid];
        let tied: BTreeSet<usize> = ties[grid].iter().map(|&part| all.root(part)).collect();
        let below = under[grid].iter().map(|&part| all.root(part));
        let looked_at: BTreeSet<usize> = tied.iter().copied().chain(below).collect();
        let hull = sim.owner_body.get(&ship.object);
        let hull = hull.and_then(|hull| index.get(hull)).copied();
        for index in looked_at {
            let Some(part) = &all.parts[index] else {
                continue;
            };
            if part.hulls.contains(&grid) {
                continue;
            }
            let inside = || {
                let smaller = |&hull: &usize| grids[hull].volume.size() < ship.volume.size();
                let from = part.members.first().and_then(|&body| sim.bodies.get(body));
                let within = from.is_some_and(|body| Group::of(body.user_data) == ship.group);
                let place = sim.space.grid(ship.group);
                part.post.is_none()
                    && part.hulls.iter().all(smaller)
                    && part
                        .centre()
                        .zip(place)
                        .is_some_and(|(at, p)| p.holds(at, within))
            };
            // What is joined to something further out as well stays with that.
            let boards = part.stands.is_none()
                && part.reach <= Some(place)
                && match part.under {
                    // No rope pulls a ship aboard that is not there.
                    Some((above, _)) if above == grid => !part.loose || inside(),
                    Some((above, _)) if rank[above] > place => false,
                    _ => inside(),
                };
            if boards {
                if let Some(part) = all.parts[index].take() {
                    sets.push(Set {
                        members: part.members,
                        home: Home::Aboard(ship.group),
                    });
                }
            } else if let Some(hull) = hull.filter(|_| tied.contains(&index)) {
                all.join(index, hull);
            }
        }
    }
    let rest = all.parts.into_iter().flatten().map(|part| {
        let largest = part.hulls.iter().copied().max_by_key(|&hull| rank[hull]);
        let home = match (part.stands, part.post, part.centre()) {
            _ if part.bodiless => Home::Here,
            (Some(body), ..) => Home::Standing(body),
            (None, Some(post), _) => Home::Post(post),
            (None, None, Some(at)) => Home::At(at, largest),
            (None, None, None) => Home::Here,
        };
        Set {
            members: part.members,
            home,
        }
    });
    sets.extend(rest);
    sets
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
    let owners = owners(sim);
    let bones: HashMap<RigidBodyHandle, Entity> = skeletal_rig::bones(sim).into_iter().collect();
    let sets = joined(sim, &owners, &bones);
    let in_sets: HashSet<RigidBodyHandle> = sets
        .iter()
        .flat_map(|set| set.members.iter().copied())
        .collect();
    let ships: HashSet<Entity> = sim.grids.list.iter().map(|grid| grid.object).collect();
    let mut bodies: Vec<(Entity, RigidBodyHandle)> = sim
        .owner_body
        .iter()
        .filter(|(_, handle)| !in_sets.contains(handle))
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
        if !walks && sim.grids.interior.contains_key(&object) {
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
        let into = if moves {
            let of = ships.contains(&object).then_some(object);
            holder(sim, from, at, of)
        } else {
            None
        };
        let to = match into {
            Some(group) => group,
            None if from.is_grid() => sim.space.group_at(at),
            None => continue,
        };
        if to != from {
            let went = transfer(sim, Some(object), handle, (from, to), placed);
            if let Some(went) = went.filter(|_| walks && !new_only) {
                sim.grids.crossed.insert(handle, went.added);
            }
            crossed = true;
        }
    }
    for set in sets {
        // All looked at before, and still in one group.
        let mut members = set.members.iter();
        let settled = members.all(|handle| sim.grids.settled.contains(handle));
        let mut groups = set
            .members
            .iter()
            .filter_map(|&handle| sim.bodies.get(handle))
            .map(|body| Group::of(body.user_data));
        let first = groups.next();
        if new_only && settled && groups.all(|group| Some(group) == first) {
            continue;
        }
        let Some(to) = home_of(sim, &set) else {
            sim.grids.settled.extend(set.members.iter().copied());
            continue;
        };
        for &handle in &set.members {
            let placed = sim.grids.settled.insert(handle);
            let Some(body) = sim.bodies.get(handle) else {
                continue;
            };
            let from = Group::of(body.user_data);
            if from == to {
                continue;
            }
            let walks = sim.walking.contains_key(&handle);
            let went = transfer(
                sim,
                owners.get(&handle).copied(),
                handle,
                (from, to),
                placed,
            );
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

/// The group a set of joined bodies belongs in, all of them; `None` when it
/// stays as it is.
fn home_of(sim: &mut Sim, set: &Set) -> Option<Group> {
    let group = |sim: &Sim, handle| sim.bodies.get(handle).map(|b| Group::of(b.user_data));
    match set.home {
        Home::Aboard(group) => Some(group),
        Home::Post(post) => group(sim, post),
        Home::Standing(body) => {
            let from = group(sim, body)?;
            if !from.is_grid() {
                return Some(from);
            }
            // It was under the grid's object, and is no more.
            let at = sim.space.world(from, sim.bodies.get(body)?.translation());
            Some(sim.space.group_at(at))
        }
        Home::Here => None,
        Home::At(at, largest) => {
            let ship = largest.map(|grid| sim.grids.list[grid].object);
            let hull = ship.and_then(|ship| sim.owner_body.get(&ship).copied());
            let from = group(sim, hull.or(set.members.first().copied())?)?;
            match holder(sim, from, at, ship) {
                Some(group) => Some(group),
                None if from.is_grid() => Some(sim.space.group_at(at)),
                None => None,
            }
        }
    }
}

/// The group of the grid that holds what is at `at` (world) and was in `from`:
/// the smallest, so the innermost. Its own grid holds it a margin further than
/// it took it in. `of` is a grid's object that is being placed: it goes into
/// none that is inside it, and into no smaller one.
fn holder(sim: &Sim, from: Group, at: DVec3, of: Option<Entity>) -> Option<Group> {
    let grids = &sim.grids.list;
    let own = of.and_then(|of| grids.iter().find(|grid| grid.object == of));
    let larger = own.map(|own| own.volume.size());
    grids
        .iter()
        .enumerate()
        .filter(|(_, grid)| {
            let place = sim.space.grid(grid.group);
            place.is_some_and(|place| place.holds(at, grid.group == from))
        })
        .filter(|&(index, grid)| {
            of.is_none_or(|of| around(sim, index).all(|outer| grids[outer].object != of))
                && larger.is_none_or(|own| grid.volume.size() > own)
        })
        .min_by(|(_, a), (_, b)| {
            let smaller = a.volume.size().total_cmp(&b.volume.size());
            smaller.then((a.group != from).cmp(&(b.group != from)))
        })
        .map(|(_, grid)| grid.group)
}

/// Put the bodies under a grid's object where the hierarchy has them in it.
/// One that a script moves goes there, and so does one that was just put in; a
/// dynamic one then moves as physics says.
pub fn seat_bodies(sim: &mut Sim) {
    if sim.grids.interior.is_empty() {
        return;
    }
    let mut objects: Vec<Entity> = sim
        .grids
        .interior
        .keys()
        .filter(|object| sim.owner_body.contains_key(object))
        .copied()
        .collect();
    objects.sort_unstable_by_key(|object| object.bits());
    let ends = sim.impulse_joints.iter();
    let joined: HashSet<RigidBodyHandle> = ends
        .flat_map(|(_, joint)| [joint.body1(), joint.body2()])
        .collect();
    let mut seated = false;
    for object in objects {
        let Some(&handle) = sim.owner_body.get(&object) else {
            continue;
        };
        // A character walks in and out by itself.
        if sim.walking.contains_key(&handle) {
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
        // What is joined is in one frame with what holds it, whichever that is
        // ([`cross`]).
        let joined = joined.contains(&handle);
        let new = if joined {
            !sim.grids.settled.contains(&handle)
        } else {
            sim.grids.settled.insert(handle)
        };
        if from != group && !joined {
            move_body(sim, handle, (from, group), new);
            report(sim, Some(object), (from, group));
            seated = true;
        }
        if !new && !kinematic {
            continue;
        }
        // Taken from the hierarchy as it is: wherever the grid goes, this does
        // not change by a bit.
        let pose = if joined && from != group {
            let Some((_, at)) = sim.grids.seat(object) else {
                continue;
            };
            sim.space.pose(from, &at)
        } else {
            Pose::from_parts(group.from_axes(metres(local.translation)), local.rotation)
        };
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
    let to = match holder(sim, from, at, None) {
        Some(group) => group,
        None if from.is_grid() => sim.space.group_at(at),
        None => return None,
    };
    bring(sim, handle, to, position)
}

/// Tell that `object` went from the grid of `from` into that of `to`.
pub(crate) fn report(sim: &mut Sim, object: Option<Entity>, (from, to): (Group, Group)) {
    for (group, spec) in [(from, GRID_LEFT), (to, GRID_ENTERED)] {
        if from == to {
            break;
        }
        if let Some(grid) = sim.grids.list.iter().find(|grid| grid.group == group) {
            sim.grids.events.push(PhysEvent {
                spec,
                owner: grid.object,
                component: grid.instance,
                other: object,
            });
        }
    }
}

/// Move the body of `object` from one group to another, tell of it, and take a
/// character's state with it.
fn transfer(
    sim: &mut Sim,
    object: Option<Entity>,
    handle: RigidBodyHandle,
    (from, to): (Group, Group),
    placed: bool,
) -> Option<Crossed> {
    let crossed = move_body(sim, handle, (from, to), placed)?;
    if let Some(walking) = sim.walking.get_mut(&handle) {
        *walking = crossed.turn * *walking + crossed.added;
        character_crossed(sim, handle, to, crossed.turn, crossed.added, placed);
    }
    // A bone or a post is no object's body: nothing to tell of.
    if object.is_some() {
        report(sim, object, (from, to));
    }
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
    sim.grids.moved = true;
    Some(Crossed { to, turn, added })
}

#[cfg(test)]
mod tests;
