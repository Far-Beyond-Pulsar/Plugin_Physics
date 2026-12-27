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

use std::collections::{BTreeMap, HashMap, HashSet};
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

/// Bodies that joints hold together.
struct Set {
    members: Vec<RigidBodyHandle>,
    /// The grids' objects it is joined to.
    tied: Vec<Entity>,
}

/// The sets of joined bodies and the bones of rigs, in an order every run
/// finds alike, and every body that is in a joint.
fn joined(sim: &Sim, bones: &[RigidBodyHandle]) -> (Vec<Set>, HashSet<RigidBodyHandle>) {
    type Key = (u32, u32);
    fn root(of: &mut BTreeMap<Key, (RigidBodyHandle, Key)>, mut key: Key) -> Key {
        while let Some(&(_, up)) = of.get(&key) {
            if up == key {
                break;
            }
            key = up;
        }
        key
    }
    fn add(of: &mut BTreeMap<Key, (RigidBodyHandle, Key)>, handle: RigidBodyHandle) -> Key {
        let key = handle.into_raw_parts();
        of.entry(key).or_insert((handle, key));
        key
    }
    // The bodies that stand for a grid's object.
    let mut hulls: HashMap<RigidBodyHandle, Entity> = HashMap::new();
    for grid in &sim.grids.list {
        let ends = [
            sim.owner_body.get(&grid.object),
            sim.grids.posts.get(&grid.group),
        ];
        hulls.extend(ends.into_iter().flatten().map(|&end| (end, grid.object)));
    }
    let mut of = BTreeMap::new();
    let mut ties: Vec<(Key, Entity)> = Vec::new();
    let mut linked = HashSet::new();
    for &bone in bones {
        add(&mut of, bone);
    }
    for (_, joint) in sim.impulse_joints.iter() {
        let (a, b) = (joint.body1(), joint.body2());
        linked.extend([a, b]);
        match (hulls.get(&a), hulls.get(&b)) {
            (None, None) => {
                let (a, b) = (add(&mut of, a), add(&mut of, b));
                let (a, b) = (root(&mut of, a), root(&mut of, b));
                if let Some(entry) = of.get_mut(&a.max(b)) {
                    entry.1 = a.min(b);
                }
            }
            (Some(&ship), None) => ties.push((add(&mut of, b), ship)),
            (None, Some(&ship)) => ties.push((add(&mut of, a), ship)),
            (Some(_), Some(_)) => {}
        }
    }
    let mut sets: BTreeMap<Key, Set> = BTreeMap::new();
    let keys: Vec<Key> = of.keys().copied().collect();
    for key in keys {
        let top = root(&mut of, key);
        let set = sets.entry(top).or_insert_with(|| Set {
            members: Vec::new(),
            tied: Vec::new(),
        });
        if let Some(&(handle, _)) = of.get(&key) {
            set.members.push(handle);
        }
    }
    ties.sort_unstable_by_key(|(key, ship)| (*key, ship.bits()));
    for (key, ship) in ties {
        let top = root(&mut of, key);
        if let Some(set) = sets.get_mut(&top) {
            set.tied.push(ship);
        }
    }
    (sets.into_values().collect(), linked)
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
    let loose: Vec<RigidBodyHandle> = bones.keys().copied().collect();
    let (sets, linked) = joined(sim, &loose);
    let in_sets: HashSet<RigidBodyHandle> = sets
        .iter()
        .flat_map(|set| set.members.iter().copied())
        .collect();
    let ships: HashSet<Entity> = sim.grids.list.iter().map(|grid| grid.object).collect();
    let mut bodies: Vec<(Entity, RigidBodyHandle)> = sim
        .owner_body
        .iter()
        // A ship that is joined to something stays where the joint is.
        .filter(|(object, handle)| {
            !in_sets.contains(handle) && !(ships.contains(object) && linked.contains(handle))
        })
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
        let Some(to) = home_of(sim, &set, &owners, &bones) else {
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
fn home_of(
    sim: &mut Sim,
    set: &Set,
    owners: &HashMap<RigidBodyHandle, Entity>,
    bones: &HashMap<RigidBodyHandle, Entity>,
) -> Option<Group> {
    // One of them under a grid's object takes them all in.
    let under = set.members.iter().find_map(|handle| {
        let owner = owners.get(handle).or_else(|| bones.get(handle))?;
        let (ship, _) = sim.grids.interior.get(owner)?;
        let grid = sim.grids.list.iter().find(|grid| grid.object == *ship)?;
        Some(grid.group)
    });
    if under.is_some() {
        return under;
    }
    // A rig on a grid's own object is part of its hull: it is where that
    // object's body is, and stays where it is without one.
    let hull_of = set
        .members
        .iter()
        .filter_map(|handle| bones.get(handle))
        .find(|&&owner| sim.grids.list.iter().any(|grid| grid.object == owner));
    if let Some(ship) = hull_of {
        let body = sim.owner_body.get(ship);
        let body = body.and_then(|&hull| sim.bodies.get(hull));
        return body.map(|body| Group::of(body.user_data));
    }
    let (mut centre, mut mass, mut held, mut from) = (DVec3::ZERO, 0.0, None, None);
    for &handle in &set.members {
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        let group = Group::of(body.user_data);
        from.get_or_insert(group);
        let walks = sim.walking.contains_key(&handle);
        // A kinematic bone goes where its animation has it: it does not stand.
        let animated = body.is_kinematic() && bones.contains_key(&handle);
        if !body.is_dynamic() && !walks && !animated {
            held.get_or_insert(group);
            continue;
        }
        let (point, weight) = if walks {
            (body.next_position().translation, 1.0)
        } else {
            (body.center_of_mass(), f64::from(body.mass().max(1.0e-3)))
        };
        centre += sim.space.world(group, point) * weight;
        mass += weight;
    }
    let from = from?;
    // What is joined to something that stands is where that is, whatever else
    // it is joined to: the post of a ship moored to the world stays outside.
    if held.is_some() {
        return held;
    }
    if let Some(&ship) = set.tied.first() {
        // Joined to a grid's object: in that grid, or else where the object is.
        let grid = sim.grids.list.iter().find(|grid| grid.object == ship)?;
        let inside = grid.group;
        let at = if mass > 0.0 {
            centre / mass
        } else {
            grid.centre
        };
        if holder(sim, from, at, None) == Some(inside) {
            return Some(inside);
        }
        let hull = sim
            .owner_body
            .get(&ship)
            .and_then(|&hull| sim.bodies.get(hull));
        return hull.map(|hull| Group::of(hull.user_data));
    }
    if mass <= 0.0 {
        return None;
    }
    let at = centre / mass;
    match holder(sim, from, at, None) {
        Some(group) => Some(group),
        None if from.is_grid() => Some(sim.space.group_at(at)),
        None => None,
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
        let new = sim.grids.settled.insert(handle);
        if from != group {
            move_body(sim, handle, (from, group), new);
            report(sim, Some(object), (from, group));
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
