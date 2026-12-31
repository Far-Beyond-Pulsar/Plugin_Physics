//! Objects without a body that something moves, for the colliders under them.
//!
//! A folder that a script slides, or a planet with houses on it, has no body in
//! the simulation. Once it moves, the colliders under it hang on bodies of the
//! simulation's own, one for each part of it that is [`NEAR`] long, which go
//! where it goes. So the simulation is told of one object, however many
//! colliders are under it, and what stands on one of them is taken along, as on
//! any kinematic body.
//!
//! They go from step to step as ground does ([`Motion`]): the scene says once a
//! frame where the object is, and it is there when the simulation has come as
//! far.

use glam::{DVec3, IVec3};
use pulsar_scenedb::Entity;
use pulsar_solids::Placement;
use rapier3d::prelude::*;

use crate::ground::Ground;
use crate::hierarchy::Above;
use crate::math::{single, At, StableMap};
use crate::motion::Motion;
use crate::sim::Sim;
use crate::space::{Group, NEAR};

/// The objects that something moves and that have colliders under them.
#[derive(Default)]
pub struct Carriers(StableMap<Entity, Carrier>);

struct Carrier {
    motion: Motion,
    /// The body of each part of it.
    bodies: StableMap<IVec3, RigidBodyHandle>,
}

/// The part of an object that its point `p` is in: the first is around its
/// origin.
fn cell(p: DVec3) -> IVec3 {
    (p / NEAR).round().as_ivec3()
}

/// The middle of the part `cell` when its object is at `at`.
fn middle(at: &Placement, cell: IVec3) -> At {
    At {
        position: at.to_world(cell.as_dvec3() * NEAR),
        rotation: at.rotation.as_quat(),
    }
}

/// Bring the objects that something moves up to where the scene has them, and
/// forget those that nothing hangs on any more. What was under those stands
/// free until its collider is read again.
pub fn show(sim: &mut Sim, placed: Vec<(Entity, Placement)>, dropped: Vec<Entity>) {
    for object in dropped {
        let Some(carrier) = sim.carriers.0.remove(&object) else {
            continue;
        };
        for handle in carrier.bodies.into_values() {
            if let Some(body) = sim.bodies.get(handle) {
                sim.colliders.touch_body(body);
            }
            sim.remove_under(handle);
        }
        sim.mark_dirty(object);
    }
    for (object, at) in placed {
        if let Some(carrier) = sim.carriers.0.get_mut(&object) {
            carrier.motion.next = at;
            continue;
        }
        let carrier = Carrier {
            motion: Motion::new(at),
            bodies: StableMap::default(),
        };
        sim.carriers.0.insert(object, carrier);
        sim.mark_dirty(object);
    }
}

/// The body that takes the colliders of `owner` along, and where `owner` is on
/// it: its own, or else that of the nearest thing `above` it that has one or
/// that something moves.
pub fn holder(sim: &mut Sim, owner: Entity, above: &[Above]) -> Option<(RigidBodyHandle, Pose)> {
    if let Some(&body) = sim.owner_body.get(&owner) {
        return Some((body, Pose::IDENTITY));
    }
    let ship = sim.grids.above(owner);
    for one in above {
        // From there on up it is the grid that has it.
        if Some(one.object) == ship {
            return None;
        }
        if let Some(&body) = sim.owner_body.get(&one.object) {
            let at = Pose::from_parts(single(one.seen.position), one.seen.rotation.as_quat());
            return Some((body, at));
        }
        if sim.carriers.0.contains_key(&one.object) {
            return hang(sim, one);
        }
    }
    None
}

/// The body of the part of a carrier that something is in, and where it is on
/// that.
fn hang(sim: &mut Sim, on: &Above) -> Option<(RigidBodyHandle, Pose)> {
    let cell = cell(on.seen.position);
    let carrier = sim.carriers.0.get(&on.object)?;
    let known = carrier.bodies.get(&cell).copied();
    let at = middle(carrier.motion.now(), cell);
    let handle = known.unwrap_or_else(|| {
        let body = RigidBodyBuilder::kinematic_position_based().build();
        sim.insert_free(&at, body)
    });
    let carrier = sim.carriers.0.get_mut(&on.object)?;
    carrier.bodies.insert(cell, handle);
    let position = single(on.seen.position - cell.as_dvec3() * NEAR);
    let pose = Pose::from_parts(position, on.seen.rotation.as_quat());
    Some((handle, pose))
}

/// A run begins that ends `seconds` from now ([`Motion::aim`]).
pub fn aim(sim: &mut Sim, seconds: f32, late: Option<f32>) {
    let mut carriers = std::mem::take(&mut sim.carriers);
    for carrier in carriers.0.values_mut() {
        carrier.bodies.retain(|_, handle| {
            let body = sim.bodies.get(*handle);
            let used = body.is_some_and(|body| !body.colliders().is_empty());
            if !used {
                sim.remove(*handle);
            }
            used
        });
        let news = carrier.motion.aim(seconds.into(), late.map(f64::from));
        if news.is_some_and(|aim| aim.jumped) {
            for (&cell, &handle) in &carrier.bodies {
                sim.put(handle, &middle(carrier.motion.now(), cell));
            }
        }
    }
    sim.carriers = carriers;
}

/// They go on for a step of `seconds`, which their bodies do in it.
pub fn step(sim: &mut Sim, seconds: f32) {
    for carrier in sim.carriers.0.values_mut() {
        if !carrier.motion.goes() {
            carrier.motion.step(seconds.into());
            continue;
        }
        carrier.motion.step(seconds.into());
        for (&cell, &handle) in &carrier.bodies {
            let Some(body) = sim.bodies.get_mut(handle) else {
                continue;
            };
            let at = middle(carrier.motion.now(), cell);
            let to = sim.space.pose(Group::of(body.user_data), &at);
            body.set_next_kinematic_position(to);
            sim.colliders.touch_body(body);
        }
    }
}

impl Carriers {
    /// As [`Ground::hold`], for what is under an object whose ground moves: who
    /// walks there was taken along by that ground.
    pub fn hold(&self, ground: &Ground, bodies: &mut RigidBodySet, held: bool) {
        for (&object, carrier) in &self.0 {
            if !ground.takes_along(object) {
                continue;
            }
            for &handle in carrier.bodies.values() {
                if let Some(body) = bodies.get_mut(handle) {
                    let kind = if held {
                        RigidBodyType::Fixed
                    } else {
                        RigidBodyType::KinematicPositionBased
                    };
                    body.set_body_type(kind, false);
                }
            }
        }
    }
}
