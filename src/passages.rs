//! Bodies going through passages ([`pulsar_solids::Passage`]: portals).
//!
//! A dynamic body goes through when its centre of mass moves into the front of
//! a passage's entry during a step: it is put where it comes out, with its
//! pose and velocities turned. Characters do the same as they walk
//! (`components::character_controller`).
//!
//! What stays where it is: a body with a joint (it would be torn from what it
//! is joined to) and one in a physics grid.
//!
//! Only the body's centre is looked at. It collides with what is behind the
//! entry until that moment, so an opening on a wall has to stand at least the
//! body's half width in front of it.

use glam::DVec3;
use pulsar_scenedb::Entity;
use pulsar_solids::{Crossing, Passage};
use rapier3d::prelude::*;

use crate::behavior::Output;
use crate::sim::Sim;
use crate::space::Group;

/// A dynamic body comes out at least this far in front of the exit, m.
const CLEARANCE: f64 = 0.05;

/// Where a body that can go through a passage was before a step.
pub(crate) struct Start {
    object: Entity,
    handle: RigidBodyHandle,
    centre: DVec3,
}

/// The bodies to look at after the step: none where there is no passage.
pub(crate) fn starts(sim: &Sim) -> Vec<Start> {
    if sim.passages.is_empty() {
        return Vec::new();
    }
    let mut starts: Vec<Start> = sim
        .owner_body
        .iter()
        .filter_map(|(&object, &handle)| {
            let body = sim.bodies.get(handle).filter(|body| body.is_dynamic())?;
            let group = Group::of(body.user_data);
            (!group.is_grid() && !joined(sim, handle)).then(|| Start {
                object,
                handle,
                centre: sim.space.world(group, body.center_of_mass()),
            })
        })
        .collect();
    starts.sort_unstable_by_key(|start| start.object.bits());
    starts
}

fn joined(sim: &Sim, handle: RigidBodyHandle) -> bool {
    sim.impulse_joints.attached_joints(handle).next().is_some()
        || sim
            .multibody_joints
            .attached_joints(handle)
            .next()
            .is_some()
}

/// Take through each body that the step moved into a passage.
pub(crate) fn cross(sim: &mut Sim, starts: Vec<Start>, out: &mut Output) {
    let mut moved = false;
    for start in starts {
        let Some(body) = sim.bodies.get(start.handle) else {
            continue;
        };
        let group = Group::of(body.user_data);
        let centre = sim.space.world(group, body.center_of_mass());
        let Some(passage) = pulsar_solids::entered(&sim.passages, start.centre, centre) else {
            continue;
        };
        put_through(sim, start.handle, group, centre, &passage);
        out.crossings.push(Crossing {
            traveller: start.object,
            passage,
        });
        moved = true;
    }
    if moved {
        sim.bodies
            .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    }
}

fn put_through(
    sim: &mut Sim,
    handle: RigidBodyHandle,
    group: Group,
    centre: DVec3,
    passage: &Passage,
) {
    // What it touched here it no longer does, and its ground is elsewhere.
    sim.wake_around(handle);
    let mut ground = std::mem::take(&mut sim.ground);
    ground.forget(sim, handle);
    sim.ground = ground;
    let turn = passage.turn();
    let out = passage.cleared(passage.carried(centre), CLEARANCE);
    let Some(body) = sim.bodies.get(handle) else {
        return;
    };
    let origin = sim.space.world(group, body.position().translation);
    let origin = out + turn * (origin - centre);
    let turn = turn.as_quat();
    let pose = Pose::from_parts(
        sim.space.local(group, origin),
        (turn * body.position().rotation).normalize(),
    );
    let Some(body) = sim.bodies.get_mut(handle) else {
        return;
    };
    let (velocity, spin) = (turn * body.linvel(), turn * body.angvel());
    body.set_position(pose, true);
    body.set_linvel(velocity, true);
    body.set_angvel(spin, true);
    sim.colliders.touch_body(body);
    crate::components::rigid_body_crossed(sim, handle);
}

#[cfg(test)]
mod tests;
