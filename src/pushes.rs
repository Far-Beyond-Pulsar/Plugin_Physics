//! Impulses and forces from outside the simulation, applied at the start of
//! a run.

use std::collections::HashSet;

use physics_api::world::{Blast, Push, PushKind};
use rapier3d::parry::query::DefaultQueryDispatcher;
use rapier3d::prelude::*;

use crate::math::{simulated, vector};
use crate::sim::Sim;

/// What was asked for in one frame.
pub enum Asked {
    Push(Push),
    Blast(Blast),
}

/// A request, with the length of the frame it was made for: how long its
/// force lasts.
pub struct Pushed {
    pub asked: Asked,
    pub seconds: f32,
}

/// Apply `pushes` in order. A force lasts at most the `longest` time a run
/// simulates, so a hitch does not turn it into a blow.
pub fn apply(sim: &mut Sim, pushes: Vec<Pushed>, longest: f32) {
    for Pushed { asked, seconds } in pushes {
        match asked {
            Asked::Push(push) => one(sim, &push, seconds.clamp(0.0, longest)),
            Asked::Blast(blast) => around(sim, &blast),
        }
    }
}

fn one(sim: &mut Sim, push: &Push, seconds: f32) {
    let body = sim
        .owner_body
        .get(&push.object)
        .and_then(|&handle| sim.bodies.get_mut(handle));
    let Some(body) = body.filter(|body| body.is_dynamic()) else {
        return;
    };
    let (PushKind::Impulse(amount)
    | PushKind::TorqueImpulse(amount)
    | PushKind::Force(amount)
    | PushKind::Torque(amount)) = push.kind;
    let lasts = match push.kind {
        PushKind::Impulse(_) | PushKind::TorqueImpulse(_) => 1.0,
        PushKind::Force(_) | PushKind::Torque(_) => seconds,
    };
    let amount = amount * lasts;
    // One number that is not one would spread to everything it touches.
    if !amount.is_finite() || push.point.is_some_and(|point| !point.is_finite()) {
        return;
    }
    let amount = vector(amount.to_array());
    match (push.kind, push.point) {
        (PushKind::TorqueImpulse(_) | PushKind::Torque(_), _) => {
            body.apply_torque_impulse(amount, true);
        }
        (_, Some(point)) => {
            body.apply_impulse_at_point(amount, vector(simulated(point.to_array())), true);
        }
        (_, None) => body.apply_impulse(amount, true),
    }
}

fn around(sim: &mut Sim, blast: &Blast) {
    let radius = blast.radius;
    if radius.is_nan() || radius <= 0.0 || !blast.impulse.is_finite() || !blast.center.is_finite() {
        return;
    }
    let center = vector(simulated(blast.center.to_array()));
    let bounds = Aabb::from_half_extents(center, Vector::splat(radius));
    let ignored = blast
        .ignore
        .and_then(|object| sim.owner_body.get(&object).copied());
    let near: HashSet<RigidBodyHandle> = sim
        .broad_phase
        .as_query_pipeline(
            &DefaultQueryDispatcher,
            &sim.bodies,
            &sim.colliders,
            QueryFilter::only_dynamic().exclude_sensors(),
        )
        .intersect_aabb_conservative(bounds)
        .filter(|(_, collider)| {
            collider.collision_groups().memberships.bits() & blast.layers.0 != 0
        })
        .filter_map(|(_, collider)| collider.parent())
        .filter(|&body| Some(body) != ignored)
        .collect();
    for handle in near {
        let Some(body) = sim.bodies.get_mut(handle) else {
            continue;
        };
        let away = body.center_of_mass() - center;
        let distance = away.length();
        let share = 1.0 - distance / radius;
        if share <= 0.0 {
            continue;
        }
        let direction = if distance > 1.0e-4 {
            away / distance
        } else {
            Vector::Y
        };
        body.apply_impulse(direction * (blast.impulse * share), true);
    }
}
