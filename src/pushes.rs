//! Impulses and forces from outside the simulation, applied at the start of
//! a run.

use glam::DVec3;
use physics_api::world::{Blast, Push, PushKind};
use pulsar_solids::Region;
use rapier3d::parry::query::DefaultQueryDispatcher;
use rapier3d::prelude::*;

use crate::math::vector;
use crate::sim::Sim;
use crate::space::{is_in, Group};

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
    let group = Group::of(body.user_data);
    // Asked in the world's axes.
    let amount = sim.space.into_axes(group, vector(amount.to_array()));
    match (push.kind, push.point) {
        (PushKind::TorqueImpulse(_) | PushKind::Torque(_), _) => {
            body.apply_torque_impulse(amount, true);
        }
        (_, Some(point)) => {
            let point = sim.space.local(group, point);
            body.apply_impulse_at_point(amount, point, true);
        }
        (_, None) => body.apply_impulse(amount, true),
    }
}

fn around(sim: &mut Sim, blast: &Blast) {
    let radius = blast.radius;
    if radius.is_nan() || radius <= 0.0 || !blast.impulse.is_finite() || !blast.center.is_finite() {
        return;
    }
    let reaches = Region::around(blast.center, DVec3::splat(f64::from(radius)));
    for shown in sim.space.shown() {
        if shown.within.meets(&reaches) {
            around_in(sim, blast, shown.group);
        }
    }
}

/// What a blast does in one group.
fn around_in(sim: &mut Sim, blast: &Blast, group: Group) {
    let radius = blast.radius;
    let center = sim.space.local(group, blast.center);
    let bounds = Aabb::from_half_extents(center, Vector::splat(radius));
    let ignored = blast
        .ignore
        .and_then(|object| sim.owner_body.get(&object).copied());
    let mut near: Vec<RigidBodyHandle> = sim
        .broad_phase
        .as_query_pipeline(
            &DefaultQueryDispatcher,
            &sim.bodies,
            &sim.colliders,
            QueryFilter::only_dynamic().exclude_sensors(),
        )
        .intersect_aabb_conservative(bounds)
        .filter(|(_, collider)| {
            is_in(collider, group)
                && collider.collision_groups().memberships.bits() & blast.layers.0 != 0
        })
        .filter_map(|(_, collider)| collider.parent())
        .filter(|&body| Some(body) != ignored)
        .collect();
    // Once each, and woken in the same order in every run: the solver takes
    // them in the order they wake.
    near.sort_unstable_by_key(|body| body.into_raw_parts());
    near.dedup();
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

#[cfg(test)]
mod tests {
    use physics_api::world::LayerMask;

    use super::*;
    use crate::math::At;

    /// A blast wakes a sleeping pile, and each cube goes on against the next:
    /// the order they wake in shows in where they end up.
    #[test]
    fn a_blast_into_a_pile_comes_out_the_same_every_time() {
        let end = || {
            let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
            let floor = RigidBodyBuilder::fixed().build();
            let floor = sim.insert_at(&At::upright([0.0, -1.0, 0.0]), floor);
            sim.colliders.insert_with_parent(
                ColliderBuilder::cuboid(20.0, 1.0, 20.0),
                floor,
                &mut sim.bodies,
            );
            let cubes: Vec<_> = (0..27)
                .map(|i| {
                    let at = [i % 3, i / 9, i / 3 % 3].map(|n| f64::from(n) * 1.001);
                    let body = RigidBodyBuilder::dynamic().build();
                    let body = sim.insert_at(&At::upright([at[0], at[1] + 0.5, at[2]]), body);
                    let cube = ColliderBuilder::cuboid(0.5, 0.5, 0.5);
                    sim.colliders
                        .insert_with_parent(cube, body, &mut sim.bodies);
                    body
                })
                .collect();
            for _ in 0..240 {
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            sim.pushes.push(Pushed {
                asked: Asked::Blast(Blast {
                    center: DVec3::new(-1.0, 0.0, -0.5),
                    radius: 6.0,
                    impulse: 8.0,
                    layers: LayerMask::ALL,
                    ignore: None,
                }),
                seconds: 1.0 / 60.0,
            });
            for _ in 0..60 {
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            let ends = cubes.iter().map(|&body| *sim.bodies[body].position());
            ends.collect::<Vec<_>>()
        };
        let first = end();
        for _ in 0..7 {
            assert_eq!(end(), first);
        }
    }
}
