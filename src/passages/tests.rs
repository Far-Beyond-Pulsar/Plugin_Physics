use glam::{DQuat, DVec2, DVec3};
use pulsar_scenedb::Entity;
use pulsar_solids::{Opening, Passage};
use rapier3d::prelude::*;

use crate::math::At;
use crate::sim::Sim;

/// In at the origin going -Z, out at 10 m east going +X.
fn passage() -> Passage {
    let opening = |centre, turn| Opening {
        centre,
        turn,
        half: DVec2::new(1.0, 1.0),
    };
    Passage {
        entry: opening(DVec3::ZERO, DQuat::IDENTITY),
        exit: opening(
            DVec3::X * 10.0,
            DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2),
        ),
    }
}

/// A ball at `at` going -Z at 5 m/s, without gravity, after half a second.
fn thrown(at: [f64; 3]) -> (Sim, RigidBodyHandle, usize) {
    let mut sim = Sim::with_gravity([0.0; 3]);
    sim.passages = vec![passage()];
    let body = RigidBodyBuilder::dynamic()
        .linvel(Vector::new(0.0, 0.0, -5.0))
        .build();
    let handle = sim.insert_body(Entity::DANGLING, &At::upright(at), body);
    let ball = ColliderBuilder::ball(0.2).build();
    sim.colliders
        .insert_with_parent(ball, handle, &mut sim.bodies);
    let mut crossings = 0;
    for _ in 0..30 {
        crossings += sim.run(Vec::new(), 1.0 / 60.0).crossings.len();
    }
    (sim, handle, crossings)
}

#[test]
fn a_thrown_body_comes_out_of_the_other_end_once() {
    let (sim, handle, crossings) = thrown([0.0, 0.0, 1.0]);
    assert_eq!(crossings, 1);
    let body = &sim.bodies[handle];
    let at = sim.at(body).position;
    assert!(at.x > 10.5 && at.z.abs() < 0.01, "{at}");
    let velocity = body.linvel();
    assert!(
        velocity.abs_diff_eq(Vector::new(5.0, 0.0, 0.0), 0.05),
        "{velocity}"
    );
}

#[test]
fn a_body_that_passes_beside_the_opening_goes_on() {
    let (sim, handle, crossings) = thrown([1.5, 0.0, 1.0]);
    assert_eq!(crossings, 0);
    let at = sim.at(&sim.bodies[handle]).position;
    assert!((at.x - 1.5).abs() < 0.01 && at.z < -1.0, "{at}");
}
