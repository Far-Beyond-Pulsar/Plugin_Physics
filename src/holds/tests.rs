use super::*;
use crate::ground::tests::{body, run, scene};

fn cube() -> ColliderBuilder {
    ColliderBuilder::cuboid(0.25, 0.25, 0.25)
}

fn height(sim: &Sim, body: RigidBodyHandle) -> f64 {
    sim.at(&sim.bodies[body]).position.y
}

/// One body has no ground: it stays, and one far above goes on falling.
#[test]
fn only_what_lacks_ground_waits() {
    let (floor, mut sim) = scene();
    floor.load(true);
    let waits = body(&mut sim, [1.0, 0.5, 1.0], [2.0, -5.0, 0.0], cube());
    let falls = body(&mut sim, [500.0, 1000.0, 1.0], [0.0; 3], cube());
    let steps = sim.steps();
    run(&mut sim, 1.0);
    assert!(sim.steps() - steps >= 59, "every run steps");
    let fell = 1000.0 - height(&sim, falls);
    assert!((4.5..5.5).contains(&fell), "it fell {fell} m");
    assert_eq!(height(&sim, waits), 0.5);
    let there = &sim.bodies[waits];
    assert_eq!(there.linvel(), Vector::new(2.0, -5.0, 0.0), "as it went");
    assert_eq!(there.locked_axes(), LockedAxes::empty());

    floor.load(false);
    run(&mut sim, 2.0);
    let y = height(&sim, waits);
    assert!((y - 0.25).abs() < 0.02, "it lies at {y}");
    assert!(sim.bodies[waits].translation().x > 1.05, "it slid on");
}

/// A body that waits for longer than bodies come to rest in goes on after it.
#[test]
fn a_body_does_not_fall_asleep_while_it_waits() {
    let (floor, mut sim) = scene();
    floor.load(true);
    let waits = body(&mut sim, [1.0, 0.5, 1.0], [0.0; 3], cube());
    run(&mut sim, 5.0);
    floor.load(false);
    run(&mut sim, 1.0);
    let y = height(&sim, waits);
    assert!((y - 0.25).abs() < 0.02, "it lies at {y}");
}

/// What lies on a body that waits, and what is joined to one, waits too; what
/// falls on it later finds it as firm as ground.
#[test]
fn what_hangs_together_waits_together() {
    let (floor, mut sim) = scene();
    let low = body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], cube());
    let on_it = body(&mut sim, [1.0, 0.75, 1.0], [0.0; 3], cube());
    let joined = body(&mut sim, [1.0, 50.0, 3.0], [0.0; 3], cube());
    let joint = FixedJointBuilder::new().local_anchor1(Vector::new(0.0, 49.75, 2.0));
    sim.impulse_joints.insert(low, joined, joint, true);
    run(&mut sim, 0.2);
    // They go where there is nothing yet.
    floor.load(true);
    let all = [low, on_it, joined];
    for body in all {
        sim.bodies[body].set_linvel(Vector::new(200.0, 0.0, 0.0), true);
    }
    run(&mut sim, 0.1);
    let place = |sim: &Sim| all.map(|body| sim.at(&sim.bodies[body]).position);
    let held = place(&sim);
    let drops = body(&mut sim, [held[1].x as f32, 2.5, 1.0], [0.0; 3], cube());
    run(&mut sim, 1.0);
    for (was, is) in held.iter().zip(place(&sim)) {
        assert!(was.distance(is) < 1.0e-3, "{was} {is}");
    }
    assert!(height(&sim, drops) > held[1].y + 0.4, "it lies on them");
}

/// A character waits as a body does.
#[test]
fn a_character_waits_for_its_ground() {
    use crate::components::character_tests::Walker;
    let (floor, mut sim) = scene();
    floor.load(true);
    let mut world = pulsar_scenedb::World::new();
    let mut walker = Walker::new(&mut sim, &mut world, DVec3::new(1.0, 1.5, 1.0));
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    let y = walker.at.y;
    assert!((0.9..=1.5).contains(&y) && !walker.grounded, "it is at {y}");
    floor.load(false);
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    assert!(walker.grounded && walker.at.y > 0.5, "{}", walker.at);
}

/// What a run costs with 3000 bodies awake, while some of them wait.
///
/// cargo test --release -p physics_plugin what_waiting_costs -- --ignored --nocapture
#[test]
#[ignore = "benchmark"]
fn what_waiting_costs() {
    const BODIES: usize = 3000;
    for waiting in [0, 30, BODIES] {
        let (floor, mut sim) = scene();
        floor.load(true);
        for i in 0..BODIES {
            // The others fall far above it all the while.
            let y = if i < waiting { 0.5 } else { 1000.0 };
            let at = [(i % 60) as f32 * 2.0, y, (i / 60) as f32 * 2.0];
            body(&mut sim, at, [0.0; 3], cube());
        }
        run(&mut sim, 0.2);
        let mut times: Vec<f64> = (0..120)
            .map(|_| {
                let start = std::time::Instant::now();
                run(&mut sim, 1.01 / 60.0);
                start.elapsed().as_secs_f64() * 1e3
            })
            .collect();
        let stayed = sim.bodies.iter().filter(|(at, _)| height(&sim, *at) == 0.5);
        let held = stayed.count();
        times.sort_by(f64::total_cmp);
        println!(
            "HOLD {waiting} of {BODIES} wait ({held} stayed): median {:.3} ms, worst {:.3} ms",
            times[60], times[119]
        );
    }
}
