//! Benchmark of the game thread's half of a physics frame: writing the
//! simulation's results into SceneDB (`apply`), then reading back what that
//! wrote (`read_moves`, `read_parts`), for N moving bodies. No simulation
//! thread: the batch is made by hand, so the numbers are the SceneDB side
//! alone. `.agents/PHYSICS_SHARED_ACCESS_PLAN.md` quotes them.
//!
//! cargo test --release -p physics_plugin writeback_bench -- --ignored --nocapture --test-threads=1

use super::*;
use crate::components::RigidBodyComponent;
use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
use std::time::Instant;

struct Scene {
    world: World,
    bodies: Vec<(Entity, Entity)>,
    streams: Streams,
}

fn scene(n: usize) -> Scene {
    let mut world = World::new();
    let mut bodies = Vec::with_capacity(n);
    for i in 0..n {
        let owner = world.spawn();
        world.insert(
            owner,
            Transform::new(TransformValue {
                position: [i as f64, 0.0, 0.0],
                ..TransformValue::default()
            }),
        );
        let instance =
            attachments::spawn_instance(&mut world, owner, NewInstance::new("bench")).unwrap();
        world.insert(instance, RigidBodyComponent::default());
        bodies.push((owner, instance));
    }
    let mut streams = Streams::default();
    // First frame: opens the cursors and asks for a full read; drain it.
    let (moved, rescan) = read_moves(&world, &mut streams);
    let _ = read_parts(&mut world, &mut streams, &moved, &[], rescan);
    Scene {
        world,
        bodies,
        streams,
    }
}

fn write_back_of(name: &str) -> fn(&mut World, Part, &mut WriteCtx) {
    behaviors()
        .iter()
        .find(|b| b.name == name)
        .and_then(|b| b.write_back)
        .expect("the behavior has a write_back")
}

/// Mean milliseconds per frame of (write-back, read_moves, read_parts), and
/// the number of rows read_parts handed to the simulation per frame.
fn frame_costs(n: usize, frames: usize, legacy: bool) -> (f64, f64, f64, usize) {
    let mut s = scene(n);
    let write_back = write_back_of(crate::components::RIGID_BODY_BENCH_NAME);
    let (mut t_apply, mut t_moves, mut t_parts, mut rows) = (0.0, 0.0, 0.0, 0);
    for frame in 1..=frames {
        let batch = crate::components::bench_batch(&s.world, &s.bodies, frame as f32);
        let t = Instant::now();
        {
            let stale = |_: Entity| false;
            let mut ctx = WriteCtx {
                stale: &stale,
                written: &mut s.streams.self_writes,
                rides: &mut s.streams.rides,
                apart: &mut s.streams.apart,
                component_writes: &mut s.streams.self_component_writes,
            };
            write_back(&mut s.world, batch, &mut ctx);
        }
        if legacy {
            // Before phase 1: the driver knew nothing about its own component writes.
            s.streams.self_component_writes.clear();
        }
        t_apply += t.elapsed().as_secs_f64();
        let t = Instant::now();
        let (moved, rescan) = read_moves(&s.world, &mut s.streams);
        t_moves += t.elapsed().as_secs_f64();
        assert!(moved.is_empty(), "physics' own writes are not moves");
        let t = Instant::now();
        let parts = read_parts(&mut s.world, &mut s.streams, &moved, &[], rescan);
        t_parts += t.elapsed().as_secs_f64();
        for (_, part) in parts {
            rows += crate::components::bodies_told_of(part).len();
        }
    }
    let f = frames as f64;
    (
        t_apply / f * 1e3,
        t_moves / f * 1e3,
        t_parts / f * 1e3,
        rows / frames,
    )
}

#[test]
#[ignore = "benchmark"]
fn writeback_frame_cost() {
    println!("legacy = the driver re-reads physics' own velocity writes (before phase 1); new = phase 1. Rounds alternate, median of 5.");
    println!("bodies  frames | mode   |  apply ms  read_moves ms  read_parts ms | total ms | rows re-read/frame");
    for (n, frames) in [(1_000, 200), (10_000, 40), (100_000, 8)] {
        let mut legacy = Vec::new();
        let mut new = Vec::new();
        for _ in 0..5 {
            legacy.push(frame_costs(n, frames, true));
            new.push(frame_costs(n, frames, false));
        }
        for (label, mut runs) in [("legacy", legacy), ("new   ", new)] {
            runs.sort_by(|a, b| (a.0 + a.1 + a.2).total_cmp(&(b.0 + b.1 + b.2)));
            let (a, m, p, rows) = runs[runs.len() / 2];
            println!(
                "{n:>7} {frames:>6} | {label} | {a:>9.3} {m:>13.3} {p:>13.3} | {:>8.3} | {rows}",
                a + m + p
            );
        }
    }
}

/// One frame as `run` does it: apply a batch, then read what changed.
fn frame(s: &mut Scene, step: f32) -> Vec<Entity> {
    let write_back = write_back_of(crate::components::RIGID_BODY_BENCH_NAME);
    let batch = crate::components::bench_batch(&s.world, &s.bodies, step);
    let stale = |_: Entity| false;
    let mut ctx = WriteCtx {
        stale: &stale,
        written: &mut s.streams.self_writes,
        rides: &mut s.streams.rides,
        apart: &mut s.streams.apart,
        component_writes: &mut s.streams.self_component_writes,
    };
    write_back(&mut s.world, batch, &mut ctx);
    let (moved, rescan) = read_moves(&s.world, &mut s.streams);
    let parts = read_parts(&mut s.world, &mut s.streams, &moved, &[], rescan);
    let mut sent = Vec::new();
    for (_, part) in parts {
        sent.extend(crate::components::bodies_told_of(part));
    }
    sent
}

#[test]
fn the_simulations_own_write_back_is_not_sent_back_to_it() {
    let mut s = scene(16);
    assert!(frame(&mut s, 1.0).is_empty(), "nothing but physics wrote");
    assert!(frame(&mut s, 2.0).is_empty(), "nor the next frame");
}

#[test]
fn an_edit_made_in_the_same_frame_as_the_write_back_is_still_read() {
    let mut s = scene(16);
    assert!(frame(&mut s, 1.0).is_empty());
    let (_, edited) = s.bodies[5];
    // A script changes the mass between two runs; the run then writes the same
    // body's velocity too, so the component has two journal entries, one not ours.
    s.world.get_mut::<RigidBodyComponent>(edited).unwrap().mass = 7.0;
    let sent = frame(&mut s, 2.0);
    assert_eq!(sent, vec![edited], "only the edited body, and it is read");
    assert!(
        frame(&mut s, 3.0).is_empty(),
        "and the next frame is quiet again"
    );
}

#[test]
fn an_edit_that_changes_nothing_physics_wrote_is_read_too() {
    let mut s = scene(4);
    assert!(frame(&mut s, 1.0).is_empty());
    let (_, edited) = s.bodies[2];
    // Same value physics is about to write: still one foreign entry plus ours.
    s.world
        .get_mut::<RigidBodyComponent>(edited)
        .unwrap()
        .linear_velocity = [2.0, 0.0, 0.0];
    assert_eq!(frame(&mut s, 2.0), vec![edited]);
}

#[test]
fn an_object_that_is_moved_is_read_once() {
    let mut s = scene(16);
    let (object, _) = s.bodies[5];
    for x in [10.0, 20.0, 30.0] {
        let mut transform = s.world.get_mut::<Transform>(object).unwrap();
        transform.get_mut().position[0] = x;
    }
    let (moved, rescan) = read_moves(&s.world, &mut s.streams);
    assert_eq!((moved, rescan), (HashSet::from([object]), false));
    let (moved, rescan) = read_moves(&s.world, &mut s.streams);
    assert_eq!((moved, rescan), (HashSet::new(), false), "and not again");
}
