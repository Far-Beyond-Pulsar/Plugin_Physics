//! What a fixed step costs with a few thousand bodies, and what drivers add.
//!
//! cargo test --release -p physics_plugin step_bench -- --ignored --nocapture --test-threads=1
//!
//! `a_step_without_drivers` uses nothing drivers brought, so it also compiles
//! in the plugin as it was before them: run the two builds in turn to compare.

use std::time::Instant;

use pulsar_scenedb::{Entity, World};
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::math::{vector, At};
use crate::sim::{ColliderInfo, Sim};

const STEP: f32 = 1.0 / 60.0;
const STACKS: usize = 1000;

fn collider(sim: &mut Sim, object: Entity, shape: ColliderBuilder) {
    let handle = match sim.owner_body.get(&object) {
        Some(&body) => sim
            .colliders
            .insert_with_parent(shape, body, &mut sim.bodies),
        None => sim.colliders.insert(shape, crate::space::Group::HOME),
    };
    let info = ColliderInfo {
        instance: object,
        owner: object,
        sensor: false,
        surface: SurfaceType::Concrete,
    };
    sim.collider_info.insert(handle, info);
}

/// Three thousand crates in stacks of three on one floor, come to rest; kept
/// awake with `awake`.
fn crates(awake: bool) -> (Sim, World) {
    let (mut sim, mut world) = (Sim::default(), World::new());
    let floor = ColliderBuilder::cuboid(200.0, 0.5, 200.0);
    let ground = world.spawn();
    collider(
        &mut sim,
        ground,
        floor.translation(vector([0.0, -0.5, 0.0])),
    );
    for i in 0..STACKS * 3 {
        let (stack, level) = (i / 3, i % 3);
        let (x, z) = ((stack % 40) as f32, (stack / 40) as f32);
        let at = [x * 3.0 - 60.0, 0.5 + level as f32 * 1.01, z * 3.0 - 90.0];
        let body = RigidBodyBuilder::dynamic();
        let object = world.spawn();
        sim.insert_body(
            object,
            &At::upright(at.map(f64::from)),
            body.can_sleep(!awake).build(),
        );
        collider(&mut sim, object, ColliderBuilder::cuboid(0.5, 0.5, 0.5));
    }
    for _ in 0..240 {
        frame(&mut sim);
    }
    (sim, world)
}

/// One step, as the simulation's thread does it for a frame of that length.
fn frame(sim: &mut Sim) {
    sim.run(Vec::new(), STEP);
    drop(sim.snapshot());
}

/// The median of `count` frames, in milliseconds.
fn median(sim: &mut Sim, count: usize) -> f64 {
    let mut times: Vec<f64> = (0..count)
        .map(|_| {
            let start = Instant::now();
            frame(sim);
            start.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    times.sort_by(f64::total_cmp);
    times[count / 2]
}

#[test]
#[ignore = "benchmark"]
fn a_step_without_drivers() {
    for awake in [true, false] {
        let (mut sim, _world) = crates(awake);
        let moving = sim.islands.active_bodies().count();
        let step = median(&mut sim, 600);
        println!("STEP {} bodies, {moving} awake: {step:.4} ms", STACKS * 3);
    }
}

mod driven {
    use std::sync::Arc;

    use glam::{Quat, Vec3};
    use physics_api::drive::{BodyDriver, Member, Step, StepPush, StepScene};
    use physics_api::world::{Filter, Placed, Shape};

    use super::*;

    /// Bodies on four swept wheels each.
    struct Cars {
        cars: Vec<Entity>,
        /// Not only asked.
        works: bool,
    }

    impl BodyDriver for Cars {
        fn name(&self) -> &'static str {
            "bench.cars"
        }
        fn members(&self, out: &mut Vec<Member>) {
            let member = |&object| Member { object, reach: 4.0 };
            out.extend(self.cars.iter().map(member));
        }
        fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>) {
            if !self.works {
                return;
            }
            let wheel = Shape::Cylinder {
                radius: 0.35,
                height: 0.25,
            };
            for &car in &self.cars {
                let body = scene.body(car).unwrap();
                let turn = body.rotation * Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
                let down = body.rotation * Vec3::NEG_Y;
                for (x, z) in [(-0.8, -1.3), (0.8, -1.3), (-0.8, 1.3), (0.8, 1.3)] {
                    let mount = body.position + (body.rotation * Vec3::new(x, 0.2, z)).as_dvec3();
                    let filter = Filter {
                        ignore: &[car],
                        ..Filter::default()
                    };
                    let placed = Placed::at(wheel, mount).rotated(turn);
                    let Some(hit) = scene.sweep(&placed, down, 0.6, &filter) else {
                        continue;
                    };
                    let speed = body.velocity_at(mount).dot(down);
                    let force = (0.6 - hit.distance) * 30000.0 + speed * 3000.0;
                    let push = -down * force.max(0.0) * step.seconds;
                    out.push(StepPush::at(car, push, hit.point));
                }
            }
        }
    }

    #[test]
    #[ignore = "benchmark"]
    fn fifty_driven_bodies() {
        let (mut sim, mut world) = crates(true);
        let cars: Vec<Entity> = (0..50)
            .map(|i| {
                let object = world.spawn();
                let at = [(i % 10) as f32 * 5.0, 0.7, 20.0 + (i / 10) as f32 * 6.0];
                let body = RigidBodyBuilder::dynamic();
                sim.insert_body(
                    object,
                    &At::upright(at.map(f64::from)),
                    body.can_sleep(false).build(),
                );
                let hull = ColliderBuilder::cuboid(0.9, 0.3, 2.0).density(280.0);
                collider(&mut sim, object, hull);
                object
            })
            .collect();
        let driver = |cars: &[Entity], works| -> Arc<dyn BodyDriver> {
            let cars = cars.to_vec();
            Arc::new(Cars { cars, works })
        };
        let kinds: [(&str, Vec<Arc<dyn BodyDriver>>); 4] = [
            ("no driver", Vec::new()),
            ("one that only looks on", vec![driver(&cars, false)]),
            ("one driving fifty", vec![driver(&cars, true)]),
            (
                "fifty driving one each",
                cars.chunks(1).map(|car| driver(car, true)).collect(),
            ),
        ];
        let mut times = [const { Vec::new() }; 4];
        for _ in 0..15 {
            for ((_, drivers), times) in kinds.iter().zip(&mut times) {
                sim.drivers.clone_from(drivers);
                // The cars rise onto their wheels, or sink.
                for _ in 0..90 {
                    frame(&mut sim);
                }
                times.push(median(&mut sim, 60));
            }
        }
        let height = |sim: &Sim| {
            let heights = cars.iter().map(|car| {
                let body = &sim.bodies[sim.owner_body[car]];
                body.translation().y
            });
            heights.fold(f32::INFINITY, f32::min)
        };
        println!("lowest car {:.2} m (0.3: on its belly)", height(&sim));
        for ((name, _), mut times) in kinds.iter().zip(times) {
            times.sort_by(f64::total_cmp);
            println!("STEP {name}: {:.4} ms", times[times.len() / 2]);
        }
    }
}
