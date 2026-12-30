//! What a collider that names a mesh file costs: building its shape, which
//! happens once for a file and scale, and stepping bodies that rest on it.
//!
//! cargo test --release -p physics_plugin mesh_bench -- --ignored --nocapture --test-threads=1
//!
//! The mesh is made here (a grid of the side its name says), so no plugin that
//! reads mesh files is needed and decoding one is not timed.

use std::time::Instant;

use engine_backend::scene::asset_geometry::{AssetGeometry, AssetGeometryRegistration};
use pulsar_scenedb::{Entity, World};
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::components::collider_asset;
use crate::math::{vector, At};
use crate::sim::{ColliderInfo, Sim};

const EXTENSION: &str = "benchgrid";
const STEP: f32 = 1.0 / 60.0;
/// Metres along each side of the grid.
const WIDTH: f32 = 100.0;

/// Cells along a side, from `<cells>.benchgrid`.
fn cells(path: &str) -> Option<u32> {
    path.strip_suffix(EXTENSION)?
        .strip_suffix('.')?
        .parse()
        .ok()
}

/// Gentle hills, so that no two neighbouring triangles lie in one plane.
fn grid(path: &str) -> Option<AssetGeometry> {
    let n = cells(path)?;
    let mut geometry = AssetGeometry::default();
    for z in 0..=n {
        for x in 0..=n {
            let at = |i: u32| (i as f32 / n as f32 - 0.5) * WIDTH;
            let (x, z) = (at(x), at(z));
            geometry
                .vertices
                .push([x, 0.2 * (x * 0.3).sin() * (z * 0.3).cos(), z]);
        }
    }
    let row = n + 1;
    for z in 0..n {
        for x in 0..n {
            let a = z * row + x;
            geometry.triangles.push([a, a + row, a + 1]);
            geometry.triangles.push([a + 1, a + row, a + row + 1]);
        }
    }
    Some(geometry)
}

fn version(path: &str) -> Option<u128> {
    cells(path).map(u128::from)
}

inventory::submit! {
    AssetGeometryRegistration {
        origin: pulsar_plugins::origin!(),
        extension: EXTENSION,
        version,
        read: grid,
    }
}

#[test]
#[ignore = "benchmark"]
fn building_a_shape_from_a_file() {
    for n in [32u32, 128, 512] {
        for hull in [false, true] {
            // A scale of its own each time, so that no run is answered from
            // the shapes already built.
            let mut times: Vec<f64> = (0..5)
                .map(|run| {
                    let scale = 1.0 + run as f32 * 0.001;
                    let path = format!("{n}.{EXTENSION}");
                    let start = Instant::now();
                    let shape = collider_asset::shape(&path, hull, [scale; 3]);
                    let took = start.elapsed().as_secs_f64() * 1e3;
                    assert!(shape.is_some(), "no shape");
                    took
                })
                .collect();
            times.sort_by(f64::total_cmp);
            let kind = if hull { "hull" } else { "triangle mesh" };
            println!("SHAPE {kind}, {} triangles: {:.3} ms", 2 * n * n, times[2]);
        }
    }
}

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

/// The median step of 1000 awake crates on `floor`, in milliseconds.
fn crates_on(floor: ColliderBuilder) -> f64 {
    let (mut sim, mut world) = (Sim::default(), World::new());
    let ground = world.spawn();
    collider(&mut sim, ground, floor);
    for i in 0..1000 {
        let at = [
            (i % 40) as f32 * 2.0 - 39.0,
            1.0,
            (i / 40) as f32 * 2.0 - 24.0,
        ];
        let object = world.spawn();
        let body = RigidBodyBuilder::dynamic().can_sleep(false).build();
        sim.insert_body(object, &At::upright(at.map(f64::from)), body);
        collider(&mut sim, object, ColliderBuilder::cuboid(0.5, 0.5, 0.5));
    }
    let frame = |sim: &mut Sim| {
        sim.run(Vec::new(), STEP);
        drop(sim.snapshot());
    };
    for _ in 0..240 {
        frame(&mut sim);
    }
    let mut times: Vec<f64> = (0..300)
        .map(|_| {
            let start = Instant::now();
            frame(&mut sim);
            start.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    let lowest = sim
        .owner_body
        .values()
        .map(|&body| sim.bodies[body].translation().y)
        .fold(f32::INFINITY, f32::min);
    assert!(lowest > 0.0, "a crate fell through: {lowest}");
    times.sort_by(f64::total_cmp);
    times[150]
}

#[test]
#[ignore = "benchmark"]
fn crates_resting_on_a_mesh() {
    let flat = ColliderBuilder::cuboid(WIDTH / 2.0, 0.5, WIDTH / 2.0)
        .translation(vector([0.0, -0.5, 0.0]));
    println!("STEP 1000 crates on a box: {:.4} ms", crates_on(flat));
    for n in [128u32, 512] {
        let path = format!("{n}.{EXTENSION}");
        let shape = collider_asset::shape(&path, false, [1.0; 3]).expect("a shape");
        let time = crates_on(ColliderBuilder::new(shape));
        println!("STEP 1000 crates on {} triangles: {time:.4} ms", 2 * n * n);
    }
}
