//! What the write-back could cost with SceneDB's shared access, measured on a
//! component laid out like `Transform` (48 bytes, f64x3 + f32x3 + f32x3): a
//! `SharedCell` over a local type, so the numbers do not depend on the scene
//! model (see `.agents/PHYSICS_SHARED_ACCESS_PLAN.md`).
//! Each pass writes every entity once and then drains the journal cursor, as
//! the next frame's `read_moves` does. Nothing here changes what ships.
//!
//! cargo test --release -p physics_plugin shared_micro -- --ignored --nocapture --test-threads=1

use pulsar_scenedb::{ChangeRead, Entity, SharedCell, SharedPlain, SharedWorld, World};
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Xf {
    position: [f64; 3],
    rotation: [f32; 3],
    scale: [f32; 3],
}

// SAFETY: plain `Copy` data, no padding (24 + 12 + 12 bytes, align 8), no handles.
unsafe impl SharedPlain for Xf {}

fn value(i: usize, pass: usize) -> Xf {
    Xf {
        position: [pass as f64, i as f64, 0.0],
        rotation: [0.0; 3],
        scale: [1.0; 3],
    }
}

fn world(n: usize) -> (World, Vec<Entity>) {
    let mut world = World::new();
    let ids: Vec<Entity> = (0..n)
        .map(|i| {
            let e = world.spawn();
            world.insert(e, SharedCell::new(value(i, 0)));
            e
        })
        .collect();
    (world, ids)
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// ns per entity of a pass (write all, drain the cursor), median of `passes`,
/// and how many drains reported `Overflowed`.
fn run(n: usize, passes: usize, mut pass: impl FnMut(usize) -> bool) -> (f64, usize) {
    let mut times = Vec::new();
    let mut overflowed = 0;
    for p in 1..=passes + 1 {
        let t = Instant::now();
        if pass(p) {
            overflowed += 1;
        }
        if p > 1 {
            times.push(t.elapsed().as_secs_f64() * 1e9 / n as f64);
        }
    }
    (median(times), overflowed)
}

#[test]
#[ignore = "benchmark"]
fn shared_write_paths() {
    println!("ns per body per pass (write, then drain the journal), median of 9 passes; 'ovf' = passes whose drain reported Overflowed");
    println!(
        "{:>7} | {:>22} | {:>22} | {:>22} | {:>22} | {:>22}",
        "bodies",
        "get_mut, plain cursor",
        "view slot, plain",
        "view slot, coalesced",
        "write_many, coalesced",
        "4 threads, coalesced"
    );
    for n in [1_000usize, 10_000, 100_000] {
        let cell = |(ns, ovf): (f64, usize)| format!("{ns:>8.1} (ovf {ovf})");

        // A. today: exclusive get_mut, plain journal.
        let a = {
            let (mut w, ids) = world(n);
            let mut cursor = w.open_change_cursor::<SharedCell<Xf>>();
            let mut out = Vec::new();
            run(n, 9, |p| {
                for (i, &e) in ids.iter().enumerate() {
                    w.get_mut::<SharedCell<Xf>>(e).unwrap().set(value(i, p));
                }
                out.clear();
                w.read_changes(&mut cursor, &mut out) == ChangeRead::Overflowed
            })
        };
        // B. `shared_view` on the exclusive world (no gate), plain journal.
        let b = {
            let (mut w, ids) = world(n);
            let mut cursor = w.open_change_cursor::<SharedCell<Xf>>();
            let mut out = Vec::new();
            run(n, 9, |p| {
                {
                    let view = w.shared_view();
                    for (i, &e) in ids.iter().enumerate() {
                        view.write::<SharedCell<Xf>>(e, value(i, p)).unwrap();
                    }
                }
                out.clear();
                w.read_changes(&mut cursor, &mut out) == ChangeRead::Overflowed
            })
        };
        // C. same, coalesced cursor.
        let c = {
            let (mut w, ids) = world(n);
            let mut cursor = w.open_change_cursor_coalesced::<SharedCell<Xf>>();
            let mut out = Vec::new();
            run(n, 9, |p| {
                {
                    let view = w.shared_view();
                    for (i, &e) in ids.iter().enumerate() {
                        view.write::<SharedCell<Xf>>(e, value(i, p)).unwrap();
                    }
                }
                out.clear();
                w.read_changes(&mut cursor, &mut out) == ChangeRead::Overflowed
            })
        };
        // D. `write_many` through a SharedWorld, coalesced cursor, one thread.
        let d = {
            let (mut w, ids) = world(n);
            let mut cursor = w.open_change_cursor_coalesced::<SharedCell<Xf>>();
            let shared = SharedWorld::new(w);
            let mut out = Vec::new();
            run(n, 9, |p| {
                let items: Vec<(Entity, Xf)> = ids
                    .iter()
                    .enumerate()
                    .map(|(i, &e)| (e, value(i, p)))
                    .collect();
                shared.write_many::<SharedCell<Xf>>(&items);
                out.clear();
                shared.exclusive().read_changes(&mut cursor, &mut out) == ChangeRead::Overflowed
            })
        };
        // E. four threads, disjoint slices, `write_many`, coalesced cursor.
        let e = {
            let (mut w, ids) = world(n);
            let mut cursor = w.open_change_cursor_coalesced::<SharedCell<Xf>>();
            let shared = SharedWorld::new(w);
            let mut out = Vec::new();
            run(n, 9, |p| {
                let items: Vec<(Entity, Xf)> = ids
                    .iter()
                    .enumerate()
                    .map(|(i, &e)| (e, value(i, p)))
                    .collect();
                std::thread::scope(|s| {
                    for part in items.chunks(items.len().div_ceil(4)) {
                        let shared = &shared;
                        s.spawn(move || shared.write_many::<SharedCell<Xf>>(part));
                    }
                });
                out.clear();
                shared.exclusive().read_changes(&mut cursor, &mut out) == ChangeRead::Overflowed
            })
        };
        println!(
            "{n:>7} | {:>22} | {:>22} | {:>22} | {:>22} | {:>22}",
            cell(a),
            cell(b),
            cell(c),
            cell(d),
            cell(e)
        );
    }
}
