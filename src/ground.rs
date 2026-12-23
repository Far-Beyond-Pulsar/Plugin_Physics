//! The solid things of other plugins (a voxel terrain) as fixed colliders,
//! where bodies are.
//!
//! What is solid comes from the engine's contract ([`pulsar_solids`]): a
//! source cuts its surface into blocks and answers each as triangles, so
//! physics names no kind of ground. Only blocks near a dynamic body or a
//! character are colliders, so a planet costs what stands on it.
//!
//! Each body keeps the blocks around it, asked for again once it nears the
//! end of them; a sleeping body keeps its own. A block that changes keeps its
//! collider until the new surface is known, then the bodies near it wake. A
//! body never falls through ground that is still loading: the run waits
//! ([`Ground::ready`]).

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use glam::DVec3;
use pulsar_solids::{Block, BlockId, PlacedSource, Region, SolidSource, Surface};
use rapier3d::prelude::*;

use crate::groups::DEFAULT_LAYER;
use crate::math::metres;
use crate::sim::Sim;
use crate::space::{shift_collider, Group, Space};

/// The seconds of its motion for which a body's blocks are asked in advance,
/// and the metres around it beyond that.
const AHEAD_SECONDS: f32 = 0.25;
const AROUND: f64 = 1.0;

/// How close to a body, beyond what it moves in the run, ground must be known.
const TOUCH: f64 = 0.1;

/// How long the simulation waits, at most, for ground a body needs.
const MAX_WAIT_SECONDS: f32 = 30.0;

/// The sources of a scene, by registration name and their own id.
pub type Sources = Vec<(&'static str, PlacedSource)>;

/// A block, as this module names it: its source's place in
/// [`Ground::sources`], its own id and the group whose bodies it is there
/// for.
type Key = (u32, BlockId, Group);

struct Source {
    name: &'static str,
    id: u64,
    source: Arc<dyn SolidSource>,
    /// Which changes were heard.
    cursor: u64,
}

struct Held {
    bounds: Region,
    collider: Option<ColliderHandle>,
    /// The bodies near it.
    bodies: HashSet<RigidBodyHandle>,
    /// Its surface has been answered once.
    known: bool,
}

/// The blocks around a body.
struct Near {
    region: Region,
    blocks: Vec<Key>,
}

/// The ground around a session's bodies.
#[derive(Default)]
pub struct Ground {
    sources: HashMap<u32, Source>,
    next_source: u32,
    blocks: HashMap<Key, Held>,
    bodies: HashMap<RigidBodyHandle, Near>,
    /// Blocks to ask for: new ones and changed ones.
    asked: HashSet<Key>,
    /// What it collides with: ground is on the default layer.
    groups: InteractionGroups,
    waited: f32,
}

fn grown(region: Region, by: f64) -> Region {
    Region {
        min: region.min - by,
        max: region.max + by,
    }
}

/// Where `handle` may be within `seconds`; `None` when it collides with
/// nothing.
fn reach(sim: &Sim, handle: RigidBodyHandle, seconds: f32) -> Option<Region> {
    let body = sim.bodies.get(handle)?;
    let shift = sim.space.shift(Group::of(body.user_data));
    let mut reach: Option<Region> = None;
    for collider in body
        .colliders()
        .iter()
        .filter_map(|&c| sim.colliders.get(c))
    {
        if collider.is_sensor() || !collider.is_enabled() {
            continue;
        }
        let bounds = collider.compute_aabb();
        let (min, max) = (metres(bounds.mins) + shift, metres(bounds.maxs) + shift);
        reach = Some(reach.map_or(Region { min, max }, |r| Region {
            min: r.min.min(min),
            max: r.max.max(max),
        }));
    }
    // Gravity's share of the fall is inside the margins its callers add.
    let velocity = sim.walking.get(&handle).copied().unwrap_or(body.linvel());
    let moves = metres(velocity) * f64::from(seconds);
    reach.map(|r| Region {
        min: r.min + moves.min(DVec3::ZERO),
        max: r.max + moves.max(DVec3::ZERO),
    })
}

impl Ground {
    /// The scene's sources now.
    pub fn show(&mut self, sources: Sources) {
        for (name, placed) in &sources {
            let known = self
                .sources
                .values_mut()
                .find(|s| s.name == *name && s.id == placed.id);
            match known {
                Some(known) if Arc::ptr_eq(&known.source, &placed.source) => {}
                // Another one in its place: everything it holds changed.
                Some(known) => {
                    known.source = placed.source.clone();
                    known.cursor = 0;
                }
                None => {
                    self.sources.insert(
                        self.next_source,
                        Source {
                            name,
                            id: placed.id,
                            source: placed.source.clone(),
                            cursor: 0,
                        },
                    );
                    self.next_source += 1;
                    // Bodies look for its blocks too.
                    self.bodies
                        .values_mut()
                        .for_each(|near| near.region = NOWHERE);
                }
            }
        }
        self.sources.retain(|_, s| {
            sources
                .iter()
                .any(|(name, p)| s.name == *name && s.id == p.id)
        });
    }

    /// Bring the colliders up to what bodies are near, for a run of `seconds`.
    /// Whether every block a body may touch in it is known; the run waits
    /// while not.
    pub fn ready(&mut self, sim: &mut Sim, seconds: f32) -> bool {
        profiling::profile_scope!("Physics::Ground");
        if self.sources.is_empty() && self.blocks.is_empty() {
            return true;
        }
        self.dress(sim);
        self.hear_changes();
        self.follow(sim, seconds);
        self.drop_unused(sim);
        self.ask(sim);
        if self.asked.is_empty() || !self.lacks(sim, seconds) {
            self.waited = 0.0;
            return true;
        }
        if self.waited >= MAX_WAIT_SECONDS {
            return true;
        }
        self.waited += seconds;
        if self.waited >= MAX_WAIT_SECONDS {
            tracing::warn!(
                "physics goes on after {MAX_WAIT_SECONDS} s with ground still loading: a body \
                 may fall through it"
            );
        }
        self.waited >= MAX_WAIT_SECONDS
    }

    /// The project's layers may have changed.
    fn dress(&mut self, sim: &mut Sim) {
        let groups = sim.layers.groups(DEFAULT_LAYER);
        if groups == self.groups {
            return;
        }
        self.groups = groups;
        for handle in self.blocks.values().filter_map(|held| held.collider) {
            if let Some(collider) = sim.colliders.get_mut(handle) {
                collider.set_collision_groups(groups);
            }
        }
    }

    /// Blocks whose source changed there are asked for again.
    fn hear_changes(&mut self) {
        let mut changed = Vec::new();
        for (&at, source) in &mut self.sources {
            changed.clear();
            source.cursor = source.source.changes(source.cursor, &mut changed);
            if changed.is_empty() {
                continue;
            }
            let moved = changed.iter().any(|region| !region.min.is_finite());
            for (key, held) in self.blocks.iter().filter(|(key, _)| key.0 == at) {
                if changed.iter().any(|region| region.meets(&held.bounds)) {
                    self.asked.insert(*key);
                }
                // Its blocks may be elsewhere now.
                if moved {
                    for body in &held.bodies {
                        if let Some(near) = self.bodies.get_mut(body) {
                            near.region = NOWHERE;
                        }
                    }
                }
            }
        }
    }

    /// The blocks around the bodies that are awake.
    fn follow(&mut self, sim: &Sim, seconds: f32) {
        let gone: Vec<_> = self
            .bodies
            .keys()
            .filter(|&&handle| !needs_ground(sim, handle))
            .copied()
            .collect();
        for handle in gone {
            self.leave(handle);
        }
        let mut found = Vec::new();
        for (handle, body) in sim.bodies.iter() {
            let near = self.bodies.get(&handle).map(|near| near.region);
            if !needs_ground(sim, handle)
                || body.is_sleeping() && near.is_some_and(|r| r != NOWHERE)
            {
                continue;
            }
            let Some(now) = reach(sim, handle, seconds) else {
                self.leave(handle);
                continue;
            };
            if near.is_some_and(|near| near.holds(&grown(now, TOUCH))) {
                continue;
            }
            let region = reach(sim, handle, seconds.max(AHEAD_SECONDS))
                .map_or(now, |ahead| grown(ahead, AROUND));
            let mut blocks = Vec::new();
            for (&at, source) in &self.sources {
                found.clear();
                source.source.blocks(&region, &mut found);
                for &(id, bounds) in &found {
                    let key = (at, id, Group::of(body.user_data));
                    let held = self.blocks.entry(key).or_insert_with(|| {
                        self.asked.insert(key);
                        Held {
                            bounds,
                            collider: None,
                            bodies: HashSet::new(),
                            known: false,
                        }
                    });
                    held.bounds = bounds;
                    held.bodies.insert(handle);
                    blocks.push(key);
                }
            }
            let kept: HashSet<Key> = blocks.iter().copied().collect();
            if let Some(old) = self.bodies.insert(handle, Near { region, blocks }) {
                for key in old.blocks.iter().filter(|key| !kept.contains(*key)) {
                    if let Some(held) = self.blocks.get_mut(key) {
                        held.bodies.remove(&handle);
                    }
                }
            }
        }
    }

    fn leave(&mut self, handle: RigidBodyHandle) {
        for key in self
            .bodies
            .remove(&handle)
            .into_iter()
            .flat_map(|near| near.blocks)
        {
            if let Some(held) = self.blocks.get_mut(&key) {
                held.bodies.remove(&handle);
            }
        }
    }

    fn drop_unused(&mut self, sim: &mut Sim) {
        let Self {
            sources,
            blocks,
            asked,
            ..
        } = self;
        blocks.retain(|key, held| {
            let source_gone = !sources.contains_key(&key.0);
            if !source_gone && !held.bodies.is_empty() {
                return true;
            }
            asked.remove(key);
            if let Some(collider) = held.collider.take() {
                sim.remove_collider(collider);
            }
            if source_gone {
                sim.wake(held.bodies.iter().copied());
            }
            false
        });
    }

    /// Take the blocks that are known by now.
    fn ask(&mut self, sim: &mut Sim) {
        let Self {
            sources,
            blocks,
            asked,
            groups,
            ..
        } = self;
        asked.retain(|key| {
            let (Some(source), Some(held)) = (sources.get(&key.0), blocks.get_mut(key)) else {
                return false;
            };
            let surface = match source.source.block(key.1) {
                Block::Loading => return true,
                Block::Open => None,
                Block::Surface(surface) => Some(surface),
            };
            if let Some(old) = held.collider.take() {
                sim.remove_collider(old);
            }
            held.collider = surface.and_then(|surface| {
                let at = sim.space.local(key.2, surface.origin);
                let collider = collider(surface, at, *groups)?;
                Some(sim.colliders.insert(collider, key.2))
            });
            if std::mem::replace(&mut held.known, true) {
                sim.wake(held.bodies.iter().copied());
            }
            false
        });
    }

    /// Whether a body may touch, within `seconds`, a block not known yet.
    fn lacks(&self, sim: &Sim, seconds: f32) -> bool {
        self.asked
            .iter()
            .filter_map(|key| self.blocks.get(key))
            .filter(|held| !held.known)
            .any(|held| {
                held.bodies
                    .iter()
                    .filter_map(|&handle| reach(sim, handle, seconds))
                    .any(|reach| grown(reach, TOUCH).meets(&held.bounds))
            })
    }

    /// The bodies are in the groups they are in now; `last` is how it was.
    pub fn regroup(&mut self, sim: &mut Sim, last: &Space) {
        let group = |sim: &Sim, handle: &RigidBodyHandle| {
            sim.bodies
                .get(*handle)
                .map(|body| Group::of(body.user_data))
        };
        let asked = std::mem::take(&mut self.asked);
        for (key, held) in std::mem::take(&mut self.blocks) {
            // Bodies that share a block are near each other.
            let to = held.bodies.iter().find_map(|body| group(sim, body));
            let to = to.unwrap_or(key.2);
            if let Some(collider) = held.collider {
                let by = last.shift(key.2) - sim.space.shift(to);
                if to != key.2 || by != DVec3::ZERO {
                    shift_collider(sim, collider, to, by);
                }
            }
            let new = (key.0, key.1, to);
            if asked.contains(&key) {
                self.asked.insert(new);
            }
            match self.blocks.entry(new) {
                Entry::Vacant(entry) => drop(entry.insert(held)),
                // Two groups had it, and are one now.
                Entry::Occupied(mut entry) => {
                    let kept = entry.get_mut();
                    kept.bodies.extend(held.bodies);
                    kept.known |= held.known;
                    if kept.collider.is_none() {
                        kept.collider = held.collider;
                    } else if let Some(spare) = held.collider {
                        sim.remove_collider(spare);
                    }
                }
            }
        }
        for (body, near) in &mut self.bodies {
            if let Some(group) = group(sim, body) {
                near.blocks.iter_mut().for_each(|key| key.2 = group);
            }
        }
    }

    /// Blocks that are colliders now.
    #[cfg(test)]
    pub fn colliders(&self) -> usize {
        self.blocks
            .values()
            .filter(|held| held.collider.is_some())
            .count()
    }
}

/// What marks these colliders (`Collider::user_data`): they are no
/// component's.
pub const GROUND: u128 = 1;

pub fn is_ground(collider: &Collider) -> bool {
    collider.user_data & GROUND != 0
}

/// Where no body is.
const NOWHERE: Region = Region {
    min: DVec3::INFINITY,
    max: DVec3::NEG_INFINITY,
};

/// Dynamic bodies rest on ground and characters walk on it. Other kinematic
/// bodies go where they are told.
fn needs_ground(sim: &Sim, handle: RigidBodyHandle) -> bool {
    sim.bodies.get(handle).is_some_and(|body| {
        body.is_enabled() && (body.is_dynamic() || sim.walking.contains_key(&handle))
    })
}

fn collider(surface: Surface, at: Vector, groups: InteractionGroups) -> Option<Collider> {
    let Surface {
        vertices,
        triangles,
        ..
    } = surface;
    let vertices = vertices
        .into_iter()
        .map(|v| Vector::new(v.x, v.y, v.z))
        .collect();
    // No triangle's edge catches what slides over it into the next one.
    let flags = TriMeshFlags::FIX_INTERNAL_EDGES;
    match ColliderBuilder::trimesh_with_flags(vertices, triangles, flags) {
        Ok(builder) => Some(
            builder
                .translation(at)
                .collision_groups(groups)
                .user_data(GROUND)
                .build(),
        ),
        Err(error) => {
            tracing::warn!("a block of ground is no collider: {error}");
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;
    use pulsar_scenedb::Entity;
    use pulsar_solids::{ChangeLog, ColumnArea, SolidColumns};
    use std::sync::Mutex;

    const SIZE: f64 = 2.0;

    /// A floor at y = 0 in blocks of 2 m, with blocks taken out.
    #[derive(Default)]
    struct Floor(Mutex<FloorState>);

    #[derive(Default)]
    struct FloorState {
        loading: bool,
        holes: HashSet<[i32; 2]>,
        changes: ChangeLog,
        answered: usize,
    }

    fn bounds([x, z]: [i32; 2]) -> Region {
        let min = DVec3::new(f64::from(x) * SIZE, -0.5, f64::from(z) * SIZE);
        Region {
            min,
            max: min + DVec3::new(SIZE, 1.0, SIZE),
        }
    }

    impl Floor {
        fn dig(&self, at: [i32; 2]) {
            let mut state = self.0.lock().unwrap();
            state.holes.insert(at);
            state.changes.push(bounds(at));
        }
    }

    impl SolidSource for Floor {
        fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
            false
        }

        fn changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
            self.0.lock().unwrap().changes.since(cursor, out)
        }

        fn blocks(&self, region: &Region, out: &mut Vec<(BlockId, Region)>) {
            let cells = |axis: usize| {
                let cell = |v: f64| (v / SIZE).floor() as i32;
                cell(region.min[axis])..=cell(region.max[axis])
            };
            for x in cells(0) {
                for z in cells(2) {
                    if bounds([x, z]).meets(region) {
                        out.push((BlockId([x, z, 0, 0]), bounds([x, z])));
                    }
                }
            }
        }

        fn block(&self, BlockId([x, z, ..]): BlockId) -> Block {
            let mut state = self.0.lock().unwrap();
            if state.loading {
                return Block::Loading;
            }
            state.answered += 1;
            if state.holes.contains(&[x, z]) {
                return Block::Open;
            }
            let size = SIZE as f32;
            Block::Surface(Surface {
                origin: DVec3::new(f64::from(x) * SIZE, 0.0, f64::from(z) * SIZE),
                vertices: vec![
                    Vec3::ZERO,
                    Vec3::new(0.0, 0.0, size),
                    Vec3::new(size, 0.0, size),
                    Vec3::new(size, 0.0, 0.0),
                ],
                triangles: vec![[0, 1, 2], [0, 2, 3]],
            })
        }
    }

    fn scene() -> (Arc<Floor>, Sim) {
        let floor = Arc::new(Floor::default());
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        (floor, sim)
    }

    fn show(sim: &mut Sim, floor: &Arc<Floor>) {
        let source: Arc<dyn SolidSource> = floor.clone();
        sim.ground
            .show(vec![("floor", PlacedSource { id: 1, source })]);
    }

    fn body(
        sim: &mut Sim,
        at: [f32; 3],
        velocity: [f32; 3],
        shape: ColliderBuilder,
    ) -> RigidBodyHandle {
        use crate::math::{vector, At};
        let body = RigidBodyBuilder::dynamic().linvel(vector(velocity)).build();
        let at = At::upright(at.map(f64::from));
        let handle = sim.insert_body(Entity::DANGLING, &at, body);
        sim.colliders
            .insert_with_parent(shape.build(), handle, &mut sim.bodies);
        handle
    }

    fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * 60.0) as usize {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
    }

    fn at(sim: &Sim, body: RigidBodyHandle) -> Vector {
        sim.bodies[body].translation()
    }

    /// A body comes to rest on ground made only around it, which stays while
    /// it sleeps and opens under it when it is dug.
    #[test]
    fn a_body_rests_on_ground_until_it_is_dug() {
        let (floor, mut sim) = scene();
        let cube = body(
            &mut sim,
            [1.0, 3.0, 1.0],
            [0.0; 3],
            ColliderBuilder::cuboid(0.25, 0.25, 0.25),
        );
        run(&mut sim, 5.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
        assert!(sim.bodies[cube].is_sleeping());
        let around = sim.ground.colliders();
        assert!((1..=9).contains(&around), "{around} blocks");
        let answered = floor.0.lock().unwrap().answered;
        run(&mut sim, 1.0);
        assert_eq!(
            floor.0.lock().unwrap().answered,
            answered,
            "still ground is not asked again"
        );

        floor.dig([5, 5]);
        run(&mut sim, 0.1);
        assert!(sim.bodies[cube].is_sleeping(), "a change elsewhere");
        floor.dig([0, 0]);
        run(&mut sim, 1.0);
        assert!(at(&sim, cube).y < -1.0, "{}", at(&sim, cube));
        sim.ground.show(Vec::new());
        run(&mut sim, 0.1);
        assert_eq!(sim.ground.colliders(), 0);
    }

    /// Time stands still while the ground a body is about to touch loads, and
    /// not for ground it is far from.
    #[test]
    fn a_body_waits_for_ground_that_loads() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().loading = true;
        let cube = body(
            &mut sim,
            [1.0, 2.0, 1.0],
            [0.0; 3],
            ColliderBuilder::ball(0.25),
        );
        run(&mut sim, 3.0);
        let held = at(&sim, cube).y;
        assert!((0.0..1.5).contains(&held), "{held}");
        floor.0.lock().unwrap().loading = false;
        run(&mut sim, 3.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
    }

    /// Ground is on the default layer: a body whose layer does not meet it
    /// falls through, also when the project's table changes.
    #[test]
    fn ground_is_on_the_default_layer() {
        let (_floor, mut sim) = scene();
        let cube = body(
            &mut sim,
            [1.0, 0.3, 1.0],
            [0.0; 3],
            ColliderBuilder::ball(0.25),
        );
        run(&mut sim, 1.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));

        sim.layers = (&crate::groups::tests::table()).into();
        let layer = |sim: &mut Sim, name: &str| {
            let groups = sim.layers.groups(name);
            let collider = sim.bodies[cube].colliders()[0];
            sim.colliders
                .get_mut(collider)
                .unwrap()
                .set_collision_groups(groups);
            sim.wake(std::iter::once(cube));
        };
        layer(&mut sim, "World");
        run(&mut sim, 1.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
        layer(&mut sim, "Player");
        run(&mut sim, 1.0);
        assert!(at(&sim, cube).y < -1.0, "{}", at(&sim, cube));
    }

    /// A box slid over blocks is not caught by their seams. (Rapier holds a
    /// body that moves more than half its size a step at each collider it
    /// meets, for a part of that step.)
    #[test]
    fn a_box_slides_over_the_seams() {
        let (_floor, mut sim) = scene();
        let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25)
            .friction(0.0)
            .friction_combine_rule(CoefficientCombineRule::Min);
        let cube = body(&mut sim, [1.0, 0.26, 1.0], [4.0, 0.0, 0.3], shape);
        run(&mut sim, 4.0);
        let (place, speed) = (at(&sim, cube), sim.bodies[cube].linvel());
        assert!(
            (place.x - 17.0).abs() < 0.1 && (place.y - 0.25).abs() < 0.01,
            "{place}"
        );
        assert!(
            (speed.x - 4.0).abs() < 0.05 && speed.y.abs() < 0.05,
            "{speed}"
        );
    }
}
