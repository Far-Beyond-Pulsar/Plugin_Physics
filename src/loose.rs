//! Bodies of other plugins that are no objects (the rocks of an asteroid
//! field, the pieces that broke off a terrain), where something moves near
//! them or they fall by themselves.
//!
//! They come from the engine's contract ([`pulsar_solids::loose`]), so physics
//! names no kind of them. A body enters the simulation when something that
//! moves comes near it and leaves it a while after nothing does. One that only
//! turns, or goes as its source said it would, moves nothing: a rock that was
//! hit takes in the rocks it flies towards, and those stay as they are until
//! it hits them.

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Weak};

use pulsar_scenedb::Entity;
use pulsar_solids::loose::{LooseBody, LooseId, LooseMoved, PlacedLoose, Skin, SolidCells, Weight};
use pulsar_solids::Everything;
use rapier3d::prelude::*;
use rayon::prelude::*;

use crate::assets::material::SurfaceType;
use crate::ground::{grown, is_ground, surface, Mover};
use crate::groups::DEFAULT_LAYER;
use crate::math::StableMap;
use crate::sim::{ColliderInfo, Sim};
use crate::space::Group;

/// The seconds of its motion for which what a body may meet is taken in, and
/// the metres around it beyond that.
const AHEAD_SECONDS: f32 = 0.5;
const AROUND: f64 = 2.0;
/// Metres of its next step along which a fast body already feels what it will
/// meet: 60 m/s is caught at 60 steps a second.
const FAST: f32 = 1.0;
/// Seconds a body stays with nothing near it.
const STAYS_SECONDS: f32 = 1.0;
/// Metres a second off what its source said, up to which a body moves nothing.
const STILL: f32 = 0.05;

/// A component's bodies.
struct Source {
    placed: PlacedLoose,
    cursor: u64,
}

struct Held {
    body: RigidBodyHandle,
    /// The velocity its source said.
    said: Vector,
    /// Seconds since something was near it.
    alone: f32,
}

type Key = (Entity, LooseId);

/// The loose bodies in a session's simulation.
#[derive(Default)]
pub struct Loose {
    sources: StableMap<Entity, Source>,
    held: StableMap<Key, Held>,
    /// The colliders made from cells and from parts of skins that are still
    /// shared, by their address and the size of a cell.
    cells: HashMap<(usize, u32), (Weak<SolidCells>, SharedShape)>,
    skins: HashMap<(usize, u32), (Weak<Skin>, Option<SharedShape>)>,
}

fn goes_elsewhere(sim: &Sim, held: &Held) -> bool {
    sim.bodies
        .get(held.body)
        .is_some_and(|body| !body.is_sleeping() && body.linvel().distance(held.said) > STILL)
}

fn weight(weight: &Weight) -> MassProperties {
    MassProperties::with_inertia_matrix(weight.centre, weight.mass, weight.inertia)
}

fn moved(sim: &Sim, id: LooseId, body: &RigidBody, left: bool) -> LooseMoved {
    LooseMoved {
        id,
        at: sim.at(body).into(),
        velocity: body.linvel(),
        spin: body.angvel(),
        rests: body.is_sleeping(),
        left,
    }
}

impl Loose {
    /// The scene's sources now.
    pub fn show(&mut self, sources: Vec<PlacedLoose>) {
        let there: HashSet<Entity> = sources.iter().map(|placed| placed.component).collect();
        self.sources
            .retain(|component, _| there.contains(component));
        for placed in sources {
            match self.sources.entry(placed.component) {
                Entry::Occupied(mut known) => {
                    let known = known.get_mut();
                    if !Arc::ptr_eq(&known.placed.source, &placed.source) {
                        known.cursor = 0;
                    }
                    known.placed = placed;
                }
                Entry::Vacant(new) => {
                    new.insert(Source { placed, cursor: 0 });
                }
            }
        }
    }

    /// The sources, for lines that go on past the bodies in the simulation.
    pub fn shown(&self) -> Vec<PlacedLoose> {
        self.sources.values().map(|s| s.placed.clone()).collect()
    }

    /// Bodies in the simulation.
    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.held.len()
    }

    /// Takes in what is near what moves, and lets go of what was alone for a
    /// while, before a run of `seconds`.
    pub fn follow(&mut self, sim: &mut Sim, seconds: f32) {
        if self.sources.is_empty() && self.held.is_empty() {
            return;
        }
        profiling::profile_scope!("Physics::Loose");
        self.hear_changes(sim);

        // Bodies are made in this order, which the solver goes by; the
        // sources say what is near in any order.
        let near = in_order(self.near(sim));
        for held in self.held.values_mut() {
            held.alone += seconds;
        }
        for key in near {
            if let Some(held) = self.held.get_mut(&key) {
                held.alone = 0.0;
            } else {
                self.take_in(sim, key);
            }
        }

        let alone: Vec<Key> = self
            .held
            .iter()
            .filter(|(_, held)| held.alone > STAYS_SECONDS)
            .map(|(key, _)| *key)
            .collect();
        for key in alone {
            self.let_go(sim, key);
        }
        self.cells.retain(|_, (of, _)| of.strong_count() > 0);
        self.skins.retain(|_, (of, _)| of.strong_count() > 0);
    }

    /// The bodies near what moves, and those that fall.
    fn near(&self, sim: &Sim) -> HashSet<Key> {
        let own: HashMap<RigidBodyHandle, Key> = self
            .held
            .iter()
            .map(|(key, held)| (held.body, *key))
            .collect();
        let mut near = HashSet::new();
        let mut found = Vec::new();
        for (&component, source) in &self.sources {
            source.placed.source.falling(&mut found);
            near.extend(found.drain(..).map(|id| (component, id)));
        }
        for (handle, body) in sim.bodies.iter() {
            if body.is_fixed()
                || !body.is_enabled()
                || is_ground(body.user_data)
                // Nothing that moves by itself is in a physics grid.
                || Group::of(body.user_data).is_grid()
            {
                continue;
            }
            if let Some(key) = own.get(&handle) {
                if !goes_elsewhere(sim, &self.held[key]) {
                    continue;
                }
                near.insert(*key);
            }
            let Some(mover) = Mover::of(sim, handle) else {
                continue;
            };
            let region = grown(mover.sweeps(AHEAD_SECONDS), AROUND);
            for (&component, source) in &self.sources {
                source.placed.source.near(&region, &mut found);
                near.extend(found.drain(..).map(|id| (component, id)));
            }
        }
        near
    }

    /// Reads again what changed.
    fn hear_changes(&mut self, sim: &mut Sim) {
        let mut changed = Vec::new();
        let mut again: HashSet<Key> = self
            .held
            .keys()
            .filter(|(component, _)| !self.sources.contains_key(component))
            .copied()
            .collect();
        for (&component, source) in &mut self.sources {
            source.cursor = source.placed.source.changes(source.cursor, &mut changed);
            if changed.contains(&LooseId::EVERYTHING) {
                again.extend(self.held.keys().filter(|key| key.0 == component));
            } else {
                again.extend(changed.iter().map(|&id| (component, id)));
            }
            changed.clear();
        }
        for key in in_order(again) {
            if let Some(held) = self.held.remove(&key) {
                sim.wake_around(held.body);
                take_out(sim, held.body);
                self.take_in(sim, key);
            }
        }
    }

    fn take_in(&mut self, sim: &mut Sim, key: Key) {
        let Some(placed) = self.sources.get(&key.0).map(|source| &source.placed) else {
            return;
        };
        let Some(loose) = placed.source.body(key.1) else {
            return;
        };
        let info = ColliderInfo {
            instance: placed.component,
            owner: placed.object,
            sensor: false,
            surface: SurfaceType::Default,
        };
        let shapes = self.shapes(&loose);
        if shapes.is_empty() {
            return;
        }
        let body = RigidBodyBuilder::dynamic()
            .linvel(loose.velocity)
            .angvel(loose.spin)
            .gravity_scale(loose.gravity)
            .linear_damping(loose.damping[0])
            .angular_damping(loose.damping[1])
            // A cell is small, and what falls far is fast.
            .soft_ccd_prediction(FAST)
            .build();
        let body = sim.insert_free(&loose.at.into(), body);
        for (n, shape) in shapes.into_iter().enumerate() {
            let collider =
                ColliderBuilder::new(shape).collision_groups(sim.layers.groups(DEFAULT_LAYER));
            // What others meet of it is its skin, if it has one. The first
            // has all the weight.
            let collider = if n == 0 {
                collider.mass_properties(weight(&loose.weight))
            } else {
                collider.density(0.0)
            };
            let collider = if n == 0 || n < loose.cells.skin.len() {
                collider.active_events(ActiveEvents::COLLISION_EVENTS)
            } else {
                collider
            };
            let collider =
                sim.colliders
                    .insert_with_parent(collider.build(), body, &mut sim.bodies);
            sim.collider_info.insert(collider, info);
        }
        self.held.insert(
            key,
            Held {
                body,
                said: loose.velocity,
                alone: 0.0,
            },
        );
    }

    /// What a body is met by: the parts of its skin, then its cells, which
    /// under a skin keep what got through it from going on. None of a body that
    /// has neither.
    fn shapes(&mut self, body: &LooseBody) -> Vec<SharedShape> {
        let of = |address: usize| (address, body.cell.to_bits());
        // Large ones take long: those not made yet are made side by side.
        let new: Vec<_> = body
            .cells
            .skin
            .iter()
            .filter(|part| !self.skins.contains_key(&of(Arc::as_ptr(part).addr())))
            .cloned()
            .collect();
        let made: Vec<_> = new
            .into_par_iter()
            .map(|part| {
                let vertices = part.vertices.iter().map(|v| *v * body.cell).collect();
                let shape = (!part.triangles.is_empty())
                    .then(|| surface(vertices, part.triangles.clone()))
                    .flatten();
                (
                    of(Arc::as_ptr(&part).addr()),
                    (Arc::downgrade(&part), shape),
                )
            })
            .collect();
        self.skins.extend(made);
        let parts = body.cells.skin.iter();
        let mut shapes: Vec<SharedShape> = parts
            .filter_map(|part| self.skins[&of(Arc::as_ptr(part).addr())].1.clone())
            .collect();
        if !body.cells.cells.is_empty() {
            let cells = self.cells.entry(of(Arc::as_ptr(&body.cells).addr()));
            let (_, shape) = cells.or_insert_with(|| {
                let shape = SharedShape::voxels(Vector::splat(body.cell), &body.cells.cells);
                (Arc::downgrade(&body.cells), shape)
            });
            shapes.push(shape.clone());
        }
        shapes
    }

    fn let_go(&mut self, sim: &mut Sim, key: Key) {
        let Some(held) = self.held.remove(&key) else {
            return;
        };
        if let (Some(source), Some(body)) = (self.sources.get(&key.0), sim.bodies.get(held.body)) {
            let last = moved(sim, key.1, body, true);
            source.placed.source.moved(&[last]);
        }
        take_out(sim, held.body);
    }

    /// Tells the sources where a run left their bodies.
    pub fn report(&self, sim: &Sim) {
        let mut reports = StableMap::<Entity, Vec<LooseMoved>>::default();
        for (key, held) in &self.held {
            if let Some(body) = sim.bodies.get(held.body) {
                let report = moved(sim, key.1, body, false);
                reports.entry(key.0).or_default().push(report);
            }
        }
        for (component, report) in reports {
            if let Some(source) = self.sources.get(&component) {
                source.placed.source.moved(&report);
            }
        }
    }
}

/// `keys` in an order of their own.
fn in_order(keys: HashSet<Key>) -> Vec<Key> {
    let mut keys: Vec<Key> = keys.into_iter().collect();
    keys.sort_unstable_by_key(|(component, id)| (component.bits(), *id));
    keys
}

/// Removes `body` and what is known of its collider.
fn take_out(sim: &mut Sim, handle: RigidBodyHandle) {
    let colliders: Vec<_> = sim
        .bodies
        .get(handle)
        .map(|body| body.colliders().to_vec())
        .unwrap_or_default();
    if let Some(body) = sim.bodies.get(handle) {
        sim.colliders.touch_body(body);
    }
    for collider in colliders {
        sim.forget_info(collider);
    }
    sim.remove(handle);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::At;
    use glam::{DVec3, IVec3, Mat3, Vec3};
    use pulsar_solids::loose::LooseSource;
    use pulsar_solids::{ChangeLog, Met, Placement, Ray, Region};
    use std::sync::Mutex;

    /// Cubes of 2 m in cells of half a metre, in a row along x.
    struct Row(Mutex<State>);

    struct State {
        falling: Vec<LooseId>,
        bodies: Vec<LooseBody>,
        inside: Vec<bool>,
        changes: ChangeLog<LooseId>,
    }

    fn cube(cells: i32) -> Arc<SolidCells> {
        let along = || -cells..cells;
        let cells = along()
            .flat_map(|x| along().flat_map(move |y| along().map(move |z| IVec3::new(x, y, z))))
            .collect();
        Arc::new(SolidCells {
            cells,
            skin: Vec::new(),
        })
    }

    /// A ball of 1 m radius in the same cells: its surface, and those of its
    /// cells that are whole.
    fn ball_of_skin() -> Arc<SolidCells> {
        const R: f32 = 2.0;
        let (rings, around) = (12, 24);
        let at = |ring: u32, n: u32| {
            let (out, up) = (ring as f32 / rings as f32 * std::f32::consts::PI).sin_cos();
            let (z, x) = (n as f32 / around as f32 * std::f32::consts::TAU).sin_cos();
            Vec3::new(x * out, up, z * out) * R
        };
        let mut skin = Skin {
            vertices: vec![Vec3::Y * R, Vec3::NEG_Y * R],
            triangles: Vec::new(),
        };
        for ring in 1..rings {
            skin.vertices.extend((0..around).map(|n| at(ring, n)));
        }
        let index = |ring: u32, n: u32| match ring {
            0 => 0,
            r if r == rings => 1,
            r => 2 + (r - 1) * around + n % around,
        };
        for ring in 0..rings {
            for n in 0..around {
                let [a, b, c, d] = [
                    index(ring, n),
                    index(ring, n + 1),
                    index(ring + 1, n + 1),
                    index(ring + 1, n),
                ];
                if ring > 0 {
                    skin.triangles.push([a, b, c]);
                }
                if ring + 1 < rings {
                    skin.triangles.push([a, c, d]);
                }
            }
        }
        for [a, b, c] in &skin.triangles {
            let [a, b, c] = [a, b, c].map(|i| skin.vertices[*i as usize]);
            assert!((b - a).cross(c - a).dot(a) > 0.0, "seen from outside");
        }
        let mut cells = cube(2).cells.clone();
        cells.retain(|c| (c.as_vec3() + 0.5).abs().length() + 0.87 <= R);
        Arc::new(SolidCells {
            cells,
            skin: vec![Arc::new(skin)],
        })
    }

    impl Row {
        fn new(at: &[f64]) -> Arc<Self> {
            Self::of(at, cube(2))
        }

        fn of(at: &[f64], cells: Arc<SolidCells>) -> Arc<Self> {
            let body = |&x: &f64| LooseBody {
                at: Placement {
                    position: DVec3::new(x, 0.0, 0.0),
                    ..Placement::IDENTITY
                },
                velocity: Vec3::ZERO,
                spin: Vec3::ZERO,
                gravity: 0.0,
                damping: [0.0; 2],
                weight: Weight {
                    mass: 8.0,
                    centre: Vec3::ZERO,
                    inertia: Mat3::from_diagonal(Vec3::splat(8.0 * 4.0 / 6.0)),
                },
                cells: cells.clone(),
                cell: 0.5,
            };
            Arc::new(Self(Mutex::new(State {
                falling: Vec::new(),
                bodies: at.iter().map(body).collect(),
                inside: vec![false; at.len()],
                changes: ChangeLog::default(),
            })))
        }

        fn x(&self, of: usize) -> f64 {
            self.0.lock().unwrap().bodies[of].at.position.x
        }

        fn inside(&self) -> Vec<bool> {
            self.0.lock().unwrap().inside.clone()
        }
    }

    impl LooseSource for Row {
        fn near(&self, region: &Region, out: &mut Vec<LooseId>) {
            for (id, body) in (0..).zip(&self.0.lock().unwrap().bodies) {
                if Region::around(body.at.position, DVec3::splat(1.0)).meets(region) {
                    out.push(LooseId(id));
                }
            }
        }

        fn falling(&self, out: &mut Vec<LooseId>) {
            out.extend(&self.0.lock().unwrap().falling);
        }

        fn body(&self, id: LooseId) -> Option<LooseBody> {
            self.0.lock().unwrap().bodies.get(id.0 as usize).cloned()
        }

        fn changes(&self, cursor: u64, out: &mut Vec<LooseId>) -> u64 {
            self.0.lock().unwrap().changes.since(cursor, out)
        }

        /// Of those along its way, a line meets the nearest one's side.
        fn raycast(&self, ray: &Ray) -> Option<(LooseId, Met)> {
            let sides = |(id, body): (u64, &LooseBody)| {
                let distance = (body.at.position.x - ray.from.x - 0.5) / ray.way.x;
                let met = Met {
                    distance,
                    normal: -DVec3::X,
                };
                (0.0..=ray.reach)
                    .contains(&distance)
                    .then_some((LooseId(id), met))
            };
            (0..)
                .zip(&self.0.lock().unwrap().bodies)
                .filter_map(sides)
                .min_by(|a, b| a.1.distance.total_cmp(&b.1.distance))
        }

        fn moved(&self, bodies: &[LooseMoved]) {
            let state = &mut *self.0.lock().unwrap();
            for moved in bodies {
                let body = &mut state.bodies[moved.id.0 as usize];
                body.at = moved.at;
                body.velocity = moved.velocity;
                body.spin = moved.spin;
                state.inside[moved.id.0 as usize] = !moved.left;
                if moved.rests {
                    state.falling.retain(|id| *id != moved.id);
                }
            }
        }
    }

    fn show(sim: &mut Sim, row: &Arc<Row>) {
        let component = Entity::from_bits(77);
        sim.loose.show(vec![PlacedLoose {
            component,
            object: Entity::from_bits(78),
            source: row.clone(),
        }]);
    }

    fn ball(sim: &mut Sim, x: f64, speed: f32) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic()
            .linvel(Vector::new(speed, 0.0, 0.0))
            .gravity_scale(0.0)
            .build();
        let body = sim.insert_at(&At::upright([x, 0.3, 0.2]), body);
        let collider = ColliderBuilder::ball(0.5).mass(8.0).build();
        sim.colliders
            .insert_with_parent(collider, body, &mut sim.bodies);
        body
    }

    fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * 60.0).round() as usize {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
    }

    /// A ray meets a body that no simulation has, and says whose it is.
    #[test]
    fn a_ray_meets_a_body_nothing_is_near() {
        let row = Row::new(&[300.0, 900.0]);
        let mut sim = Sim::default();
        show(&mut sim, &row);
        run(&mut sim, 0.02);
        assert_eq!(sim.loose.len(), 0);
        let snapshot = sim.snapshot().expect("there are bodies");
        let ray = physics_api::world::Ray::new(DVec3::ZERO, Vec3::X, 1_000.0);
        let filter = physics_api::world::Filter {
            only_dynamic: true,
            ..Default::default()
        };
        let hit = snapshot.raycast(&ray, &filter).expect("the first");
        assert_eq!(hit.distance, 299.5);
        assert_eq!(hit.object, Some(Entity::from_bits(78)));
        assert_eq!(hit.component, Some(Entity::from_bits(77)));
    }

    #[test]
    fn what_is_hit_moves_and_the_rest_stays_out() {
        let row = Row::new(&[10.0, 16.0, 300.0]);
        let mut sim = Sim::default();
        show(&mut sim, &row);
        run(&mut sim, 0.1);
        assert_eq!(sim.loose.len(), 0, "nothing moves");

        let ball = ball(&mut sim, 0.0, 6.0);
        run(&mut sim, 0.5);
        assert_eq!(sim.loose.len(), 0, "still far");
        run(&mut sim, 0.7);
        assert_eq!(row.inside(), [true, false, false]);
        assert_eq!(row.x(0), 10.0, "not hit yet");
        // Momentum goes on through the row: the second is hit by the first.
        run(&mut sim, 4.0);
        assert!(
            row.x(0) > 11.0 && row.x(1) > 17.0,
            "{} {}",
            row.x(0),
            row.x(1)
        );
        assert_eq!(row.x(2), 300.0);
        assert!(!row.inside()[2]);
        let momentum = sim.bodies[ball].linvel().x
            + row
                .0
                .lock()
                .unwrap()
                .bodies
                .iter()
                .map(|b| b.velocity.x)
                .sum::<f32>();
        assert!((momentum - 6.0).abs() < 0.05, "{momentum}");
    }

    #[test]
    fn what_is_alone_leaves_and_is_the_same_when_it_comes_back() {
        let row = Row::new(&[3.0]);
        row.0.lock().unwrap().bodies[0].spin = Vec3::new(0.0, 0.5, 0.0);
        let mut sim = Sim::default();
        show(&mut sim, &row);
        let ball = ball(&mut sim, 0.0, 0.0);
        run(&mut sim, 1.0);
        assert_eq!(row.inside(), [true]);
        let turned = row.0.lock().unwrap().bodies[0].at.rotation;
        assert!((turned.to_scaled_axis().y - 0.5).abs() < 0.02, "{turned:?}");
        sim.put(ball, &At::upright([-50.0, 0.0, 0.0]));
        run(&mut sim, STAYS_SECONDS + 0.1);
        assert_eq!((row.inside(), sim.loose.len()), (vec![false], 0));
        assert_eq!(row.x(0), 3.0, "only turned");
    }

    #[test]
    fn what_falls_is_in_until_it_lies_still() {
        let row = Row::new(&[0.0, 300.0]);
        {
            let state = &mut *row.0.lock().unwrap();
            state.falling.push(LooseId(0));
            state.bodies[0].gravity = 1.0;
        }
        let mut sim = Sim::default();
        let floor = RigidBodyBuilder::fixed().build();
        let floor = sim.insert_at(&At::upright([0.0, -5.0, 0.0]), floor);
        sim.colliders.insert_with_parent(
            ColliderBuilder::cuboid(5.0, 1.0, 5.0).build(),
            floor,
            &mut sim.bodies,
        );
        show(&mut sim, &row);
        run(&mut sim, 0.2);
        assert_eq!(row.inside(), [true, false], "nothing is near it");
        // Down 3 m, and still for the time it takes to sleep and to leave.
        run(&mut sim, 6.0);
        assert_eq!(row.inside(), [false, false]);
        let y = row.0.lock().unwrap().bodies[0].at.position.y;
        assert!((y + 3.0).abs() < 0.02, "{y}");
    }

    /// 80 m of flat ground 4 m down, of triangles `size` metres long.
    fn mesh_floor(size: f32, flags: TriMeshFlags) -> Collider {
        let side = (80.0 / size) as u32;
        let at = |i: u32| (i as f32).mul_add(size, -40.0);
        let (mut points, mut triangles) = (Vec::new(), Vec::new());
        for i in 0..(side + 1) * (side + 1) {
            let (x, z) = (i % (side + 1), i / (side + 1));
            points.push(Vector::new(at(x), -4.0, at(z)));
            if x < side && z < side {
                let below = i + side + 1;
                triangles.push([i, below, i + 1]);
                triangles.push([i + 1, below, below + 1]);
            }
        }
        let ground = ColliderBuilder::trimesh_with_flags(points, triangles, flags);
        ground.unwrap().density(0.0).build()
    }

    /// The ground is a mesh, and what falls has the edges of its cells and of
    /// the triangles under it.
    #[test]
    fn what_falls_lies_on_a_mesh_however_fast() {
        for (size, flags) in [
            (5.0, TriMeshFlags::empty()),
            (0.5, TriMeshFlags::FIX_INTERNAL_EDGES),
        ] {
            for velocity in [Vec3::ZERO, Vec3::NEG_Y * 50.0, Vec3::new(3.0, 0.0, 1.0)] {
                let row = Row::new(&[0.0]);
                {
                    let state = &mut *row.0.lock().unwrap();
                    state.falling.push(LooseId(0));
                    state.bodies[0].gravity = 1.0;
                    state.bodies[0].velocity = velocity;
                }
                let mut sim = Sim::default();
                sim.colliders
                    .insert(mesh_floor(size, flags), crate::space::Group::HOME);
                show(&mut sim, &row);
                run(&mut sim, 8.0);
                let at = row.0.lock().unwrap().bodies[0].at;
                // 2 m wide, so 3 m down, and lying on one of its faces.
                let y = at.position.y;
                assert!((y + 3.0).abs() < 0.03, "{size} {velocity}: {y}");
                assert_eq!(row.inside(), [false], "{size} {velocity}: still");
            }
        }
    }

    /// A body with a skin is met where that is, not at its cells: it lies on
    /// a mesh a radius up, however fast it came, and two bounce off each other
    /// a diameter apart.
    #[test]
    fn a_skin_is_what_is_met() {
        for velocity in [Vec3::ZERO, Vec3::NEG_Y * 50.0, Vec3::new(3.0, 0.0, 1.0)] {
            let row = Row::of(&[0.0], ball_of_skin());
            {
                let state = &mut *row.0.lock().unwrap();
                state.falling.push(LooseId(0));
                state.bodies[0].gravity = 1.0;
                state.bodies[0].damping = [0.5; 2];
                state.bodies[0].velocity = velocity;
            }
            let mut sim = Sim::default();
            sim.colliders.insert(
                mesh_floor(0.5, TriMeshFlags::FIX_INTERNAL_EDGES),
                crate::space::Group::HOME,
            );
            show(&mut sim, &row);
            run(&mut sim, 4.0);
            let y = row.0.lock().unwrap().bodies[0].at.position.y;
            // As far as the flat triangles of the ball are inside it.
            assert!((y + 3.0).abs() < 0.03, "{velocity}: {y}");
        }

        let row = Row::of(&[0.0, 6.0], ball_of_skin());
        {
            let state = &mut *row.0.lock().unwrap();
            state.falling.extend([LooseId(0), LooseId(1)]);
            state.bodies[0].velocity = Vec3::X * 5.0;
        }
        let mut sim = Sim::default();
        show(&mut sim, &row);
        let mut nearest = f64::MAX;
        for _ in 0..200 {
            run(&mut sim, 0.01);
            nearest = nearest.min(row.x(1) - row.x(0));
        }
        assert!((nearest - 2.0).abs() < 0.06, "{nearest}");
        let speeds = [0, 1].map(|n| row.0.lock().unwrap().bodies[n].velocity.x);
        assert!((speeds[0] + speeds[1] - 5.0).abs() < 0.05, "{speeds:?}");
        assert!(speeds[1] >= speeds[0], "{speeds:?}");
    }

    /// The cubes are pushed apart as they fall, so the order their bodies are
    /// made in shows in the last bits of where they end up.
    #[test]
    fn a_pile_comes_out_the_same_every_time() {
        let end = || {
            let at: Vec<f64> = (0..8).map(|i| f64::from(i) * 1.9 - 7.0).collect();
            let row = Row::new(&at);
            {
                let state = &mut *row.0.lock().unwrap();
                state.falling.extend((0..8).map(LooseId));
                state.bodies.iter_mut().for_each(|body| body.gravity = 1.0);
            }
            let mut sim = Sim::default();
            let floor = RigidBodyBuilder::fixed().build();
            let floor = sim.insert_at(&At::upright([0.0, -3.0, 0.0]), floor);
            sim.colliders.insert_with_parent(
                ColliderBuilder::cuboid(20.0, 1.0, 20.0).build(),
                floor,
                &mut sim.bodies,
            );
            show(&mut sim, &row);
            run(&mut sim, 1.0);
            let state = row.0.lock().unwrap();
            let ends = state.bodies.iter();
            ends.map(|body| (body.at.position, body.at.rotation))
                .collect::<Vec<_>>()
        };
        let first = end();
        for _ in 0..7 {
            assert_eq!(end(), first);
        }
    }

    #[test]
    fn a_body_that_changes_is_read_again() {
        let row = Row::new(&[3.0]);
        let mut sim = Sim::default();
        show(&mut sim, &row);
        // Towards its upper half, which is dug away.
        ball(&mut sim, 0.0, 0.0);
        run(&mut sim, 0.1);
        let mass = |sim: &Sim| {
            let held = sim.loose.held.values().next().unwrap();
            sim.bodies[held.body].mass()
        };
        assert_eq!(mass(&sim), 8.0);
        {
            let state = &mut *row.0.lock().unwrap();
            state.bodies[0].cells = cube(1);
            state.bodies[0].weight.mass = 1.0;
            state.changes.push(LooseId(0));
        }
        run(&mut sim, 0.1);
        assert_eq!((sim.loose.len(), mass(&sim)), (1, 1.0));
        sim.loose.show(Vec::new());
        run(&mut sim, 0.1);
        assert_eq!((sim.loose.len(), sim.collider_info.len()), (0, 0));
    }

    /// What it takes to let in the largest rock there is, 256 cells across.
    #[test]
    #[ignore = "benchmark"]
    fn what_a_large_skin_costs() {
        let side = 400u32;
        let at = |x: u32, z: u32| {
            let (up, turn) = (
                z as f32 / side as f32 * 3.1,
                x as f32 / side as f32 * std::f32::consts::TAU,
            );
            Vec3::new(up.sin() * turn.cos(), up.cos(), up.sin() * turn.sin()) * 128.0
        };
        let vertices: Vec<Vec3> = (0..side * side).map(|i| at(i % side, i / side)).collect();
        let triangles: Vec<[u32; 3]> = (0..side * (side - 1))
            .filter(|i| i % side + 1 < side)
            .flat_map(|i| [[i, i + 1, i + side], [i + 1, i + side + 1, i + side]])
            .collect();
        let count = triangles.len();
        let start = std::time::Instant::now();
        assert!(surface(vertices.clone(), triangles).is_some());
        println!("{count} triangles: {:?}", start.elapsed());
        let cells: Vec<IVec3> = vertices.iter().map(|v| v.as_ivec3()).collect();
        let start = std::time::Instant::now();
        SharedShape::voxels(Vector::splat(0.5), &cells);
        println!("{} cells: {:?}", cells.len(), start.elapsed());
    }
}
