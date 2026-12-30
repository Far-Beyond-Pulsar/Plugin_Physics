//! What floats, sinks and drifts: the push of the scene's waters
//! ([`pulsar_liquids`]) on every body in them.
//!
//! A body is cut into cells once per shape. The cells under the surface push up
//! with the weight of the water they take the place of, each where it is, so a
//! crate rights itself and one with its load on a side lists. Water also slows
//! what moves through it, along each of the body's own axes by what it shows of
//! itself that way: a hull goes forward easily and hardly sideways.
//!
//! Both are taken at the end of a step instead of its start. The lift of
//! something light is hundreds of times its weight, and as a plain force would
//! throw it out of the water.
//!
//! Water that is simulated is told where the bodies in it are, by the same
//! cells, and makes room for them.

use std::collections::HashMap;
use std::sync::{Arc, Weak};

use pulsar_liquids::{Liquids, Solid, SolidPart, Wet};
use rapier3d::prelude::*;

use crate::math::single;
use crate::sim::Sim;
use crate::space::Group;

/// Cells along the longest side of a shape, and the most in all: a crate is
/// 4 x 4 x 4.
const ALONG: f32 = 4.0;

/// How much of the speed up or down of something at the surface goes into waves
/// in a second, and of its turning in the water. Nothing of it does when it is
/// all under.
const BOBBING: f32 = 1.5;
/// What sleeps in water wakes when that rises or falls by this, m, or flows
/// faster than this, m/s.
const RISES: f64 = 0.02;
const FLOWS: f64 = 0.4;
/// The drag of a blunt thing: the share of the water in its way that it takes
/// along.
const BLUNT: f32 = 1.0;

/// No cell is lower than this, m.
const LOWEST: f32 = 1.0e-4;

/// A part of a shape: where it is, in the shape's frame, and its volume, m³.
struct Cell {
    centre: Vector,
    volume: f32,
}

/// A shape's cells and their sides.
struct Cells {
    cells: Vec<Cell>,
    side: Vector,
}

impl Cells {
    fn of(shape: &dyn Shape) -> Self {
        let all = shape.mass_properties(1.0);
        let volume = all.mass();
        let bounds = shape.compute_local_aabb();
        let size = bounds.maxs - bounds.mins;
        let longest = size.max_element();
        let solid = volume > 1.0e-6 * size.element_product();
        if !(solid && volume.is_finite() && longest.is_finite()) {
            // A sheet or an open mesh takes no water's place.
            return Self {
                cells: Vec::new(),
                side: Vector::ZERO,
            };
        }
        let count = (size / longest * ALONG).ceil().max(Vector::ONE);
        let side = size / count;
        let count = count.to_array().map(|count| count as u32);
        let mut centres = Vec::new();
        for x in 0..count[0] {
            for y in 0..count[1] {
                for z in 0..count[2] {
                    let at = Vector::new(x as f32, y as f32, z as f32) + 0.5;
                    let centre = bounds.mins + at * side;
                    if shape.contains_local_point(centre) {
                        centres.push(centre);
                    }
                }
            }
        }
        if centres.is_empty() {
            centres.push(all.local_com);
        }
        // Together they have the shape's volume and are around its middle.
        let share = volume / centres.len() as f32;
        let middle = centres.iter().sum::<Vector>() / centres.len() as f32;
        let cells = centres.into_iter().map(|centre| Cell {
            centre: centre - middle + all.local_com,
            volume: share,
        });
        Self {
            cells: cells.collect(),
            side,
        }
    }
}

/// The scene's waters in a session's simulation.
#[derive(Default)]
pub struct Floating {
    pub waters: Liquids,
    /// How deep each body near water was when it was first seen asleep.
    asleep: HashMap<RigidBodyHandle, Option<f64>>,
    /// The cells of the shapes that were in water, by the shape's address.
    shapes: HashMap<usize, (Weak<dyn Shape>, Arc<Cells>)>,
}

/// What the water does to a body in one step.
#[derive(Default)]
struct Lift {
    /// N and N m, about the centre of mass.
    force: Vector,
    torque: Vector,
    /// The water it takes the place of: m³ and kg.
    volume: f32,
    mass: f32,
    /// The volume of all of it.
    whole: f32,
    /// How the water flows and which way is up, each by the volume in it.
    flow: Vector,
    up: Vector,
    /// How much less it is lifted for every metre it rises, N/m, and turned back
    /// for every radian about each axis: only what is at the surface.
    stiffness: f32,
    rights: Matrix,
}

/// A speed after a step in which it loses `share` of itself a second and
/// `drag` times its square, as it is at the step's end.
fn slowed(speed: f32, share: f32, drag: f32, seconds: f32) -> f32 {
    let (linear, square) = (1.0 + share * seconds, drag * seconds);
    // `square v² + linear v = speed`, without losing digits where it is small.
    2.0 * speed / (linear + (linear * linear + 4.0 * square * speed.abs()).sqrt())
}

impl Floating {
    /// The scene's waters now. What sleeps where they changed wakes.
    pub fn show(sim: &mut Sim, waters: Liquids) {
        if waters.is_empty() && sim.floating.waters.is_empty() {
            return;
        }
        let before = std::mem::take(&mut sim.floating.asleep);
        let (mut asleep, mut woken) = (HashMap::new(), Vec::new());
        for (handle, body) in sim.bodies.iter() {
            // The scene's waters are not in a physics grid.
            if !(body.is_dynamic() && body.is_sleeping()) || Group::of(body.user_data).is_grid() {
                continue;
            }
            let group = Group::of(body.user_data);
            let at = sim.space.world(group, body.center_of_mass());
            let known = before.get(&handle);
            let old = &sim.floating.waters;
            let reach = f64::from(reach(sim, body));
            if known.is_none() && !waters.is_near(at, reach) && !old.is_near(at, reach) {
                continue;
            }
            let wet = waters.at(at);
            let depth = wet.map(|wet| wet.depth);
            let was = known.copied();
            let was = was.unwrap_or_else(|| old.at(at).map(|wet| wet.depth));
            let moved = match (was, depth) {
                // What lies deep under waves does not feel them come and go.
                (Some(was), Some(is)) => (was - is).abs() > RISES && was.min(is) < reach,
                (was, is) => was.is_some() != is.is_some(),
            };
            let flows = wet.is_some_and(|wet| wet.depth > 0.0 && wet.flow.length() > FLOWS);
            if moved || flows {
                woken.push(handle);
            } else {
                asleep.insert(handle, was);
            }
        }
        sim.wake(woken.into_iter());
        sim.floating.asleep = asleep;
        sim.floating.waters = waters;
        Self::make_room(sim);
    }

    /// Tells simulated waters what stands in them.
    fn make_room(sim: &mut Sim) {
        let waters = sim.floating.waters.clone();
        for water in &waters.live {
            let mut floating = std::mem::take(&mut sim.floating);
            let bodies = sim.bodies.iter().map(|(_, body)| body);
            let solids = bodies
                .filter(|body| body.is_enabled() && !body.is_fixed())
                .filter(|body| !Group::of(body.user_data).is_grid())
                .filter(|body| {
                    let group = Group::of(body.user_data);
                    let at = sim.space.world(group, body.center_of_mass());
                    water.is_near(at, f64::from(reach(sim, body)))
                })
                .map(|body| floating.solid(sim, body))
                .collect();
            sim.floating = floating;
            waters.make_room(&**water, solids);
        }
    }

    /// `body` by its cells, as the world has it.
    fn solid(&mut self, sim: &Sim, body: &RigidBody) -> Solid {
        let group = Group::of(body.user_data);
        let mut parts = Vec::new();
        for collider in solid_colliders(sim, body) {
            let cells = self.cells(collider.shared_shape());
            let pose = *collider.position();
            let turned = Matrix::from_quat(pose.rotation);
            let half = (turned.abs() * cells.side * 0.5).as_dvec3();
            parts.extend(cells.cells.iter().map(|cell| SolidPart {
                centre: sim.space.world(group, pose.transform_point(cell.centre)),
                half,
                volume: f64::from(cell.volume),
            }));
        }
        parts
    }

    fn cells(&mut self, shape: &SharedShape) -> Arc<Cells> {
        let key = Arc::as_ptr(&shape.0).cast::<()>().addr();
        if let Some((known, cells)) = self.shapes.get(&key) {
            if known.strong_count() > 0 {
                return cells.clone();
            }
        }
        self.shapes.retain(|_, (known, _)| known.strong_count() > 0);
        let cells = Arc::new(Cells::of(&*shape.0));
        self.shapes
            .insert(key, (Arc::downgrade(&shape.0), cells.clone()));
        cells
    }

    /// The water's hold on `body`, before it moves.
    fn lift(&mut self, sim: &Sim, body: &RigidBody) -> Lift {
        let group = Group::of(body.user_data);
        let centre = body.center_of_mass();
        let pull = single(sim.gravity.at(sim.space.world(group, centre)));
        let mut lift = Lift::default();
        for collider in solid_colliders(sim, body) {
            let cells = self.cells(collider.shared_shape());
            let pose = *collider.position();
            let turned = Matrix::from_quat(pose.rotation);
            let places = cells
                .cells
                .iter()
                .map(|cell| pose.transform_point(cell.centre));
            let points: Vec<_> = places.map(|at| sim.space.world(group, at)).collect();
            let mut wet = vec![None; points.len()];
            self.waters.read(&points, &mut wet);
            for (cell, wet) in cells.cells.iter().zip(wet) {
                lift.whole += cell.volume;
                let at = pose.transform_point(cell.centre);
                let Some(wet) = wet else {
                    continue;
                };
                let up = single(wet.up);
                let height = (turned.transpose() * up).abs().dot(cells.side);
                let volume = cell.volume * under(&wet, height);
                if volume <= 0.0 {
                    continue;
                }
                let mass = volume * wet.density as f32;
                let force = -pull * mass;
                lift.force += force;
                lift.torque += (at - centre).cross(force);
                lift.volume += volume;
                lift.mass += mass;
                lift.flow += single(wet.flow) * volume;
                lift.up += up * volume;
                if volume < cell.volume {
                    let stiffness = force.length() / volume * cell.volume / height.max(LOWEST);
                    let turns = (at - centre).cross(up);
                    lift.stiffness += stiffness;
                    lift.rights +=
                        Matrix::from_cols(turns * turns.x, turns * turns.y, turns * turns.z)
                            * stiffness;
                }
            }
        }
        lift
    }

    /// Pushes everything in water for the next step of `seconds`.
    pub fn step(sim: &mut Sim, seconds: f32) {
        if sim.floating.waters.is_empty() {
            return;
        }
        profiling::profile_scope!("Physics::Floating");
        let awake: Vec<_> = sim.islands.active_bodies().collect();
        let mut floating = std::mem::take(&mut sim.floating);
        for handle in awake {
            let Some(body) = sim.bodies.get(handle).filter(|body| body.is_dynamic()) else {
                continue;
            };
            let group = Group::of(body.user_data);
            let at = sim.space.world(group, body.center_of_mass());
            if group.is_grid() || !floating.waters.is_near(at, f64::from(reach(sim, body))) {
                continue;
            }
            let lift = floating.lift(sim, body);
            if lift.volume > 0.0 && body.mass() > 0.0 {
                let pull = single(sim.gravity.at(at)) * body.gravity_scale();
                let (force, torque) = push(sim, body, &lift, pull, seconds);
                if force.is_finite() && torque.is_finite() {
                    sim.push(handle, force, false);
                    sim.twist(handle, torque);
                }
            }
        }
        sim.floating = floating;
    }
}

/// The colliders of `body` that take water's place.
fn solid_colliders<'a>(sim: &'a Sim, body: &'a RigidBody) -> impl Iterator<Item = &'a Collider> {
    let colliders = body.colliders().iter();
    colliders
        .filter_map(|&collider| sim.colliders.get(collider))
        .filter(|collider| collider.is_enabled() && !collider.is_sensor())
}

/// How much of a cell `height` high is under the surface.
fn under(wet: &Wet, height: f32) -> f32 {
    (wet.depth as f32 / height.max(LOWEST) + 0.5).clamp(0.0, 1.0)
}

/// How far from its centre of mass any of `body` may be, m.
fn reach(sim: &Sim, body: &RigidBody) -> f32 {
    let centre = body.center_of_mass();
    let colliders = body.colliders().iter();
    colliders
        .filter_map(|&collider| sim.colliders.get(collider))
        .map(|collider| {
            let bounds = collider.compute_aabb();
            bounds.center().distance(centre) + bounds.half_extents().length()
        })
        .fold(0.0, f32::max)
}

/// The force and the torque that bring `body` to where the lift, its weight and
/// the water in its way leave it at the end of a step.
fn push(sim: &Sim, body: &RigidBody, lift: &Lift, pull: Vector, seconds: f32) -> (Vector, Vector) {
    let mass = body.mass();
    let (flow, up) = (lift.flow / lift.volume, lift.up.normalize_or(Vector::Y));
    let wet = lift.volume / lift.whole;
    let turned = *body.rotation();

    // Its box, in its own axes: what it shows of itself along each.
    let half = own_half(sim, body);
    let shown = Vector::new(half.y * half.z, half.z * half.x, half.x * half.y) * 4.0 * wet;
    // A round thing shows less than its box.
    let fill = (lift.whole / (8.0 * half.element_product()).max(1.0e-9)).min(1.0);
    let density = lift.mass / lift.volume;
    let drag = 0.5 * density * BLUNT * fill;

    // As it would be after the step with nothing in its way, seen from the
    // water. Up and down it also makes waves, and has less lift the higher it
    // gets.
    let free = body.linvel() - flow + (pull + lift.force / mass) * seconds;
    let rise = free.dot(up);
    let waves = BOBBING * lift.mass / mass * (4.0 * (1.0 - wet)).min(1.0);
    let holds = waves + lift.stiffness * seconds / mass;
    let above = (turned.inverse() * up).abs().dot(shown);
    let rises = slowed(rise, holds, drag * above / mass, seconds);
    let own = turned.inverse() * (free - up * rise);
    let each = |axis: usize| slowed(own[axis], 0.0, drag * shown[axis] / mass, seconds);
    let then = turned * Vector::new(each(0), each(1), each(2)) + up * rises + flow;
    let force = (then - body.linvel()) * (mass / seconds) - pull * mass;

    // The same about each of its axes.
    let inertia = body.mass_properties().local_mprops.principal_inertia();
    let principal = turned
        * body
            .mass_properties()
            .local_mprops
            .principal_inertia_local_frame;
    let free = principal.inverse() * body.angvel()
        + principal.inverse() * lift.torque * seconds * invert(inertia);
    let round = half.length_squared() - half * half;
    let round = principal.inverse() * (turned * round);
    let each = |axis: usize| {
        // The water a turn takes along is all around it.
        let moved = lift.mass * round[axis].abs() / inertia[axis].max(1.0e-9);
        let about = principal * Vector::from(std::array::from_fn(|i| f32::from(i == axis)));
        let rights = about.dot(lift.rights * about).max(0.0) * seconds / inertia[axis].max(1.0e-9);
        slowed(
            free[axis],
            BOBBING * moved + rights,
            0.5 * BLUNT * moved,
            seconds,
        )
    };
    let then = Vector::new(each(0), each(1), each(2));
    let change = (then - principal.inverse() * body.angvel()) * inertia / seconds;
    (force, principal * change)
}

fn invert(v: Vector) -> Vector {
    v.to_array()
        .map(|v| if v > 0.0 { 1.0 / v } else { 0.0 })
        .into()
}

/// Half the sides of the box around all of `body`'s colliders, in its axes.
fn own_half(sim: &Sim, body: &RigidBody) -> Vector {
    let back = body.position().inverse();
    let mut bounds = Aabb::new_invalid();
    for &collider in body.colliders() {
        if let Some(collider) = sim.colliders.get(collider).filter(|c| !c.is_sensor()) {
            bounds.merge(
                &collider
                    .shape()
                    .compute_aabb(&(back * *collider.position())),
            );
        }
    }
    bounds.half_extents().max(Vector::splat(1.0e-3))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::At;
    use glam::DVec3;
    use pulsar_liquids::{Liquid, Pool, Surface};
    use pulsar_scenedb::Entity;

    const G: f32 = 9.81;
    /// What a cubic metre of fresh water weighs, kg.
    const FRESH: f64 = 1000.0;

    fn ocean(height: f64) -> Liquids {
        let water = Pool {
            object: Entity::DANGLING,
            liquid: Liquid::named("water"),
            surface: Surface::Flat(height),
            basin: None,
            flow: DVec3::ZERO,
            density: FRESH,
        };
        Liquids {
            still: vec![water],
            ..Liquids::default()
        }
    }

    fn sim(waters: Liquids) -> Sim {
        let mut sim = Sim::default();
        Floating::show(&mut sim, waters);
        sim
    }

    /// Something of `density` (kg/m³) at `at`.
    fn drop(sim: &mut Sim, shape: SharedShape, density: f32, at: [f64; 3]) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic().build();
        let body = sim.insert_free(&At::upright(at), body);
        let collider = ColliderBuilder::new(shape).density(density).build();
        sim.colliders
            .insert_with_parent(collider, body, &mut sim.bodies);
        body
    }

    fn cube() -> SharedShape {
        SharedShape::cuboid(0.5, 0.5, 0.5)
    }

    fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * 60.0) as u32 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
    }

    fn height(sim: &Sim, body: RigidBodyHandle) -> f64 {
        sim.at(&sim.bodies[body]).position.y
    }

    /// Archimedes: what floats is under as far as its share of the water's
    /// weight. From nothing (foam) to nearly water itself.
    #[test]
    fn what_is_lighter_than_water_floats_as_deep_as_it_weighs() {
        for density in [1.0f32, 100.0, 500.0, 900.0] {
            let mut sim = sim(ocean(0.0));
            let body = drop(&mut sim, cube(), density, [0.0, 1.0, 0.0]);
            let mut highest = f64::MIN;
            run(&mut sim, 1.0);
            for _ in 0..30 {
                run(&mut sim, 1.0);
                highest = highest.max(height(&sim, body));
            }
            let wanted = 0.5 - f64::from(density) / FRESH;
            let is = height(&sim, body);
            // It falls asleep over the last of its bobbing.
            assert!((is - wanted).abs() < 0.04, "{density}: {is} for {wanted}");
            assert!(highest < 1.0, "{density}: thrown out to {highest}");
            assert!(sim.bodies[body].is_sleeping(), "{density} lies still");
        }
    }

    #[test]
    fn what_is_heavier_sinks_no_faster_than_the_water_lets_it() {
        let mut sim = sim(ocean(0.0));
        let body = drop(&mut sim, cube(), 2500.0, [0.0, -2.0, 0.0]);
        run(&mut sim, 5.0);
        // Its weight in water is its drag: ½ ρ v² A = (2500 - 1000) g V.
        let fastest = (2.0 * 1.5 * G).sqrt();
        let falls = -sim.bodies[body].linvel().y;
        assert!((falls - fastest).abs() < 0.1, "{falls} for {fastest}");
    }

    /// Foam let go deep under water has a lift of a thousand times its weight.
    #[test]
    fn something_very_light_is_not_shot_out_of_the_water() {
        let mut sim = sim(ocean(0.0));
        let body = drop(&mut sim, cube(), 1.0, [0.0, -10.0, 0.0]);
        let (mut fastest, mut highest) = (0.0f32, f64::MIN);
        for _ in 0..600 {
            run(&mut sim, 1.0 / 60.0 + 1.0e-4);
            fastest = fastest.max(sim.bodies[body].linvel().length());
            highest = highest.max(height(&sim, body));
        }
        assert!(fastest > 2.0 && fastest < 6.0, "rose at {fastest}");
        assert!(highest < 2.5, "flew to {highest}");
    }

    #[test]
    fn a_plank_on_its_end_falls_over_and_lies_flat() {
        let mut sim = sim(ocean(0.0));
        let plank = SharedShape::cuboid(0.2, 2.0, 0.5);
        let body = drop(&mut sim, plank, 500.0, [0.0, 0.0, 0.0]);
        let tilt = Vector::new(0.05, 0.0, 0.0);
        sim.bodies[body].set_angvel(tilt, true);
        run(&mut sim, 30.0);
        let long = *sim.bodies[body].rotation() * Vector::Y;
        assert!(long.y.abs() < 0.05, "it stands: {long}");
        assert!(sim.bodies[body].is_sleeping());
    }

    #[test]
    fn a_hull_glides_forward_and_stops_sideways() {
        let gone = |way: Vector| {
            let mut sim = sim(ocean(0.0));
            let hull = SharedShape::cuboid(0.5, 0.3, 3.0);
            let body = drop(&mut sim, hull, 400.0, [0.0, 0.06, 0.0]);
            sim.bodies[body].set_linvel(way * 5.0, true);
            run(&mut sim, 3.0);
            sim.at(&sim.bodies[body]).position.length()
        };
        let (forward, sideways) = (gone(Vector::Z), gone(Vector::X));
        assert!(forward > 2.0 * sideways, "{forward} and {sideways}");
    }

    #[test]
    fn a_stream_takes_along_what_floats() {
        let mut waters = ocean(0.0);
        waters.still[0].flow = DVec3::new(2.0, 0.0, 0.0);
        let mut sim = sim(waters);
        let body = drop(&mut sim, cube(), 500.0, [0.0, 0.0, 0.0]);
        run(&mut sim, 20.0);
        let speed = sim.bodies[body].linvel();
        assert!((speed.x - 2.0).abs() < 0.2, "{speed}");
    }

    /// On every side of a planet a cube floats the same.
    #[test]
    fn a_round_sea_carries_on_all_its_sides() {
        use pulsar_gravity::{Gravity, Well};
        let radius = 2000.0;
        for side in [DVec3::X, DVec3::NEG_Y, DVec3::NEG_Z] {
            let mut waters = ocean(0.0);
            waters.still[0].surface = Surface::Round {
                centre: DVec3::ZERO,
                radius,
            };
            let mut sim = sim(waters);
            sim.pull(Gravity {
                level: DVec3::ZERO,
                wells: vec![Well {
                    object: Entity::DANGLING,
                    centre: DVec3::ZERO,
                    radius,
                    pull: 9.81,
                    reach: 4.0 * radius,
                }],
            });
            let at = (side * (radius + 1.0)).to_array();
            let body = drop(&mut sim, SharedShape::ball(0.5), 500.0, at);
            run(&mut sim, 30.0);
            let is = sim.at(&sim.bodies[body]).position;
            // A ball of half the water's density is half under.
            assert!((is.length() - radius).abs() < 0.03, "{side}: {is}");
            assert!((is.normalize() - side).length() < 1.0e-3, "{side}: {is}");
        }
    }

    #[test]
    fn what_floats_asleep_wakes_when_the_water_goes() {
        let mut sim = sim(ocean(0.0));
        let body = drop(&mut sim, cube(), 500.0, [0.0, 0.0, 0.0]);
        run(&mut sim, 20.0);
        assert!(sim.bodies[body].is_sleeping());
        Floating::show(&mut sim, ocean(-5.0));
        run(&mut sim, 10.0);
        assert!((height(&sim, body) + 5.0).abs() < 0.05);
        Floating::show(&mut sim, Liquids::default());
        run(&mut sim, 2.0);
        assert!(height(&sim, body) < -10.0);
    }

    /// Waves of one length that go along x: the sea of one moment.
    struct Rolls {
        high: f64,
        long: f64,
        seconds: f64,
    }

    impl Rolls {
        /// Deep water's: long ones go faster.
        fn phase(&self, x: f64) -> (f64, f64) {
            let way = std::f64::consts::TAU / self.long;
            let turns = (f64::from(G) * way).sqrt();
            (way * x - turns * self.seconds, turns)
        }

        fn height(&self, x: f64) -> f64 {
            self.high * self.phase(x).0.cos()
        }
    }

    impl pulsar_liquids::Waves for Rolls {
        fn highest(&self) -> f64 {
            self.high
        }

        fn read(&self, places: &[(DVec3, f64)], lifts: &mut [pulsar_liquids::Lift]) {
            for ((at, depth), lift) in places.iter().zip(lifts) {
                let (phase, turns) = self.phase(at.x);
                let down = (depth + self.height(at.x)).max(0.0);
                let share = (-std::f64::consts::TAU / self.long * down).exp();
                let goes = DVec3::new(phase.cos(), phase.sin(), 0.0);
                *lift = pulsar_liquids::Lift {
                    height: self.high * phase.cos() * share,
                    flow: goes * self.high * turns * share,
                };
            }
        }
    }

    fn rolling(seconds: f64) -> Liquids {
        let mut waters = ocean(0.0);
        let waves = Rolls {
            high: 1.0,
            long: 60.0,
            seconds,
        };
        waters.waves.push(pulsar_liquids::Swell {
            on: waters.still[0].clone(),
            waves: std::sync::Arc::new(waves),
        });
        waters
    }

    /// A raft on a long swell goes up and down with it and leans as it slopes, and is
    /// not carried off. A stone on the ground far below sleeps through it.
    #[test]
    fn a_raft_rides_the_swell() {
        let mut sim = sim(rolling(0.0));
        let shape = SharedShape::cuboid(2.0, 0.25, 2.0);
        let raft = drop(&mut sim, shape, 500.0, [0.0, 1.0, 0.0]);
        let floor = ColliderBuilder::cuboid(50.0, 1.0, 50.0).translation(Vector::Y * -41.0);
        sim.colliders.insert(floor, Group::HOME);
        let stone = drop(&mut sim, cube(), 2500.0, [0.0, -39.4, 0.0]);
        let (mut off, mut leans, mut rose) = (0.0f64, 0.0f32, (f64::MAX, f64::MIN));
        let mut slept = 0;
        for tick in 0..60 * 40 {
            let seconds = f64::from(tick) / 60.0;
            Floating::show(&mut sim, rolling(seconds));
            run(&mut sim, 1.0 / 60.0 + 1e-4);
            if seconds < 20.0 {
                continue;
            }
            slept += usize::from(sim.bodies[stone].is_sleeping());
            let at = sim.at(&sim.bodies[raft]).position;
            let swell = Rolls {
                high: 1.0,
                long: 60.0,
                seconds: seconds + 1.0 / 60.0,
            };
            off = off.max((at.y - swell.height(at.x)).abs());
            rose = (rose.0.min(at.y), rose.1.max(at.y));
            let up = sim.bodies[raft].rotation() * Vector::Y;
            leans = leans.max(up.x.abs());
        }
        // Its steepest is `tau * high / long`.
        let steepest = std::f32::consts::TAU / 60.0;
        println!("off by {off} m, from {rose:?}, leans {leans} of {steepest}");
        assert!(off < 0.15, "off by {off} m");
        assert!(rose.0 < -0.9 && rose.1 > 0.9, "{rose:?}");
        assert!((0.7..1.4).contains(&(leans / steepest)), "leans {leans}");
        assert!(slept > 1100, "the stone slept {slept} of 1200");
    }

    /// A raft of wood carries stone up to what it takes the place of.
    #[test]
    fn a_raft_carries_its_load() {
        let raft_with = |load: f32| {
            let mut sim = sim(ocean(0.0));
            let raft = SharedShape::cuboid(2.0, 0.25, 2.0);
            let raft = drop(&mut sim, raft, 500.0, [0.0, 0.1, 0.0]);
            let stone = SharedShape::cuboid(0.4, 0.4, 0.4);
            let stone = drop(&mut sim, stone, load / 0.512, [0.0, 0.8, 0.0]);
            run(&mut sim, 20.0);
            (height(&sim, raft), height(&sim, stone))
        };
        // 8 m³ of wood in the water, half of it free to carry 4 t; 4 m² a side.
        let (raft, stone) = raft_with(1000.0);
        let wanted = 0.25 - (4000.0 + 1000.0) / (FRESH * 16.0);
        assert!((raft - wanted).abs() < 0.04, "{raft} for {wanted}");
        assert!(stone > raft + 0.6, "on it");
        let (raft, _) = raft_with(6000.0);
        assert!(
            raft < -0.25 || raft > -0.2,
            "under, or it lost the stone: {raft}"
        );
    }

    #[test]
    fn a_shapes_cells_have_its_volume_and_middle() {
        let shapes = [
            cube(),
            SharedShape::ball(0.7),
            SharedShape::capsule_y(1.0, 0.3),
            SharedShape::cuboid(5.0, 0.02, 0.3),
            SharedShape::voxels(
                Vector::splat(0.5),
                &[IVector::ZERO, IVector::X, IVector::new(1, 1, 0)],
            ),
        ];
        for shape in shapes {
            let all = shape.mass_properties(1.0);
            let cells = Cells::of(&*shape.0);
            let volume: f32 = cells.cells.iter().map(|cell| cell.volume).sum();
            assert!((volume / all.mass() - 1.0).abs() < 1.0e-3);
            let middle: Vector = cells.cells.iter().map(|c| c.centre * c.volume).sum();
            assert!((middle / volume - all.local_com).length() < 1.0e-3);
            assert!(cells.cells.len() <= 64);
        }
        let sheet = SharedShape::trimesh(vec![Vector::X, Vector::Y, Vector::Z], vec![[0, 1, 2]]);
        assert!(Cells::of(&*sheet.unwrap().0).cells.is_empty());
    }
}
