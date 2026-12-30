//! Other plugins' drivers ([`physics_api::drive`]) in the simulation: before a
//! step each is shown the scene as it is, and then what they ask for is done.

use std::collections::HashMap;
use std::sync::Arc;

use glam::{Mat3, Quat, Vec3};
use physics_api::drive::{BodyDriver, BodyState, Member, Motion, Place, Step, StepPush, StepScene};
use physics_api::world::{Filter, Hit, LayerMask, Placed, Ray};
use pulsar_gravity::Gravity;
use pulsar_scenedb::Entity;
use pulsar_treads::soft::{Foot, Soft, SoftGrounds};
use rapier3d::prelude::*;

use crate::grids::Grids;
use crate::groups::Layers;
use crate::math::{array, vector, At};
use crate::queries::Snapshot;
use crate::sim::Sim;
use crate::space::{Group, Space};

/// The furthest from its body a driver is given ground, metres: a mistaken
/// reach must not make colliders of a whole terrain.
const MAX_REACH: f32 = 100.0;

/// Ask the drivers which bodies they drive, for the ground around them.
pub fn gather(sim: &mut Sim) {
    sim.reaches.clear();
    if sim.drivers.is_empty() {
        return;
    }
    let mut members = Vec::new();
    for driver in &sim.drivers {
        driver.members(&mut members);
    }
    for Member { object, reach } in members {
        let Some(&handle) = sim.owner_body.get(&object) else {
            continue;
        };
        let known = sim.reaches.entry(handle).or_insert(0.0);
        *known = known.max(reach.min(MAX_REACH));
    }
}

/// Let every driver push before a step of `seconds`.
pub fn drive(sim: &mut Sim, seconds: f32) {
    if sim.drivers.is_empty() {
        return;
    }
    profiling::profile_scope!("Physics::Drive");
    let (mut places, mut pushes) = (Vec::new(), Vec::new());
    show(sim, seconds, |drivers, step, scene| {
        for driver in drivers {
            driver.place(step, scene, &mut places);
        }
        if places.is_empty() {
            for driver in drivers {
                driver.step(step, scene, &mut pushes);
            }
        }
    });
    if !places.is_empty() {
        for to in &places {
            place(sim, to);
        }
        // The scene is another one now.
        show(sim, seconds, |drivers, step, scene| {
            for driver in drivers {
                driver.step(step, scene, &mut pushes);
            }
        });
    }
    for push in pushes {
        apply(sim, &push);
    }
    fall_first(sim, seconds);
    // One that comes to rest in this step moves in it.
    sim.touch_awake();
}

/// Show the drivers the scene as it is now.
fn show(sim: &mut Sim, seconds: f32, look: impl FnOnce(&[Arc<dyn BodyDriver>], &Step, &Scene)) {
    // What the last step moved, before the drivers look at it.
    sim.touch_awake();
    let snapshot = sim.scene();
    let step = Step {
        index: sim.steps(),
        seconds,
        gravity: sim.gravity.level.as_vec3(),
    };
    let scene = Scene {
        snapshot: &snapshot,
        bodies: &sim.bodies,
        space: &sim.space,
        owner_body: &sim.owner_body,
        walking: &sim.walking,
        grids: &sim.grids,
        layers: &sim.layers,
        soft: &sim.soft,
        gravity: &sim.gravity,
        joints: &sim.impulse_joints,
        seconds,
    };
    look(&sim.drivers, &step, &scene);
}

fn place(sim: &mut Sim, to: &Place) {
    let Some(&handle) = sim.owner_body.get(&to.object) else {
        return;
    };
    let is_dynamic = |body: &RigidBody| body.is_dynamic();
    let is_told = to.position.is_finite()
        && to.rotation.is_normalized()
        && to.linear.is_finite()
        && to.angular.is_finite();
    if !is_told || !sim.bodies.get(handle).is_some_and(is_dynamic) {
        return;
    }
    let [x, y, z, w] = to.rotation.to_array();
    let at = At {
        position: to.position,
        rotation: Rotation::from_xyzw(x, y, z, w),
    };
    sim.put(handle, &at);
    if let Some(body) = sim.bodies.get_mut(handle) {
        let group = Group::of(body.user_data);
        let linear = sim.space.into_axes(group, vector(to.linear.to_array()));
        let angular = sim.space.into_axes(group, vector(to.angular.to_array()));
        body.set_linvel(linear, true);
        body.set_angvel(angular, true);
    }
}

fn apply(sim: &mut Sim, push: &StepPush) {
    let body = sim
        .owner_body
        .get(&push.object)
        .and_then(|&handle| sim.bodies.get_mut(handle));
    let Some(body) = body.filter(|body| body.is_dynamic()) else {
        return;
    };
    if body.is_sleeping() && !push.wake {
        return;
    }
    // One number that is not one would spread to everything it touches.
    if !push.impulse.is_finite()
        || !push.twist.is_finite()
        || push.point.is_some_and(|point| !point.is_finite())
    {
        return;
    }
    let group = Group::of(body.user_data);
    let impulse = sim.space.into_axes(group, vector(push.impulse.to_array()));
    let twist = sim.space.into_axes(group, vector(push.twist.to_array()));
    match push.point {
        Some(point) => {
            let point = sim.space.local(group, point);
            body.apply_impulse_at_point(impulse, point, push.wake);
        }
        None => body.apply_impulse(impulse, push.wake),
    }
    body.apply_torque_impulse(twist, push.wake);
}

/// Gives the driven bodies this step's gravity at once, as they got their
/// pushes. The solver gives it bit by bit while they move: what a driver holds
/// up exactly then rose first and fell back, and a car parked on a hill crept
/// up it.
fn fall_first(sim: &mut Sim, seconds: f32) {
    let mut driven: Vec<_> = sim.reaches.keys().copied().collect();
    driven.sort_unstable_by_key(|body| body.into_raw_parts());
    for handle in driven {
        let Some(body) = sim.bodies.get(handle) else {
            continue;
        };
        if !body.is_dynamic() || body.is_sleeping() {
            continue;
        }
        let pull = sim.pull_at(Group::of(body.user_data), body.center_of_mass());
        let weight = pull * (body.mass() * body.gravity_scale());
        sim.push(handle, -weight, false);
        if let Some(body) = sim.bodies.get_mut(handle) {
            body.apply_impulse(weight * seconds, false);
        }
    }
}

/// The simulation between two steps.
struct Scene<'a> {
    snapshot: &'a Snapshot,
    bodies: &'a RigidBodySet,
    space: &'a Space,
    owner_body: &'a HashMap<Entity, RigidBodyHandle>,
    walking: &'a HashMap<RigidBodyHandle, Vector>,
    grids: &'a Grids,
    layers: &'a Layers,
    soft: &'a SoftGrounds,
    gravity: &'a Gravity,
    joints: &'a ImpulseJointSet,
    seconds: f32,
}

fn vec3(v: Vector) -> Vec3 {
    Vec3::from_array(array(v))
}

fn quat(q: &Rotation) -> Quat {
    Quat::from_xyzw(q.x, q.y, q.z, q.w)
}

impl Scene<'_> {
    /// How a body that goes where it is put moves in the coming step.
    fn carried(&self, handle: RigidBodyHandle, body: &RigidBody) -> (Vec3, Vec3) {
        if let Some(&velocity) = self.walking.get(&handle) {
            return (vec3(velocity), Vec3::ZERO);
        }
        let (now, next) = (body.position(), body.next_position());
        let center = body.mass_properties().local_mprops.local_com;
        let moved = vec3(*next * center) - vec3(*now * center);
        let turned = quat(&next.rotation) * quat(&now.rotation).inverse();
        // The short way round.
        let turned = if turned.w < 0.0 { -turned } else { turned };
        (moved / self.seconds, turned.to_scaled_axis() / self.seconds)
    }
}

impl StepScene for Scene<'_> {
    fn body(&self, object: Entity) -> Option<BodyState> {
        let &handle = self.owner_body.get(&object)?;
        let body = self.bodies.get(handle)?;
        let motion = match body.body_type() {
            RigidBodyType::Dynamic => Motion::Dynamic,
            RigidBodyType::Fixed => Motion::Fixed,
            _ => Motion::Moved,
        };
        let (linear, angular) = match motion {
            Motion::Dynamic => (vec3(body.linvel()), vec3(body.angvel())),
            Motion::Moved => self.carried(handle, body),
            Motion::Fixed => (Vec3::ZERO, Vec3::ZERO),
        };
        let (mass, inverse_inertia) = if motion == Motion::Dynamic {
            let i = &body.mass_properties().effective_world_inv_inertia;
            let columns = [
                Vec3::new(i.m11, i.m12, i.m13),
                Vec3::new(i.m12, i.m22, i.m23),
                Vec3::new(i.m13, i.m23, i.m33),
            ];
            let [x, y, z] = columns;
            (body.mass(), Mat3::from_cols(x, y, z))
        } else {
            (0.0, Mat3::ZERO)
        };
        let group = Group::of(body.user_data);
        // In the world's axes; in a grid, velocities stay relative to it.
        let (linear, angular, inverse_inertia) = if group.is_grid() {
            let turn = quat(&self.space.turn(group));
            let axes = Mat3::from_quat(turn);
            (
                turn * linear,
                turn * angular,
                axes * inverse_inertia * axes.transpose(),
            )
        } else {
            (linear, angular, inverse_inertia)
        };
        Some(BodyState {
            position: self.space.world(group, body.translation()),
            rotation: quat(&(self.space.turn(group) * *body.rotation())),
            center_of_mass: self.space.world(group, body.center_of_mass()),
            linear,
            angular,
            mass,
            inverse_inertia,
            motion,
            asleep: body.is_sleeping(),
        })
    }

    fn frame_gravity(&self, object: Entity) -> Option<Vec3> {
        let body = self.bodies.get(*self.owner_body.get(&object)?)?;
        let group = Group::of(body.user_data);
        group.is_grid().then(|| {
            let pull = self.grids.pull(self.space, group, body.center_of_mass());
            quat(&self.space.turn(group)) * vec3(pull)
        })
    }

    fn is_free(&self, object: Entity) -> bool {
        let Some(&handle) = self.owner_body.get(&object) else {
            return false;
        };
        let body = self.bodies.get(handle);
        body.is_some_and(|body| !Group::of(body.user_data).is_grid())
            && self.joints.attached_joints(handle).next().is_none()
    }

    fn layers(&self, names: &str) -> LayerMask {
        // A name the project lacks is reported where it is written.
        self.layers.mask(names, |_| {})
    }

    fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit> {
        self.snapshot.raycast(ray, filter)
    }

    fn sweep(&self, shape: &Placed, direction: Vec3, length: f32, filter: &Filter) -> Option<Hit> {
        self.snapshot.sweep(shape, direction, length, filter)
    }

    fn soft(&self, foot: &Foot, filter: &Filter) -> Option<Soft> {
        // Up is away from what pulls there, whichever way the ground faces.
        let is_open = || {
            let up = self.gravity.up(foot.place);
            let up = up.map_or(foot.normal, |up| up.as_vec3());
            self.snapshot.is_open(foot.place, up, filter)
        };
        self.soft.at(foot, &is_open)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use glam::DVec3;
    use physics_api::drive::BodyDriver;
    use physics_api::world::Shape;
    use pulsar_scenedb::World;

    use super::*;
    use crate::assets::material::SurfaceType;
    use crate::sim::{ColliderInfo, Weight};

    const STEP: f32 = 1.0 / 60.0;

    /// A driver that does what a test says.
    struct Does<F>(&'static str, F);

    impl<F: Fn(&Step, &dyn StepScene, &mut Vec<StepPush>) + Send + Sync> BodyDriver for Does<F> {
        fn name(&self) -> &'static str {
            self.0
        }
        fn members(&self, _: &mut Vec<Member>) {}
        fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>) {
            self.1(step, scene, out);
        }
    }

    fn does(
        name: &'static str,
        act: impl Fn(&Step, &dyn StepScene, &mut Vec<StepPush>) + Send + Sync + 'static,
    ) -> Arc<dyn BodyDriver> {
        Arc::new(Does(name, act))
    }

    /// What a driver of a test saw.
    fn seen<T: Send + 'static>() -> (Arc<Mutex<Vec<T>>>, Arc<Mutex<Vec<T>>>) {
        let seen = Arc::new(Mutex::new(Vec::new()));
        (seen.clone(), seen)
    }

    fn objects<const N: usize>() -> [Entity; N] {
        let mut world = World::new();
        std::array::from_fn(|_| world.spawn())
    }

    /// A collider of `object`, as its component makes it.
    fn collider(sim: &mut Sim, object: Entity, shape: ColliderBuilder) -> ColliderHandle {
        let handle = match sim.owner_body.get(&object) {
            Some(&body) => sim
                .colliders
                .insert_with_parent(shape, body, &mut sim.bodies),
            None => sim.colliders.insert(shape, Group::HOME),
        };
        let info = ColliderInfo {
            instance: object,
            owner: object,
            sensor: false,
            surface: SurfaceType::Asphalt,
        };
        sim.collider_info.insert(handle, info);
        handle
    }

    /// A ball of radius 0.5 and `mass` at `at`.
    fn ball(sim: &mut Sim, object: Entity, at: [f32; 3], mass: f32) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic();
        let handle = sim.insert_body(object, &At::upright(at.map(f64::from)), body.build());
        collider(sim, object, ColliderBuilder::ball(0.5));
        let weight = Weight {
            mass,
            ..Weight::default()
        };
        sim.set_weight(handle, weight);
        handle
    }

    fn floor(sim: &mut Sim, object: Entity) {
        let slab = ColliderBuilder::cuboid(50.0, 0.5, 50.0);
        collider(sim, object, slab.translation(vector([0.0, -0.5, 0.0])));
    }

    fn run(sim: &mut Sim, steps: usize) {
        for _ in 0..steps {
            sim.run(Vec::new(), STEP);
        }
    }

    #[test]
    fn a_driver_is_asked_once_a_step() {
        let mut sim = Sim::with_gravity([0.0, -3.0, 0.0]);
        let (steps, seen) = seen();
        sim.drivers = vec![does("steps", move |step, _, _| {
            seen.lock().unwrap().push(*step);
        })];
        // Half a step more, so the sum of three does not fall short of them.
        sim.run(Vec::new(), 3.5 * STEP);
        sim.run(Vec::new(), STEP);
        let steps = steps.lock().unwrap();
        let expected = |index| Step {
            index,
            seconds: STEP,
            gravity: Vec3::Y * -3.0,
        };
        assert_eq!(*steps, [0, 1, 2, 3].map(expected));
    }

    #[test]
    fn a_steady_impulse_is_a_force() {
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [object] = objects();
        let body = ball(&mut sim, object, [0.0; 3], 4.0);
        let force = Vec3::new(20.0, 0.0, -8.0);
        sim.drivers = vec![does("force", move |step, _, out| {
            out.push(StepPush::on(object, force * step.seconds));
        })];
        run(&mut sim, 60);
        let speed = vec3(sim.bodies[body].linvel());
        assert!((speed - force / 4.0).length() < 1.0e-3, "{speed}");
    }

    #[test]
    fn a_push_off_the_centre_turns_the_body_as_it_says_it_turns() {
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [object] = objects();
        let body = ball(&mut sim, object, [100.0, 0.0, 0.0], 4.0);
        let (states, seen) = seen();
        let (arm, impulse, twist) = (Vec3::X * 0.5, Vec3::Y * 2.0, Vec3::X * 0.1);
        sim.drivers = vec![does("hit", move |step, scene, out| {
            let state = scene.body(object).unwrap();
            if step.index == 0 {
                let point = state.center_of_mass + arm.as_dvec3();
                out.push(StepPush::at(object, impulse, point).twisting(twist));
                out.push(StepPush::on(object, Vec3::NAN));
            }
            seen.lock().unwrap().push(state);
        })];
        run(&mut sim, 1);
        let state = states.lock().unwrap()[0];
        assert_eq!((state.mass, state.motion), (4.0, Motion::Dynamic));
        // 2/5 m r².
        assert!((state.inverse_inertia.x_axis.x - 1.0 / 0.4).abs() < 1.0e-3);
        let spin = state.inverse_inertia * (arm.cross(impulse) + twist);
        let turned = vec3(sim.bodies[body].angvel());
        assert!((turned - spin).length() < 1.0e-3, "{turned} {spin}");
    }

    /// On a planet far from the level's origin a driver sees the body where it
    /// is, to the millimetre, its rays meet it, and a push acts at its point.
    #[test]
    fn a_driver_far_from_the_origin_works_as_near_it() {
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [object] = objects();
        let place = DVec3::new(1.2e7, -3.4e6, 8.1e6);
        let body = RigidBodyBuilder::dynamic();
        let body = sim.insert_body(object, &At::upright(place), body.build());
        collider(&mut sim, object, ColliderBuilder::ball(0.5));
        let (states, seen) = seen();
        sim.drivers = vec![does("hit", move |step, scene, out| {
            let state = scene.body(object).unwrap();
            let ray = Ray::new(place + DVec3::Y * 5.0, Vec3::NEG_Y, 10.0);
            let hit = scene.raycast(&ray, &Filter::default()).unwrap();
            if step.index == 0 {
                let point = state.center_of_mass + DVec3::X * 0.5;
                out.push(StepPush::at(object, Vec3::Y * 0.01, point));
            }
            seen.lock().unwrap().push((state, hit.distance));
        })];
        run(&mut sim, 1);
        let (state, distance) = states.lock().unwrap()[0];
        assert!(state.position.distance(place) < 1.0e-3, "{state:?}");
        assert!((distance - 4.5).abs() < 1.0e-3, "{distance}");
        let spin = state.inverse_inertia * Vec3::Z * 0.005;
        let turned = vec3(sim.bodies[body].angvel());
        assert!(
            (turned - spin).length() < 1.0e-3 * spin.length().max(1.0),
            "{turned} {spin}"
        );
    }

    /// What another machine says of a body holds before anyone looks at it.
    #[test]
    fn a_body_is_where_a_driver_places_it() {
        struct Places(Entity, Arc<Mutex<Vec<BodyState>>>);
        impl BodyDriver for Places {
            fn name(&self) -> &'static str {
                "places"
            }
            fn members(&self, _: &mut Vec<Member>) {}
            fn place(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<Place>) {
                assert!(scene.is_free(self.0));
                let to = Place {
                    object: self.0,
                    position: DVec3::new(5.0, 1.0, 0.0),
                    rotation: Quat::from_rotation_y(1.0),
                    linear: Vec3::X * 6.0,
                    angular: Vec3::Y,
                };
                match step.index {
                    1 => out.push(to),
                    2 => out.push(Place {
                        position: DVec3::NAN,
                        ..to
                    }),
                    _ => {}
                }
            }
            fn step(&self, _: &Step, scene: &dyn StepScene, _: &mut Vec<StepPush>) {
                self.1.lock().unwrap().push(scene.body(self.0).unwrap());
                let above = DVec3::new(5.0, 5.0, 0.0);
                let ray = Ray::new(above, Vec3::NEG_Y, 10.0);
                let hit = scene.raycast(&ray, &Filter::default());
                let there = self.1.lock().unwrap().len() > 1;
                assert_eq!(hit.is_some(), there, "its colliders come with it");
            }
        }
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [object] = objects();
        ball(&mut sim, object, [0.0; 3], 1.0);
        let (states, seen) = seen();
        sim.drivers = vec![Arc::new(Places(object, seen))];
        run(&mut sim, 3);
        let states = states.lock().unwrap();
        assert_eq!(states[0].position, DVec3::ZERO);
        assert_eq!(states[1].position, DVec3::new(5.0, 1.0, 0.0));
        assert!(states[1].rotation.angle_between(Quat::from_rotation_y(1.0)) < 1.0e-3);
        assert_eq!(
            (states[1].linear, states[1].angular),
            (Vec3::X * 6.0, Vec3::Y)
        );
        assert!((states[2].position.x - 5.1).abs() < 1.0e-4, "{states:?}");
    }

    /// Neither sees the other's push of the same step.
    #[test]
    fn the_order_of_drivers_does_not_matter() {
        let speeds = [false, true].map(|swapped| {
            let mut sim = Sim::with_gravity([0.0; 3]);
            let [object] = objects();
            let body = ball(&mut sim, object, [0.0; 3], 1.0);
            let push = does("push", move |_, scene, out| {
                let speed = scene.body(object).unwrap().linear;
                out.push(StepPush::on(object, Vec3::X + speed * 0.25));
            });
            let slow = does("slow", move |_, scene, out| {
                let speed = scene.body(object).unwrap().linear;
                out.push(StepPush::on(object, speed * -0.5));
            });
            sim.drivers = vec![push, slow];
            if swapped {
                sim.drivers.reverse();
            }
            run(&mut sim, 3);
            sim.bodies[body].linvel()
        });
        // 1, then 1 + 1 + 0.25 - 0.5, then that + 1 - 0.4375.
        assert_eq!(speeds.map(|v| v.x), [2.3125; 2]);
    }

    #[test]
    fn a_body_held_up_without_waking_it_comes_to_rest_and_stays() {
        let mut sim = Sim::with_gravity([0.0, -10.0, 0.0]);
        let [object] = objects();
        let body = ball(&mut sim, object, [0.0, 5.0, 0.0], 2.0);
        let hold = |wake| {
            does("hold", move |step, _, out| {
                let weight = Vec3::Y * 20.0 * step.seconds;
                out.push(StepPush::on(object, weight).waking(wake));
            })
        };
        sim.drivers = vec![hold(false)];
        run(&mut sim, 300);
        assert!(sim.bodies[body].is_sleeping());
        let rests = sim.bodies[body].translation();
        assert!((rests.y - 5.0).abs() < 0.05, "{rests}");
        run(&mut sim, 60);
        assert!(sim.bodies[body].is_sleeping());
        assert_eq!(sim.bodies[body].translation(), rests);

        sim.drivers = vec![hold(true)];
        run(&mut sim, 2);
        assert!(!sim.bodies[body].is_sleeping());
    }

    /// A driver's rays find what this run brought and what the last step
    /// moved, and the game's snapshot comes out of the run as ever.
    #[test]
    fn a_step_shows_the_scene_as_it_is() {
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [ground, moving] = objects();
        floor(&mut sim, ground);
        let body = RigidBodyBuilder::dynamic().linvel(vector([0.0, 6.0, 0.0]));
        sim.insert_body(moving, &At::upright([0.0, 5.0, 0.0]), body.build());
        collider(&mut sim, moving, ColliderBuilder::ball(0.5));
        let (hits, seen) = seen();
        sim.drivers = vec![does("look", move |_, scene, _| {
            let ray = Ray::new(DVec3::Y * 20.0, Vec3::NEG_Y, 30.0);
            let first = scene.raycast(&ray, &Filter::default()).unwrap();
            let filter = Filter {
                ignore: &[moving],
                ..Filter::default()
            };
            let under = scene.raycast(&ray, &filter).unwrap();
            assert_eq!((under.object, under.surface), (Some(ground), "asphalt"));
            assert!((under.distance - 20.0).abs() < 1.0e-4);
            assert!(scene.body(ground).is_none());
            seen.lock()
                .unwrap()
                .push((first.object, 20.0 - first.distance));
        })];
        sim.run(Vec::new(), 3.5 * STEP);
        let hits = hits.lock().unwrap();
        for (step, (object, top)) in hits.iter().enumerate() {
            assert_eq!(*object, Some(moving));
            let expected = 5.5 + 0.1 * step as f32;
            assert!((top - expected).abs() < 1.0e-3, "{step}: {top}");
        }
        assert_eq!(hits.len(), 3);

        let ray = Ray::new(DVec3::Y * 20.0, Vec3::NEG_Y, 30.0);
        let shown = sim.snapshot().expect("something moved");
        let top = 20.0 - shown.raycast(&ray, &Filter::default()).unwrap().distance;
        assert!((top - 5.8).abs() < 1.0e-3, "{top}");
    }

    #[test]
    fn what_carries_a_body_says_how_it_moves() {
        let mut sim = Sim::with_gravity([0.0; 3]);
        let [lift] = objects();
        let body = RigidBodyBuilder::kinematic_position_based();
        let body = sim.insert_body(lift, &At::upright([0.0; 3]), body.build());
        collider(&mut sim, lift, ColliderBuilder::cuboid(2.0, 0.1, 2.0));
        let turn = 0.6 * STEP;
        let next = Pose::from_parts(
            vector([0.0, 3.0 * STEP, 0.0]),
            Rotation::from_rotation_y(turn),
        );
        sim.bodies[body].set_next_kinematic_position(next);
        let (states, seen) = seen();
        sim.drivers = vec![does("look", move |_, scene, _| {
            seen.lock().unwrap().push(scene.body(lift).unwrap());
        })];
        run(&mut sim, 1);
        let state = states.lock().unwrap()[0];
        assert_eq!((state.motion, state.mass), (Motion::Moved, 0.0));
        let edge = state.velocity_at(state.center_of_mass + DVec3::X * 2.0);
        assert!(
            (edge - Vec3::new(0.0, 3.0, -1.2)).length() < 1.0e-2,
            "{edge}"
        );
    }

    /// A wheel, lying along X, let down on a box, a slope and a mesh.
    #[test]
    fn a_cylinder_lands_on_boxes_slopes_and_meshes() {
        let mut sim = Sim::default();
        let [flat, slope, mesh] = objects();
        let slab = || ColliderBuilder::cuboid(3.0, 0.5, 3.0);
        collider(&mut sim, flat, slab().translation(vector([0.0, -0.5, 0.0])));
        // Its top goes through (10, 0, 0) and rises towards -Z.
        let angle = 0.3_f32;
        let tilt = Quat::from_rotation_x(angle);
        let at = Vec3::X * 10.0 - tilt * Vec3::Y * 0.5;
        let tilted = Pose::from_parts(vector(at.to_array()), Rotation::from_rotation_x(angle));
        collider(&mut sim, slope, slab().position(tilted));
        let corners = [[17., 0., -3.], [17., 0., 3.], [23., 0., 3.], [23., 0., -3.]];
        let ground =
            ColliderBuilder::trimesh(corners.map(vector).to_vec(), vec![[0, 1, 2], [0, 2, 3]]);
        collider(&mut sim, mesh, ground.unwrap());
        let (hits, seen) = seen();
        sim.drivers = vec![does("wheels", move |_, scene, _| {
            for x in [0.0, 10.0, 20.0] {
                let shape = Shape::Cylinder {
                    radius: 0.4,
                    height: 0.2,
                };
                let wheel = Placed::at(shape, DVec3::new(x, 2.0, 0.0))
                    .rotated(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2));
                let hit = scene.sweep(&wheel, Vec3::NEG_Y, 5.0, &Filter::default());
                seen.lock().unwrap().push(hit.unwrap());
            }
        })];
        run(&mut sim, 1);
        let hits = hits.lock().unwrap();
        // On a slope a circle touches earlier: r / cos.
        let expected = [
            (flat, 1.6, Vec3::Y),
            (slope, 2.0 - 0.4 / angle.cos(), tilt * Vec3::Y),
            (mesh, 1.6, Vec3::Y),
        ];
        for (hit, (object, distance, normal)) in hits.iter().zip(expected) {
            assert_eq!(hit.object, Some(object));
            assert!((hit.distance - distance).abs() < 2.0e-3, "{hit:?}");
            assert!((hit.normal - normal).length() < 1.0e-2, "{hit:?}");
        }
    }
}
