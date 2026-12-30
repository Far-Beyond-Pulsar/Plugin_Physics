//! Pushing bodies inside the simulation, one fixed step at a time.
//!
//! A [`Push`](crate::world::Push) is applied once a frame, from what the scene
//! looked like a frame ago. That is enough for a kick or an explosion, and too
//! late for whatever holds a body up or steers it: a stiff spring needs the
//! body as this step finds it. Such a thing is a [`BodyDriver`]: the
//! simulation calls it before every fixed step, on its own thread.
//!
//! ```ignore
//! struct Floats { /* what the game thread hands over, behind a lock */ }
//!
//! impl BodyDriver for Floats {
//!     fn name(&self) -> &'static str { "mykind.floats" }
//!     fn members(&self, out: &mut Vec<Member>) { /* the bodies it pushes */ }
//!     fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>) {
//!         let Some(body) = scene.body(raft) else { return };
//!         out.push(StepPush::at(raft, lift * step.seconds, corner));
//!     }
//! }
//!
//! // From a system, on an entity the plugin owns, while it has work:
//! world.insert(mine, BodyDriverHere(floats.clone()));
//! ```
//!
//! A driver is found in the `World` ([`drivers`]), as the simulation itself is
//! ([`crate::world::PhysicsHere`]): this crate holds no registry. Removing the
//! component, or its entity, ends the driving.
//!
//! # Order and repeatability
//!
//! In a step the simulation's own force fields act first, then every driver
//! answers for the same scene, in the order of [`BodyDriver::name`], and only
//! then are the pushes applied, in the order they were given. So no driver
//! sees another's push of the same step.
//!
//! Units are SI in the world's frame, +Y up.

use std::sync::Arc;

use glam::{DVec3, Mat3, Quat, Vec3};
use pulsar_scenedb::{Entity, World};
use pulsar_treads::soft::{Foot, Soft};

use crate::world::{Filter, Hit, LayerMask, Placed, Ray};

/// Pushes bodies, a fixed step at a time.
///
/// Called on the simulation's thread, which never sees the `World`: the game
/// thread hands its wishes over and takes results back through the driver's
/// own state. Hold a lock on it only briefly there; the simulation waits.
pub trait BodyDriver: Send + Sync {
    /// What orders this driver among others: `<kind>.<what>`, the same in
    /// every run of the program.
    fn name(&self) -> &'static str;

    /// Adds the bodies it drives. Asked once a frame, before the frame's
    /// steps.
    fn members(&self, out: &mut Vec<Member>);

    /// Before the drivers are asked for the pushes of a step: adds the bodies
    /// that have to be elsewhere than the simulation has them, because
    /// another machine says so. Every driver then finds them there.
    fn place(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<Place>) {
        let _ = (step, scene, out);
    }

    /// Before one fixed step: adds the pushes that act during it.
    fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>);
}

/// A body someone drives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Member {
    /// The object with the body.
    pub object: Entity,
    /// How many metres around the body's origin its driver looks for ground.
    /// Ground that belongs to no object (a terrain) is only solid near
    /// bodies, so what lies outside is not found.
    pub reach: f32,
}

/// One fixed step of the simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// Steps simulated before this one since the session's simulation began.
    pub index: u64,
    /// How much time the step covers. The same for every step until the
    /// project's step rate changes.
    pub seconds: f32,
    /// Metres per second squared; what the simulation adds to every body's
    /// velocity in this step, times its gravity scale.
    /// The level's: what a planet pulls with is not in it.
    pub gravity: Vec3,
}

/// The simulated scene as a step finds it, before anything has moved in it.
/// A driver may ask from several threads.
pub trait StepScene: Sync {
    /// The body of `object`; `None` when it has none (a collider alone, which
    /// never moves, or an object that is gone).
    fn body(&self, object: Entity) -> Option<BodyState>;

    /// What `object`'s body falls by in this step, in the world's axes, where
    /// that is not [`Step::gravity`]: in a physics grid, whose gravity is its
    /// own and turns with it. `None` outside every grid.
    fn frame_gravity(&self, object: Entity) -> Option<Vec3> {
        let _ = object;
        None
    }

    /// Whether `object`'s body goes through the world by itself: no joint
    /// holds it to another one, and it is in no physics grid. Only of such a
    /// body do two machines that simulate it apart agree where it is.
    fn is_free(&self, object: Entity) -> bool {
        self.frame_gravity(object).is_none()
    }

    /// The layers named in `names`, as
    /// [`Physics::layers`](crate::world::Physics::layers). Look them up once
    /// a step, not once a ray.
    fn layers(&self, names: &str) -> LayerMask;

    /// The first collider `ray` meets.
    fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit>;

    /// The first collider `shape` touches when it moves `length` metres along
    /// `direction` without turning.
    fn sweep(&self, shape: &Placed, direction: Vec3, length: f32, filter: &Filter) -> Option<Hit>;

    /// The snow, mud, sand or water on the ground under `foot`. No collider:
    /// what stands in it stands on the ground under it. `None` where that is
    /// not known. What `filter` finds over it is a roof.
    fn soft(&self, foot: &Foot, filter: &Filter) -> Option<Soft> {
        let _ = (foot, filter);
        None
    }
}

/// What moves a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// Nothing: it stands still.
    Fixed,
    /// The game: it goes where it is put, whatever pushes it.
    Moved,
    /// Forces. Only such a body takes a [`StepPush`].
    Dynamic,
}

/// A body at the start of a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    /// Its object's origin.
    pub position: DVec3,
    /// Its object's rotation: from the object's axes to the world's.
    pub rotation: Quat,
    /// Its centre of mass, in the world.
    pub center_of_mass: DVec3,
    /// Velocity of the centre of mass, metres per second.
    pub linear: Vec3,
    /// Radians per second about each world axis.
    pub angular: Vec3,
    /// Kilograms; 0 unless the body is [`Motion::Dynamic`].
    pub mass: f32,
    /// How easily it turns about each world axis, 1 / (kg m²); zero unless
    /// the body is [`Motion::Dynamic`].
    pub inverse_inertia: Mat3,
    pub motion: Motion,
    /// It rests, and is not simulated until something wakes it.
    pub asleep: bool,
}

impl BodyState {
    /// How fast the body moves at `point`, metres per second.
    pub fn velocity_at(&self, point: DVec3) -> Vec3 {
        self.linear + self.angular.cross((point - self.center_of_mass).as_vec3())
    }
}

/// A push during one step. It never moves a body that is not
/// [`Motion::Dynamic`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepPush {
    /// The object with the body: one of the driver's own members, or what
    /// carries one (the other half of a push).
    pub object: Entity,
    /// Newton-seconds: a force times [`Step::seconds`].
    pub impulse: Vec3,
    /// Where the impulse acts; `None`: at the centre of mass.
    pub point: Option<DVec3>,
    /// Newton-metre-seconds about each world axis, besides what the impulse's
    /// place makes.
    pub twist: Vec3,
    /// Wake the body if it rests. Without it, pushing a resting body does
    /// nothing, and a body that is pushed the same way every step may still
    /// come to rest.
    pub wake: bool,
}

impl StepPush {
    /// An impulse at the centre of mass, which wakes the body.
    pub fn on(object: Entity, impulse: Vec3) -> Self {
        Self {
            object,
            impulse,
            point: None,
            twist: Vec3::ZERO,
            wake: true,
        }
    }

    /// An impulse at `point`, which wakes the body.
    pub fn at(object: Entity, impulse: Vec3, point: DVec3) -> Self {
        Self {
            point: Some(point),
            ..Self::on(object, impulse)
        }
    }

    pub fn twisting(self, twist: Vec3) -> Self {
        Self { twist, ..self }
    }

    pub fn waking(self, wake: bool) -> Self {
        Self { wake, ..self }
    }
}

/// Where a body is from now on, and how it moves there. One that is not
/// [`Motion::Dynamic`] stays where it is, and so does one that is told
/// something that is not a number.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    /// The object with the body: one of the driver's own members.
    pub object: Entity,
    /// As [`BodyState::position`] and [`BodyState::rotation`].
    pub position: DVec3,
    pub rotation: Quat,
    /// As [`BodyState::linear`] and [`BodyState::angular`].
    pub linear: Vec3,
    pub angular: Vec3,
}

/// A driver at work, on one of the entities of the plugin that drives. An
/// entity holds one.
pub struct BodyDriverHere(pub Arc<dyn BodyDriver>);

/// The scene's drivers, in the order they are asked. The simulation reads
/// them once a frame.
pub fn drivers(world: &World) -> Vec<Arc<dyn BodyDriver>> {
    let mut found: Vec<(Entity, Arc<dyn BodyDriver>)> = world
        .query::<&BodyDriverHere>()
        .map(|(entity, here)| (entity, here.0.clone()))
        .collect();
    found.sort_by_key(|(entity, driver)| (driver.name(), entity.bits()));
    found.into_iter().map(|(_, driver)| driver).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Named(&'static str);

    impl BodyDriver for Named {
        fn name(&self) -> &'static str {
            self.0
        }
        fn members(&self, _out: &mut Vec<Member>) {}
        fn step(&self, _step: &Step, _scene: &dyn StepScene, _out: &mut Vec<StepPush>) {}
    }

    #[test]
    fn drivers_come_by_name_until_their_entity_goes() {
        let mut world = World::new();
        let entities = ["b.second", "a.first"].map(|name| {
            let entity = world.spawn();
            world.insert(entity, BodyDriverHere(Arc::new(Named(name))));
            entity
        });
        let names = |world: &World| -> Vec<_> { drivers(world).iter().map(|d| d.name()).collect() };
        assert_eq!(names(&world), ["a.first", "b.second"]);
        world.despawn(entities[1]);
        assert_eq!(names(&world), ["b.second"]);
    }

    #[test]
    fn a_turning_body_moves_faster_away_from_its_centre() {
        let body = BodyState {
            position: DVec3::ZERO,
            rotation: Quat::IDENTITY,
            center_of_mass: DVec3::new(1000.0, 1.0, 0.0),
            linear: Vec3::X,
            angular: Vec3::Y * 2.0,
            mass: 1.0,
            inverse_inertia: Mat3::IDENTITY,
            motion: Motion::Dynamic,
            asleep: false,
        };
        assert_eq!(body.velocity_at(body.center_of_mass), Vec3::X);
        let ahead = body.center_of_mass - DVec3::Z * 3.0;
        assert_eq!(body.velocity_at(ahead), Vec3::new(-5.0, 0.0, 0.0));
    }
}
