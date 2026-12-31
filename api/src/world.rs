//! The simulated scene, for whoever asks what is there or pushes it: rays,
//! sweeps and overlaps, impulses and forces.
//!
//! ```ignore
//! let Some(physics) = physics_api::world::of(world) else { return };
//! let ray = Ray::new(eye, forward, 50.0);
//! let filter = Filter { ignore: &[shooter], ..Filter::on(physics.layers("Enemies, World")) };
//! if let Some(hit) = physics.raycast(&ray, &filter) {
//!     if let Some(object) = hit.object {
//!         physics.push(Push::on(object, PushKind::Impulse(forward * 5.0)).at(hit.point));
//!     }
//! }
//! ```
//!
//! # What an answer describes
//!
//! The scene as the last finished simulation run left it, which is also what
//! the objects' `Transform`s show. It does not change during a frame, so
//! asking twice gives the same answer, and asking takes no lock the
//! simulation holds. A collider added this frame is found once the simulation
//! has seen it, a frame or two later.
//!
//! A player over a network sees the others where they were a moment ago. What
//! decides whether that player hit something asks with [`Filter::as_seen`], as
//! the `physics::` functions of scripts do.
//!
//! Lengths are metres in the world's frame, +Y up. Directions need not be
//! normalized.

use std::sync::Arc;

pub use glam::{DVec3, Quat, Vec3};
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::past::{self, Moved};

/// A set of collision layers: bit `i` is the `i`th layer of the project's
/// `.physlayers` table.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct LayerMask(pub u32);

impl LayerMask {
    pub const ALL: Self = Self(u32::MAX);
    pub const NONE: Self = Self(0);

    pub fn intersects(self, other: Self) -> bool {
        self.0 & other.0 != 0
    }
}

/// What a query considers. The default: every solid collider.
#[derive(Clone, Copy, Debug)]
pub struct Filter<'a> {
    /// Only colliders on one of these layers ([`Physics::layers`]).
    pub layers: LayerMask,
    /// Colliders of these objects are passed through.
    pub ignore: &'a [Entity],
    /// Triggers count too.
    pub triggers: bool,
    /// Only colliders that dynamic bodies carry.
    pub only_dynamic: bool,
    /// Colliders of these objects are found where the objects were then
    /// ([`Filter::as_seen`]).
    pub moved: Option<&'a Moved>,
}

impl Default for Filter<'_> {
    fn default() -> Self {
        Self::on(LayerMask::ALL)
    }
}

impl Filter<'_> {
    /// Every solid collider on `layers`.
    pub fn on(layers: LayerMask) -> Self {
        Self {
            layers,
            ignore: &[],
            triggers: false,
            only_dynamic: false,
            moved: None,
        }
    }
}

impl<'a> Filter<'a> {
    /// The same, for what a player does to what they see. While a server runs
    /// an event that a player called, others are found where that player saw
    /// them, and not where they went since. Anywhere else it changes nothing.
    pub fn as_seen(self, world: &'a World) -> Self {
        Self {
            moved: past::moved(world),
            ..self
        }
    }
}

/// A line from `origin` along `direction`, `length` metres long.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ray {
    pub origin: DVec3,
    pub direction: Vec3,
    pub length: f32,
}

impl Ray {
    pub fn new(origin: DVec3, direction: Vec3, length: f32) -> Self {
        Self {
            origin,
            direction,
            length,
        }
    }
}

/// A shape to sweep or to look for overlaps with, around its centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Sphere {
        radius: f32,
    },
    Box {
        half_extents: Vec3,
    },
    /// Along Y; `height` is the straight part between the caps, as a
    /// collider's.
    Capsule {
        radius: f32,
        height: f32,
    },
    /// Along Y, `height` from end to end.
    Cylinder {
        radius: f32,
        height: f32,
    },
    /// Along Y, `height` from its base, which has the `radius`, up to its tip.
    Cone {
        radius: f32,
        height: f32,
    },
}

/// A shape somewhere.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub shape: Shape,
    pub position: DVec3,
    pub rotation: Quat,
}

impl Placed {
    /// `shape` around `position`, not rotated.
    pub fn at(shape: Shape, position: DVec3) -> Self {
        Self {
            shape,
            position,
            rotation: Quat::IDENTITY,
        }
    }

    pub fn rotated(self, rotation: Quat) -> Self {
        Self { rotation, ..self }
    }
}

/// A collider that was found.
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    /// The object it belongs to; `None` for solid things that are nobody's.
    pub object: Option<Entity>,
    /// Its component, a [`Found::object`]'s.
    pub component: Option<Entity>,
    /// The layers it is on.
    pub layers: LayerMask,
    /// The surface its physics material names (`metal`), or what a terrain is
    /// made of where it was hit; `default` when nobody says.
    pub surface: &'static str,
}

/// Where a ray or a swept shape first touches a collider.
#[derive(Clone, Debug, PartialEq)]
pub struct Hit {
    pub found: Found,
    pub point: DVec3,
    /// Out of the collider's surface. Against the direction asked in when
    /// the query started inside it.
    pub normal: Vec3,
    /// Metres travelled; 0 when it started inside.
    pub distance: f32,
}

impl std::ops::Deref for Hit {
    type Target = Found;

    fn deref(&self) -> &Found {
        &self.found
    }
}

/// One object's solid colliders, taken together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bulk {
    /// Metres from side to side of the box around them, along the axes of
    /// the first one: a crate that lies askew is as large as one that does
    /// not.
    pub size: Vec3,
    /// The height of their lowest point in the world: a character's feet.
    pub bottom: f64,
}

/// How a [`Push`] moves a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PushKind {
    /// Newton-seconds at once: changes the velocity by `impulse / mass`.
    Impulse(Vec3),
    /// Newton-metre-seconds about each world axis, at once.
    TorqueImpulse(Vec3),
    /// Newtons for as long as this frame lasts. Push every frame to keep
    /// pushing.
    Force(Vec3),
    /// Newton-metres about each world axis for as long as this frame lasts.
    Torque(Vec3),
}

/// A push on one object's body. Only dynamic bodies move from it; it wakes
/// them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// The object with the body.
    pub object: Entity,
    pub kind: PushKind,
    /// Where an impulse or a force acts; `None`: at the centre of mass.
    pub point: Option<DVec3>,
}

impl Push {
    pub fn on(object: Entity, kind: PushKind) -> Self {
        Self {
            object,
            kind,
            point: None,
        }
    }

    pub fn at(self, point: DVec3) -> Self {
        Self {
            point: Some(point),
            ..self
        }
    }
}

/// A push on every dynamic body in a sphere, away from its centre (towards
/// it when negative).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blast {
    pub center: DVec3,
    pub radius: f32,
    /// Newton-seconds at the centre, falling linearly to none at `radius`.
    pub impulse: f32,
    /// Only bodies with a collider on one of these layers.
    pub layers: LayerMask,
    /// An object that does not feel it.
    pub ignore: Option<Entity>,
}

/// A session's simulated scene. Queries are answered at once; pushes are
/// applied by the next simulation run, in the order given.
pub trait Physics: Send + Sync {
    /// The layers named in `names`, separated by commas; empty: all of them.
    /// A name the project's table does not have is warned about and selects
    /// nothing; without a table, layers are off and this is every layer.
    fn layers(&self, names: &str) -> LayerMask;

    /// The first collider `ray` meets.
    fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit>;

    /// Every collider `ray` meets, nearest first, each once.
    fn raycast_all(&self, ray: &Ray, filter: &Filter) -> Vec<Hit>;

    /// The first collider `shape` touches when it moves `length` metres
    /// along `direction` without turning.
    fn sweep(&self, shape: &Placed, direction: Vec3, length: f32, filter: &Filter) -> Option<Hit>;

    /// Every collider that overlaps `shape`, in no particular order.
    fn overlaps(&self, shape: &Placed, filter: &Filter) -> Vec<Found>;

    /// How large `object` is; `None` for one without a solid
    /// collider, and where nobody can tell.
    fn bulk(&self, _object: Entity) -> Option<Bulk> {
        None
    }

    /// The objects that are in a trigger of `object` now, each once.
    fn inside(&self, _object: Entity) -> Vec<Entity> {
        Vec::new()
    }

    fn push(&self, push: Push);

    fn blast(&self, blast: Blast);
}

/// The running simulation, on one of the scene's entities while there is one.
/// The physics plugin keeps it there; read it with [`of`].
pub struct PhysicsHere(pub Arc<dyn Physics>);

/// `world`'s simulated scene; `None` while nothing is simulated (no physics
/// component is in play, or the level turned physics off).
pub fn of(world: &World) -> Option<&dyn Physics> {
    world
        .query::<&PhysicsHere>()
        .next()
        .map(|(_, here)| &*here.0)
}
