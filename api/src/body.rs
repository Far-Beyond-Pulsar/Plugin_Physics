//! A `RigidBodyComponent` as others use it: what holds a body up, sets it going
//! or stops it. Pushing it is [`crate::world`] and [`crate::drive`].

use pulsar_reflection::Reflectable;
use serde::{Deserialize, Serialize};

/// How a body takes part in the simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum BodyType {
    /// Moved by forces, gravity and collisions.
    #[default]
    Dynamic,
    /// Follows its object's `Transform`; pushes dynamic bodies but is never
    /// pushed back.
    Kinematic,
    /// Never moves; collides with everything else.
    Static,
}

pulsar_world_registry::component_api! {
    /// The bodies of a level, one object at a time.
    pub struct RigidBody for "RigidBodyComponent" {
        /// Switched off it is not simulated, and nothing moves it.
        pub enabled: bool,
        pub body_type: BodyType,
        /// Kilograms, the colliders' included. Zero: what they weigh.
        pub mass: f32,
        /// Whether `center_of_mass` holds, and not where the colliders balance.
        pub custom_center_of_mass: bool,
        /// Metres from the object's origin, along its axes.
        pub center_of_mass: [f32; 3],
        /// About the object's axes through the centre of mass, kg m². Zero on an
        /// axis: as the colliders make it.
        pub inertia: [f32; 3],
        /// Shows the body between physics steps, so it moves evenly.
        pub smooth_motion: bool,
        /// Metres per second. The simulation keeps it current; writing it
        /// changes how the body moves.
        pub linear_velocity: [f32; 3],
        /// Radians per second about each axis, as `linear_velocity`.
        pub angular_velocity: [f32; 3],
    }
}
