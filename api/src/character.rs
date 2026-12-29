//! Driving a `CharacterControllerComponent`: what whoever walks a character
//! asks of its controller, and what the simulation says of it.

pulsar_world_registry::component_api! {
    /// The character controllers of a level, one object at a time.
    pub struct CharacterController for "CharacterControllerComponent" {
        /// Where to move in the world, metres per second: written every frame.
        /// Gravity and jumping act on `vertical_velocity`.
        pub desired_velocity: [f32; 3],
        /// Speed away from the ground, metres per second. Positive to jump; any
        /// speed set is taken once, and gravity goes on from it.
        pub vertical_velocity: f32,
        /// The capsule's height as it is asked to be, metres.
        pub height: f32,
        /// The capsule's radius, metres.
        pub radius: f32,
        /// The tallest step it walks up without jumping, metres.
        pub step_height: f32,
        /// The steepest slope it can walk up, degrees.
        pub slope_limit_degrees: f32,
        /// The height it has: less than `height` while something overhead keeps
        /// it from growing. Only the simulation writes it.
        pub capsule_height: f32,
        /// Is not stopped by other controllers that have this set too: whoever
        /// sets it keeps them apart.
        pub in_crowd: bool,
        /// Whether it stands on ground. Only the simulation writes it.
        pub grounded: bool,
        /// Whether it swims. Only the simulation writes it.
        pub swimming: bool,
        /// Shows the character between physics steps, so it moves evenly.
        pub smooth_motion: bool,
    }
}
