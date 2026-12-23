mod component;
mod mapping;
mod runtime;
mod scene_props;
mod sub_props;
mod types;
#[cfg(feature = "gpu")]
mod water;

pub use component::PhysicsComponent;
pub use types::{
    CollisionChannel, CollisionPreset, CollisionResponse, InterpolationMethod, MotionType,
    RegisteredCollisionChannel, RegisteredCollisionPreset, RegisteredCollisionResponse,
    RegisteredInterpolationMethod, RegisteredMotionType, RegisteredSimulationInterface,
    SimulationInterface,
};
#[cfg(feature = "gpu")]
pub use water::{
    WaterHitboxSourceRow, WATER_HITBOX_EDGE_SOFTNESS, WATER_HITBOX_SOURCES_BUFFER,
    WATER_HITBOX_STRENGTH,
};
