//! Physics World components defined by this plugin.
//!
//! Each class is a `#[world_component]`; `crate::registrations` registers
//! them (with this crate as their origin, so the plugin gate skips them while
//! a project disables the plugin). With the `editor` feature, [`definitions`]
//! and [`factories`] are the property panel's "Add component" entries.

mod character_controller;
mod collider;
pub(crate) mod collider_asset;
pub(crate) mod collider_geometry;
#[cfg(feature = "gpu")]
pub mod collision_source;
mod force_field;
mod joint;
pub mod legacy;
mod physics_grid;
mod ragdoll;
mod rigid_body;
pub(crate) mod skeletal_rig;

#[cfg(test)]
pub(crate) use character_controller::character_tests;
pub(crate) use character_controller::{
    crossed as character_crossed, moves as character_moves, placed as character_placed,
};
pub use character_controller::{
    CharacterControllerComponent, AIRBORNE, CHARACTER_CONTROLLER_CLASS_NAME, GROUNDED,
};
pub(crate) use collider::any_uses_own_geometry as any_collider_uses_own_geometry;
pub(crate) use collider::rehome as rehome_colliders;
pub use collider::{
    ColliderAxis, ColliderComponent, ColliderShape, ColliderShapeData, COLLIDER_CLASS_NAME,
    COLLISION_ENTER, COLLISION_EXIT, TRIGGER_ENTER, TRIGGER_EXIT,
};
pub use force_field::{
    FalloffMode, ForceFieldComponent, ForceFieldKind, BODY_ENTERED, BODY_EXITED,
    FORCE_FIELD_CLASS_NAME,
};
pub(crate) use joint::regroup as joints_regroup;
pub use joint::{JointComponent, JointKind, JointOrder, MotorMode, JOINT_BROKEN, JOINT_CLASS_NAME};
pub(crate) use physics_grid::{frame_of_object, grid_at, grid_of};
pub use physics_grid::{
    GridGravity, PhysicsGridComponent, GRID_ENTERED, GRID_LEFT, PHYSICS_GRID_CLASS_NAME,
};
pub(crate) use ragdoll::keep_poses;
pub use ragdoll::{RagdollComponent, SavedBone, RAGDOLL_CLASS_NAME};
pub(crate) use rigid_body::crossed as rigid_body_crossed;
pub(crate) use rigid_body::moves as body_moves;
#[cfg(test)]
pub(crate) use rigid_body::{
    bench_batch, told_of as bodies_told_of, BENCH_NAME as RIGID_BODY_BENCH_NAME,
};
pub use rigid_body::{BodyType, RigidBodyComponent, RIGID_BODY_CLASS_NAME, SLEEP, WAKE};

#[cfg(feature = "editor")]
use plugin_editor_api::{ComponentDefinition, ComponentFactory};
#[cfg(feature = "editor")]
use pulsar_reflection::EngineClass;

#[cfg(feature = "editor")]
fn factory<T: EngineClass + Default + 'static>() -> ComponentFactory {
    Box::new(|| Box::new(T::default()) as Box<dyn EngineClass>)
}

/// The property panel's "Add component" entries.
#[cfg(feature = "editor")]
pub fn definitions() -> Vec<ComponentDefinition> {
    let def = |id: &str, name: &str, description: &str| ComponentDefinition {
        id: id.into(),
        display_name: name.into(),
        category: "Physics".into(),
        description: description.into(),
        icon: None,
    };
    vec![
        def(
            RIGID_BODY_CLASS_NAME,
            "Rigid Body",
            "Makes this object move under the physics simulation: dynamic, kinematic or static",
        ),
        def(
            COLLIDER_CLASS_NAME,
            "Collider",
            "Collision shape: box, sphere, capsule, cylinder, cone or mesh",
        ),
        def(
            JOINT_CLASS_NAME,
            "Joint",
            "Constrains this body to another: fixed, hinge, slider, ball socket or spring",
        ),
        def(
            CHARACTER_CONTROLLER_CLASS_NAME,
            "Character Controller",
            "Kinematic capsule mover with step and slope handling",
        ),
        def(
            FORCE_FIELD_CLASS_NAME,
            "Force Field",
            "Applies directional, radial, vortex or drag forces to bodies in range",
        ),
        def(
            PHYSICS_GRID_CLASS_NAME,
            "Physics Grid",
            "A moving interior: what is inside moves as if this object stood still",
        ),
        def(
            RAGDOLL_CLASS_NAME,
            "Ragdoll",
            "Turns this object's skeletal mesh ragdoll on and off, and blends back to its animation",
        ),
        def(
            "PhysicsComponent",
            "Physics",
            "Physical body with collision and simulation settings",
        ),
        def(
            "RigidbodyComponent",
            "Rigidbody",
            "Rigid body dynamics (mass, velocity, forces)",
        ),
    ]
}

/// Default-instance factories keyed by class name.
#[cfg(feature = "editor")]
pub fn factories() -> Vec<(String, ComponentFactory)> {
    vec![
        (
            RIGID_BODY_CLASS_NAME.into(),
            factory::<RigidBodyComponent>(),
        ),
        (COLLIDER_CLASS_NAME.into(), factory::<ColliderComponent>()),
        (JOINT_CLASS_NAME.into(), factory::<JointComponent>()),
        (
            CHARACTER_CONTROLLER_CLASS_NAME.into(),
            factory::<CharacterControllerComponent>(),
        ),
        (
            FORCE_FIELD_CLASS_NAME.into(),
            factory::<ForceFieldComponent>(),
        ),
        (
            PHYSICS_GRID_CLASS_NAME.into(),
            factory::<PhysicsGridComponent>(),
        ),
        (RAGDOLL_CLASS_NAME.into(), factory::<RagdollComponent>()),
        (
            "PhysicsComponent".into(),
            factory::<legacy::PhysicsComponent>(),
        ),
        (
            "RigidbodyComponent".into(),
            factory::<legacy::RigidbodyComponent>(),
        ),
    ]
}
