//! What the physics plugin registers: the one place it registers its
//! contributions (`build`, called by the root's `build`), grouped by the engine seam each plugs into. The runtime
//! part is what a game links; the editor part comes with the `editor`
//! feature.
//!
//! The plugin's own registries stay next to what they describe: each
//! component's file registers its simulation behavior
//! (`behavior::PhysicsBehavior`) and declares its events
//! (`physics_events::EventSpec`, through `declare_events!`); this module
//! only hands the plugin's contributions to the engine.

use engine_backend::scene::class_spec::ActorTable;
use engine_backend::scene::{ClassSpec, ComponentsBuilder};
use pulsar_world_registry::{
    systems::COMPONENTS, ComponentEventRegistration, Presentation, System,
};

use crate::components::*;

/// Offers each declared physics event (`declare_events!`) to scripts: its
/// Gamma descriptor and its script-side declaration. Class-scoped, so they
/// are link-time registrations.
macro_rules! component_events {
    ($($event:ident),* $(,)?) => {$(
        inventory::submit! {
            ComponentEventRegistration {
                class_name: $event.class,
                descriptor: || $event.descriptor(),
                declaration: || $event.declaration(),
            }
        }
    )*};
}

// ── Events ──────────────────────────────────────────────────────────────────

component_events!(
    SLEEP,
    WAKE,
    COLLISION_ENTER,
    COLLISION_EXIT,
    TRIGGER_ENTER,
    TRIGGER_EXIT,
    JOINT_BROKEN,
    GROUNDED,
    AIRBORNE,
    BODY_ENTERED,
    BODY_EXITED,
    GRID_ENTERED,
    GRID_LEFT,
);

/// The simulation: one world-wide system a frame, after the component
/// lifecycles.
const STEP: System = System::new("pulsar.physics.step", crate::runtime::run).after(&[COMPONENTS]);

/// Everything the runtime part registers: the component classes (the rigid
/// body's with the simulation step) and the colliders' rows.
pub(crate) fn build(p: &mut pulsar_plugins::PluginBuilder) {
    // ── Viewport ────────────────────────────────────────────────────────────
    // Colliders and joints as lines in an editor viewport.
    #[cfg(feature = "gpu")]
    p.add(
        engine_backend::subsystems::render::EditorLinesRegistration {
            origin: p.origin(),
            name: "physics.colliders",
            new: crate::outline::new_lines,
        },
    );
    #[cfg(feature = "gpu")]
    p.add(
        engine_backend::subsystems::render::EditorLinesRegistration {
            origin: p.origin(),
            name: "physics.debug",
            new: crate::outline::new_debug_lines,
        },
    );

    // Copied with the object it holds on to, a joint holds on to the copy.
    p.add(pulsar_world_registry::ObjectReferenceRegistration {
        origin: p.origin(),
        class_name: JOINT_CLASS_NAME,
        visit: |value, visit| {
            if let Some(it) = value.downcast_mut::<JointComponent>() {
                visit(&mut it.connected_object);
            }
        },
    });

    // ── Component classes ───────────────────────────────────────────────────

    // Existence is lifecycle: each of the five classes registers itself in
    // the session's simulation when it begins play and leaves when it ends
    // (`crate::lifecycle`). The driver is the rigid body class's system: one
    // world-wide step a frame moves SceneDB's changes to the simulation
    // thread and its results back (`crate::runtime`).
    p.components()
        .class::<RigidBodyComponent>(ClassSpec {
            systems: &[STEP],
            streams: Some(crate::streaming::body_reach),
            actor: Some(ActorTable::of_world::<RigidBodyComponent>()),
            ..ClassSpec::default()
        })
        .class::<ColliderComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<ColliderComponent>()),
            solid: Some(crate::streaming::collider_reach),
            reach_assets: Some(crate::streaming::collider_assets),
            ..ClassSpec::default()
        })
        .class::<JointComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<JointComponent>()),
            ..ClassSpec::default()
        })
        .class::<CharacterControllerComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<CharacterControllerComponent>()),
            ..ClassSpec::default()
        })
        .class::<ForceFieldComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<ForceFieldComponent>()),
            ..ClassSpec::default()
        })
        .class::<PhysicsGridComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<PhysicsGridComponent>()),
            ..ClassSpec::default()
        })
        .class::<RagdollComponent>(ClassSpec {
            actor: Some(ActorTable::of_world::<RagdollComponent>()),
            ..ClassSpec::default()
        })
        .class::<legacy::PhysicsComponent>(ClassSpec::default())
        // Levels that carry it still load; nobody adds another beside
        // `RigidBodyComponent`.
        .class::<legacy::RigidbodyComponent>(ClassSpec {
            presentation: Presentation::Internal,
            ..ClassSpec::default()
        });

    // The simulation reports contacts (`BeginOverlap`, `EndOverlap`, `Hit`).
    p.add(
        engine_backend::scene::game_hooks::ContactProducerRegistration {
            origin: p.origin(),
            name: "physics.contacts",
        },
    );

    // The rigs' physics assets, read before Play so that no tick waits for them.
    p.add(engine_backend::scene::game_hooks::GameSessionPrepare {
        origin: p.origin(),
        name: "physics.skeletal_assets",
        prepare: crate::components::skeletal_rig::scan_ahead,
    });

    // A level switch ends the level's simulation; the next one starts with
    // the new level's gravity.
    p.add(engine_backend::scene::game_hooks::LevelEndRegistration {
        origin: p.origin(),
        name: "physics.level",
        level_ended: crate::runtime::level_ended,
    });

    // A save holds how each ragdoll lies, which only the simulation knows.
    p.add(engine_backend::scene::game_hooks::BeforeSaveRegistration {
        origin: p.origin(),
        name: "physics.ragdolls",
        before_save: |world, _| crate::components::keep_poses(world),
    });

    // A streaming level keeps what is solid around what falls and walks.
    p.add(
        engine_backend::scene::level_streaming::StreamingBodiesRegistration {
            origin: p.origin(),
            name: "physics.bodies",
            bodies: crate::streaming::bodies,
        },
    );

    // Fixed colliders are solid ground for whoever simulates on it (fluids).
    p.add(pulsar_solids::SolidsRegistration {
        origin: p.origin(),
        name: "physics.colliders",
        sources: crate::solids::sources,
    });

    // Whoever sends a ship to another server asks what is in it.
    p.add(
        pulsar_world_registry::pulsar_scene_model::aboard::RoomsRegistration {
            origin: p.origin(),
            name: "physics.grids",
            rooms: crate::grids::aboard::rooms,
        },
    );

    // An edited material or layer table reaches a running simulation.
    p.add(
        engine_backend::scene::game_hooks::AssetChangedRegistration {
            origin: p.origin(),
            name: "physics.files",
            on_changed: crate::project_files::asset_changed,
        },
    );

    // The `physics::` functions of scripts and Blueprints.
    p.add(pulsar_world_registry::ScriptFunctionsRegistration {
        origin: p.origin(),
        namespace: "physics",
        functions: crate::natives::all,
    });

    // ── Settings ────────────────────────────────────────────────────────────

    // The project's `physics` settings (how the simulation steps).
    p.add(pulsar_settings::project::ProjectSettingsRegistration {
        origin: p.origin(),
        name: "physics.simulation",
        register: crate::settings::register,
    });

    // ── Files ───────────────────────────────────────────────────────────────

    // The plugin's `examples/` folder: example materials, collision layer
    // tables and skeletal physics assets, read-only (`crate::examples`).
    p.add(crate::examples::provider(p.origin()));

    // ── Editor ──────────────────────────────────────────────────────────────

    #[cfg(feature = "editor")]
    editor::build(p);

    #[cfg(feature = "gpu")]
    build_rows(p);
}

/// The rows physics gives the renderer.
#[cfg(feature = "gpu")]
fn build_rows(p: &mut pulsar_plugins::PluginBuilder) {
    // The colliders as every effect reads them: each `ColliderComponent`
    // derives a collision source row under the frame's contract
    // (`helio_frame_api::collision::COLLISION_SOURCES`), with its body's
    // velocity while it moves. Whatever effect reacts to colliders places
    // the rows meant for it in its own join; physics names none of them.
    p.add(engine_backend::scene::SceneRowsRegistration {
        origin: p.origin(),
        name: "physics.collision_sources",
        register_columns: |store, device| {
            crate::components::collision_source::ColliderSourceRow::register_gpu_columns_growable(
                store, 64, device,
            );
        },
        derivation: None,
    });
}

/// What the editor adds: the physics asset editors and file types, and the
/// components' "Add component" entries, as a linked editor provider; and the
/// level's physics settings in World Settings.
#[cfg(feature = "editor")]
mod editor {
    use std::sync::Arc;

    use crate::builtin_provider::PhysicsBuiltinProvider;
    use plugin_editor_api::world_settings::{WorldSettingField, WorldSettingKind};

    pub(super) fn build(p: &mut pulsar_plugins::PluginBuilder) {
        // The property categories, translated where shown (`locales/`).
        pulsar_plugins::translations!(p);
        p.add(plugin_manager::PluginEditorProvider {
            origin: p.origin(),
            id: PhysicsBuiltinProvider::ID,
            create: || Arc::new(PhysicsBuiltinProvider),
        });

        // Drag handles that resize colliders, in the mode picker.
        p.add(ui_level_editor::extend::ToolModeRegistration {
            origin: p.origin(),
            id: "physics.colliders",
            order: 17,
            make: || Box::new(crate::collider_mode::ColliderMode),
        });

        // What the running level reports (`crate::problems`), translated.
        p.add(pulsar_findings::FindingTranslator {
            origin: p.origin(),
            id: "physics",
            prefix: "Physics.Problem.",
            template: |key| rust_i18n::t!(key).into_owned(),
        });

        // The level's physics settings, kept under the keys levels have always
        // stored them by.
        p.add(WorldSettingField {
            origin: p.origin(),
            id: "physics.enabled",
            section: "Physics",
            section_title: || rust_i18n::t!("Physics.World.Section").into_owned(),
            label: || rust_i18n::t!("Physics.World.Enabled").into_owned(),
            order: 0,
            key: "physics_enabled",
            kind: WorldSettingKind::Toggle { default: true },
        });

        p.add(WorldSettingField {
            origin: p.origin(),
            id: "physics.gravity",
            section: "Physics",
            section_title: || rust_i18n::t!("Physics.World.Section").into_owned(),
            label: || rust_i18n::t!("Physics.World.Gravity").into_owned(),
            order: 10,
            key: "gravity",
            kind: WorldSettingKind::Vector3 {
                default: [0.0, -9.81, 0.0],
                unit: "m/s²",
            },
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_component_class_is_registered() {
        for class in [
            RIGID_BODY_CLASS_NAME,
            COLLIDER_CLASS_NAME,
            JOINT_CLASS_NAME,
            CHARACTER_CONTROLLER_CLASS_NAME,
            FORCE_FIELD_CLASS_NAME,
            PHYSICS_GRID_CLASS_NAME,
            "PhysicsComponent",
            "RigidbodyComponent",
        ] {
            assert!(
                pulsar_world_registry::component_id_for_class(class).is_some(),
                "{class} is not a registered world component"
            );
        }
    }

    /// What other plugins use of these components is there, with the types they
    /// were told: a renamed or retyped property fails here and not silently in
    /// the plugin that uses it.
    #[test]
    fn the_component_apis_resolve() {
        assert!(physics_api::character::CharacterController::resolve().is_some());
        assert!(physics_api::body::RigidBody::resolve().is_some());
    }

    /// Every event a component declares is offered to scripts, once.
    #[test]
    fn every_declared_event_is_offered_to_scripts() {
        for spec in inventory::iter::<crate::physics_events::EventSpec> {
            let offered = inventory::iter::<ComponentEventRegistration>
                .into_iter()
                .filter(|registration| {
                    registration.class_name == spec.class
                        && (registration.declaration)().name == spec.qualified_name()
                })
                .count();
            assert_eq!(offered, 1, "{}", spec.qualified_name());
        }
    }

    /// Every registration of the plugin names this crate, so it resolves to
    /// the plugin's id.
    #[test]
    fn every_registration_resolves_to_the_plugin() {
        let ours: Vec<_> = pulsar_plugins::contributions()
            .into_iter()
            .filter(|summary| summary.origin == pulsar_plugins::origin!())
            .collect();
        assert!(ours
            .iter()
            .any(|summary| summary.category == "component.class"));
        for summary in &ours {
            assert_eq!(
                pulsar_plugins::plugin_of(summary.origin).map(|plugin| plugin.id.as_str()),
                Some("pulsar.physics"),
                "{summary:?}"
            );
        }
    }
}
