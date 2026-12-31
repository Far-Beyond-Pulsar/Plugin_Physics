//! The project's physics simulation settings (`project.physics`): how often
//! and how accurately the simulation steps, when bodies sleep, and which
//! collision layers there are. A running simulation takes a change on its next
//! frame.
//!
//! What a body is and does stays on its components; gravity and whether a
//! level simulates at all are the level's (World Settings).

use engine_state::settings::{
    ConfigManager, ConfigValue, DropdownOption, FieldType, NamespaceSchema, SchemaEntry, Validator,
    NS_PROJECT,
};
use rapier3d::dynamics::RigidBodyActivation;

/// The project settings owner.
pub const OWNER: &str = "physics";

/// The setting that names the project's `.physlayers` table.
const COLLISION_LAYERS: &str = "collision_layers";

/// The step rates offered (steps a second).
const STEP_RATES: [i64; 6] = [30, 60, 90, 120, 180, 240];

/// How the simulation steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimConfig {
    /// Fixed steps a simulated second.
    pub step_hz: u32,
    /// Most steps run for one frame's time; past it time is dropped.
    pub max_substeps: u32,
    /// Constraint solver iterations a step.
    pub solver_iterations: usize,
    /// Most extra passes a step makes for bodies with continuous collision
    /// detection (0: none).
    pub ccd_substeps: usize,
    /// Whether bodies at rest sleep (a body whose component forbids sleeping
    /// never does).
    pub sleeping: bool,
    /// Seconds a body must rest before it sleeps.
    pub sleep_delay: f32,
    /// Whether the simulation says what to draw of itself
    /// (`crate::debug_draw`).
    pub debug_draw: bool,
}

impl Default for SimConfig {
    fn default() -> Self {
        let rapier = rapier3d::dynamics::IntegrationParameters::default();
        Self {
            step_hz: 60,
            max_substeps: 5,
            solver_iterations: rapier.num_solver_iterations,
            ccd_substeps: rapier.max_ccd_substeps,
            sleeping: true,
            sleep_delay: RigidBodyActivation::default_time_until_sleep(),
            debug_draw: false,
        }
    }
}

impl SimConfig {
    /// One step's length in seconds.
    pub fn step_seconds(&self) -> f32 {
        1.0 / self.step_hz.max(1) as f32
    }

    /// The `project.physics` values in `config`, the default for any that is
    /// missing or of another type.
    pub fn from_config(config: &ConfigManager) -> Self {
        let defaults = Self::default();
        let get = |key: &str| config.get(NS_PROJECT, OWNER, key).ok();
        let int = |key: &str, default: i64| {
            get(key)
                .and_then(|v| v.as_int().ok())
                .unwrap_or(default)
                .max(0)
        };
        Self {
            step_hz: int("step_rate", i64::from(defaults.step_hz)).max(1) as u32,
            max_substeps: int("max_substeps", i64::from(defaults.max_substeps)).max(1) as u32,
            solver_iterations: int("solver_iterations", defaults.solver_iterations as i64).max(1)
                as usize,
            ccd_substeps: int("ccd_substeps", defaults.ccd_substeps as i64) as usize,
            sleeping: get("allow_sleeping")
                .and_then(|v| v.as_bool().ok())
                .unwrap_or(defaults.sleeping),
            sleep_delay: get("sleep_delay")
                .and_then(|v| v.as_float().ok())
                .map_or(defaults.sleep_delay, |v| v.max(0.0) as f32),
            debug_draw: get(SHOW_PHYSICS_DEBUG)
                .and_then(|v| v.as_bool().ok())
                .unwrap_or(defaults.debug_draw),
        }
    }
}

/// The setting that draws bounds, contacts and sleep state in a running game.
const SHOW_PHYSICS_DEBUG: &str = "show_physics_debug";

/// The setting that draws every collider and joint, not the selection's only.
const SHOW_ALL_COLLIDERS: &str = "show_all_colliders";

/// Whether the editor viewport draws every collider and joint.
#[cfg(feature = "gpu")]
pub fn show_all_colliders(config: &ConfigManager) -> bool {
    config
        .get(NS_PROJECT, OWNER, SHOW_ALL_COLLIDERS)
        .ok()
        .and_then(|value| value.as_bool().ok())
        .unwrap_or(false)
}

/// The project's `.physlayers` table; empty: none.
pub fn collision_layers(config: &ConfigManager) -> String {
    config
        .get(NS_PROJECT, OWNER, COLLISION_LAYERS)
        .ok()
        .and_then(|value| value.as_str().ok().map(|path| path.trim().to_owned()))
        .unwrap_or_default()
}

/// Choose the project's table.
#[cfg(test)]
pub fn choose_collision_layers(config: &ConfigManager, path: &str) {
    let owner = config.owner_handle(NS_PROJECT, OWNER).unwrap();
    owner.set(COLLISION_LAYERS, path).unwrap();
}

/// Turn "Show Physics Debug" on or off.
#[cfg(test)]
pub fn choose_debug_draw(config: &ConfigManager, on: bool) {
    let owner = config.owner_handle(NS_PROJECT, OWNER).unwrap();
    owner.set(SHOW_PHYSICS_DEBUG, on).unwrap();
}

fn slider(
    description: &str,
    label: &str,
    page: &str,
    default: i64,
    (min, max): (i64, i64),
) -> SchemaEntry {
    SchemaEntry::new(description, default)
        .label(label)
        .page(page)
        .field_type(FieldType::Slider {
            min: min as f64,
            max: max as f64,
            step: 1.0,
        })
        .validator(Validator::int_range(min, max))
}

/// Register the `project.physics` settings.
pub fn register(cfg: &'static ConfigManager) {
    let defaults = SimConfig::default();
    let schema = NamespaceSchema::new(
        "Physics",
        "How the physics simulation steps and what collides",
    )
    .setting(
        "step_rate",
        SchemaEntry::new(
            "Fixed simulation steps a second, whatever the frame rate. Higher is more \
                 accurate and steadier for fast or stacked bodies, and costs in proportion",
            i64::from(defaults.step_hz),
        )
        .label("Step Rate")
        .page("Stepping")
        .field_type(FieldType::Dropdown {
            options: STEP_RATES
                .iter()
                .map(|hz| DropdownOption::new(format!("{hz} Hz"), hz.to_string()))
                .collect(),
        })
        .validator(Validator::int_range(STEP_RATES[0], STEP_RATES[5])),
    )
    .setting(
        "max_substeps",
        slider(
            "Most steps run to catch up on one long frame; past it the simulation slows \
                 down instead of stalling further",
            "Max Steps per Frame",
            "Stepping",
            i64::from(defaults.max_substeps),
            (1, 16),
        ),
    )
    .setting(
        "solver_iterations",
        slider(
            "Constraint solver iterations a step: more keep stacks and joints stiffer, \
                 and cost more",
            "Solver Iterations",
            "Accuracy",
            defaults.solver_iterations as i64,
            (1, 32),
        ),
    )
    .setting(
        "ccd_substeps",
        slider(
            "Most extra passes a step for bodies with continuous collision detection, so \
                 fast ones do not pass through walls (0: none)",
            "Continuous Collision Passes",
            "Accuracy",
            defaults.ccd_substeps as i64,
            (0, 8),
        ),
    )
    .setting(
        "allow_sleeping",
        SchemaEntry::new(
            "Bodies at rest stop being simulated until something touches them. Off, every \
                 body is simulated every step",
            defaults.sleeping,
        )
        .label("Allow Sleeping")
        .page("Sleeping")
        .field_type(FieldType::Checkbox),
    )
    .setting(
        "sleep_delay",
        SchemaEntry::new(
            "Seconds a body must rest before it sleeps",
            ConfigValue::Float(f64::from(defaults.sleep_delay)),
        )
        .label("Sleep Delay (s)")
        .page("Sleeping")
        .field_type(FieldType::Slider {
            min: 0.1,
            max: 10.0,
            step: 0.1,
        })
        .validator(Validator::float_range(0.1, 10.0)),
    )
    .setting(
        SHOW_ALL_COLLIDERS,
        SchemaEntry::new(
            "Draw every collider and joint in the editor viewport. Off, only those of \
                 the selected objects",
            false,
        )
        .label("Show All Colliders")
        .page("Viewport")
        .field_type(FieldType::Checkbox),
    )
    .setting(
        SHOW_PHYSICS_DEBUG,
        SchemaEntry::new(
            "Draw the simulation over a running game: each collider's bounds (green awake, \
                 blue asleep, grey fixed) and each contact with its normal (red)",
            false,
        )
        .label("Show Physics Debug")
        .page("Viewport")
        .field_type(FieldType::Checkbox),
    )
    .setting(
        COLLISION_LAYERS,
        SchemaEntry::new(
            "The .physlayers file whose layers colliders, characters and queries name, \
                 project-relative. Empty: everything collides with everything",
            "",
        )
        .label("Collision Layers")
        .page("Collision")
        .field_type(FieldType::PathSelector { directory: false }),
    );
    let _ = cfg.register(NS_PROJECT, OWNER, schema);
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A settings database holding only the physics schema.
    pub(crate) fn config() -> &'static ConfigManager {
        let config: &'static ConfigManager = Box::leak(Box::new(ConfigManager::new()));
        register(config);
        config
    }

    #[test]
    fn the_schema_defaults_are_the_default_configuration() {
        assert_eq!(SimConfig::from_config(config()), SimConfig::default());
    }

    #[test]
    fn the_collision_layers_are_the_chosen_file() {
        let config = config();
        assert_eq!(collision_layers(config), "");
        choose_collision_layers(config, " physics/game.physlayers ");
        assert_eq!(collision_layers(config), "physics/game.physlayers");
    }

    #[test]
    fn every_setting_reaches_the_configuration() {
        for (key, value) in [
            ("step_rate", ConfigValue::Int(120)),
            ("max_substeps", ConfigValue::Int(9)),
            ("solver_iterations", ConfigValue::Int(12)),
            ("ccd_substeps", ConfigValue::Int(3)),
            ("allow_sleeping", ConfigValue::Bool(false)),
            ("sleep_delay", ConfigValue::Float(2.5)),
        ] {
            let config = config();
            config
                .owner_handle(NS_PROJECT, OWNER)
                .unwrap()
                .set(key, value)
                .unwrap();
            assert_ne!(
                SimConfig::from_config(config),
                SimConfig::default(),
                "`{key}` reaches nothing"
            );
        }
    }
}
