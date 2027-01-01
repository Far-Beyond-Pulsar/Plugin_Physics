//! Turning a skeletal mesh's ragdoll on and off.
//!
//! The bodies and joints are the mesh's `.physasset`, simulated by
//! `skeletal_rig`. Without this component a rig is always simulated as the
//! asset authors it. With it on the same object, the component says whether
//! the ragdoll is on, how much of the drawn pose it replaces, and how long the
//! mesh takes to return to its animation once it is off.

use engine_class_derive::{engine_class, world_component};
use glam::Vec3;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::{ComponentOwner, Transform};
use serde::{Deserialize, Serialize};

use crate::behavior::{read_rows, Part, PhysicsBehavior, Rows, Touched};
use crate::math::StableMap;
use crate::sim::Sim;

/// The class name scripts and level files use.
pub const RAGDOLL_CLASS_NAME: &str = "RagdollComponent";

/// The behavior's name, which its own write-backs are noted under.
pub(crate) const BEHAVIOR: &str = "ragdoll";

/// One simulated bone of a ragdoll, in its object's axes, as a saved game
/// holds it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SavedBone {
    /// The bone's name in the physics asset.
    pub bone: String,
    pub position: [f32; 3],
    /// A quaternion, x, y, z, w.
    pub rotation: [f32; 4],
    pub linear_velocity: [f32; 3],
    pub angular_velocity: [f32; 3],
}

#[engine_class(
    version = 2,
    category = "Physics",
    clone,
    debug,
    serialize,
    deserialize
)]
#[category("Ragdoll", category_color = "#FF6B6B")]
#[serde(default)]
pub struct RagdollComponent {
    /// Whether the mesh is a ragdoll now. Off, it has no bodies and shows its
    /// animation.
    #[property(category = "Ragdoll")]
    pub ragdoll: bool,
    /// How much of the drawn pose the ragdoll replaces: 1 is the simulation,
    /// 0 the animation. The bodies are simulated at every weight.
    #[property(min = 0.0, max = 1.0, step = 0.05, category = "Ragdoll")]
    pub blend_weight: f32,
    /// Also simulate the bodies the physics asset marks kinematic, so the whole
    /// character falls. Off, those bodies keep following the animation.
    #[property(category = "Ragdoll")]
    pub full_body: bool,
    /// Seconds to blend from where the ragdoll lay back to the animation when
    /// it is turned off. 0 snaps.
    #[property(min = 0.0, max = 10.0, step = 0.05, category = "Ragdoll")]
    pub get_up_seconds: f32,
    /// How the ragdoll lay and moved when the game was saved. Written right
    /// before a save (`keep_poses`) and taken by the rig when the component
    /// is loaded.
    #[doc(hidden)]
    #[serde(skip_serializing_if = "Option::is_none")]
    #[added(in = 2)]
    pub pose: Option<Vec<SavedBone>>,
    /// What the running simulation last said the pose is. Only the
    /// simulation writes it.
    #[doc(hidden)]
    #[serde(skip)]
    pub live: Option<Vec<SavedBone>>,
    /// Where the ragdoll's first body last was, in the world. Only the
    /// simulation writes it.
    #[doc(hidden)]
    #[serde(skip)]
    pub lying_at: Option<[f64; 3]>,
}

impl Default for RagdollComponent {
    fn default() -> Self {
        Self {
            ragdoll: false,
            blend_weight: 1.0,
            full_body: true,
            get_up_seconds: 0.4,
            pose: None,
            live: None,
            lying_at: None,
        }
    }
}

#[world_component]
impl RagdollComponent {}

// Scripts and Blueprints turn the ragdoll on and off and set its blend with the
// property nodes (`set_ragdoll`, `set_blend_weight`): a method of the same name
// would be a second native under it.
#[pulsar_scenedb::component_methods]
impl RagdollComponent {
    /// Where the ragdoll lies (its first body, usually the pelvis), in the
    /// world. Move the object there before turning the ragdoll off to get up
    /// where it fell. Before the ragdoll has moved, the object's position.
    #[world_method(category = "Physics")]
    fn ragdoll_position(world: &mut World, entity: Entity) -> Result<Vec3, String> {
        let held = world
            .get::<RagdollComponent>(entity)
            .ok_or("the object has no RagdollComponent")?;
        if let Some([x, y, z]) = held.lying_at {
            return Ok(glam::DVec3::new(x, y, z).as_vec3());
        }
        let owner = world
            .get::<ComponentOwner>(entity)
            .ok_or("the RagdollComponent belongs to no object")?
            .entity();
        let transform = world.get::<Transform>(owner).ok_or("the object is gone")?;
        Ok(glam::DVec3::from(transform.load().position).as_vec3())
    }
}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

/// Put what the simulation knows of each ragdoll into its component, so a save
/// holds it (`BeforeSaveRegistration`).
pub(crate) fn keep_poses(world: &mut World) {
    let stale: Vec<Entity> = world
        .query::<&RagdollComponent>()
        .filter(|(_, held)| {
            if held.ragdoll {
                held.live.is_some() && held.live != held.pose
            } else {
                held.live.is_some() || held.pose.is_some()
            }
        })
        .map(|(instance, _)| instance)
        .collect();
    for instance in stale {
        let Some(mut held) = world.get_mut::<RagdollComponent>(instance) else {
            continue;
        };
        if held.ragdoll {
            held.pose = held.live.clone();
        } else {
            held.pose = None;
            held.live = None;
        }
    }
}

/// What one object's component asks of its rigs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Settings {
    /// The component instance that says it.
    pub instance: Entity,
    pub ragdoll: bool,
    pub weight: f32,
    pub full_body: bool,
    pub get_up: f32,
}

/// The settings the simulation knows, by object.
#[derive(Default)]
pub(crate) struct State {
    pub by_owner: StableMap<Entity, Settings>,
    owners: StableMap<Entity, Entity>,
}

impl State {
    fn forget(&mut self, instance: Entity) {
        let Some(owner) = self.owners.remove(&instance) else {
            return;
        };
        if self
            .by_owner
            .get(&owner)
            .is_some_and(|settings| settings.instance == instance)
        {
            self.by_owner.remove(&owner);
        }
    }
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    read_rows::<RagdollComponent>(world, touched, |_| true).map(|rows| Box::new(rows) as Part)
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<RagdollComponent>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            state.by_owner.clear();
            state.owners.clear();
        }
        for &instance in &rows.remove {
            state.forget(instance);
        }
        for row in &rows.upsert {
            state.forget(row.instance);
            let finite = |value: f32, or: f32| if value.is_finite() { value } else { or };
            state.owners.insert(row.instance, row.owner);
            // A pose the simulation has not written over was loaded.
            if row.cfg.ragdoll && row.cfg.live.is_none() {
                if let Some(pose) = &row.cfg.pose {
                    crate::components::skeletal_rig::lay_as_saved(sim, row.owner, pose.clone());
                }
            }
            state.by_owner.insert(
                row.owner,
                Settings {
                    instance: row.instance,
                    ragdoll: row.cfg.ragdoll,
                    weight: finite(row.cfg.blend_weight, 1.0).clamp(0.0, 1.0),
                    full_body: row.cfg.full_body,
                    get_up: finite(row.cfg.get_up_seconds, 0.0).max(0.0),
                },
            );
        }
        crate::components::skeletal_rig::follow_ragdolls(sim, &state.by_owner);
    });
}

inventory::submit! {
    PhysicsBehavior {
        name: BEHAVIOR,
        // Before the rigs, so a rig is built as its component says.
        order: 14,
        component: component_id::<RagdollComponent>,
        read,
        apply,
        settle: None,
        before_step: None,
        after_steps: None,
        every_run: None,
        write_back: None,
    }
}
