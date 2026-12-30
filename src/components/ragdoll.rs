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

use crate::behavior::{read_rows, Part, PhysicsBehavior, Rows, Touched};
use crate::math::StableMap;
use crate::sim::Sim;

/// The class name scripts and level files use.
pub const RAGDOLL_CLASS_NAME: &str = "RagdollComponent";

/// The behavior's name, which its own write-backs are noted under.
pub(crate) const BEHAVIOR: &str = "ragdoll";

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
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
            lying_at: None,
        }
    }
}

#[world_component]
impl RagdollComponent {}

fn ragdoll_of(world: &World, entity: Entity) -> Result<&RagdollComponent, String> {
    world
        .get::<RagdollComponent>(entity)
        .ok_or_else(|| "the object has no RagdollComponent".to_string())
}

fn edit(
    world: &mut World,
    entity: Entity,
    change: impl FnOnce(&mut RagdollComponent),
) -> Result<(), String> {
    let mut held = world
        .get_mut::<RagdollComponent>(entity)
        .ok_or("the object has no RagdollComponent")?;
    change(&mut held);
    Ok(())
}

#[pulsar_scenedb::component_methods]
impl RagdollComponent {
    /// Turn the ragdoll on or off. On, it starts from the pose shown now and
    /// keeps the speed the animation was moving each bone at. Off, the mesh
    /// blends back to its animation over `get_up_seconds`.
    #[world_method(category = "Physics")]
    fn set_ragdoll(world: &mut World, entity: Entity, enabled: bool) -> Result<(), String> {
        edit(world, entity, |ragdoll| ragdoll.ragdoll = enabled)
    }

    /// How much of the drawn pose the ragdoll replaces, 0 to 1.
    #[world_method(category = "Physics")]
    fn set_blend_weight(world: &mut World, entity: Entity, weight: f32) -> Result<(), String> {
        if !weight.is_finite() {
            return Err("the blend weight is not a number".to_string());
        }
        edit(world, entity, |ragdoll| {
            ragdoll.blend_weight = weight.clamp(0.0, 1.0)
        })
    }

    /// Whether the ragdoll is on.
    #[world_method(category = "Physics")]
    fn is_ragdoll(world: &mut World, entity: Entity) -> Result<bool, String> {
        Ok(ragdoll_of(world, entity)?.ragdoll)
    }

    /// Where the ragdoll lies (its first body, usually the pelvis), in the
    /// world. Move the object there before turning the ragdoll off to get up
    /// where it fell. Before the ragdoll has moved, the object's position.
    #[world_method(category = "Physics")]
    fn ragdoll_position(world: &mut World, entity: Entity) -> Result<Vec3, String> {
        if let Some([x, y, z]) = ragdoll_of(world, entity)?.lying_at {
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
