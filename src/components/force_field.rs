//! A region that pushes bodies: wind, gravity wells, whirlpools, drag zones.

use std::collections::{HashMap, HashSet};

use engine_class_derive::{engine_class, world_component};
use physics_api::world::LayerMask;
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use rapier3d::prelude::RigidBodyHandle;
use serde::{Deserialize, Serialize};

use crate::behavior::{read_rows, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched};
use crate::declare_events;
use crate::math::{array, length, single, vector};
use crate::sim::Sim;
use crate::space::Group;
use glam::DVec3;

/// The class name scripts and level files use.
pub const FORCE_FIELD_CLASS_NAME: &str = "ForceFieldComponent";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum ForceFieldKind {
    /// Along `direction`, everywhere in range (wind, conveyor).
    #[default]
    Directional,
    /// Toward the owner (positive strength) or away (negative).
    Radial,
    /// Around the owner's Y axis (whirlpool, tornado).
    Vortex,
    /// Against the body's velocity (mud, thick air).
    Drag,
}

/// How strength falls off from the centre to `radius`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum FalloffMode {
    Constant,
    #[default]
    Linear,
    Quadratic,
}

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
#[category("Field", category_color = "#4ECDC4")]
#[category("Range", category_color = "#A78BFA")]
#[serde(default)]
pub struct ForceFieldComponent {
    #[property(category = "Field")]
    pub enabled: bool,
    #[property(category = "Field")]
    pub kind: ForceFieldKind,
    /// Force at full strength; for drag, the drag coefficient.
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Field")]
    pub strength: f32,
    /// Directional fields, in the owner's space.
    #[property(category = "Field")]
    pub direction: [f32; 3],
    #[property(min = 0.0, max = 100000.0, step = 0.1, category = "Range")]
    pub radius: f32,
    #[property(category = "Range")]
    pub falloff: FalloffMode,
    /// Only bodies with a collider on this layer feel it (several: separated
    /// by commas). Empty: all.
    #[property(category = "Range")]
    pub affected_layer: String,
}

impl Default for ForceFieldComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            kind: ForceFieldKind::Directional,
            strength: 10.0,
            direction: [0.0, 1.0, 0.0],
            radius: 5.0,
            falloff: FalloffMode::Linear,
            affected_layer: String::new(),
        }
    }
}

impl ForceFieldComponent {
    /// Strength scale in 0..=1 at `distance` from the centre; zero outside
    /// `radius`.
    pub fn falloff_at(&self, distance: f32) -> f32 {
        if !(0.0..=self.radius).contains(&distance) || self.radius <= 0.0 {
            return 0.0;
        }
        let t = 1.0 - distance / self.radius;
        match self.falloff {
            FalloffMode::Constant => 1.0,
            FalloffMode::Linear => t,
            FalloffMode::Quadratic => t * t,
        }
    }
}

#[world_component]
impl ForceFieldComponent {}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// `other` came within the field's radius.
    pub const BODY_ENTERED = (FORCE_FIELD_CLASS_NAME, "body_entered");
    /// `other` left the field's radius.
    pub const BODY_EXITED = (FORCE_FIELD_CLASS_NAME, "body_exited");
}

/// Force a field applies to a body `offset` from its centre moving at
/// `velocity`.
pub fn field_force(field: &ForceFieldComponent, offset: [f32; 3], velocity: [f32; 3]) -> [f32; 3] {
    let scale = field.strength * field.falloff_at(length(offset));
    if scale == 0.0 {
        return [0.0; 3];
    }
    let unit = |v: [f32; 3]| {
        let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if len <= f32::EPSILON {
            [0.0; 3]
        } else {
            [v[0] / len, v[1] / len, v[2] / len]
        }
    };
    let direction = match field.kind {
        ForceFieldKind::Directional => unit(field.direction),
        ForceFieldKind::Radial => unit([-offset[0], -offset[1], -offset[2]]),
        // Y x offset: counter-clockwise seen from above.
        ForceFieldKind::Vortex => unit([offset[2], 0.0, -offset[0]]),
        ForceFieldKind::Drag => {
            return [
                -velocity[0] * scale,
                -velocity[1] * scale,
                -velocity[2] * scale,
            ];
        }
    };
    direction.map(|d| d * scale)
}

/// Simulation-side state: the fields as stepped each run. The working copy
/// is replaced by every edit in SceneDB; the field's centre follows its
/// object when that moves.
#[derive(Default)]
struct State {
    fields: HashMap<Entity, Row<ForceFieldComponent>>,
    /// `(field object, body object)` pairs currently in range.
    inside: HashSet<(Entity, Entity)>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    read_rows::<ForceFieldComponent>(world, touched, |c| c.enabled)
        .map(|rows| Box::new(rows) as Part)
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<ForceFieldComponent>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, _| {
        if rows.replace {
            state.fields.clear();
        }
        for instance in &rows.remove {
            state.fields.remove(instance);
        }
        for mut row in rows.upsert {
            // Rows that did not move arrive with a possibly stale transform:
            // keep the centre the field already had.
            if let (false, Some(old)) = (row.moved, state.fields.get(&row.instance)) {
                row.transform = old.transform;
            }
            state.fields.insert(row.instance, row);
        }
    });
}

/// `pairs` in an order of their own, for events said the same way every run.
fn in_order<'a>(pairs: impl Iterator<Item = &'a (Entity, Entity)>) -> Vec<(Entity, Entity)> {
    let mut pairs: Vec<_> = pairs.copied().collect();
    pairs.sort_unstable_by_key(|(field, body)| (field.bits(), body.bits()));
    pairs
}

/// Push every dynamic body in range, and report who came and went.
fn before_step(sim: &mut Sim, out: &mut Output) {
    sim.with_state::<State, _>(|state, sim| {
        if state.fields.is_empty() && state.inside.is_empty() {
            return;
        }
        let mut forces: Vec<(RigidBodyHandle, [f32; 3])> = Vec::new();
        let mut inside = HashSet::new();
        // Forces add up in the same order in every run.
        let mut rows: Vec<_> = state.fields.values().collect();
        rows.sort_by_key(|field| field.instance.bits());
        let fields: Vec<_> = rows
            .into_iter()
            .map(|field| {
                let layers = sim.layers.mask(&field.cfg.affected_layer, |name| {
                    sim.problems.layer(name, sim.layers.on());
                });
                (field, layers)
            })
            .collect();
        let mut owners: Vec<(Entity, RigidBodyHandle)> =
            sim.owner_body.iter().map(|(o, h)| (*o, *h)).collect();
        owners.sort_by_key(|(owner, _)| owner.bits());
        for (owner, handle) in owners {
            let Some(body) = sim.bodies.get(handle) else {
                continue;
            };
            if !body.is_dynamic() {
                continue;
            }
            // In the world's axes, as fields are.
            let group = Group::of(body.user_data);
            let velocity = array(sim.space.out_axes(group, body.linvel()));
            let at = sim.at(body).position;
            let on = body
                .colliders()
                .iter()
                .filter_map(|&collider| sim.colliders.get(collider))
                .fold(0, |on, c| on | c.collision_groups().memberships.bits());
            for (field, layers) in &fields {
                // A body without a collider is on no layer.
                if !layers.intersects(LayerMask(on)) && *layers != LayerMask::ALL {
                    continue;
                }
                let offset = array(single(at - DVec3::from(field.transform.position)));
                let radius = field.cfg.radius;
                if radius > 0.0 && length(offset) <= radius {
                    inside.insert((field.owner, owner));
                }
                let force = field_force(&field.cfg, offset, velocity);
                if force != [0.0; 3] {
                    forces.push((handle, force));
                }
            }
        }
        // Of two fields on one object, the same one is named in every run.
        let by_owner: HashMap<Entity, Entity> =
            fields.iter().map(|(f, _)| (f.owner, f.instance)).collect();
        for (field, body) in in_order(inside.difference(&state.inside)) {
            if let Some(&component) = by_owner.get(&field) {
                out.events.push(PhysEvent {
                    spec: BODY_ENTERED,
                    owner: field,
                    component,
                    other: Some(body),
                });
            }
        }
        for (field, body) in in_order(state.inside.difference(&inside)) {
            if let Some(&component) = by_owner.get(&field) {
                out.events.push(PhysEvent {
                    spec: BODY_EXITED,
                    owner: field,
                    component,
                    other: Some(body),
                });
            }
        }
        state.inside = inside;
        for (handle, force) in forces {
            let group = sim.bodies.get(handle).map(|body| Group::of(body.user_data));
            let force = sim
                .space
                .into_axes(group.unwrap_or(Group::HOME), vector(force));
            sim.push(handle, force, true);
        }
    });
}

inventory::submit! {
    PhysicsBehavior {
        name: "force_field",
        order: 30,
        component: component_id::<ForceFieldComponent>,
        read,
        apply,
        settle: None,
        before_step: Some(before_step),
        after_steps: None,
        every_run: None,
        write_back: None,
    }
}

#[cfg(test)]
mod behavior_tests {
    use super::*;

    #[test]
    fn force_fields_fall_off_and_point_the_right_way() {
        let mut field = ForceFieldComponent::default();
        field.kind = ForceFieldKind::Radial;
        field.strength = 10.0;
        field.radius = 10.0;
        field.falloff = FalloffMode::Linear;
        let f = field_force(&field, [5.0, 0.0, 0.0], [0.0; 3]);
        assert!(f[0] < 0.0 && f[1] == 0.0, "pulls toward the centre: {f:?}");
        assert_eq!(field_force(&field, [11.0, 0.0, 0.0], [0.0; 3]), [0.0; 3]);
        field.kind = ForceFieldKind::Drag;
        let f = field_force(&field, [1.0, 0.0, 0.0], [4.0, 0.0, 0.0]);
        assert!(f[0] < 0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn falloff_is_zero_outside_range() {
        let mut f = ForceFieldComponent::default();
        assert_eq!(f.falloff_at(5.5), 0.0);
        assert_eq!(f.falloff_at(-1.0), 0.0);
        assert_eq!(f.falloff_at(0.0), 1.0);
        assert!((f.falloff_at(2.5) - 0.5).abs() < 1e-6);
        f.falloff = FalloffMode::Quadratic;
        assert!((f.falloff_at(2.5) - 0.25).abs() < 1e-6);
        f.falloff = FalloffMode::Constant;
        assert_eq!(f.falloff_at(5.0), 1.0);
    }
}

#[cfg(test)]
mod order_tests {
    use super::*;
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder};

    /// Many fields on one body add up to the same bits in every run.
    #[test]
    fn overlapping_fields_push_the_same_in_every_run() {
        let pushed = || {
            let mut world = World::new();
            let mut sim = Sim::with_gravity([0.0; 3]);
            let body = RigidBodyBuilder::dynamic().build();
            let at = crate::math::At::upright([0.3, 0.2, 0.1]);
            let body = sim.insert_body(world.spawn(), &at, body);
            sim.colliders
                .insert_with_parent(ColliderBuilder::ball(0.5), body, &mut sim.bodies);
            let row = |index: usize| {
                let mut cfg = ForceFieldComponent::default();
                cfg.kind = ForceFieldKind::Radial;
                cfg.strength = 1.7 + index as f32 * 0.37;
                let instance = world.spawn();
                let mut transform =
                    pulsar_world_registry::pulsar_scene_model::TransformValue::default();
                transform.position = [f64::from(index as u32).sin(), 0.1, 0.7];
                Row {
                    instance,
                    owner: instance,
                    transform,
                    moved: true,
                    cfg,
                }
            };
            let rows = Rows {
                replace: true,
                upsert: (0..40).map(row).collect(),
                remove: Vec::new(),
            };
            apply(&mut sim, Box::new(rows));
            for _ in 0..20 {
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            array(sim.bodies[body].translation()).map(f32::to_bits)
        };
        let first = pushed();
        for _ in 0..5 {
            assert_eq!(pushed(), first);
        }
    }
}
