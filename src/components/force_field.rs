//! A region that pushes bodies: wind, gravity wells, whirlpools, drag zones.

use std::collections::{HashMap, HashSet};
use std::sync::{Mutex, PoisonError};

use engine_class_derive::{engine_class, world_component};
use physics_api::world::LayerMask;
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use rapier3d::prelude::{Pose, RigidBodyHandle};
use serde::{Deserialize, Serialize};

use crate::behavior::{
    read_rows_with, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched,
};
use crate::declare_events;
use crate::hierarchy::{place_of, Above, Followers};
use crate::math::{array, length, single, vector, At};
use crate::sim::Sim;
use crate::space::Group;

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
    /// Directional fields: which way it pushes, in the owner's space.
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
/// `velocity`, all in the axes of the field's object.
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

/// What the simulation is told about one field. The row's transform is its place
/// in the world.
#[derive(Clone)]
struct Input {
    cfg: ForceFieldComponent,
    /// What its object is under, the nearest first.
    above: Vec<Above>,
}

/// Simulation-side state: the fields as stepped each run. The working copy
/// is replaced by every edit in SceneDB, and whenever its object or something
/// above that moved.
#[derive(Default)]
struct State {
    fields: HashMap<Entity, Row<Input>>,
    /// `(field object, body object)` pairs currently in range.
    inside: HashSet<(Entity, Entity)>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let followers = world.extension::<Mutex<Followers>>();
    let mut followers = followers.lock().unwrap_or_else(PoisonError::into_inner);
    let followers = &mut followers.fields;
    if touched.rescan {
        followers.clear();
    }
    let mut moved = touched.moved.clone();
    for &object in touched.carried {
        moved.extend(followers.of(object));
    }
    let touched = Touched {
        changed: touched.changed.clone(),
        removed: touched.removed.clone(),
        moved: &moved,
        ..*touched
    };
    let id = component_id::<ForceFieldComponent>();
    let mut rows = read_rows_with(world, &touched, id, |world, instance| {
        let cfg = world.get::<ForceFieldComponent>(instance)?;
        cfg.enabled.then(|| Input {
            cfg: cfg.clone(),
            above: Vec::new(),
        })
    })?;
    for &instance in &rows.remove {
        followers.forget(instance);
    }
    for row in &mut rows.upsert {
        if let Some((place, above)) = place_of(world, row.owner) {
            row.transform = place;
            row.cfg.above = above;
        }
        let above = row.cfg.above.iter().map(|one| one.object);
        let by = std::iter::once(row.owner).chain(above).collect();
        followers.note(row.instance, row.owner, by);
    }
    rows.reject_unplaceable(world);
    Some(Box::new(rows))
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<Input>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, _| {
        if rows.replace {
            state.fields.clear();
        }
        for instance in &rows.remove {
            state.fields.remove(instance);
        }
        for row in rows.upsert {
            state.fields.insert(row.instance, row);
        }
    });
}

/// Where a field is: on the body that takes its object along, which the scene
/// has a frame behind, or where the scene says.
fn stands(sim: &Sim, field: &Row<Input>) -> At {
    let told = At::of(&field.transform);
    let body = |object: Entity| {
        let &handle = sim.owner_body.get(&object)?;
        Some((handle, sim.bodies.get(handle)?))
    };
    // A character's body is not turned the way its object faces.
    let placed = |handle, body, seen: &Pose| {
        let walks = sim.walking.contains_key(&handle);
        (!walks).then(|| sim.at(body).then(seen))
    };
    if let Some((handle, body)) = body(field.owner) {
        return placed(handle, body, &Pose::IDENTITY).unwrap_or(told);
    }
    let ship = sim.grids.above(field.owner);
    for one in &field.cfg.above {
        if Some(one.object) == ship {
            return sim.grids.seat(field.owner).map_or(told, |(_, at)| at);
        }
        if let Some((handle, body)) = body(one.object) {
            let seen = Pose::from_parts(single(one.seen.position), one.seen.rotation.as_quat());
            return placed(handle, body, &seen).unwrap_or(told);
        }
    }
    told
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
                let layers = sim.layers.mask(&field.cfg.cfg.affected_layer, |name| {
                    sim.problems.layer(name, sim.layers.on());
                });
                (field, layers, stands(sim, field))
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
            let velocity = sim.space.out_axes(group, body.linvel());
            let at = sim.at(body).position;
            let on = body
                .colliders()
                .iter()
                .filter_map(|&collider| sim.colliders.get(collider))
                .fold(0, |on, c| on | c.collision_groups().memberships.bits());
            for (field, layers, stands) in &fields {
                // A body without a collider is on no layer.
                if !layers.intersects(LayerMask(on)) && *layers != LayerMask::ALL {
                    continue;
                }
                let offset = single(at - stands.position);
                let radius = field.cfg.cfg.radius;
                if !(radius > 0.0 && length(array(offset)) <= radius) {
                    continue;
                }
                inside.insert((field.owner, owner));
                // It pushes along its object's axes.
                let [offset, velocity] =
                    [offset, velocity].map(|v| array(stands.rotation.inverse() * v));
                let force = field_force(&field.cfg.cfg, offset, velocity);
                if force != [0.0; 3] {
                    forces.push((handle, array(stands.rotation * vector(force))));
                }
            }
        }
        // Of two fields on one object, the same one is named in every run.
        let by_owner: HashMap<Entity, Entity> =
            fields.iter().map(|(f, ..)| (f.owner, f.instance)).collect();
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
