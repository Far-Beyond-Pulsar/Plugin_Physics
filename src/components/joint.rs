//! A constraint between this object's body and another's.

use std::collections::{HashMap, HashSet};
use std::hash::{Hash, Hasher};
use std::sync::atomic::{AtomicU64, Ordering};

use engine_class_derive::{engine_class, world_component};
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::{Name, SceneWorldExt as _};
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

use crate::behavior::{
    read_rows, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched, WriteCtx,
};
use crate::declare_events;
use crate::grids;
use crate::math::{vector, At, StableMap};
use crate::sim::Sim;
use crate::space::Group;

/// The class name scripts and level files use.
pub const JOINT_CLASS_NAME: &str = "JointComponent";

/// The stiffness (Hz) of a joint that can break against its limits.
///
/// Rapier's limit rows push only in a substep that begins past the limit, and
/// it keeps the last substep's impulse only. At the default joint stiffness a
/// body resting on a stop sits within rounding of it, so that impulse is often
/// nothing. This soft, it rests a few hundredths of a millimetre past the stop
/// and the row carries the load in every substep.
const BREAKABLE_STOP_HZ: f32 = 60.0;

/// How strongly a velocity motor holds its speed (1/s), and how a position
/// motor pulls to its target: the spring of a critically damped motion at
/// 4 Hz. Both are of the motion, whatever the bodies weigh; the motor's
/// strength is what limits the force.
const MOTOR_VELOCITY_DAMPING: f32 = 1000.0;
const MOTOR_STIFFNESS: f32 = 632.0;
const MOTOR_DAMPING: f32 = 50.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum JointKind {
    /// Welds the bodies together.
    #[default]
    Fixed,
    /// Rotates about `axis` (a door, a wheel). Limits are angles in degrees.
    Hinge,
    /// Slides along `axis`. Limits are distances.
    Slider,
    /// Free rotation about the anchor, like a shoulder.
    BallSocket,
    /// Pulls toward `rest_length` apart with `stiffness` and `damping`.
    Spring,
}

/// What drives a hinge or a slider.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum MotorMode {
    /// Moves freely.
    #[default]
    Off,
    /// Holds `motor_velocity`.
    Velocity,
    /// Goes to `motor_position` and holds it.
    Position,
}

/// The newest break or reconnect asked of any joint. One count for all, so
/// that a component put in the place of another never has a number the
/// simulation heard from that one.
static NEWEST_ORDER: AtomicU64 = AtomicU64::new(0);

/// The last time a script broke or reconnected a joint.
#[derive(Clone, Copy, Debug, Default)]
pub struct JointOrder {
    /// Zero: never.
    number: u64,
    broken: bool,
}

#[engine_class(
    version = 2,
    category = "Physics",
    clone,
    debug,
    serialize,
    deserialize
)]
#[category("Joint", category_color = "#F4C542")]
#[category("Limits", category_color = "#A78BFA")]
#[category("Motor", category_color = "#F97316")]
#[category("Spring", category_color = "#4ECDC4", default_collapsed = true)]
#[serde(default)]
pub struct JointComponent {
    #[property(category = "Joint")]
    pub kind: JointKind,
    /// The object this joint connects to, by id or name. Empty: the world.
    #[property(category = "Joint")]
    pub connected_object: String,
    /// Anchor on this object, in its space.
    #[property(category = "Joint")]
    pub anchor: [f32; 3],
    /// Anchor on the connected object, in its space.
    #[property(category = "Joint")]
    pub connected_anchor: [f32; 3],
    /// Hinge and slider axis, in this object's space.
    #[property(category = "Joint")]
    pub axis: [f32; 3],
    #[property(category = "Joint")]
    pub collide_connected: bool,
    /// Force in newtons at which the joint breaks, until it is edited. A body
    /// of 1 kg at rest weighs 9.81. Zero: unbreakable.
    #[property(min = 0.0, max = 1000000.0, step = 1.0, category = "Joint")]
    pub break_force: f32,
    #[property(category = "Limits")]
    pub limits_enabled: bool,
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Limits")]
    pub limit_min: f32,
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Limits")]
    pub limit_max: f32,
    /// What drives a hinge or a slider. Other kinds have no motor.
    #[property(category = "Motor")]
    pub motor: MotorMode,
    /// The speed a velocity motor holds: degrees per second for a hinge,
    /// metres per second for a slider. Signed as the limits are.
    #[property(min = -100000.0, max = 100000.0, step = 1.0, category = "Motor")]
    pub motor_velocity: f32,
    /// Where a position motor goes: degrees for a hinge (-180 to 180), metres
    /// for a slider. Measured as the limits are.
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Motor")]
    pub motor_position: f32,
    /// The most the motor pushes with: newton metres for a hinge, newtons for
    /// a slider.
    #[property(min = 0.0, max = 1000000.0, step = 1.0, category = "Motor")]
    pub motor_strength: f32,
    #[property(min = 0.0, max = 1000000.0, step = 0.1, category = "Spring")]
    pub stiffness: f32,
    #[property(min = 0.0, max = 1000000.0, step = 0.1, category = "Spring")]
    pub damping: f32,
    #[property(min = 0.0, max = 100000.0, step = 0.01, category = "Spring")]
    pub rest_length: f32,
    /// Whether the joint is broken, by its load or by a script: saved with the
    /// game, and kept current by the simulation. Unset it, or edit the joint,
    /// to join it again.
    #[property(category = "Joint")]
    #[added(in = 2)]
    pub broken: bool,
    /// What a script last asked. Public so that a joint can be written with
    /// `..Default::default()`; only the joint uses it.
    #[doc(hidden)]
    #[serde(skip)]
    pub order: JointOrder,
}

impl Default for JointComponent {
    fn default() -> Self {
        Self {
            kind: JointKind::Fixed,
            connected_object: String::new(),
            anchor: [0.0; 3],
            connected_anchor: [0.0; 3],
            axis: [1.0, 0.0, 0.0],
            collide_connected: false,
            break_force: 0.0,
            limits_enabled: false,
            limit_min: -45.0,
            limit_max: 45.0,
            motor: MotorMode::Off,
            motor_velocity: 0.0,
            motor_position: 0.0,
            motor_strength: 1000.0,
            stiffness: 100.0,
            damping: 5.0,
            rest_length: 1.0,
            broken: false,
            order: JointOrder::default(),
        }
    }
}

impl JointComponent {
    /// `(min, max)` in order, or `None` when limits are off.
    pub fn limits(&self) -> Option<(f32, f32)> {
        self.limits_enabled.then(|| {
            (
                self.limit_min.min(self.limit_max),
                self.limit_min.max(self.limit_max),
            )
        })
    }

    /// Whether every setting of the joint itself is the same: a broken joint
    /// stays broken until one changes. The motor's settings are not among
    /// them, so driving a broken joint does not mend it.
    fn same_settings(&self, other: &Self) -> bool {
        self.kind == other.kind
            && self.connected_object == other.connected_object
            && self.anchor == other.anchor
            && self.connected_anchor == other.connected_anchor
            && self.axis == other.axis
            && self.collide_connected == other.collide_connected
            && self.break_force == other.break_force
            && self.limits_enabled == other.limits_enabled
            && self.limit_min == other.limit_min
            && self.limit_max == other.limit_max
            && self.stiffness == other.stiffness
            && self.damping == other.damping
            && self.rest_length == other.rest_length
    }

    /// The axis as a unit vector; X when it is zero or not finite.
    pub fn unit_axis(&self) -> [f32; 3] {
        let [x, y, z] = self.axis;
        let len = (x * x + y * y + z * z).sqrt();
        if len.is_finite() && len > 1e-6 {
            [x / len, y / len, z / len]
        } else {
            [1.0, 0.0, 0.0]
        }
    }
}

#[world_component]
impl JointComponent {}

/// Change the joint component `entity`.
fn edit(
    world: &mut World,
    entity: Entity,
    change: impl FnOnce(&mut JointComponent),
) -> Result<(), String> {
    let mut joint = world
        .get_mut::<JointComponent>(entity)
        .ok_or("the object has no JointComponent")?;
    change(&mut joint);
    Ok(())
}

/// Turn on the motor of the joint component `entity`.
fn drive(
    world: &mut World,
    entity: Entity,
    mode: MotorMode,
    target: f32,
    strength: f32,
) -> Result<(), String> {
    let kind = world
        .get::<JointComponent>(entity)
        .ok_or("the object has no JointComponent")?
        .kind;
    if !matches!(kind, JointKind::Hinge | JointKind::Slider) {
        return Err("only a hinge or a slider has a motor".into());
    }
    if !(target.is_finite() && strength.is_finite() && strength >= 0.0) {
        return Err("a motor needs a finite target and a strength of zero or more".into());
    }
    edit(world, entity, |joint| {
        joint.motor = mode;
        joint.motor_strength = strength;
        match mode {
            MotorMode::Velocity => joint.motor_velocity = target,
            MotorMode::Position => joint.motor_position = target,
            MotorMode::Off => {}
        }
    })
}

/// Break or reconnect the joint component `entity`.
fn order(world: &mut World, entity: Entity, broken: bool) -> Result<(), String> {
    edit(world, entity, |joint| {
        joint.broken = broken;
        joint.order = JointOrder {
            number: NEWEST_ORDER.fetch_add(1, Ordering::Relaxed) + 1,
            broken,
        };
    })
}

// The properties have their own nodes (`set_motor`, `set_motor_velocity`), so
// these are named apart from them.
#[pulsar_scenedb::component_methods]
impl JointComponent {
    /// Turn the motor on at a speed: degrees per second for a hinge, metres
    /// per second for a slider. `strength` is the most it pushes with (newton
    /// metres, or newtons).
    #[world_method(category = "Physics")]
    fn drive_motor(
        world: &mut World,
        entity: Entity,
        velocity: f32,
        strength: f32,
    ) -> Result<(), String> {
        drive(world, entity, MotorMode::Velocity, velocity, strength)
    }

    /// Turn the motor on toward a position, and hold it there: degrees for a
    /// hinge, metres for a slider. `strength` is the most it pushes with.
    #[world_method(category = "Physics")]
    fn move_motor(
        world: &mut World,
        entity: Entity,
        position: f32,
        strength: f32,
    ) -> Result<(), String> {
        drive(world, entity, MotorMode::Position, position, strength)
    }

    /// Turn the motor off: the joint moves freely.
    #[world_method(category = "Physics")]
    fn stop_motor(world: &mut World, entity: Entity) -> Result<(), String> {
        edit(world, entity, |joint| joint.motor = MotorMode::Off)
    }

    /// Let go of the connected object until the joint is reconnected.
    #[world_method(category = "Physics")]
    fn break_joint(world: &mut World, entity: Entity) -> Result<(), String> {
        order(world, entity, true)
    }

    /// Join again a joint that broke, by its load or by a script.
    #[world_method(category = "Physics")]
    fn reconnect_joint(world: &mut World, entity: Entity) -> Result<(), String> {
        order(world, entity, false)
    }

    /// Whether the joint is broken.
    #[reflect_method(side_effect_free, category = "Physics")]
    fn is_broken(&self) -> bool {
        self.broken
    }
}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// The joint's load exceeded `break_force` and it was removed. `other` is
    /// the object it connected to, if any.
    pub const JOINT_BROKEN = (JOINT_CLASS_NAME, "joint_broken");
}

impl JointComponent {
    fn signature(&self, body1: RigidBodyHandle, body2: RigidBodyHandle) -> u64 {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        (self.kind as u8, self.collide_connected, self.limits_enabled).hash(&mut h);
        self.breaks_against_a_stop().hash(&mut h);
        body1.into_raw_parts().hash(&mut h);
        body2.into_raw_parts().hash(&mut h);
        for v in [
            self.anchor,
            self.connected_anchor,
            self.axis,
            [self.limit_min, self.limit_max, self.stiffness],
            [self.damping, self.rest_length, 0.0],
        ] {
            v.map(f32::to_bits).hash(&mut h);
        }
        h.finish()
    }

    /// Whether a limit's load has to be read to break this joint.
    fn breaks_against_a_stop(&self) -> bool {
        self.break_force > 0.0
            && self.limits_enabled
            && matches!(self.kind, JointKind::Hinge | JointKind::Slider)
    }

    /// Which motor is on, as far as the simulation has to be told.
    fn motor_signature(&self) -> (u8, u32, u32) {
        let target = match self.motor {
            MotorMode::Off => return (0, 0, 0),
            MotorMode::Velocity => self.motor_velocity,
            MotorMode::Position => self.motor_position,
        };
        (
            self.motor as u8,
            target.to_bits(),
            self.motor_strength.to_bits(),
        )
    }

    /// Set the motor of `joint` as the settings say. Changing it keeps the
    /// joint, and so what it has pushed with.
    fn set_motor(&self, joint: &mut GenericJoint) {
        let (axis, mask) = match self.kind {
            JointKind::Hinge => (JointAxis::AngX, JointAxesMask::ANG_X),
            JointKind::Slider => (JointAxis::LinX, JointAxesMask::LIN_X),
            _ => return,
        };
        // Degrees for a hinge, as its limits are.
        let unit = |v: f32| match self.kind {
            JointKind::Hinge => v.to_radians(),
            _ => v,
        };
        let finite = |v: f32| if v.is_finite() { v } else { 0.0 };
        match self.motor {
            MotorMode::Off => {
                joint.motor_axes.remove(mask);
                joint.motors[axis as usize].impulse = 0.0;
                return;
            }
            MotorMode::Velocity => {
                joint.set_motor_velocity(
                    axis,
                    unit(finite(self.motor_velocity)),
                    MOTOR_VELOCITY_DAMPING,
                );
            }
            MotorMode::Position => {
                joint.set_motor_position(
                    axis,
                    unit(finite(self.motor_position)),
                    MOTOR_STIFFNESS,
                    MOTOR_DAMPING,
                );
            }
        }
        joint.set_motor_max_force(axis, finite(self.motor_strength).max(0.0));
    }

    fn joint(&self) -> GenericJoint {
        let axis = vector(self.unit_axis());
        let (a1, a2) = (vector(self.anchor), vector(self.connected_anchor));
        let mut joint: GenericJoint = match self.kind {
            JointKind::Fixed => FixedJointBuilder::new()
                .local_anchor1(a1)
                .local_anchor2(a2)
                .contacts_enabled(self.collide_connected)
                .build()
                .into(),
            JointKind::Hinge => {
                let mut b = RevoluteJointBuilder::new(axis)
                    .local_anchor1(a1)
                    .local_anchor2(a2)
                    .contacts_enabled(self.collide_connected);
                if let Some((lo, hi)) = self.limits() {
                    b = b.limits([lo.to_radians(), hi.to_radians()]);
                }
                b.build().into()
            }
            JointKind::Slider => {
                let mut b = PrismaticJointBuilder::new(axis)
                    .local_anchor1(a1)
                    .local_anchor2(a2)
                    .contacts_enabled(self.collide_connected);
                if let Some((lo, hi)) = self.limits() {
                    b = b.limits([lo, hi]);
                }
                b.build().into()
            }
            JointKind::BallSocket => SphericalJointBuilder::new()
                .local_anchor1(a1)
                .local_anchor2(a2)
                .contacts_enabled(self.collide_connected)
                .build()
                .into(),
            JointKind::Spring => {
                SpringJointBuilder::new(self.rest_length, self.stiffness, self.damping)
                    .local_anchor1(a1)
                    .local_anchor2(a2)
                    .contacts_enabled(self.collide_connected)
                    .build()
                    .into()
            }
        };
        self.set_motor(&mut joint);
        if self.breaks_against_a_stop() {
            joint.softness.natural_frequency = BREAKABLE_STOP_HZ;
        }
        joint
    }
}

/// The changed joint rows plus the object each `connected_object` name
/// resolved to when it was read.
struct JointPart {
    rows: Option<Rows<JointComponent>>,
    connected: HashMap<Entity, Entity>,
    /// Joints that were waiting for a name which an object now has.
    retargets: Vec<(Entity, Entity)>,
}

/// Kept on a joint instance that names an object, so a name nobody had yet is
/// found when an object with it appears.
struct Named {
    name: String,
    found: Option<Entity>,
}

/// A joint the simulation wants. It is kept without a Rapier joint while
/// either of its bodies is missing, and connected as soon as both exist.
struct Wanted {
    row: Row<JointComponent>,
    connected: Option<Entity>,
    joint: Option<(ImpulseJointHandle, u64)>,
    /// The motor the joint has ([`JointComponent::motor_signature`]).
    motor: (u8, u32, u32),
    /// The fixed body a joint to the world holds on to.
    post: Option<RigidBodyHandle>,
    broken: bool,
    /// The last break or reconnect it heard of ([`JointOrder`]).
    heard: u64,
    /// What the component was last told of `broken` and `heard`.
    shown: (bool, u64),
    /// Where the joint to the world was last put.
    anchored: Option<[f32; 3]>,
    /// How the two bodies were turned relative to each other when they were
    /// first joined: what the joint holds (and measures a hinge's angle from).
    rest: Option<Rotation>,
}

#[derive(Default)]
struct State {
    joints: StableMap<Entity, Wanted>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let rows = read_rows::<JointComponent>(world, touched, |_| true);
    let mut connected = HashMap::new();
    if let Some(rows) = &rows {
        for &instance in &rows.remove {
            if world.is_alive(instance) {
                world.remove::<Named>(instance);
            }
        }
        // Names are only looked up for joints that name something.
        let names: HashMap<String, Entity> = if rows
            .upsert
            .iter()
            .any(|r| !r.cfg.connected_object.is_empty())
        {
            world
                .query::<&Name>()
                .map(|(entity, name)| (name.0.clone(), entity))
                .collect()
        } else {
            HashMap::new()
        };
        for row in &rows.upsert {
            let name = &row.cfg.connected_object;
            if name.is_empty() {
                world.remove::<Named>(row.instance);
                continue;
            }
            let found = world.entity_for(name).or_else(|| names.get(name).copied());
            if let Some(other) = found {
                connected.insert(row.instance, other);
            }
            let name = name.clone();
            world.insert(row.instance, Named { name, found });
        }
    }
    let retargets = retarget(world, touched.moved);
    if rows.is_none() && retargets.is_empty() {
        return None;
    }
    Some(Box::new(JointPart {
        rows,
        connected,
        retargets,
    }) as Part)
}

/// The waiting joints whose object is among those that just appeared (or were
/// moved): `(joint, object)`.
fn retarget(world: &mut World, moved: &HashSet<Entity>) -> Vec<(Entity, Entity)> {
    if moved.is_empty() {
        return Vec::new();
    }
    let waiting: Vec<(Entity, String)> = world
        .query::<&Named>()
        .filter(|(_, named)| named.found.is_none_or(|e| !world.is_alive(e)))
        .map(|(instance, named)| (instance, named.name.clone()))
        .collect();
    let mut found = Vec::new();
    for (instance, name) in waiting {
        // Of two with the name, the same one in every run.
        let other = moved
            .iter()
            .copied()
            .filter(|&e| {
                world.get::<Name>(e).is_some_and(|n| n.0 == name)
                    || world.stable_id_of(e) == Some(name.as_str())
            })
            .min_by_key(|e| e.bits());
        if let Some(other) = other {
            let named = Named {
                name,
                found: Some(other),
            };
            world.insert(instance, named);
            found.push((instance, other));
        }
    }
    found
}

fn disconnect(sim: &mut Sim, wanted: &mut Wanted) {
    if let Some((handle, _)) = wanted.joint.take() {
        sim.impulse_joints.remove(handle, true);
    }
}

fn remove_post(sim: &mut Sim, wanted: &mut Wanted) {
    if let Some(post) = wanted.post.take() {
        sim.remove(post);
    }
}

/// Bring the Rapier joint in line with `wanted` and the bodies that exist.
fn connect(sim: &mut Sim, wanted: &mut Wanted) {
    let cfg = &wanted.row.cfg;
    let body1 = sim.owner_body.get(&wanted.row.owner).copied();
    // Empty name: the world. A name nobody has: not connected yet.
    let to_world = wanted.connected.is_none() && cfg.connected_object.is_empty();
    let body2 = if to_world {
        let at = At::upright(cfg.connected_anchor.map(f64::from));
        match wanted.post {
            // One in a physics grid has gone with it since: it is put again
            // only when the joint says another place.
            Some(post) if wanted.anchored != Some(cfg.connected_anchor) => sim.put(post, &at),
            Some(_) => {}
            None => wanted.post = Some(sim.insert_at(&at, RigidBodyBuilder::fixed().build())),
        }
        wanted.anchored = Some(cfg.connected_anchor);
        wanted.post
    } else {
        remove_post(sim, wanted);
        wanted
            .connected
            .and_then(|other| sim.owner_body.get(&other).copied())
    };
    let cfg = &wanted.row.cfg;
    // A joint between a body and itself is nothing.
    let (Some(body1), Some(body2)) = (body1, body2.filter(|&b| Some(b) != body1)) else {
        disconnect(sim, wanted);
        return;
    };
    // From inside a physics grid, a joint to the grid's own body holds on to a
    // post in the grid.
    let (body1, body2) = (
        grids::seen_from(sim, body1, body2),
        grids::seen_from(sim, body2, body1),
    );
    if wanted.broken {
        disconnect(sim, wanted);
        return;
    }
    let signature = cfg.signature(body1, body2);
    let mut joint = cfg.joint();
    if to_world {
        // The post stands on it.
        joint.local_frame2.translation = Vector::ZERO;
    }
    let motor = cfg.motor_signature();
    if let Some((handle, current)) = wanted.joint {
        if current == signature && sim.impulse_joints.get(handle).is_some() {
            if wanted.motor != motor {
                if let Some(held) = sim.impulse_joints.get_mut(handle, true) {
                    cfg.set_motor(&mut held.data);
                }
                wanted.motor = motor;
            }
            return;
        }
        disconnect(sim, wanted);
    }
    let (Some(a), Some(b)) = (sim.bodies.get(body1), sim.bodies.get(body2)) else {
        return;
    };
    // Join the bodies as they stand, instead of turning one to the other. As
    // the world sees them: one may be in a grid and the other not yet.
    let turned = |body: &RigidBody| sim.space.turn(Group::of(body.user_data)) * *body.rotation();
    let rest = *wanted
        .rest
        .get_or_insert_with(|| turned(b).inverse() * turned(a));
    joint.local_frame2.rotation = rest * joint.local_frame1.rotation;
    let handle = sim.impulse_joints.insert(body1, body2, joint, true);
    wanted.joint = Some((handle, signature));
    wanted.motor = motor;
}

/// Bodies went into or out of physics grids: join again what is to hold on to
/// another body there.
pub(crate) fn regroup(sim: &mut Sim) {
    sim.with_state::<State, _>(|state, sim| {
        // In an order every run finds alike: the order joints and their posts
        // are made in is the order the solver works them in.
        let mut joints: Vec<_> = state.joints.iter_mut().collect();
        joints.sort_unstable_by_key(|(instance, _)| instance.bits());
        for (_, wanted) in joints {
            connect(sim, wanted);
        }
    });
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(mut wanted) = state.joints.remove(&instance) {
        disconnect(sim, &mut wanted);
        remove_post(sim, &mut wanted);
    }
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(part) = part.downcast::<JointPart>() else {
        return;
    };
    let JointPart {
        rows,
        connected,
        retargets,
    } = *part;
    sim.with_state::<State, _>(|state, sim| {
        if let Some(rows) = rows {
            apply_rows(state, sim, rows, &connected);
        }
        for (instance, other) in retargets {
            if let Some(wanted) = state.joints.get_mut(&instance) {
                if wanted.connected != Some(other) {
                    wanted.connected = Some(other);
                    wanted.rest = None;
                }
                connect(sim, wanted);
            }
        }
    });
}

fn apply_rows(
    state: &mut State,
    sim: &mut Sim,
    rows: Rows<JointComponent>,
    connected: &HashMap<Entity, Entity>,
) {
    if rows.replace {
        let live: HashSet<Entity> = rows.upsert.iter().map(|r| r.instance).collect();
        let stale: Vec<Entity> = state
            .joints
            .keys()
            .filter(|i| !live.contains(i))
            .copied()
            .collect();
        for instance in stale {
            forget(state, sim, instance);
        }
    }
    for instance in rows.remove {
        forget(state, sim, instance);
    }
    for row in rows.upsert {
        let connected = connected.get(&row.instance).copied();
        let instance = row.instance;
        // An edit of the joint gives a broken one another chance; its
        // object moving does not.
        let mut wanted = match state.joints.remove(&instance) {
            Some(mut old) => {
                old.broken &= old.row.cfg.same_settings(&row.cfg);
                // Something else than it was told, as when a save is loaded.
                if row.cfg.broken != old.shown.0 {
                    old.broken = row.cfg.broken;
                }
                if old.connected != connected {
                    old.rest = None;
                }
                old.row = row;
                old.connected = connected;
                old
            }
            None => Wanted {
                broken: row.cfg.broken,
                row,
                connected,
                joint: None,
                motor: (0, 0, 0),
                post: None,
                heard: 0,
                shown: (false, 0),
                anchored: None,
                rest: None,
            },
        };
        // The component may say something else than the simulation knows,
        // after an edit mended the joint or a disable made it anew.
        let order = wanted.row.cfg.order;
        wanted.shown = (wanted.row.cfg.broken, order.number);
        if order.number != 0 && order.number != wanted.heard {
            wanted.heard = order.number;
            wanted.broken = order.broken;
        }
        connect(sim, &mut wanted);
        state.joints.insert(instance, wanted);
    }
}

/// A body one end needs appeared or went away: reconnect.
fn settle(sim: &mut Sim) {
    if sim.dirty.is_empty() {
        return;
    }
    sim.with_state::<State, _>(|state, sim| {
        for wanted in state.joints.values_mut() {
            let touches = sim.dirty.contains(&wanted.row.owner)
                || wanted
                    .connected
                    .is_some_and(|other| sim.dirty.contains(&other));
            if touches {
                connect(sim, wanted);
            }
        }
    });
}

// ---------------------------------------------------------------------------
// Breaking
// ---------------------------------------------------------------------------

/// Rapier solves the joints of one solver colour in its wide form, which
/// orders a joint's rows differently, when the colour has at least this many
/// (`dynamics/solver/staged_island_solver` of rapier3d 0.35).
const WIDE_COLOR: usize = 64;

/// One direction a joint pushes along, as the solver has it: what a unit
/// impulse does to the two bodies, and the impulse it gave.
#[derive(Clone, Copy)]
struct Direction {
    lin: Vector,
    ang1: Vector,
    ang2: Vector,
    impulse: f32,
}

/// The joints Rapier solves in the wide form. It does not say, so its colouring
/// is repeated here: no two joints of a colour share a moving body, a joint
/// between two takes the lowest free colour and one on a single moving body the
/// highest (`solver/interaction_groups.rs`). The colours contacts take are not
/// known, so from [`WIDE_COLOR`] joints on bodies in contact this is an
/// estimate.
fn wide_joints(sim: &Sim) -> HashSet<ImpulseJointHandle> {
    let mut wide = HashSet::new();
    if sim.impulse_joints.len() < WIDE_COLOR {
        return wide;
    }
    let mut used: HashMap<RigidBodyHandle, u128> = HashMap::new();
    let mut counts = [0_usize; 128];
    let mut eligible = Vec::new();
    for (handle, joint) in sim.impulse_joints.iter() {
        let moving = [joint.body1(), joint.body2()]
            .map(|b| sim.bodies.get(b).filter(|body| !body.is_fixed()).map(|_| b));
        let taken = moving
            .iter()
            .flatten()
            .fold(0_u128, |mask, b| mask | used.get(b).copied().unwrap_or(0));
        let free = !taken;
        if free == 0 {
            continue;
        }
        let color = match moving {
            [Some(_), Some(_)] => free.trailing_zeros() as usize,
            [None, None] => continue,
            _ => 127 - free.leading_zeros() as usize,
        };
        for body in moving.into_iter().flatten() {
            *used.entry(body).or_insert(0) |= 1 << color;
        }
        counts[color] += 1;
        let data = &joint.data;
        if (data.motor_axes & !data.locked_axes).is_empty()
            && (data.limit_axes & data.coupled_axes).is_empty()
        {
            eligible.push((handle, color));
        }
    }
    wide.extend(
        eligible
            .into_iter()
            .filter(|&(_, color)| counts[color] >= WIDE_COLOR)
            .map(|(handle, _)| handle),
    );
    wide
}

/// The force (newtons), and the torque about the anchor (newton metres),
/// `joint` carried over the last substep of `substep` seconds.
///
/// Rapier keeps one impulse per solver row, and the impulses of the last
/// substep only. It makes each row after the locked ones independent of them
/// (Gram-Schmidt over the mass matrix), so the rows are rebuilt the same way
/// before their impulses are added up.
fn load(
    bodies: &RigidBodySet,
    joint: &ImpulseJoint,
    substep: f32,
    wide: bool,
) -> Option<(f32, f32)> {
    const LIN: [JointAxesMask; 3] = [
        JointAxesMask::LIN_X,
        JointAxesMask::LIN_Y,
        JointAxesMask::LIN_Z,
    ];
    const ANG: [JointAxesMask; 3] = [
        JointAxesMask::ANG_X,
        JointAxesMask::ANG_Y,
        JointAxesMask::ANG_Z,
    ];
    if substep <= 0.0 {
        return None;
    }
    let body1 = bodies.get(joint.body1())?;
    let body2 = bodies.get(joint.body2())?;
    let data = &joint.data;
    let locked = data.locked_axes;
    let limited = data.limit_axes & !locked;
    let motored = data.motor_axes & !locked;
    // A spring has one row, along the line between its anchors.
    if data.coupled_axes.intersects(JointAxesMask::LIN_AXES) {
        let mut impulse = 0.0;
        if motored.contains(JointAxesMask::LIN_X) {
            impulse += data.motors[0].impulse;
        }
        if limited.contains(JointAxesMask::LIN_X) {
            impulse += data.limits[0].impulse;
        }
        return Some((impulse.abs() / substep, 0.0));
    }

    let frame1 = *body1.position() * data.local_frame1;
    let frame2 = *body2.position() * data.local_frame2;
    let axes = [Vector::X, Vector::Y, Vector::Z].map(|axis| frame1.rotation * axis);
    // Where the first body is pushed: the second's anchor along free axes.
    let apart = frame2.translation - frame1.translation;
    let mut at = frame2.translation;
    for (i, mask) in LIN.into_iter().enumerate() {
        if locked.contains(mask) {
            at -= axes[i] * apart.dot(axes[i]);
        }
    }
    let r1 = at - body1.center_of_mass();
    let r2 = frame2.translation - body2.center_of_mass();
    let linear = |i: usize, impulse: f32| Direction {
        lin: axes[i],
        ang1: r1.cross(axes[i]),
        ang2: r2.cross(axes[i]),
        impulse,
    };
    let angular = |axis: Vector, impulse: f32| Direction {
        lin: Vector::ZERO,
        ang1: axis,
        ang2: axis,
        impulse,
    };

    let mut rows = Vec::with_capacity(12);
    // The wide form locks the positions first, the other the angles.
    for angles in if wide { [false, true] } else { [true, false] } {
        for i in 0..3 {
            // A locked angle's row is half the axis long.
            if angles && locked.contains(ANG[i]) {
                rows.push(angular(axes[i] * 0.5, joint.impulses[3 + i]));
            } else if !angles && locked.contains(LIN[i]) {
                rows.push(linear(i, joint.impulses[i]));
            }
        }
    }
    let locks = rows.len();
    for (i, mask) in ANG.into_iter().enumerate() {
        if limited.contains(mask) {
            rows.push(angular(axes[i], data.limits[3 + i].impulse));
        }
    }
    for (i, mask) in LIN.into_iter().enumerate() {
        if limited.contains(mask) {
            rows.push(linear(i, data.limits[i].impulse));
        }
    }

    let (mass1, mass2) = (body1.mass_properties(), body2.mass_properties());
    let inv_mass = mass1.effective_inv_mass + mass2.effective_inv_mass;
    let inertia1 = mass1.effective_world_inv_inertia;
    let inertia2 = mass2.effective_world_inv_inertia;
    let dot = |a: Direction, b: Direction| {
        a.lin.dot(inv_mass * b.lin)
            + (inertia1 * a.ang1).dot(b.ang1)
            + (inertia2 * a.ang2).dot(b.ang2)
    };
    for j in 0..locks {
        let base = rows[j];
        let length = dot(base, base);
        if length == 0.0 {
            continue;
        }
        for other in &mut rows[j + 1..] {
            let share = dot(*other, base) / length;
            other.lin -= base.lin * share;
            other.ang1 -= base.ang1 * share;
            other.ang2 -= base.ang2 * share;
        }
    }
    // Motor rows are solved as they are.
    for (i, mask) in ANG.into_iter().enumerate() {
        if motored.contains(mask) {
            rows.push(angular(axes[i], data.motors[3 + i].impulse));
        }
    }
    for (i, mask) in LIN.into_iter().enumerate() {
        if motored.contains(mask) {
            rows.push(linear(i, data.motors[i].impulse));
        }
    }

    let mut force = Vector::ZERO;
    let mut turn = Vector::ZERO;
    for row in rows {
        force += row.lin * row.impulse;
        turn += row.ang1 * row.impulse;
    }
    // What is left of the turning once the force at the anchor is taken out.
    let torque = turn - r1.cross(force);
    Some((force.length() / substep, torque.length() / substep))
}

/// Remove every joint that carried more than its `break_force` in the last
/// step.
fn break_overloaded(sim: &mut Sim, out: &mut Output) {
    let substep = sim.substep_seconds();
    sim.with_state::<State, _>(|state, sim| {
        let breakable = |w: &Wanted| w.row.cfg.break_force > 0.0 && w.joint.is_some();
        if !state.joints.values().any(breakable) {
            return;
        }
        let wide = wide_joints(sim);
        for (&instance, wanted) in &mut state.joints {
            let limit = wanted.row.cfg.break_force;
            let Some((handle, _)) = wanted.joint else {
                continue;
            };
            if limit <= 0.0 {
                continue;
            }
            let Some((force, torque)) = sim
                .impulse_joints
                .get(handle)
                .and_then(|joint| load(&sim.bodies, joint, substep, wide.contains(&handle)))
            else {
                continue;
            };
            if force > limit {
                tracing::debug!(force, torque, limit, "joint broke");
                disconnect(sim, wanted);
                wanted.broken = true;
                out.events.push(PhysEvent {
                    spec: JOINT_BROKEN,
                    owner: wanted.row.owner,
                    component: instance,
                    other: wanted.connected,
                });
            }
        }
    });
}

/// What the components are to show: `(joint, broken, heard)`.
struct Shown(Vec<(Entity, bool, u64)>);

/// Tell the components of the joints that broke or were mended.
fn report(sim: &mut Sim, _part: f32, out: &mut Output) {
    sim.with_state::<State, _>(|state, _| {
        let mut changed = Vec::new();
        for (&instance, wanted) in &mut state.joints {
            let now = (wanted.broken, wanted.heard);
            if wanted.shown != now {
                wanted.shown = now;
                changed.push((instance, now.0, now.1));
            }
        }
        if !changed.is_empty() {
            out.batches
                .push(("joint", Box::new(Shown(changed)) as Part));
        }
    });
}

fn write_back(world: &mut World, batch: Part, ctx: &mut WriteCtx) {
    let Ok(shown) = batch.downcast::<Shown>() else {
        return;
    };
    for (instance, broken, heard) in shown.0 {
        // A script asked for something since: the run had not heard it.
        let stale = world
            .get::<JointComponent>(instance)
            .is_none_or(|joint| joint.order.number != heard || joint.broken == broken);
        if stale {
            continue;
        }
        if let Some(mut joint) = world.get_mut::<JointComponent>(instance) {
            joint.broken = broken;
            ctx.wrote_component("joint", instance);
        }
    }
}

/// The load of every step but a run's last is read before the next one.
fn before_step(sim: &mut Sim, out: &mut Output) {
    break_overloaded(sim, out);
}

fn after_steps(sim: &mut Sim, _seconds: f32, out: &mut Output) {
    break_overloaded(sim, out);
}

inventory::submit! {
    PhysicsBehavior {
        name: "joint",
        order: 20,
        component: component_id::<JointComponent>,
        read,
        apply,
        settle: Some(settle),
        before_step: Some(before_step),
        after_steps: Some(after_steps),
        every_run: Some(report),
        write_back: Some(write_back),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};

    #[test]
    fn limits_are_ordered_and_optional() {
        let mut j = JointComponent::default();
        assert_eq!(j.limits(), None);
        j.limits_enabled = true;
        j.limit_min = 30.0;
        j.limit_max = -10.0;
        assert_eq!(j.limits(), Some((-10.0, 30.0)));
    }

    /// A copy has the name of what it was copied from, but its own id. It may
    /// also arrive after the joint.
    #[test]
    fn a_joint_finds_its_object_by_id_before_name() {
        use pulsar_world_registry::pulsar_scene_model::StableId;

        let mut world = World::new();
        let frame = |world: &mut World, id: &str| {
            let entity = world.spawn();
            world.insert(entity, StableId(id.into()));
            world.insert(entity, Name("Frame".into()));
            entity
        };
        let joint = |world: &mut World, to: &str| {
            let door = world.spawn();
            let joint = JointComponent {
                connected_object: to.into(),
                ..Default::default()
            };
            pulsar_world_registry::instances::attach_value(world, door, joint).unwrap()
        };
        let first = frame(&mut world, "first");
        let copy = frame(&mut world, "copy");
        let [to_first, to_copy] = ["first", "copy"].map(|to| joint(&mut world, to));
        let to_late = joint(&mut world, "late");

        let none = HashSet::new();
        let mut touched = Touched {
            rescan: true,
            changed: Vec::new(),
            removed: Vec::new(),
            relinked: &[],
            reparented: &[],
            moved: &none,
            carried: &[],
        };
        let part = read(&mut world, &touched).unwrap();
        let connected = part.downcast::<JointPart>().unwrap().connected;
        assert_eq!(connected.get(&to_first), Some(&first));
        assert_eq!(connected.get(&to_copy), Some(&copy));
        assert_eq!(connected.get(&to_late), None);

        let late = frame(&mut world, "late");
        let moved = HashSet::from([late]);
        touched.rescan = false;
        touched.moved = &moved;
        let part = read(&mut world, &touched).unwrap();
        let retargets = part.downcast::<JointPart>().unwrap().retargets;
        assert_eq!(retargets, [(to_late, late)]);
    }

    /// A lamp that hangs from its ship inside a physics grid hangs from the
    /// grid, however the ship goes.
    #[test]
    fn a_joint_to_the_ship_from_inside_its_grid_holds() {
        use crate::components::PhysicsGridComponent;
        use pulsar_solids::Placement;

        let mut world = World::new();
        let [ship, grid, lamp, joint] = [(); 4].map(|()| world.spawn());
        let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
        let flies = RigidBodyBuilder::dynamic()
            .linvel(Vector::new(30.0, 0.0, 0.0))
            .angvel(Vector::new(0.0, 1.0, 0.0))
            .gravity_scale(0.0)
            .additional_mass(100.0)
            .can_sleep(false);
        let at = At::upright([0.0; 3]);
        let hull = sim.insert_body(ship, &at, flies.build());
        let frame = grids::frame_id("ship");
        let cfg = PhysicsGridComponent::default();
        grids::upsert(&mut sim, grid, ship, cfg, at, frame);
        let body = cube(&mut sim, lamp, [2.0, 0.0, 0.0], [0.0; 3]);
        let cfg = JointComponent {
            kind: JointKind::BallSocket,
            connected_object: "ship".into(),
            anchor: [0.0, 1.0, 0.0],
            connected_anchor: [2.0, 1.0, 0.0],
            ..Default::default()
        };
        let rows = Rows {
            replace: false,
            upsert: vec![Row {
                instance: joint,
                owner: lamp,
                transform: Default::default(),
                moved: false,
                cfg,
            }],
            remove: Vec::new(),
        };
        apply(
            &mut sim,
            Box::new(JointPart {
                rows: Some(rows),
                connected: HashMap::from([(joint, ship)]),
                retargets: Vec::new(),
            }),
        );
        for frame in 0..120 {
            sim.run(Vec::new(), 1.0 / 60.0);
            assert!(Group::of(sim.bodies[body].user_data).is_grid());
            let ship_at = sim.at(&sim.bodies[hull]);
            let seen = Placement::from(ship_at).to_local(sim.at(&sim.bodies[body]).position);
            let off = seen.distance(glam::DVec3::new(2.0, 0.0, 0.0));
            assert!(off < 0.05, "frame {frame}: {off} m");
        }
    }

    #[test]
    fn degenerate_axis_falls_back_to_x() {
        let mut j = JointComponent::default();
        j.axis = [0.0; 3];
        assert_eq!(j.unit_axis(), [1.0, 0.0, 0.0]);
        j.axis = [0.0, 3.0, 4.0];
        assert_eq!(j.unit_axis(), [0.0, 0.6, 0.8]);
    }

    /// A free 1 m cube of 1 kg (it weighs 9.81 N) for `owner` at `at`.
    fn cube(sim: &mut Sim, owner: Entity, at: [f32; 3], turned: [f32; 3]) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic().rotation(vector(turned)).build();
        let at = At {
            rotation: *body.rotation(),
            ..At::upright(at.map(f64::from))
        };
        let body = sim.insert_body(owner, &at, body);
        let collider = ColliderBuilder::cuboid(0.5, 0.5, 0.5).density(1.0).build();
        sim.colliders
            .insert_with_parent(collider, body, &mut sim.bodies);
        body
    }

    fn add(sim: &mut Sim, instance: Entity, owner: Entity, cfg: JointComponent, moved: bool) {
        let rows = Rows {
            replace: false,
            upsert: vec![Row {
                instance,
                owner,
                transform: Default::default(),
                moved,
                cfg,
            }],
            remove: Vec::new(),
        };
        apply(
            sim,
            Box::new(JointPart {
                rows: Some(rows),
                connected: HashMap::new(),
                retargets: Vec::new(),
            }),
        );
    }

    /// A joint from a cube at `at` to the world point `offset` from it, on the
    /// cube's own point there.
    fn to_world(kind: JointKind, at: [f32; 3], offset: [f32; 3]) -> JointComponent {
        JointComponent {
            kind,
            anchor: offset,
            connected_anchor: [at[0] + offset[0], at[1] + offset[1], at[2] + offset[2]],
            ..Default::default()
        }
    }

    fn run(sim: &mut Sim, frames: usize) -> usize {
        (0..frames)
            .map(|_| {
                sim.run(Vec::new(), 1.0 / 60.0)
                    .events
                    .iter()
                    .filter(|e| e.spec == JOINT_BROKEN)
                    .count()
            })
            .sum()
    }

    fn jointed(sim: &mut Sim, instance: Entity) -> bool {
        sim.with_state::<State, _>(|state, _| state.joints[&instance].joint.is_some())
    }

    /// (force, torque) the joint of `instance` carries.
    fn held(sim: &mut Sim, instance: Entity) -> (f32, f32) {
        let substep = sim.substep_seconds();
        sim.with_state::<State, _>(|state, sim| {
            let (handle, _) = state.joints[&instance].joint.expect("joined");
            let wide = wide_joints(sim).contains(&handle);
            let joint = sim.impulse_joints.get(handle).unwrap();
            load(&sim.bodies, joint, substep, wide).unwrap()
        })
    }

    fn assert_near(got: f32, want: f32, what: &str) {
        assert!(
            (got - want).abs() <= (want * 0.15).max(0.5),
            "{what}: {got}, expected {want}"
        );
    }

    /// One cube on one joint, at rest: (force, torque).
    fn rest_load(cfg: impl FnOnce([f32; 3]) -> JointComponent) -> (f32, f32) {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let at = [0.0, 5.0, 0.0];
        cube(&mut sim, owner, at, [0.0; 3]);
        add(&mut sim, instance, owner, cfg(at), false);
        run(&mut sim, 120);
        held(&mut sim, instance)
    }

    /// The anchor 2 m to the side of a 9.81 N cube: 9.81 N and 19.62 Nm.
    const ASIDE: [f32; 3] = [-2.0, 0.0, 0.0];

    #[test]
    fn a_weld_carries_the_weight_and_its_moment() {
        let (force, torque) = rest_load(|at| to_world(JointKind::Fixed, at, ASIDE));
        assert_near(force, 9.81, "force");
        assert_near(torque, 19.62, "torque");
    }

    #[test]
    fn a_hinge_and_a_slider_carry_the_weight_and_its_moment() {
        for (kind, axis) in [
            (JointKind::Hinge, [0.0, 1.0, 0.0]),
            (JointKind::Slider, [1.0, 0.0, 0.0]),
        ] {
            let (force, torque) = rest_load(|at| JointComponent {
                axis,
                ..to_world(kind, at, ASIDE)
            });
            assert_near(force, 9.81, "force");
            assert_near(torque, 19.62, "torque");
        }
    }

    #[test]
    fn a_ball_socket_and_a_spring_carry_the_weight_alone() {
        let (force, torque) = rest_load(|at| to_world(JointKind::BallSocket, at, [0.0, 2.0, 0.0]));
        assert_near(force, 9.81, "ball force");
        assert_near(torque, 0.0, "ball torque");
        // Stretched by mg / k = 0.0981 at rest.
        let (force, _) = rest_load(|at| JointComponent {
            kind: JointKind::Spring,
            connected_anchor: [at[0], at[1] + 1.0981, at[2]],
            ..Default::default()
        });
        assert_near(force, 9.81, "spring force");
    }

    #[test]
    fn what_a_limit_holds_counts_too() {
        // A slider along gravity resting on its stop. Both joints can break,
        // far over what they hold: only then is a limit's load kept readable.
        let (force, _) = rest_load(|at| JointComponent {
            break_force: 1.0e6,
            axis: [0.0, 1.0, 0.0],
            limits_enabled: true,
            limit_min: -0.1,
            limit_max: 0.1,
            ..to_world(JointKind::Slider, at, [0.0; 3])
        });
        assert_near(force, 9.81, "slider force");
        // A hinge gravity turns, resting on its stop.
        let (force, torque) = rest_load(|at| JointComponent {
            break_force: 1.0e6,
            axis: [0.0, 0.0, 1.0],
            limits_enabled: true,
            limit_min: -1.0,
            limit_max: 1.0,
            ..to_world(JointKind::Hinge, at, ASIDE)
        });
        assert_near(force, 9.81, "hinge force");
        assert_near(torque, 19.62, "hinge torque");
    }

    #[test]
    fn a_joint_resting_on_its_stop_breaks_over_its_break_force() {
        for (limit, breaks) in [(8.0, true), (30.0, false)] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let at = [0.0, 5.0, 0.0];
            cube(&mut sim, owner, at, [0.0; 3]);
            // Stops so close that reaching one is no blow.
            let cfg = JointComponent {
                axis: [0.0, 1.0, 0.0],
                limits_enabled: true,
                limit_min: -1.0e-5,
                limit_max: 1.0e-5,
                break_force: limit,
                ..to_world(JointKind::Slider, at, [0.0; 3])
            };
            add(&mut sim, instance, owner, cfg, false);
            assert_eq!(run(&mut sim, 60), usize::from(breaks), "{limit}");
            assert_eq!(jointed(&mut sim, instance), !breaks, "{limit}");
        }
    }

    #[test]
    fn many_joints_solved_together_are_read_the_same() {
        let mut world = World::new();
        let mut sim = Sim::default();
        let joints: Vec<Entity> = (0..70)
            .map(|i| {
                let (instance, owner) = (world.spawn(), world.spawn());
                let at = [i as f32 * 5.0, 5.0, 0.0];
                cube(&mut sim, owner, at, [0.0; 3]);
                add(
                    &mut sim,
                    instance,
                    owner,
                    to_world(JointKind::Fixed, at, ASIDE),
                    false,
                );
                instance
            })
            .collect();
        run(&mut sim, 60);
        assert_eq!(wide_joints(&sim).len(), 70);
        for instance in joints {
            let (force, torque) = held(&mut sim, instance);
            assert_near(force, 9.81, "force");
            assert_near(torque, 19.62, "torque");
        }
    }

    #[test]
    fn a_joint_breaks_over_its_break_force_in_newtons() {
        for (kind, limit, breaks) in [
            (JointKind::Fixed, 8.0, true),
            (JointKind::Fixed, 12.0, false),
            (JointKind::Spring, 8.0, true),
            (JointKind::Spring, 12.0, false),
        ] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let at = [0.0, 5.0, 0.0];
            cube(&mut sim, owner, at, [0.0; 3]);
            let mut cfg = to_world(kind, at, ASIDE);
            if kind == JointKind::Spring {
                cfg.anchor = [0.0; 3];
                cfg.connected_anchor = [0.0, at[1] + 1.0981, 0.0];
                // Well damped, so that starting at rest it stays there.
                cfg.damping = 20.0;
            }
            cfg.break_force = limit;
            add(&mut sim, instance, owner, cfg, false);
            assert_eq!(run(&mut sim, 60), usize::from(breaks), "{kind:?} {limit}");
            assert_eq!(jointed(&mut sim, instance), !breaks, "{kind:?} {limit}");
        }
    }

    #[test]
    fn a_broken_joint_stays_broken_until_it_is_edited() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let at = [0.0, 5.0, 0.0];
        cube(&mut sim, owner, at, [0.0; 3]);
        let mut cfg = to_world(JointKind::Fixed, at, [0.0; 3]);
        cfg.break_force = 5.0;
        add(&mut sim, instance, owner, cfg.clone(), false);
        assert_eq!(run(&mut sim, 10), 1);
        // As the write-back tells the component.
        cfg.broken = true;
        // The object moving sends the same row again.
        add(&mut sim, instance, owner, cfg.clone(), true);
        assert!(!jointed(&mut sim, instance));
        cfg.break_force = 500.0;
        add(&mut sim, instance, owner, cfg, false);
        assert!(jointed(&mut sim, instance));
    }

    /// A joint that loads with `broken` set, as from a save, holds nothing,
    /// whether it is new to the simulation or was joined already.
    #[test]
    fn a_joint_that_loads_broken_is_not_joined() {
        for joined_first in [false, true] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let at = [0.0, 5.0, 0.0];
            cube(&mut sim, owner, at, [0.0; 3]);
            let mut cfg = to_world(JointKind::Fixed, at, [0.0; 3]);
            if joined_first {
                add(&mut sim, instance, owner, cfg.clone(), false);
                assert!(jointed(&mut sim, instance));
            }
            cfg.broken = true;
            add(&mut sim, instance, owner, cfg.clone(), false);
            assert!(!jointed(&mut sim, instance), "{joined_first}");
            // Unset, it is joined again.
            cfg.broken = false;
            add(&mut sim, instance, owner, cfg, false);
            assert!(jointed(&mut sim, instance), "{joined_first}");
        }
    }

    #[test]
    fn a_weld_holds_a_turned_object_as_it_was_placed() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let at = [0.0, 5.0, 0.0];
        let body = cube(&mut sim, owner, at, [0.0, 0.0, 1.2]);
        let placed = *sim.bodies[body].rotation();
        add(
            &mut sim,
            instance,
            owner,
            to_world(JointKind::Fixed, at, [0.0; 3]),
            false,
        );
        run(&mut sim, 60);
        let turned = sim.bodies[body].rotation().angle_between(placed);
        assert!(turned < 0.02, "turned by {turned}");
    }

    #[test]
    fn a_joint_to_its_own_object_is_not_made() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        cube(&mut sim, owner, [0.0; 3], [0.0; 3]);
        let mut cfg = JointComponent::default();
        cfg.connected_object = "me".into();
        add(&mut sim, instance, owner, cfg, false);
        apply(
            &mut sim,
            Box::new(JointPart {
                rows: None,
                connected: HashMap::new(),
                retargets: vec![(instance, owner)],
            }),
        );
        assert!(!jointed(&mut sim, instance));
    }

    #[test]
    fn a_waiting_joint_finds_an_object_spawned_later() {
        let mut world = World::new();
        let mut sim = Sim::default();
        let owner = world.spawn();
        let instance =
            attachments::spawn_instance(&mut world, owner, NewInstance::new("test")).unwrap();
        let mut cfg = JointComponent::default();
        cfg.connected_object = "post".into();
        world.insert(instance, cfg);
        cube(&mut sim, owner, [0.0; 3], [0.0; 3]);
        let touched = |changed: Vec<Entity>, moved: &HashSet<Entity>, world: &mut World| {
            read(
                world,
                &Touched {
                    rescan: false,
                    changed,
                    removed: Vec::new(),
                    relinked: &[],
                    reparented: &[],
                    moved,
                    carried: &[],
                },
            )
        };
        let part = touched(vec![instance], &HashSet::new(), &mut world).unwrap();
        apply(&mut sim, part);
        assert!(!jointed(&mut sim, instance), "nothing is called post yet");

        let post = world.spawn();
        world.insert(post, Name("post".to_string()));
        cube(&mut sim, post, [3.0, 0.0, 0.0], [0.0; 3]);
        let part = touched(Vec::new(), &HashSet::from([post]), &mut world).unwrap();
        apply(&mut sim, part);
        assert!(jointed(&mut sim, instance));
    }
}
