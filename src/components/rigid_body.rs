//! A simulated body: what moves an object under the physics step.
//!
//! The component is the body's authoritative description. Its behavior,
//! below, keeps the Rapier body in step with it: an edit to the component
//! (or a move of its object) reaches the body on the next simulation run,
//! and the body's results are written back into the object's `Transform`
//! and this component's velocities.

use std::collections::HashSet;
use std::sync::{Mutex, PoisonError};

use engine_class_derive::{engine_class, world_component};
use glam::{DMat4, DVec3, Vec3};
pub use physics_api::body::BodyType;
use physics_api::world::{Push, PushKind};
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::{
    from_matrix, to_matrix, world_transform_of, MAX_DEPTH,
};
use pulsar_world_registry::pulsar_scene_model::{
    ComponentOwner, SceneWorldExt, Transform, TransformValue,
};
use rapier3d::prelude::*;

use crate::apart::Apart;
use crate::asked::Asked;
use crate::behavior::{
    read_rows_with, say_rejected, Output, Part, PhysEvent, PhysicsBehavior, Rows, Touched, WriteCtx,
};
use crate::declare_events;
use crate::ground::Ride;
use crate::hierarchy::{in_grid, place_of, Followers};
use crate::math::{array, euler_degrees_from_quat, vector, At, StableMap};
use crate::sim::{Sim, Weight};
use crate::space::Group;

/// The class name scripts and level files use.
pub const RIGID_BODY_CLASS_NAME: &str = "RigidBodyComponent";

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
#[category("Body", category_color = "#FF6B6B")]
#[category("Damping", category_color = "#4ECDC4")]
#[category("Constraints", category_color = "#A78BFA", default_collapsed = true)]
#[category("Motion", category_color = "#F4C542")]
#[serde(default)]
pub struct RigidBodyComponent {
    #[property(category = "Body")]
    pub enabled: bool,
    #[property(category = "Body")]
    pub body_type: BodyType,
    /// Total mass in kilograms, the colliders' included. Zero: what the
    /// colliders weigh by their materials' density.
    #[property(min = 0.0, max = 1000000.0, step = 0.1, category = "Body")]
    pub mass: f32,
    /// Balances the body around `center_of_mass` instead of where its
    /// colliders do.
    #[property(category = "Body")]
    pub custom_center_of_mass: bool,
    /// Where the mass is centred, in metres from the object's origin along the
    /// object's axes. Used with `custom_center_of_mass`.
    #[property(step = 0.01, category = "Body")]
    pub center_of_mass: [f32; 3],
    /// How hard the body is to turn about each of the object's axes through
    /// the centre of mass, in kg m². Zero on an axis: as its colliders, at the
    /// body's mass, make it.
    #[property(min = 0.0, step = 0.1, category = "Body")]
    pub inertia: [f32; 3],
    #[property(min = -100.0, max = 100.0, step = 0.1, category = "Body")]
    pub gravity_scale: f32,
    /// Allows the body to rest when it stops moving.
    #[property(category = "Body")]
    pub can_sleep: bool,
    /// Shows a dynamic body between its physics steps, by how far the frame
    /// is into the next one, so it moves evenly at any frame rate. The
    /// object's `Transform` is then up to one step behind the body.
    #[property(category = "Motion")]
    pub smooth_motion: bool,
    /// Sweeps fast movement so the body cannot tunnel through thin colliders.
    #[property(category = "Body")]
    pub continuous_collision: bool,
    #[property(min = 0.0, max = 1000.0, step = 0.01, category = "Damping")]
    pub linear_damping: f32,
    #[property(min = 0.0, max = 1000.0, step = 0.01, category = "Damping")]
    pub angular_damping: f32,
    #[property(category = "Constraints")]
    pub lock_position_x: bool,
    #[property(category = "Constraints")]
    pub lock_position_y: bool,
    #[property(category = "Constraints")]
    pub lock_position_z: bool,
    #[property(category = "Constraints")]
    pub lock_rotation_x: bool,
    #[property(category = "Constraints")]
    pub lock_rotation_y: bool,
    #[property(category = "Constraints")]
    pub lock_rotation_z: bool,
    /// Metres per second. Authored as the starting velocity; the simulation
    /// keeps it current while the body moves, and writing it changes the
    /// body's velocity.
    #[property(category = "Motion")]
    pub linear_velocity: [f32; 3],
    /// Radians per second about each axis; same contract as `linear_velocity`.
    #[property(category = "Motion")]
    pub angular_velocity: [f32; 3],
    /// Which velocities the simulation has. Public so that a body can be written
    /// with `..Default::default()`; only the simulation uses it.
    #[doc(hidden)]
    #[serde(skip)]
    pub asked: AskedVelocities,
}

/// The two velocities of a body, each asked by itself.
#[derive(Clone, Copy, Debug, Default)]
pub struct AskedVelocities {
    linear: Asked<[f32; 3]>,
    angular: Asked<[f32; 3]>,
}

impl AskedVelocities {
    fn numbers(&self) -> (u64, u64) {
        (self.linear.number(), self.angular.number())
    }
}

impl Default for RigidBodyComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            body_type: BodyType::Dynamic,
            mass: 0.0,
            custom_center_of_mass: false,
            center_of_mass: [0.0; 3],
            inertia: [0.0; 3],
            gravity_scale: 1.0,
            can_sleep: true,
            continuous_collision: false,
            smooth_motion: false,
            linear_damping: 0.0,
            angular_damping: 0.05,
            lock_position_x: false,
            lock_position_y: false,
            lock_position_z: false,
            lock_rotation_x: false,
            lock_rotation_y: false,
            lock_rotation_z: false,
            linear_velocity: [0.0; 3],
            angular_velocity: [0.0; 3],
            asked: AskedVelocities::default(),
        }
    }
}

#[world_component]
impl RigidBodyComponent {}

/// Ask the simulation to push the object of the body component `body`.
fn push(world: &World, body: Entity, kind: PushKind, point: Option<Vec3>) -> Result<(), String> {
    let object = world
        .get::<ComponentOwner>(body)
        .ok_or("the RigidBodyComponent belongs to no object")?
        .entity();
    // Nothing simulated: there is nothing to push.
    if let Some(physics) = physics_api::world::of(world) {
        let point = point.map(|point| point.as_dvec3());
        physics.push(Push {
            object,
            kind,
            point,
        });
    }
    Ok(())
}

#[pulsar_scenedb::component_methods]
impl RigidBodyComponent {
    /// Hit the body at its centre of mass: its velocity changes at once by
    /// `impulse` (newton-seconds) divided by its mass. Dynamic bodies only.
    #[world_method(category = "Physics")]
    fn add_impulse(world: &mut World, entity: Entity, impulse: Vec3) -> Result<(), String> {
        push(world, entity, PushKind::Impulse(impulse), None)
    }

    /// Hit the body at `point` (world position): off its centre of mass, it
    /// spins too. `impulse` is in newton-seconds.
    #[world_method(category = "Physics")]
    fn add_impulse_at(
        world: &mut World,
        entity: Entity,
        impulse: Vec3,
        point: Vec3,
    ) -> Result<(), String> {
        push(world, entity, PushKind::Impulse(impulse), Some(point))
    }

    /// Spin the body at once, about the world axis `impulse` points along
    /// (newton-metre-seconds).
    #[world_method(category = "Physics")]
    fn add_torque_impulse(world: &mut World, entity: Entity, impulse: Vec3) -> Result<(), String> {
        push(world, entity, PushKind::TorqueImpulse(impulse), None)
    }

    /// Push the body with `force` newtons for this frame. Call it every frame
    /// to keep pushing; the result does not depend on the frame rate.
    #[world_method(category = "Physics")]
    fn add_force(world: &mut World, entity: Entity, force: Vec3) -> Result<(), String> {
        push(world, entity, PushKind::Force(force), None)
    }

    /// Push the body at `point` (world position) with `force` newtons for
    /// this frame.
    #[world_method(category = "Physics")]
    fn add_force_at(
        world: &mut World,
        entity: Entity,
        force: Vec3,
        point: Vec3,
    ) -> Result<(), String> {
        push(world, entity, PushKind::Force(force), Some(point))
    }

    /// Turn the body with `torque` newton-metres about the world axis it
    /// points along, for this frame.
    #[world_method(category = "Physics")]
    fn add_torque(world: &mut World, entity: Entity, torque: Vec3) -> Result<(), String> {
        push(world, entity, PushKind::Torque(torque), None)
    }
}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// The body came to rest.
    pub const SLEEP = (RIGID_BODY_CLASS_NAME, "sleep");
    /// The body started moving again.
    pub const WAKE = (RIGID_BODY_CLASS_NAME, "wake");
}

/// `taken`: something its object is under moves, and takes a static body along
/// as a kinematic one, so what stands on it goes with it.
fn rapier_type(kind: BodyType, taken: bool) -> RigidBodyType {
    match kind {
        BodyType::Dynamic => RigidBodyType::Dynamic,
        BodyType::Static if taken => RigidBodyType::KinematicPositionBased,
        BodyType::Kinematic => RigidBodyType::KinematicPositionBased,
        BodyType::Static => RigidBodyType::Fixed,
    }
}

impl RigidBodyComponent {
    fn weight(&self) -> Weight {
        Weight {
            mass: self.mass,
            center: self.custom_center_of_mass.then_some(self.center_of_mass),
            inertia: self.inertia,
        }
    }

    /// Apply every setting that can change while the body lives. `taken` as
    /// [`rapier_type`] has it.
    fn configure(&self, body: &mut RigidBody, taken: bool) {
        body.set_body_type(rapier_type(self.body_type, taken), true);
        body.set_linear_damping(self.linear_damping.max(0.0));
        body.set_angular_damping(self.angular_damping.max(0.0));
        body.set_gravity_scale(self.gravity_scale, false);
        body.enable_ccd(self.continuous_collision);
        body.set_enabled_translations(
            !self.lock_position_x,
            !self.lock_position_y,
            !self.lock_position_z,
            false,
        );
        body.set_enabled_rotations(
            !self.lock_rotation_x,
            !self.lock_rotation_y,
            !self.lock_rotation_z,
            false,
        );
        if !self.can_sleep {
            body.activation_mut().normalized_linear_threshold = -1.0;
            body.activation_mut().angular_threshold = -1.0;
        }
    }
}

/// What the simulation thread remembers about one body component.
struct Tracked {
    owner: Entity,
    /// The last velocities it was asked to have ([`AskedVelocities::numbers`]).
    heard: (u64, u64),
    asleep: bool,
    /// [`RigidBodyComponent::smooth_motion`].
    smooth: bool,
    /// Where a smoothed body was before the last step; `None` when it was
    /// put somewhere since, or is not smoothed.
    from: Option<At>,
    /// The object was last shown short of where its body is.
    behind: bool,
    /// Something its object is under has moved since it was put somewhere.
    taken: bool,
}

/// Simulation-side state of this behavior, by component instance.
#[derive(Default)]
struct State {
    bodies: StableMap<Entity, Tracked>,
}

/// What the simulation is told about one body. The row's transform is its place
/// in the world.
#[derive(Clone)]
struct Input {
    cfg: RigidBodyComponent,
    /// What its object is under, the nearest first.
    above: Vec<Entity>,
    /// It is elsewhere because that moved, and was not moved itself.
    taken: bool,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let followers = world.extension::<Mutex<Followers>>();
    let mut followers = followers.lock().unwrap_or_else(PoisonError::into_inner);
    let followers = &mut followers.bodies;
    if touched.rescan {
        followers.clear();
    }
    let mut taken = HashSet::new();
    if !followers.is_empty() {
        for &object in touched.carried {
            // What is in a physics grid stays where it is in that.
            taken.extend(
                followers
                    .of(object)
                    .filter(|&owner| !touched.moved.contains(&owner) && !in_grid(world, owner)),
            );
        }
    }
    let all: HashSet<Entity>;
    let moved = if taken.is_empty() {
        touched.moved
    } else {
        all = touched.moved.union(&taken).copied().collect();
        &all
    };
    let touched = Touched {
        changed: touched.changed.clone(),
        removed: touched.removed.clone(),
        moved,
        ..*touched
    };
    let rows = read_rows_with(
        world,
        &touched,
        component_id::<RigidBodyComponent>(),
        |world, instance| {
            let cfg = world.get::<RigidBodyComponent>(instance)?;
            cfg.enabled.then(|| Input {
                cfg: cfg.clone(),
                above: Vec::new(),
                taken: false,
            })
        },
    );
    let mut rows = rows?;
    for &instance in &rows.remove {
        followers.forget(instance);
    }
    for row in &mut rows.upsert {
        if let Some((place, above)) = place_of(world, row.owner) {
            row.transform = place;
            row.cfg.above = above.iter().map(|one| one.object).collect();
        }
        row.cfg.taken = taken.contains(&row.owner);
        if row.cfg.cfg.body_type == BodyType::Dynamic {
            followers.forget(row.instance);
        } else {
            followers.note(row.instance, row.owner, row.cfg.above.clone());
        }
        let cfg = &mut row.cfg.cfg;
        reject_velocities(world, row.instance, cfg);
        let linear = cfg.asked.linear.note(cfg.linear_velocity);
        let angular = cfg.asked.angular.note(cfg.angular_velocity);
        if linear || angular {
            if let Some(mut held) = world.get_mut::<RigidBodyComponent>(row.instance) {
                held.asked = cfg.asked;
            }
        }
    }
    rows.reject_unplaceable(world);
    Some(Box::new(rows))
}

/// A velocity that is not finite is not taken: the component gets back the one
/// it had, and the body goes on as it was.
fn reject_velocities(world: &mut World, instance: Entity, cfg: &mut RigidBodyComponent) {
    let finite = |v: &[f32; 3]| v.iter().all(|v| v.is_finite());
    let (linear, angular) = (finite(&cfg.linear_velocity), finite(&cfg.angular_velocity));
    if linear && angular {
        return;
    }
    if let Some(object) = world.get::<ComponentOwner>(instance).map(|of| of.entity()) {
        say_rejected(world, object, "a rigid body velocity is not finite");
    }
    if !linear {
        cfg.linear_velocity = cfg.asked.linear.known().unwrap_or_default();
    }
    if !angular {
        cfg.angular_velocity = cfg.asked.angular.known().unwrap_or_default();
    }
    if let Some(mut held) = world.get_mut::<RigidBodyComponent>(instance) {
        held.linear_velocity = cfg.linear_velocity;
        held.angular_velocity = cfg.angular_velocity;
    }
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<Input>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: std::collections::HashSet<Entity> =
                rows.upsert.iter().map(|r| r.instance).collect();
            let stale: Vec<Entity> = state
                .bodies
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
            let target = At::of(&row.transform);
            let Input { cfg, above, taken } = &row.cfg;
            let taken = *taken;
            if let Some(tracked) = state.bodies.get_mut(&row.instance) {
                let handle = sim.owner_body.get(&tracked.owner).copied();
                let Some((handle, body)) =
                    handle.and_then(|h| sim.bodies.get_mut(h).map(|body| (h, body)))
                else {
                    state.bodies.remove(&row.instance);
                    continue;
                };
                let kind = body.body_type();
                // Put somewhere itself, it stands there.
                tracked.taken = taken || tracked.taken && !row.moved;
                cfg.configure(body, tracked.taken);
                if body.body_type() != kind {
                    sim.colliders.reshape(handle);
                }
                match cfg.body_type {
                    BodyType::Kinematic | BodyType::Static if follows(cfg, taken) => {
                        let group = Group::of(body.user_data);
                        body.set_next_kinematic_position(sim.space.pose(group, &target));
                    }
                    _ if row.moved => {
                        let group = Group::of(body.user_data);
                        let linear = sim.space.into_axes(group, vector(cfg.linear_velocity));
                        let angular = sim.space.into_axes(group, vector(cfg.angular_velocity));
                        body.set_linvel(linear, true);
                        body.set_angvel(angular, true);
                    }
                    _ => {
                        // Written by a script or the inspector.
                        let group = Group::of(body.user_data);
                        if cfg.asked.linear.number() != tracked.heard.0 {
                            let linear = vector(cfg.linear_velocity);
                            body.set_linvel(sim.space.into_axes(group, linear), true);
                        }
                        if cfg.asked.angular.number() != tracked.heard.1 {
                            let angular = vector(cfg.angular_velocity);
                            body.set_angvel(sim.space.into_axes(group, angular), true);
                        }
                    }
                }
                sim.colliders.touch_body(body);
                if row.moved && !follows(cfg, taken) {
                    sim.put(handle, &target);
                    sim.grids.unsettle(handle);
                }
                tracked.heard = cfg.asked.numbers();
                tracked.smooth = cfg.smooth_motion;
                // Put somewhere else: not shown on the way there.
                if row.moved || !cfg.smooth_motion {
                    tracked.from = None;
                }
                sim.set_weight(handle, cfg.weight());
                bear(sim, handle, cfg, above);
                continue;
            }
            // One body per object: the first component (or a character
            // controller) wins.
            if sim.owner_body.contains_key(&row.owner) {
                continue;
            }
            let mut body = RigidBodyBuilder::new(rapier_type(cfg.body_type, false))
                .linvel(vector(cfg.linear_velocity))
                .angvel(vector(cfg.angular_velocity))
                .build();
            cfg.configure(&mut body, false);
            let body = sim.insert_body(row.owner, &target, body);
            sim.set_weight(body, cfg.weight());
            bear(sim, body, cfg, above);
            state.bodies.insert(
                row.instance,
                Tracked {
                    owner: row.owner,
                    heard: cfg.asked.numbers(),
                    asleep: false,
                    smooth: cfg.smooth_motion,
                    from: None,
                    behind: false,
                    taken: false,
                },
            );
        }
    });
}

/// Whether a body goes to its place in the next step, and is not put there.
fn follows(cfg: &RigidBodyComponent, taken: bool) -> bool {
    match cfg.body_type {
        BodyType::Dynamic => false,
        BodyType::Kinematic => true,
        BodyType::Static => taken,
    }
}

/// A body that goes with what its object is under does not push that away.
fn bear(sim: &mut Sim, body: RigidBodyHandle, cfg: &RigidBodyComponent, above: &[Entity]) {
    let above = match cfg.body_type {
        BodyType::Dynamic => &[],
        BodyType::Kinematic | BodyType::Static => above,
    };
    sim.borne.set(body, above);
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(tracked) = state.bodies.remove(&instance) {
        sim.remove_body(tracked.owner);
    }
}

/// Whether the component `instance` still moves `object`.
pub(crate) fn moves(world: &World, instance: Entity, object: Entity) -> bool {
    let link = world.get::<ComponentOwner>(instance);
    link.is_some_and(|link| link.is_enabled() && link.entity() == object)
        && world
            .get::<RigidBodyComponent>(instance)
            .is_some_and(|body| body.enabled && body.body_type == BodyType::Dynamic)
}

/// One dynamic body's results.
struct BodyOut {
    owner: Entity,
    instance: Entity,
    position: [f64; 3],
    rotation: [f32; 3],
    linear: [f32; 3],
    angular: [f32; 3],
    /// [`Tracked::heard`].
    heard: (u64, u64),
    ride: Option<Ride>,
    /// For a body under a grid's object and in its grid: that object, and the
    /// pose in its axes.
    seated: Option<(Entity, DVec3, Rotation)>,
}

/// The `Transform` of `object`, which is under `ship` in the hierarchy, that
/// puts it at `at`, turned by `turn`, in the axes of `ship`. Taken from there
/// and not from where it is in the world, it does not lag behind a ship that
/// moves.
fn under_ship(
    world: &World,
    object: Entity,
    (ship, at, turn): (Entity, DVec3, Rotation),
) -> Option<TransformValue> {
    let mut chain = DMat4::IDENTITY;
    let mut above = world.parent_of(object)?;
    for _ in 0..MAX_DEPTH {
        if above == ship {
            let scale = DVec3::from(world_transform_of(world, ship)?.scale.map(f64::from));
            let parent = DMat4::from_scale(scale) * chain;
            let wanted = DMat4::from_rotation_translation(turn.as_dquat(), at);
            return Some(from_matrix(parent.inverse() * wanted));
        }
        chain = to_matrix(&world.get::<Transform>(above)?.load()) * chain;
        above = world.parent_of(above)?;
    }
    None
}

fn after_steps(sim: &mut Sim, _seconds: f32, out: &mut Output) {
    let mut results = Vec::new();
    sim.with_state::<State, _>(|state, sim| {
        for (&instance, tracked) in &mut state.bodies {
            let handle = sim.owner_body.get(&tracked.owner);
            let Some((handle, body)) = handle.and_then(|&h| Some((h, sim.bodies.get(h)?))) else {
                continue;
            };
            let owner = tracked.owner;
            let asleep = body.is_sleeping();
            if asleep != tracked.asleep {
                tracked.asleep = asleep;
                out.events.push(PhysEvent {
                    spec: if asleep { SLEEP } else { WAKE },
                    owner,
                    component: instance,
                    other: None,
                });
            }
            if body.body_type() != RigidBodyType::Dynamic || asleep {
                continue;
            }
            // In the world's axes; in a grid, still relative to the grid.
            let group = Group::of(body.user_data);
            let linear = array(sim.space.out_axes(group, body.linvel()));
            let angular = array(sim.space.out_axes(group, body.angvel()));
            let at = sim.at(body);
            let r = at.rotation;
            let seated = sim.grids.ship_of(owner, group).map(|ship| {
                let pose = body.position();
                (ship, group.in_axes(pose.translation), pose.rotation)
            });
            results.push(BodyOut {
                owner,
                instance,
                position: at.position.to_array(),
                // What is in the grid it is under goes along in the hierarchy.
                ride: seated.map_or_else(|| sim.ride(handle, at), |_| None),
                seated,
                rotation: euler_degrees_from_quat([r.x, r.y, r.z, r.w]),
                linear,
                angular,
                heard: tracked.heard,
            });
        }
    });
    if !results.is_empty() {
        out.batches.push((NAME, Box::new(results)));
    }
}

/// A smoothed body's pose between two steps.
struct Between {
    owner: Entity,
    instance: Entity,
    position: [f64; 3],
    rotation: [f32; 3],
}

/// Keep where each smoothed body is before a step.
fn before_step(sim: &mut Sim, _out: &mut Output) {
    sim.with_state::<State, _>(|state, sim| {
        for tracked in state.bodies.values_mut().filter(|t| t.smooth) {
            let handle = sim.owner_body.get(&tracked.owner);
            let body = handle.and_then(|&h| sim.bodies.get(h));
            tracked.from = body.filter(|body| body.is_dynamic()).map(|b| sim.at(b));
        }
    });
}

/// The body of `handle` went through a passage: it is not shown on the way
/// there.
pub(crate) fn crossed(sim: &mut Sim, handle: RigidBodyHandle) {
    sim.with_state::<State, _>(|state, sim| {
        let owned = |t: &&mut Tracked| sim.owner_body.get(&t.owner) == Some(&handle);
        if let Some(tracked) = state.bodies.values_mut().find(owned) {
            tracked.from = None;
        }
    });
}

/// Show each smoothed body `part` of the way from where it was before the
/// last step to where it is.
fn between_steps(sim: &mut Sim, part: f32, out: &mut Output) {
    let mut shown = Vec::new();
    sim.with_state::<State, _>(|state, sim| {
        for (&instance, tracked) in &mut state.bodies {
            let Some(from) = tracked.from.filter(|_| tracked.smooth) else {
                continue;
            };
            let handle = sim.owner_body.get(&tracked.owner).copied();
            let Some((handle, body)) = handle.and_then(|h| Some((h, sim.bodies.get(h)?))) else {
                continue;
            };
            let now = sim.at(body);
            // What rides moving ground is placed with the ground.
            if !body.is_dynamic() || sim.ride(handle, now).is_some() {
                continue;
            }
            let moved = from.position != now.position || from.rotation != now.rotation;
            if !moved && !tracked.behind {
                continue;
            }
            tracked.behind = moved;
            let at = between(&from, &now, part);
            let r = at.rotation;
            shown.push(Between {
                owner: tracked.owner,
                instance,
                position: at.position.to_array(),
                rotation: euler_degrees_from_quat([r.x, r.y, r.z, r.w]),
            });
        }
    });
    if !shown.is_empty() {
        out.batches.push((NAME, Box::new(shown)));
    }
}

/// `part` of the way (0 to 1) from `from` to `to`.
fn between(from: &At, to: &At, part: f32) -> At {
    At {
        position: from.position.lerp(to.position, f64::from(part)),
        rotation: from.rotation.slerp(to.rotation, part),
    }
}

/// Game thread: write the bodies' new poses and velocities into SceneDB.
fn write_back(world: &mut World, batch: Part, ctx: &mut WriteCtx) {
    let results = match batch.downcast::<Vec<BodyOut>>() {
        Ok(results) => results,
        Err(batch) => {
            let Ok(shown) = batch.downcast::<Vec<Between>>() else {
                return;
            };
            for body in *shown {
                if world.parent_of(body.owner).is_some() {
                    let place = Apart {
                        component: body.instance,
                        position: body.position,
                        rotation: body.rotation,
                    };
                    ctx.place_apart(body.owner, place);
                    continue;
                }
                ctx.write_transform(world, body.owner, |t| {
                    t.position = body.position;
                    t.rotation = body.rotation;
                });
            }
            return;
        }
    };
    for body in *results {
        let local = body
            .seated
            .and_then(|seated| under_ship(world, body.owner, seated));
        let (position, rotation) = local.map_or((body.position, body.rotation), |local| {
            (local.position, local.rotation)
        });
        // Under something else, it may move without that.
        let apart = local.is_none() && world.parent_of(body.owner).is_some();
        let written = if apart {
            let place = Apart {
                component: body.instance,
                position,
                rotation,
            };
            ctx.place_apart(body.owner, place)
        } else {
            ctx.write_transform(world, body.owner, |t| {
                t.position = position;
                t.rotation = rotation;
            })
        };
        if !written {
            continue;
        }
        ctx.ride(body.owner, body.ride, true);
        if let Some(mut component) = world.get_mut::<RigidBodyComponent>(body.instance) {
            let (mut linear, mut angular) = (component.linear_velocity, component.angular_velocity);
            let mut asked = component.asked;
            let mut changed = asked.linear.show(&mut linear, body.linear, body.heard.0);
            changed |= asked.angular.show(&mut angular, body.angular, body.heard.1);
            if changed {
                component.linear_velocity = linear;
                component.angular_velocity = angular;
                component.asked = asked;
            }
            // One guard written through is one journal entry; the driver matches the
            // count so these entries are not sent back to the simulation.
            if changed {
                ctx.wrote_component(NAME, body.instance);
            }
        }
    }
}

const NAME: &str = "rigid_body";

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        order: 0,
        component: component_id::<RigidBodyComponent>,
        read,
        apply,
        settle: None,
        before_step: Some(before_step),
        after_steps: Some(after_steps),
        every_run: Some(between_steps),
        write_back: Some(write_back),
    }
}

/// A write-back batch for the benchmark in `crate::runtime::writeback_bench`:
/// every body moves by `step` along x and has a velocity that changes each call.
#[cfg(test)]
pub(crate) fn bench_batch(world: &World, bodies: &[(Entity, Entity)], step: f32) -> Part {
    let results: Vec<BodyOut> = bodies
        .iter()
        .map(|&(owner, instance)| BodyOut {
            owner,
            instance,
            position: [f64::from(step), 1.0, 0.0],
            rotation: [0.0, step, 0.0],
            linear: [step, 0.0, 0.0],
            angular: [0.0, step, 0.0],
            heard: world
                .get::<RigidBodyComponent>(instance)
                .map_or((0, 0), |body| body.asked.numbers()),
            ride: None,
            seated: None,
        })
        .collect();
    Box::new(results)
}

/// The body components that a part of this behavior tells of.
#[cfg(test)]
pub(crate) fn told_of(part: Part) -> Vec<Entity> {
    let rows = part.downcast::<Rows<Input>>();
    rows.map_or(Vec::new(), |rows| {
        rows.upsert.iter().map(|row| row.instance).collect()
    })
}

#[cfg(test)]
pub(crate) const BENCH_NAME: &str = NAME;

#[cfg(test)]
mod smooth_tests {
    use super::*;

    fn run(smooth: bool) -> Vec<Vec<f64>> {
        let mut sim = Sim::default();
        let mut state = State::default();
        let mut world = World::new();
        let (owner, instance) = (world.spawn(), world.spawn());
        let body = RigidBodyBuilder::dynamic()
            .linvel(vector([6.0, 0.0, 0.0]))
            .can_sleep(false)
            .build();
        let handle = sim.insert_body(owner, &At::upright([0.0; 3]), body);
        sim.bodies[handle].set_additional_mass(1.0, true);
        state.bodies.insert(
            instance,
            Tracked {
                owner,
                heard: (0, 0),
                asleep: false,
                smooth,
                from: None,
                behind: false,
                taken: false,
            },
        );
        sim.with_state::<State, _>(|kept, _| *kept = state);
        // Frames at two and a half times the 60 Hz steps.
        (0..12)
            .map(|_| {
                let out = sim.run(Vec::new(), 1.0 / 150.0);
                let mut shown = Vec::new();
                for (_, batch) in out.batches {
                    if let Ok(batch) = batch.downcast::<Vec<Between>>() {
                        shown.extend(batch.iter().map(|body| body.position[0]));
                    }
                }
                shown
            })
            .collect()
    }

    #[test]
    fn a_smoothed_body_moves_evenly_between_steps() {
        let shown: Vec<f64> = run(true).into_iter().flatten().collect();
        assert!(shown.len() >= 8, "{shown:?}");
        // 6 m/s at 150 frames a second is 4 cm a frame.
        for pair in shown.windows(2) {
            assert!((pair[1] - pair[0] - 0.04).abs() < 0.002, "{shown:?}");
        }
        assert!(run(false).iter().all(Vec::is_empty));
    }
}
