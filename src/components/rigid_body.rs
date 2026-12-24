//! A simulated body: what moves an object under the physics step.
//!
//! The component is the body's authoritative description. Its behavior,
//! below, keeps the Rapier body in step with it: an edit to the component
//! (or a move of its object) reaches the body on the next simulation run,
//! and the body's results are written back into the object's `Transform`
//! and this component's velocities.

use std::collections::HashMap;

use engine_class_derive::{engine_class, world_component};
use glam::Vec3;
use physics_api::world::{Push, PushKind};
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::ComponentOwner;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

use crate::behavior::{
    read_rows, Output, Part, PhysEvent, PhysicsBehavior, Rows, Touched, WriteCtx,
};
use crate::declare_events;
use crate::ground::Ride;
use crate::math::{array, euler_degrees_from_quat, near, vector, At};
use crate::sim::{Sim, Weight};
use crate::space::Group;

/// The class name scripts and level files use.
pub const RIGID_BODY_CLASS_NAME: &str = "RigidBodyComponent";

/// How a body takes part in the simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum BodyType {
    /// Moved by forces, gravity and collisions.
    #[default]
    Dynamic,
    /// Follows its object's `Transform`; pushes dynamic bodies but is never
    /// pushed back.
    Kinematic,
    /// Never moves; collides with everything else.
    Static,
}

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

fn rapier_type(kind: BodyType) -> RigidBodyType {
    match kind {
        BodyType::Dynamic => RigidBodyType::Dynamic,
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

    /// Apply every setting that can change while the body lives.
    fn configure(&self, body: &mut RigidBody) {
        body.set_body_type(rapier_type(self.body_type), true);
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
    /// The velocities the last step produced; a component holding other
    /// ones was written by someone else.
    velocity_token: ([f32; 3], [f32; 3]),
    asleep: bool,
}

/// Simulation-side state of this behavior, by component instance.
#[derive(Default)]
struct State {
    bodies: HashMap<Entity, Tracked>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    read_rows::<RigidBodyComponent>(world, touched, |c| c.enabled)
        .map(|rows| Box::new(rows) as Part)
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<RigidBodyComponent>>() else {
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
            let cfg = &row.cfg;
            if let Some(tracked) = state.bodies.get_mut(&row.instance) {
                let handle = sim.owner_body.get(&tracked.owner).copied();
                let Some((handle, body)) =
                    handle.and_then(|h| sim.bodies.get_mut(h).map(|body| (h, body)))
                else {
                    state.bodies.remove(&row.instance);
                    continue;
                };
                let kind = body.body_type();
                cfg.configure(body);
                if body.body_type() != kind {
                    sim.colliders.reshape(handle);
                }
                match cfg.body_type {
                    BodyType::Kinematic => {
                        let group = Group::of(body.user_data);
                        body.set_next_kinematic_position(sim.space.pose(group, &target));
                    }
                    _ if row.moved => {
                        body.set_linvel(vector(cfg.linear_velocity), true);
                        body.set_angvel(vector(cfg.angular_velocity), true);
                    }
                    _ => {
                        // A velocity that is not the one the last step
                        // produced was written by a script or the inspector.
                        if !near(cfg.linear_velocity, tracked.velocity_token.0) {
                            body.set_linvel(vector(cfg.linear_velocity), true);
                        }
                        if !near(cfg.angular_velocity, tracked.velocity_token.1) {
                            body.set_angvel(vector(cfg.angular_velocity), true);
                        }
                    }
                }
                sim.colliders.touch_body(body);
                if row.moved && cfg.body_type != BodyType::Kinematic {
                    sim.put(handle, &target);
                }
                tracked.velocity_token = (cfg.linear_velocity, cfg.angular_velocity);
                sim.set_weight(handle, cfg.weight());
                continue;
            }
            // One body per object: the first component (or a character
            // controller) wins.
            if sim.owner_body.contains_key(&row.owner) {
                continue;
            }
            let mut body = RigidBodyBuilder::new(rapier_type(cfg.body_type))
                .linvel(vector(cfg.linear_velocity))
                .angvel(vector(cfg.angular_velocity))
                .build();
            cfg.configure(&mut body);
            let body = sim.insert_body(row.owner, &target, body);
            sim.set_weight(body, cfg.weight());
            state.bodies.insert(
                row.instance,
                Tracked {
                    owner: row.owner,
                    velocity_token: (cfg.linear_velocity, cfg.angular_velocity),
                    asleep: false,
                },
            );
        }
    });
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(tracked) = state.bodies.remove(&instance) {
        sim.remove_body(tracked.owner);
    }
}

/// One dynamic body's results.
struct BodyOut {
    owner: Entity,
    instance: Entity,
    position: [f64; 3],
    rotation: [f32; 3],
    linear: [f32; 3],
    angular: [f32; 3],
    ride: Option<Ride>,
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
            let r = body.rotation();
            let linear = array(body.linvel());
            let angular = array(body.angvel());
            tracked.velocity_token = (linear, angular);
            let at = sim.at(body);
            results.push(BodyOut {
                owner,
                instance,
                position: at.position.to_array(),
                ride: sim.ground.ride(sim, handle, at),
                rotation: euler_degrees_from_quat([r.x, r.y, r.z, r.w]),
                linear,
                angular,
            });
        }
    });
    if !results.is_empty() {
        out.batches.push((NAME, Box::new(results)));
    }
}

/// Game thread: write the bodies' new poses and velocities into SceneDB.
fn write_back(world: &mut World, batch: Part, ctx: &mut WriteCtx) {
    let Ok(results) = batch.downcast::<Vec<BodyOut>>() else {
        return;
    };
    for body in *results {
        let written = ctx.write_transform(world, body.owner, |t| {
            t.position = body.position;
            t.rotation = body.rotation;
        });
        if !written {
            continue;
        }
        ctx.ride(body.owner, body.ride, true);
        if let Some(mut component) = world.get_mut::<RigidBodyComponent>(body.instance) {
            let mut changed = false;
            if component.linear_velocity != body.linear {
                component.linear_velocity = body.linear;
                changed = true;
            }
            if component.angular_velocity != body.angular {
                component.angular_velocity = body.angular;
                changed = true;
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
        before_step: None,
        after_steps: Some(after_steps),
        write_back: Some(write_back),
    }
}

/// A write-back batch for the benchmark in `crate::runtime::writeback_bench`:
/// every body moves by `step` along x and has a velocity that changes each call.
#[cfg(test)]
pub(crate) fn bench_batch(bodies: &[(Entity, Entity)], step: f32) -> Part {
    let results: Vec<BodyOut> = bodies
        .iter()
        .map(|&(owner, instance)| BodyOut {
            owner,
            instance,
            position: [f64::from(step), 1.0, 0.0],
            rotation: [0.0, step, 0.0],
            linear: [step, 0.0, 0.0],
            angular: [0.0, step, 0.0],
            ride: None,
        })
        .collect();
    Box::new(results)
}

#[cfg(test)]
pub(crate) const BENCH_NAME: &str = NAME;
