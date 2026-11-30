//! The Rapier world shared by the physics behaviors.
//!
//! This is only the container: Rapier's sets and pipeline, the maps that let
//! behaviors find each other's handles (an owner's body, a collider's
//! owner), a fixed-step loop, and a typed scratch space per behavior. What a
//! component *means* to the simulation lives in that component's file; see
//! [`crate::behavior`].
//!
//! SceneDB stays the source of truth. A [`Sim`] is rebuilt from it by one
//! full `replace` read, so dropping it loses nothing; what behaviors keep
//! here is Rapier handles, change-detection tokens, and the working copy of
//! rows that must be stepped every tick without the `World` (force fields).
//! Every SceneDB edit replaces the working copy.
//!
//! `Sim` knows nothing about SceneDB or threads; `crate::runtime` runs it on
//! its own thread.

use std::any::{Any, TypeId};
use std::collections::{HashMap, HashSet};
use std::sync::mpsc::{channel, Receiver};

use pulsar_scenedb::Entity;
use rapier3d::pipeline::ChannelEventCollector;
use rapier3d::prelude::*;

use crate::behavior::{behaviors, Output, Part};
use crate::math::vector;
use crate::settings::SimConfig;

/// The gravity of a level that sets none (World Settings' default).
pub const GRAVITY: [f32; 3] = [0.0, -9.81, 0.0];

/// What a collider handle means to event translation.
#[derive(Clone, Copy)]
pub struct ColliderInfo {
    pub instance: Entity,
    pub owner: Entity,
    pub sensor: bool,
}

/// The project's sleeping policy on `body`: how long it rests before it
/// sleeps, never with sleeping off. Only the delay changes, so a body whose
/// component forbids sleeping (its thresholds) still never sleeps.
fn apply_sleeping(config: SimConfig, body: &mut RigidBody) {
    let activation = body.activation_mut();
    activation.time_until_sleep = if config.sleeping {
        config.sleep_delay
    } else {
        f32::INFINITY
    };
    if !config.sleeping {
        body.wake_up(true);
    }
}

/// One session's Rapier world.
pub struct Sim {
    pipeline: PhysicsPipeline,
    pub islands: IslandManager,
    pub broad_phase: DefaultBroadPhase,
    narrow_phase: NarrowPhase,
    pub impulse_joints: ImpulseJointSet,
    pub multibody_joints: MultibodyJointSet,
    ccd: CCDSolver,
    params: IntegrationParameters,
    /// How it steps (`configure`).
    config: SimConfig,
    pub bodies: RigidBodySet,
    pub colliders: ColliderSet,
    /// The simulated body of each object (rigid body or character).
    pub owner_body: HashMap<Entity, RigidBodyHandle>,
    pub collider_info: HashMap<ColliderHandle, ColliderInfo>,
    /// A fixed body joints attach to when they connect to "the world".
    pub anchor: RigidBodyHandle,
    /// Objects whose body appeared or disappeared during this run; cleared
    /// after every behavior's `settle` has seen it.
    pub dirty: HashSet<Entity>,
    states: HashMap<TypeId, Box<dyn Any + Send>>,
    accumulator: f32,
    /// The level's gravity (m/s²), read from its settings when the session's
    /// simulation started.
    pub gravity: [f32; 3],
    collisions: Receiver<CollisionEvent>,
    collector: ChannelEventCollector,
}

impl Default for Sim {
    fn default() -> Self {
        let params = IntegrationParameters::default();
        let (collision_tx, collisions) = channel();
        let (force_tx, _forces) = channel();
        let mut bodies = RigidBodySet::new();
        let anchor = bodies.insert(RigidBodyBuilder::fixed().build());
        Self {
            pipeline: PhysicsPipeline::new(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd: CCDSolver::new(),
            params,
            config: SimConfig::default(),
            bodies,
            colliders: ColliderSet::new(),
            owner_body: HashMap::new(),
            collider_info: HashMap::new(),
            anchor,
            dirty: HashSet::new(),
            states: HashMap::new(),
            accumulator: 0.0,
            gravity: GRAVITY,
            collisions,
            collector: ChannelEventCollector::new(collision_tx, force_tx),
        }
    }
}

impl Sim {
    /// A simulation under `gravity`.
    pub fn with_gravity(gravity: [f32; 3]) -> Self {
        Self {
            gravity,
            ..Self::default()
        }
    }

    /// Step as `config` says from the next run on.
    pub fn configure(&mut self, config: SimConfig) {
        self.params.dt = config.step_seconds();
        self.params.num_solver_iterations = config.solver_iterations;
        self.params.max_ccd_substeps = config.ccd_substeps;
        let sleep_changed = (config.sleeping, config.sleep_delay)
            != (self.config.sleeping, self.config.sleep_delay);
        self.config = config;
        if sleep_changed {
            for (_, body) in self.bodies.iter_mut() {
                apply_sleeping(config, body);
            }
        }
    }

    /// `(bodies, colliders, joints)` currently simulated.
    pub fn counts(&self) -> (usize, usize, usize) {
        (
            self.owner_body.len(),
            self.collider_info.len(),
            self.impulse_joints.len(),
        )
    }

    /// Run `f` with behavior state `T` (created on first use) and the sim.
    /// The state is moved out for the call, so `f` can use both freely.
    pub fn with_state<T: Default + Send + 'static, R>(
        &mut self,
        f: impl FnOnce(&mut T, &mut Sim) -> R,
    ) -> R {
        let mut state: Box<T> = self
            .states
            .remove(&TypeId::of::<T>())
            .and_then(|s| s.downcast().ok())
            .unwrap_or_default();
        let result = f(&mut state, self);
        self.states.insert(TypeId::of::<T>(), state);
        result
    }

    /// Note that `owner`'s body appeared or disappeared; behaviors that
    /// depend on it reconnect in `settle`.
    pub fn mark_dirty(&mut self, owner: Entity) {
        self.dirty.insert(owner);
    }

    /// Insert a body for `owner` and remember it.
    pub fn insert_body(&mut self, owner: Entity, mut body: RigidBody) -> RigidBodyHandle {
        apply_sleeping(self.config, &mut body);
        let handle = self.bodies.insert(body);
        self.owner_body.insert(owner, handle);
        self.mark_dirty(owner);
        handle
    }

    /// Remove `owner`'s body. Colliders attached to it stay in the world,
    /// detached; their behavior re-attaches or removes them in `settle`.
    pub fn remove_body(&mut self, owner: Entity) {
        if let Some(handle) = self.owner_body.remove(&owner) {
            self.bodies.remove(
                handle,
                &mut self.islands,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                false,
            );
            self.mark_dirty(owner);
        }
    }

    /// Drain the collision events the last steps produced.
    pub fn take_collisions(&mut self) -> Vec<CollisionEvent> {
        self.collisions.try_iter().collect()
    }

    /// Apply the messages (`(behavior index, part)`), step for `dt` seconds
    /// and let every behavior report.
    pub fn run(&mut self, mut parts: Vec<(usize, Part)>, dt: f32) -> Output {
        let behaviors = behaviors();
        let mut out = Output::default();
        {
            profiling::profile_scope!("Physics::Reconcile");
            parts.sort_by_key(|(index, _)| *index);
            for (index, part) in parts {
                (behaviors[index].apply)(self, part);
            }
            for behavior in behaviors {
                if let Some(settle) = behavior.settle {
                    settle(self);
                }
            }
            self.dirty.clear();
        }

        self.accumulator += dt.clamp(0.0, 0.25);
        let mut steps = 0;
        let step_seconds = self.config.step_seconds();
        while self.accumulator >= step_seconds && steps < self.config.max_substeps {
            self.accumulator -= step_seconds;
            steps += 1;
            profiling::profile_scope!("Physics::Step");
            for behavior in behaviors {
                if let Some(before) = behavior.before_step {
                    before(self, &mut out);
                }
            }
            self.pipeline.step(
                vector(self.gravity),
                &self.params,
                &mut self.islands,
                &mut self.broad_phase,
                &mut self.narrow_phase,
                &mut self.bodies,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                &mut self.ccd,
                &(),
                &self.collector,
            );
        }
        if steps == self.config.max_substeps {
            self.accumulator = 0.0;
        }
        if steps > 0 {
            profiling::profile_scope!("Physics::Collect");
            let seconds = steps as f32 * step_seconds;
            for behavior in behaviors {
                if let Some(after) = behavior.after_steps {
                    after(self, seconds, &mut out);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod settings_tests {
    use super::*;

    fn falling_body(sim: &mut Sim, can_sleep: bool) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic().can_sleep(can_sleep).build();
        sim.insert_body(Entity::DANGLING, body)
    }

    #[test]
    fn the_step_rate_and_the_step_limit_decide_how_much_one_run_simulates() {
        let height = |config: SimConfig| {
            let mut sim = Sim::with_gravity([0.0, -10.0, 0.0]);
            sim.configure(config);
            let handle = falling_body(&mut sim, true);
            sim.bodies[handle].set_additional_mass(1.0, true);
            sim.run(Vec::new(), 0.2);
            sim.bodies[handle].translation().y
        };
        let defaults = SimConfig::default();
        // 0.2 s is 12 steps at 60 Hz: five run by default, twelve allowed.
        let capped = height(defaults);
        let caught_up = height(SimConfig {
            max_substeps: 16,
            ..defaults
        });
        assert!(caught_up < capped, "{caught_up} {capped}");
        // Twice the rate within the same five steps simulates half the time.
        let faster = height(SimConfig {
            step_hz: 120,
            ..defaults
        });
        assert!(faster > capped, "{faster} {capped}");
    }

    #[test]
    fn sleeping_follows_the_project_without_overriding_a_body_that_never_sleeps() {
        let mut sim = Sim::default();
        let before = falling_body(&mut sim, true);
        let never = falling_body(&mut sim, false);
        sim.configure(SimConfig {
            sleeping: false,
            ..SimConfig::default()
        });
        let after = falling_body(&mut sim, true);
        for handle in [before, never, after] {
            assert_eq!(
                sim.bodies[handle].activation().time_until_sleep,
                f32::INFINITY
            );
        }
        sim.configure(SimConfig {
            sleep_delay: 3.0,
            ..SimConfig::default()
        });
        assert_eq!(sim.bodies[before].activation().time_until_sleep, 3.0);
        assert!(sim.bodies[before].activation().normalized_linear_threshold >= 0.0);
        assert!(sim.bodies[never].activation().normalized_linear_threshold < 0.0);
    }
}
