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
//! here is Rapier handles, what each was last asked, and the working copy of
//! rows that must be stepped every tick without the `World` (force fields).
//! Every SceneDB edit replaces the working copy.
//!
//! `Sim` knows nothing about SceneDB or threads; `crate::runtime` runs it on
//! its own thread.

use std::any::{Any, TypeId};
use std::collections::{HashMap, HashSet};
use std::sync::mpsc::{channel, Receiver};
use std::sync::Arc;

use glam::{DVec3, Vec3};
use physics_api::drive::BodyDriver;
use pulsar_events::contacts::Impact;
use pulsar_gravity::Gravity;
use pulsar_scenedb::Entity;
use rapier3d::pipeline::ChannelEventCollector;
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::behavior::{behaviors, Output, Part};
use crate::borne::{self, Borne};
use crate::carriers::{self, Carriers};
use crate::colliders::Colliders;
use crate::components::character_placed;
use crate::components::joints_regroup;
use crate::drivers;
use crate::floating::Floating;
use crate::grids::{self, Grids};
use crate::ground::{needs_ground, Ground, Ride};
use crate::groups::Layers;
use crate::holds::Holds;
use crate::loose::Loose;
use crate::math::{array, single, vector, At};
use crate::passages;
use crate::problems::Problems;
use crate::pushes::{self, Pushed};
use crate::queries::{Publisher, Snapshot};
use crate::settings::SimConfig;
use crate::space::{dress, Group, Hooks, Space, Stands};
use crate::surfaces::Surfaces;

/// What a collider handle means to event translation and scene queries.
#[derive(Clone, Copy)]
pub struct ColliderInfo {
    pub instance: Entity,
    pub owner: Entity,
    pub sensor: bool,
    /// The surface its material names.
    pub surface: SurfaceType,
}

/// One change of contact the steps produced, in the order it happened.
pub enum SimContact {
    /// Shapes started or stopped touching.
    Event(CollisionEvent),
    /// Solid shapes that started touching a step ago, with the impact of the
    /// two steps (contact is found a little before the shapes meet, so the
    /// first one holds only part of it). `impact.normal` points into `a`.
    Hit {
        a: ColliderHandle,
        b: ColliderHandle,
        impact: Impact,
    },
}

/// What a body weighs, as its component asks.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Weight {
    /// Kilograms, the colliders' included; 0: what they weigh.
    pub mass: f32,
    /// The centre of mass, in the body's axes from its origin; `None`: the
    /// colliders'.
    pub center: Option<[f32; 3]>,
    /// kg m² about each of the body's axes through the centre of mass; 0: as
    /// the colliders have it.
    pub inertia: [f32; 3],
}

impl Weight {
    /// Whether the colliders' own weight, scaled to the mass, will do.
    fn is_plain(&self) -> bool {
        self.center.is_none() && self.inertia == [0.0; 3]
    }

    /// The weight of a body whose colliders have `colliders`' in all.
    fn over(&self, colliders: MassProperties) -> MassProperties {
        let own = colliders.mass();
        let mass = if self.mass > 0.0 { self.mass } else { own };
        let mut inertia = colliders.reconstruct_inertia_matrix();
        if own > 0.0 {
            inertia *= mass / own;
        }
        let mut columns = inertia.to_cols_array_2d();
        for (axis, &wanted) in self.inertia.iter().enumerate() {
            if wanted > 0.0 {
                for other in 0..3 {
                    columns[axis][other] = 0.0;
                    columns[other][axis] = 0.0;
                }
                columns[axis][axis] = wanted;
            }
        }
        MassProperties::with_inertia_matrix(
            self.center.map_or(colliders.local_com, vector),
            mass,
            Matrix::from_cols_array_2d(&columns),
        )
    }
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
    pub colliders: Colliders,
    /// The simulated body of each object (rigid body or character).
    pub owner_body: HashMap<Entity, RigidBodyHandle>,
    pub collider_info: HashMap<ColliderHandle, ColliderInfo>,
    /// The objects with bone colliders, and how many of their rigs have them.
    pub bone_owners: HashMap<Entity, u32>,
    /// What each rigid body component asks its body to weigh.
    weights: HashMap<RigidBodyHandle, Weight>,
    /// The project's collision layers.
    pub layers: Layers,
    /// The project's physics materials.
    pub surfaces: Surfaces,
    /// The layers or materials were read again: whatever uses them takes
    /// them again in `settle`. Cleared after it.
    pub refresh: bool,
    /// What is wrong with the use of either.
    pub problems: Problems,
    /// Who was put somewhere since the last run, and where on moving ground.
    pub placed: HashMap<Entity, Option<Ride>>,
    /// Impulses and forces for this run.
    pub pushes: Vec<Pushed>,
    publisher: Publisher,
    /// The colliders as last looked at.
    scene: Arc<Snapshot>,
    /// Nobody outside has been given `scene` yet.
    unshown: bool,
    /// Who else pushes bodies, a step at a time, in the order they are asked.
    pub drivers: Vec<Arc<dyn BodyDriver>>,
    /// How far around each driven body its driver looks for ground, metres.
    pub reaches: HashMap<RigidBodyHandle, f32>,
    /// Steps so far.
    steps: u64,
    /// The velocity of each character's body, which moves by position.
    pub walking: HashMap<RigidBodyHandle, Vector>,
    /// How ground that jumps turned the characters on it since their last step.
    pub turned_along: HashMap<RigidBodyHandle, Rotation>,
    /// The moving body under each character that weighs on one.
    pub stands: Stands,
    /// The bodies that go where another takes them.
    pub borne: Borne,
    /// What other plugins say is solid, near the bodies.
    pub ground: Ground,
    /// What other plugins have that moves without an object, near the bodies.
    pub loose: Loose,
    /// The scene's waters, and what they carry.
    pub floating: Floating,
    /// Snow, mud and sand that feet sink in.
    pub soft: pulsar_treads::soft::SoftGrounds,
    /// Objects whose body appeared or disappeared during this run; cleared
    /// after every behavior's `settle` has seen it.
    pub dirty: HashSet<Entity>,
    states: HashMap<TypeId, Box<dyn Any + Send>>,
    accumulator: f32,
    /// The last run did not take all of its time, so the scene is ahead by more
    /// than the accumulator.
    behind: bool,
    /// Where in the simulation each part of the world is.
    pub space: Space,
    /// The bodies whose ground is not there in this run ([`crate::holds`]).
    pub held: HashSet<RigidBodyHandle>,
    /// The physics grids, and what is in them.
    pub grids: Grids,
    /// Where one place leads to another, as of the last submission.
    pub passages: Vec<pulsar_solids::Passage>,
    /// The objects without a body that something moves.
    pub carriers: Carriers,
    /// The scene's gravity, as of the last submission.
    pub told: Gravity,
    /// It, with what pulls where the simulation has that by now.
    pub gravity: Gravity,
    /// The bodies the last step pushed ([`Sim::push`]).
    pushed: Vec<RigidBodyHandle>,
    collisions: Receiver<CollisionEvent>,
    collector: ChannelEventCollector,
    /// What the steps saw, until [`Sim::take_contacts`].
    contacts: Vec<SimContact>,
    /// Solid pairs that started touching in the last step.
    new_hits: Vec<(ColliderHandle, ColliderHandle, Impact, f32)>,
    /// Colliders taken away since the contacts were last read: whose they
    /// were, for the "stopped touching" events still to come.
    pub gone: HashMap<ColliderHandle, ColliderInfo>,
}

impl Default for Sim {
    fn default() -> Self {
        let params = IntegrationParameters {
            normalized_max_linear_velocity: crate::space::FASTEST,
            ..IntegrationParameters::default()
        };
        let (collision_tx, collisions) = channel();
        let (force_tx, _forces) = channel();
        Self {
            pipeline: PhysicsPipeline::new(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::with_query_dispatcher(crate::voxels::dispatcher()),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd: CCDSolver::new(),
            params,
            config: SimConfig::default(),
            bodies: RigidBodySet::new(),
            colliders: Colliders::default(),
            owner_body: HashMap::new(),
            collider_info: HashMap::new(),
            bone_owners: HashMap::new(),
            weights: HashMap::new(),
            layers: Layers::default(),
            surfaces: Surfaces::default(),
            refresh: false,
            problems: Problems::default(),
            placed: HashMap::new(),
            pushes: Vec::new(),
            publisher: Publisher::default(),
            scene: Arc::default(),
            unshown: false,
            drivers: Vec::new(),
            reaches: HashMap::new(),
            steps: 0,
            walking: HashMap::new(),
            turned_along: HashMap::new(),
            stands: Stands::new(),
            borne: Borne::default(),
            ground: Ground::default(),
            loose: Loose::default(),
            floating: Floating::default(),
            soft: Default::default(),
            dirty: HashSet::new(),
            states: HashMap::new(),
            accumulator: 0.0,
            behind: false,
            held: HashSet::new(),
            space: Space::default(),
            grids: Grids::default(),
            passages: Vec::new(),
            carriers: Carriers::default(),
            told: Gravity::default(),
            gravity: Gravity::default(),
            pushed: Vec::new(),
            collisions,
            collector: ChannelEventCollector::new(collision_tx, force_tx),
            contacts: Vec::new(),
            new_hits: Vec::new(),
            gone: HashMap::new(),
        }
    }
}

impl Sim {
    /// One whose bodies all fall with `gravity`.
    #[cfg(test)]
    pub fn with_gravity(gravity: [f32; 3]) -> Self {
        let mut sim = Self::default();
        sim.pull(Gravity::level(gravity.map(f64::from).into()));
        sim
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

    /// The length of one fixed step.
    pub fn step_seconds(&self) -> f32 {
        self.config.step_seconds()
    }

    /// The length of one solver substep: what the impulses left on a joint or
    /// contact cover.
    pub fn substep_seconds(&self) -> f32 {
        self.params.dt / self.params.num_solver_iterations.max(1) as f32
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

    /// The scene's gravity from now on.
    pub fn pull(&mut self, gravity: Gravity) {
        self.gravity = gravity.clone();
        self.told = gravity;
    }

    /// The gravity at `point` of `group`, in the group's axes: a grid's own in
    /// a grid, with what is felt there of its motion, else what pulls there in
    /// the world.
    pub fn pull_at(&self, group: Group, point: Vector) -> Vector {
        if group.is_grid() {
            self.grids.pull(&self.space, group, point)
        } else {
            single(self.gravity.at(self.space.world(group, point)))
        }
    }

    /// Where something at `at` that goes with `handle` is in the grid it is in,
    /// or on moving ground.
    pub fn ride(&self, handle: RigidBodyHandle, at: At) -> Option<Ride> {
        let group = self
            .bodies
            .get(handle)
            .map_or(Group::HOME, |body| Group::of(body.user_data));
        match self.space.grid(group) {
            Some(grid) => Some(Ride {
                ground: grid.object,
                at: grid.at.sees(&at.into()),
            }),
            None => self.ground.ride(self, handle, at),
        }
    }

    /// Note that `owner`'s body appeared or disappeared; behaviors that
    /// depend on it reconnect in `settle`.
    pub fn mark_dirty(&mut self, owner: Entity) {
        self.dirty.insert(owner);
    }

    /// Insert a body that is no object's at `at`, which sleeps as the project
    /// says.
    pub fn insert_free(&mut self, at: &At, mut body: RigidBody) -> RigidBodyHandle {
        apply_sleeping(self.config, &mut body);
        self.insert_at(at, body)
    }

    /// Insert `body` at `at`.
    pub fn insert_at(&mut self, at: &At, mut body: RigidBody) -> RigidBodyHandle {
        let group = self.space.group_at(at.position);
        body.set_position(self.space.pose(group, at), false);
        body.user_data = group.tag(body.user_data);
        self.bodies.insert(body)
    }

    /// Where `body` is in the world, and where it goes: another place than
    /// where it is for a kinematic one on its way.
    pub fn at(&self, body: &RigidBody) -> At {
        self.space.at(Group::of(body.user_data), body.position())
    }

    /// Put `handle` at `at` at once.
    pub fn put(&mut self, handle: RigidBodyHandle, at: &At) {
        if let Some(body) = self.bodies.get_mut(handle) {
            let group = Group::of(body.user_data);
            let to = self.space.moved(group, at.position);
            body.set_position(self.space.pose(to, at), true);
            self.colliders.bring(body);
            if to != group {
                body.user_data = to.tag(body.user_data);
                for &collider in body.colliders() {
                    if let Some(collider) = self.colliders.raw().get_mut(collider) {
                        dress(collider, to);
                    }
                }
            }
        }
    }

    /// Puts who was `placed` where that is on the ground as it is in here.
    fn place_on_ground(&mut self) {
        for (owner, ride) in std::mem::take(&mut self.placed) {
            let at = ride.and_then(|ride| self.ground.place(&ride));
            let handle = self.owner_body.get(&owner).copied();
            let handle = handle.filter(|&handle| needs_ground(self, handle));
            if let (Some(at), Some(handle)) = (at, handle) {
                self.put(handle, &at);
            }
        }
    }

    /// Insert a body for `owner` at `at` and remember it.
    pub fn insert_body(&mut self, owner: Entity, at: &At, body: RigidBody) -> RigidBodyHandle {
        let handle = self.insert_free(at, body);
        self.owner_body.insert(owner, handle);
        self.mark_dirty(owner);
        handle
    }

    /// Remove `owner`'s body. Colliders attached to it stay in the world,
    /// detached; their behavior re-attaches or removes them in `settle`.
    pub fn remove_body(&mut self, owner: Entity) {
        if let Some(handle) = self.owner_body.remove(&owner) {
            self.weights.remove(&handle);
            if let Some(body) = self.bodies.get(handle) {
                self.colliders.touch_body(body);
            }
            self.walking.remove(&handle);
            self.turned_along.remove(&handle);
            self.borne.forget(handle);
            self.remove_with(handle, false);
            self.mark_dirty(owner);
        }
    }

    /// Remove a body that is no object's, and its colliders with it.
    pub fn remove(&mut self, handle: RigidBodyHandle) {
        self.remove_with(handle, true);
    }

    /// Remove a body that is no object's. Its colliders stay in the world.
    pub fn remove_under(&mut self, handle: RigidBodyHandle) {
        self.remove_with(handle, false);
    }

    fn remove_with(&mut self, handle: RigidBodyHandle, colliders: bool) {
        self.bodies.remove(
            handle,
            &mut self.islands,
            self.colliders.raw(),
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            colliders,
        );
    }

    /// `body` weighs what `weight` says.
    pub fn set_weight(&mut self, body: RigidBodyHandle, weight: Weight) {
        let amount = |v: f32| if v.is_finite() { v.max(0.0) } else { 0.0 };
        let weight = Weight {
            mass: amount(weight.mass),
            center: weight.center.filter(|c| c.iter().all(|v| v.is_finite())),
            inertia: weight.inertia.map(amount),
        };
        if self.weights.insert(body, weight) != Some(weight) {
            self.colliders.reshape(body);
        }
    }

    /// Give the bodies whose colliders or wanted weight changed their mass, at
    /// once: Rapier would do it in the next step, too late for an impulse on
    /// a body that was just made.
    fn settle_masses(&mut self) {
        let mut reshaped: Vec<_> = self.colliders.take_reshaped().into_iter().collect();
        reshaped.sort_unstable_by_key(|body| body.into_raw_parts());
        for handle in reshaped {
            let Some(body) = self.bodies.get_mut(handle).filter(|b| b.is_dynamic()) else {
                continue;
            };
            let wanted = self.weights.get(&handle).copied();
            self.colliders.lower(body.colliders());
            if let Some(weight) = wanted.filter(|weight| !weight.is_plain()) {
                // Rapier only adds to what the colliders weigh.
                let colliders = self.colliders.lift(body.colliders());
                body.set_additional_mass_properties(weight.over(colliders), false);
            } else if let Some(Weight { mass: wanted, .. }) = wanted {
                // Rapier adds this to what the colliders weigh.
                let colliders: f32 = body
                    .colliders()
                    .iter()
                    .filter_map(|&collider| self.colliders.get(collider))
                    .filter(|collider| collider.is_enabled())
                    .map(|collider| collider.mass())
                    .sum();
                let more = if wanted > 0.0 {
                    wanted - colliders
                } else {
                    0.0
                };
                body.set_additional_mass(more, false);
            }
            body.recompute_mass_properties_from_colliders(&self.colliders);
        }
    }

    /// Pushes `body` with `force` (N) for one step. `wakes`: one that is
    /// about to rest does not.
    pub fn push(&mut self, body: RigidBodyHandle, force: Vector, wakes: bool) {
        if let Some(on) = self.bodies.get_mut(body) {
            on.add_force(force, wakes);
            self.pushed.push(body);
        }
    }

    /// [`Self::push`] at `point`, which wakes nothing.
    pub fn push_at(&mut self, body: RigidBodyHandle, force: Vector, point: Vector) {
        if let Some(on) = self.bodies.get_mut(body) {
            on.add_force_at_point(force, point, false);
            self.pushed.push(body);
        }
    }

    /// Turns `body`, which is pushed already, with `torque` (N m) for one step.
    pub fn twist(&mut self, body: RigidBodyHandle, torque: Vector) {
        if let Some(on) = self.bodies.get_mut(body) {
            on.add_torque(torque, false);
        }
    }

    /// Gives every body its gravity for the next step; returns what the
    /// solver gives them all, which is all of it where no planet pulls.
    fn gravitate(&mut self) -> Vector {
        if self.gravity.is_uniform() {
            let level = single(self.gravity.level);
            if self.space.has_grids() {
                self.gravitate_grids(level);
            }
            return level;
        }
        let falling: Vec<_> = self
            .islands
            .active_bodies()
            .filter_map(|handle| Some((handle, self.bodies.get(handle)?)))
            .filter(|(_, body)| body.is_dynamic())
            .map(|(handle, body)| {
                let group = Group::of(body.user_data);
                // What is felt of a ship's motion does not scale with gravity.
                let force = if group.is_grid() {
                    self.grids.body_pull(&self.space, body) * body.mass()
                } else {
                    let pull = self.pull_at(group, body.center_of_mass());
                    pull * (body.mass() * body.gravity_scale())
                };
                (handle, force)
            })
            .collect();
        for (handle, force) in falling {
            self.push(handle, force, false);
        }
        Vector::ZERO
    }

    /// The solver gives every body `level`; those in a grid are given the rest
    /// of their grid's gravity.
    fn gravitate_grids(&mut self, level: Vector) {
        let falling: Vec<_> = self
            .islands
            .active_bodies()
            .filter_map(|handle| Some((handle, self.bodies.get(handle)?)))
            .filter(|(_, body)| body.is_dynamic() && Group::of(body.user_data).is_grid())
            .map(|(handle, body)| {
                let pull = self.grids.body_pull(&self.space, body);
                (handle, (pull - level * body.gravity_scale()) * body.mass())
            })
            .collect();
        for (handle, force) in falling {
            self.push(handle, force, false);
        }
    }

    /// The colliders of the bodies that are awake move in a step.
    pub fn touch_awake(&mut self) {
        for handle in self.islands.active_bodies() {
            if let Some(body) = self.bodies.get(handle) {
                self.colliders.touch_body(body);
            }
        }
    }

    /// Remove a collider that has no body; what touches it wakes.
    pub fn remove_collider(&mut self, handle: ColliderHandle) {
        self.colliders
            .remove(handle, &mut self.islands, &mut self.bodies, true);
    }

    /// The bodies `body` touches; one may come more than once.
    pub fn touching(&self, body: RigidBodyHandle) -> impl Iterator<Item = RigidBodyHandle> + '_ {
        let own = self.bodies.get(body).map_or(&[][..], RigidBody::colliders);
        own.iter()
            .flat_map(|&own| {
                self.narrow_phase
                    .contact_pairs_with(own)
                    .filter(|pair| pair.has_any_active_contact())
                    .map(move |pair| {
                        if pair.collider1 == own {
                            pair.collider2
                        } else {
                            pair.collider1
                        }
                    })
            })
            .filter_map(|collider| self.colliders.get(collider)?.parent())
    }

    /// Wakes what touches `body`, which is about to change or go.
    pub fn wake_around(&mut self, body: RigidBodyHandle) {
        let touching: Vec<_> = self.touching(body).collect();
        self.wake(touching.into_iter());
    }

    /// Wake `bodies`.
    pub fn wake(&mut self, bodies: impl Iterator<Item = RigidBodyHandle>) {
        for handle in bodies {
            if let Some(body) = self.bodies.get_mut(handle) {
                body.wake_up(true);
            }
        }
    }

    /// Steps so far.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// The colliders as they are now. Drop it before the next call: that one
    /// brings the same up to date.
    pub fn scene(&mut self) -> Arc<Snapshot> {
        profiling::profile_scope!("Physics::Snapshot");
        let touched = self.colliders.take_touched();
        let mut publisher = std::mem::take(&mut self.publisher);
        let mut scene = std::mem::take(&mut self.scene);
        self.unshown |= publisher.publish(self, &touched, &mut scene);
        self.publisher = publisher;
        self.scene = scene;
        Arc::clone(&self.scene)
    }

    /// The colliders as the last [`Self::scene`] had them: for what hardly
    /// moves, as a roof.
    pub fn shown(&self) -> &Snapshot {
        &self.scene
    }

    /// The colliders for scene queries, when something changed since the last
    /// call.
    pub fn snapshot(&mut self) -> Option<Arc<Snapshot>> {
        let scene = self.scene();
        std::mem::take(&mut self.unshown).then_some(scene)
    }

    /// Drain what the last steps saw start and stop touching.
    pub fn take_contacts(&mut self) -> Vec<SimContact> {
        std::mem::take(&mut self.contacts)
    }

    /// Stop answering for `handle`, which is about to be removed.
    pub fn forget_info(&mut self, handle: ColliderHandle) {
        if let Some(info) = self.collider_info.remove(&handle) {
            self.gone.insert(handle, info);
        }
    }

    /// Read what a step saw, while its contact manifolds are current.
    fn collect_contacts(&mut self) {
        for (a, b, mut impact, bounce) in std::mem::take(&mut self.new_hits) {
            if let Some(pair) = self.narrow_phase.contact_pair(a, b) {
                if pair.has_any_active_contact() {
                    impact.impulse += f64::from(pair.total_impulse_magnitude());
                }
            }
            let gives = self.gives(a, &impact) + self.gives(b, &impact);
            impact.speed = impact.impulse * gives / f64::from(1.0 + bounce);
            self.contacts.push(SimContact::Hit { a, b, impact });
        }
        let events: Vec<CollisionEvent> = self.collisions.try_iter().collect();
        for event in events {
            if event.started() && !event.sensor() {
                let (a, b) = (event.collider1(), event.collider2());
                let impact = self.impact(a, b);
                self.new_hits.push((a, b, impact, self.bounce(a, b)));
            }
            self.contacts.push(SimContact::Event(event));
        }
    }

    /// Where and how hard `a` and `b` touch after the last step.
    fn impact(&self, a: ColliderHandle, b: ColliderHandle) -> Impact {
        let mut impact = Impact::default();
        let Some(pair) = self.narrow_phase.contact_pair(a, b) else {
            return impact;
        };
        let Some(first) = self.colliders.get(pair.collider1) else {
            return impact;
        };
        let pose = *first.position();
        let (mut point, mut normal, mut count) = (Vector::ZERO, Vector::ZERO, 0u32);
        for manifold in pair.solver_manifolds() {
            if manifold.data.solver_contacts.is_empty() {
                continue;
            }
            normal += manifold.data.normal;
            for contact in &manifold.points {
                let local = manifold
                    .subshape_pos1()
                    .map_or(contact.local_p1, |shape| *shape * contact.local_p1);
                point += pose * local;
                count += 1;
            }
        }
        if count > 0 {
            let point = self
                .space
                .world(Group::of(first.user_data), point / count as f32);
            impact.point = point.to_array();
        }
        // The manifold's normal points from the first collider to the second.
        let into_a = if pair.collider1 == a {
            -normal.normalize_or_zero()
        } else {
            normal.normalize_or_zero()
        };
        let into_a = self.space.out_axes(Group::of(first.user_data), into_a);
        impact.normal = [into_a.x, into_a.y, into_a.z].map(f64::from);
        impact.impulse = f64::from(pair.total_impulse_magnitude());
        // Out of each one, and so into the other.
        let out = [-into_a, into_a].map(|v| Vec3::from_array(array(v)));
        let point = DVec3::from_array(impact.point);
        impact.surfaces = [(a, out[0]), (b, out[1])].map(|(handle, out)| {
            let collider = self.colliders.get(handle);
            let ground = collider.and_then(|c| self.ground.surface(c, point, out));
            ground.unwrap_or_else(|| {
                let info = self.collider_info.get(&handle);
                info.map_or(SurfaceType::Default, |info| info.surface).id()
            })
        });
        impact
    }

    /// How much of the speed `a` and `b` meet at they leave each other with.
    fn bounce(&self, a: ColliderHandle, b: ColliderHandle) -> f32 {
        let pair = self.narrow_phase.contact_pair(a, b);
        let manifolds = pair.into_iter().flat_map(|pair| pair.solver_manifolds());
        manifolds.map(|m| m.data.restitution).fold(0.0, f32::max)
    }

    /// How much faster a newton-second along `impact`'s normal makes
    /// `collider`'s body there, metres per second: what the solver divides
    /// by, so an impulse times this of both bodies is how much it changed the
    /// speed they meet at.
    fn gives(&self, collider: ColliderHandle, impact: &Impact) -> f64 {
        let body = self
            .colliders
            .get(collider)
            .and_then(|collider| self.bodies.get(collider.parent()?))
            .filter(|body| body.is_dynamic());
        let Some(body) = body else { return 0.0 };
        let mass = &body.mass_properties();
        let group = Group::of(body.user_data);
        let point = self.space.local(group, impact.point.into());
        let normal = self.space.into_axes(group, single(impact.normal.into()));
        let turn = (point - body.center_of_mass()).cross(normal);
        let along = normal.dot(mass.effective_inv_mass * normal);
        f64::from(along + turn.dot(mass.effective_world_inv_inertia * turn))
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
            let placed = self.placed.len();
            self.place_on_ground();
            self.ground.trace(self, &format!("placed {placed} dt {dt} acc {}", self.accumulator));
            borne::settle(self);
            self.dirty.clear();
            self.refresh = false;
            self.settle_masses();
            let longest = self.config.step_seconds() * self.config.max_substeps as f32;
            let pushes = std::mem::take(&mut self.pushes);
            pushes::apply(self, pushes, longest);
        }

        drivers::gather(self);
        let long = dt.max(0.0);
        let dt = long.min(0.25);
        let late = (self.behind || long > dt).then_some(long);
        // It is until some time goes by.
        self.behind &= long == 0.0;
        if self.space.has_grids() {
            grids::follow(self, dt);
            character_placed(self);
            grids::seat_bodies(self);
            grids::cross(self, true);
        }
        if self.grids.take_moved() {
            joints_regroup(self);
        }
        out.events.append(&mut self.grids.events);
        Space::settle(self, dt);
        let mut ground = std::mem::take(&mut self.ground);
        ground.aim(self, self.accumulator + dt, late);
        self.ground = ground;
        carriers::aim(self, self.accumulator + dt, late);
        self.ground.trace(self, &format!("aimed late {late:?}"));
        let mut loose = std::mem::take(&mut self.loose);
        loose.follow(self, dt);
        self.loose = loose;
        Space::settle_moved(self);
        let mut ground = std::mem::take(&mut self.ground);
        let lacking = ground.lacking(self, self.accumulator + dt, dt);
        self.ground = ground;
        self.accumulator += dt;
        // Before and after the steps: one that comes to rest in them moved too.
        self.touch_awake();
        let mut steps = 0;
        let step_seconds = self.config.step_seconds();
        let holds = if self.accumulator >= step_seconds {
            Holds::take(self, lacking)
        } else {
            Holds::default()
        };
        while self.accumulator >= step_seconds && steps < self.config.max_substeps {
            self.accumulator -= step_seconds;
            steps += 1;
            profiling::profile_scope!("Physics::Step");
            for handle in self.pushed.drain(..) {
                if let Some(body) = self.bodies.get_mut(handle) {
                    body.reset_forces(false);
                    body.reset_torques(false);
                }
            }
            for behavior in behaviors {
                if let Some(before) = behavior.before_step {
                    before(self, &mut out);
                }
            }
            let mut ground = std::mem::take(&mut self.ground);
            ground.step(self, step_seconds);
            ground.draw_along(&self.told.wells, &mut self.gravity.wells);
            self.ground = ground;
            carriers::step(self, step_seconds);
            // Before the drivers' blows, which what is aboard passes on too.
            if self.space.has_grids() {
                grids::weigh(self);
            }
            let gravity = self.gravitate();
            Floating::step(self, step_seconds);
            drivers::drive(self, step_seconds);
            holds.go_along(self, step_seconds);
            let starts = passages::starts(self);
            self.pipeline.step(
                gravity,
                &self.params,
                &mut self.islands,
                &mut self.broad_phase,
                &mut self.narrow_phase,
                &mut self.bodies,
                self.colliders.raw(),
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                &mut self.ccd,
                &Hooks(&self.stands, &self.collider_info, &self.borne),
                &self.collector,
            );
            self.steps += 1;
            passages::cross(self, starts, &mut out);
            if self.space.has_grids() {
                grids::push_back(self, step_seconds);
                grids::follow(self, 0.0);
            }
            self.collect_contacts();
        }
        // Before anything goes into another frame: its speed is one in this.
        holds.release(self);
        // The bodies and the grids' objects are at the same time again.
        if self.space.has_grids() && steps > 0 {
            // An object that was held goes as fast as it did again.
            grids::follow(self, 0.0);
            grids::cross(self, false);
        }
        if self.grids.take_moved() {
            joints_regroup(self);
        }
        out.events.append(&mut self.grids.events);
        if steps == self.config.max_substeps {
            self.accumulator = 0.0;
            self.behind = true;
        }
        if steps > 0 {
            self.touch_awake();
            profiling::profile_scope!("Physics::Collect");
            let seconds = steps as f32 * step_seconds;
            for behavior in behaviors {
                if let Some(after) = behavior.after_steps {
                    after(self, seconds, &mut out);
                }
            }
            self.loose.report(self);
        }
        self.ground.trace(self, &format!("ran {steps} acc {}", self.accumulator));
        self.held.clear();
        let part = (self.accumulator / step_seconds).clamp(0.0, 1.0);
        for behavior in behaviors {
            if let Some(every) = behavior.every_run {
                every(self, part, &mut out);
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
        sim.insert_body(Entity::DANGLING, &At::upright([0.0; 3]), body)
    }

    #[test]
    fn the_step_rate_and_the_step_limit_decide_how_much_one_run_simulates() {
        let height = |config: SimConfig| {
            let mut sim = Sim::default();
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

    /// Whatever its colliders weigh, a body weighs what it is told, and what
    /// they weigh again once it is told nothing.
    #[test]
    fn a_body_is_balanced_as_it_is_told() {
        let shapes = [
            ColliderBuilder::cuboid(0.5, 0.25, 1.0),
            ColliderBuilder::capsule_y(0.5, 0.5),
            ColliderBuilder::convex_hull(
                &[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(vector),
            )
            .unwrap(),
        ];
        for shape in shapes {
            let mut sim = Sim::with_gravity([0.0; 3]);
            let handle = falling_body(&mut sim, true);
            let shape = shape.density(100.0).translation(vector([0.0, 1.0, 0.0]));
            let collider = sim
                .colliders
                .insert_with_parent(shape, handle, &mut sim.bodies);
            let weighed = |sim: &mut Sim, weight: Weight| {
                sim.set_weight(handle, weight);
                // The step weighs it again too.
                sim.run(Vec::new(), 1.0 / 60.0);
                let props = sim.bodies[handle].mass_properties().local_mprops;
                let inertia = props.reconstruct_inertia_matrix().to_cols_array_2d();
                (
                    props.mass(),
                    props.local_com,
                    [inertia[0][0], inertia[1][1], inertia[2][2]],
                )
            };
            let near = |a: f32, b: f32| (a - b).abs() <= 2.0e-3 * b.abs().max(1.0);
            let own = weighed(&mut sim, Weight::default());
            assert!(own.0 > 10.0 && own.1.y > 0.9, "{own:?}");

            let center = [0.1, 0.4, -0.2];
            let yaw = own.2[1] * 5.0;
            let told = Weight {
                mass: own.0 * 2.0,
                center: Some(center),
                inertia: [0.0, yaw, 0.0],
            };
            let (mass, com, inertia) = weighed(&mut sim, told);
            assert!(near(mass, own.0 * 2.0), "{mass}");
            assert!((com - vector(center)).length() < 1.0e-4, "{com}");
            assert!(near(inertia[1], yaw), "{inertia:?}");
            assert!(near(inertia[0], own.2[0] * 2.0), "{inertia:?} {own:?}");

            // A collider of twice the density, under a body told its centre only.
            let collider = sim.colliders.get_mut(collider).unwrap();
            assert_eq!(collider.density(), 100.0);
            collider.set_density(200.0);
            let centred = Weight {
                center: Some(center),
                ..Weight::default()
            };
            let (mass, com, _) = weighed(&mut sim, centred);
            assert!(near(mass, own.0 * 2.0), "{mass}");
            assert!((com - vector(center)).length() < 1.0e-4, "{com}");

            let (mass, com, _) = weighed(&mut sim, Weight::default());
            assert!(near(mass, own.0 * 2.0), "{mass}");
            assert!((com - own.1).length() < 1.0e-4, "{com}");
        }
    }
}
