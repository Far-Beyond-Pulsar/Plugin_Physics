//! Drives the physics behaviors: SceneDB's change journals in, a simulation
//! on its own thread, results and events back out.
//!
//! This file knows no component. Each component's file registers a
//! [`PhysicsBehavior`] (see [`crate::behavior`]) saying what its changes
//! mean to Rapier; the driver only moves data between SceneDB and the
//! behaviors.
//!
//! The driver is one system of the rigid body class
//! (`pulsar_world_registry::System`, [`run`], registered in
//! `crate::registrations`) run once a frame with the whole `World`. That is
//! the hook plugins have for a world-wide pass; per-instance callbacks
//! cannot see the other rows that colliders, joints and force fields relate
//! to.
//!
//! # Lifecycle owns existence
//!
//! A session's simulation is a [`PhysicsSession`], a resource in the
//! session's scope (`SessionScope`). The five physics components
//! (`crate::lifecycle`) call [`begin`] from `begin_play` and [`end`] from
//! `end_play`: the first `begin` starts the simulation thread (reading the
//! level's `physics_enabled` from the session's settings;
//! disabled registers nothing), the last `end` stops and joins it, and the end
//! of the session drops the resource, which joins it too. Nothing is keyed by
//! an address and nothing is pruned by time. Property changes of a running
//! component still flow through the journals.
//!
//! # Per frame, on the game thread (`run`)
//!
//! 1. **Moves**: the `Transform` journal says which objects changed; the
//!    ones whose new value is not what physics last wrote were moved by
//!    someone else (the editor, a script, a level load).
//! 2. **Apply**: what the simulation finished since last frame is written
//!    into SceneDB and its events are published in the `physics` namespace.
//!    A result is dropped for an object that was moved since the run it
//!    comes from began; the move is already on its way to the simulation.
//! 3. **Read**: every behavior's component journal (plus `ComponentOwner`
//!    and moves) says what to send. A frame in which nothing changed sends
//!    only the elapsed time.
//!
//! So an edited component reaches its Rapier counterpart on the next run,
//! and the simulation's results come back a frame later. Nothing on the game
//! thread waits for the simulation.
//!
//! # After a panic
//!
//! A simulation that panicked is thrown away, whatever state it was in, and
//! the level is where the next one comes from: the thread says that the last
//! one is lost, the next frame ends what that one had touching and reads the
//! whole level again, as the first read does, and until then nothing is
//! simulated. Bodies go on from where they were last seen, at the speed they
//! had. What only the simulation knew is gone: a joint that broke holds
//! again. After [`MAX_PANICS`] in a row physics stands still until the next
//! play.
//!
//! # The simulation thread
//!
//! One thread per `World`, named `Pulsar-Physics`, a service of the engine's thread registry (visible in the Tasks window). Its scopes (`Physics::*`)
//! are recorded in the editor's profiler (a DLL build's `export_plugin!`
//! shares the host profiler with this library when it loads).

use editor_task_queue::{ServiceDescription, ServiceHandle, TaskContext, ThreadRole};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use crate::debug_draw::{DebugHere, DebugLines};
use engine_backend::scene::class_spec::{ActorCx, SessionScope};
use physics_api::drive::BodyDriver;
use physics_api::world::PhysicsHere;
use pulsar_events::contacts::ContactChange;
use pulsar_events::EventHub;
use pulsar_gravity::Gravity;
use pulsar_liquids::Liquids;
use pulsar_scenedb::{
    ChangeCursor, ChangeRead, ComponentChange, ComponentChangeKind, Entity, World,
};
use pulsar_settings::project::Watch;
use pulsar_solids::loose::PlacedLoose;
use pulsar_solids::{PlacedSource, Placement};
use pulsar_treads::soft::SoftGrounds;
use pulsar_world_registry::pulsar_scene_model::components::Parent;
use pulsar_world_registry::pulsar_scene_model::frames::RigidFrame;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;
use pulsar_world_registry::pulsar_scene_model::motion::Mirrored;
use pulsar_world_registry::pulsar_scene_model::piloted::Piloted;
use pulsar_world_registry::pulsar_scene_model::{
    ComponentOwner, SceneWorldExt as _, Transform, TransformValue,
};
use pulsar_world_registry::{ComponentRuntimeState, SystemContext};

use crate::apart::Places;
use crate::behavior::{behaviors, Output, Part, PhysEvent, Riding, Touched, WriteCtx};
use crate::components::{CharacterControllerComponent, PhysicsGridComponent, RigidBodyComponent};
use crate::floating::Floating;
use crate::ground::{Arrivals, Coming, GroundFrame, Ride, Sources};
use crate::groups::Layers;
use crate::handle::Handle;
use crate::hierarchy::{goes_with_ground, has_body, walks, Followers};
use crate::math::{euler_degrees_from_quat, At, StableMap};
use crate::ongoing::Ongoing;
use crate::physics_events::{self, EventIds};
use crate::pushes::Pushed;
use crate::queries::Snapshot;
use crate::settings::SimConfig;
use crate::sim::Sim;
use crate::solids::{ColliderSolids, SolidsHere};

/// How long the simulation waits, at most, for the assets a mesh collider is
/// made from.
const MAX_GEOMETRY_WAIT_SECONDS: f32 = 30.0;

/// Events kept for a frame the game thread has not collected yet.
const MAX_PENDING_EVENTS: usize = 10_000;

/// A simulation that panics so often within [`PANICS_WITHIN`] is not started
/// again before the next play: the level itself breaks it, and reading all of
/// it anew every frame would only hold up the game.
const MAX_PANICS: usize = 3;
const PANICS_WITHIN: Duration = Duration::from_secs(10);

/// The engine's `editor_task_queue::SURVIVED_PANIC`: the editor saves a report
/// of what is logged under it and tells the person.
const SURVIVED_PANIC: &str = "survived_panic";

/// Who the contacts this simulation reports come from.
const PRODUCER: &str = pulsar_plugins::origin!();

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// What other plugins have in the scene that bodies meet.
struct Around {
    solids: Sources,
    /// Where something solid is still to come.
    coming: Arrivals,
    /// The bodies that are no objects.
    loose: Vec<PlacedLoose>,
    gravity: Gravity,
    waters: Liquids,
    /// Where one place leads to another.
    passages: Vec<pulsar_solids::Passage>,
    /// Snow, mud and sand that feet sink in.
    soft: SoftGrounds,
}

#[derive(Default)]
struct Inbox {
    parts: Vec<(usize, Part)>,
    /// `parts` hold everything there is in the level.
    whole: bool,
    /// Who was put somewhere, and where on moving ground.
    placed: HashMap<Entity, Option<Ride>>,
    /// Where moving grounds were before a new simulation's first tick.
    were: HashMap<Entity, Placement>,
    /// Impulses and forces asked for, in order.
    pushes: Vec<Pushed>,
    /// The project's settings, when they changed: how it steps and the
    /// layer table's path.
    config: Option<(SimConfig, String)>,
    /// What is around the bodies, as of the last submission.
    around: Option<Around>,
    /// Who else pushes bodies, as of the last submission.
    drivers: Option<Vec<Arc<dyn BodyDriver>>>,
    dt: f32,
    shutdown: bool,
}

#[derive(Default)]
struct Outbox {
    /// Batches in run order, with the run each came from.
    batches: Vec<(u64, &'static str, Part)>,
    /// The colliders after the last run, when it changed any.
    snapshot: Option<Arc<Snapshot>>,
    events: Vec<PhysEvent>,
    /// Never trimmed: each start is counted against its end.
    contacts: Vec<ContactChange>,
    crossings: Vec<pulsar_solids::Crossing>,
}

#[derive(Default)]
struct Shared {
    inbox: Mutex<Inbox>,
    wake: Condvar,
    outbox: Mutex<Outbox>,
    /// What others ask and push the scene through.
    handle: Arc<Handle>,
    /// (bodies, colliders, joints) after the last run.
    counts: Mutex<(usize, usize, usize)>,
    /// The solid colliders, for other plugins.
    solids: Arc<ColliderSolids>,
    /// What "Show Physics Debug" draws of the simulation.
    debug: Arc<DebugLines>,
    /// The simulation panicked, and the new one has nothing in it. Set once
    /// all that the last one did is in the outbox.
    lost: AtomicBool,
    submitted: AtomicU64,
    processed: Mutex<u64>,
    settled: Condvar,
}

impl Shared {
    /// Queue this frame's messages; returns the submission's sequence number.
    fn submit(
        &self,
        parts: Vec<(usize, Part)>,
        whole: bool,
        placed: HashMap<Entity, Option<Ride>>,
        were: HashMap<Entity, Placement>,
        around: Around,
        drivers: Vec<Arc<dyn BodyDriver>>,
        dt: f32,
    ) -> u64 {
        let pushes = self.handle.take_pushes(dt);
        let seq = {
            let mut inbox = lock(&self.inbox);
            inbox.parts.extend(parts);
            inbox.whole |= whole;
            inbox.placed.extend(placed);
            inbox.were.extend(were);
            inbox.pushes.extend(pushes);
            inbox.around = Some(around);
            inbox.drivers = Some(drivers);
            inbox.dt += dt;
            self.submitted.fetch_add(1, Ordering::AcqRel) + 1
        };
        self.wake.notify_one();
        seq
    }
}

/// The game thread's view of SceneDB's journals for one session.
#[derive(Default)]
struct Streams {
    opened: bool,
    /// One cursor per behavior, in `behaviors()` order.
    components: Vec<ChangeCursor>,
    links: Option<ChangeCursor>,
    /// Who was given another parent.
    parents: Option<ChangeCursor>,
    transforms: Option<ChangeCursor>,
    /// The `Transform` physics last wrote per object.
    self_writes: HashMap<Entity, TransformValue>,
    /// Writes from runs before this submission are stale for the object.
    fences: HashMap<Entity, u64>,
    /// What is on ground that moves.
    rides: StableMap<Entity, Riding>,
    /// What is under another object and goes its own way.
    apart: Places,
    /// Who was given another parent since the last frame.
    reparented: Vec<Entity>,
    /// Objects whose `Transform` changed while results were applied, and not by
    /// them (a script that hears an event): the next frame's news.
    unread: Vec<Entity>,
    scratch: Vec<ComponentChange>,
    /// Component writes the write-back made this frame, by behavior and
    /// instance (`WriteCtx::wrote_component`); consumed by the next
    /// `read_parts`, which skips an instance whose journal entries are all these.
    self_component_writes: Vec<(&'static str, Entity)>,
}

/// Where the ground of these objects was in the last frame, whether anything was
/// simulated in it or not: who was put there since may be the first body. A
/// resource of the session's scope.
#[derive(Default)]
struct GroundsBefore {
    at: HashMap<Entity, Placement>,
    /// Those that have moved.
    moving: HashSet<Entity>,
}

impl GroundsBefore {
    /// Where those that move were.
    fn moving(&self) -> HashMap<Entity, Placement> {
        let moving = self.at.iter().filter(|(at, _)| self.moving.contains(*at));
        moving.map(|(&object, &at)| (object, at)).collect()
    }
}

/// A session's simulation: its thread, mailboxes, the component instances
/// that began play and the game thread's view of the journals. A resource of
/// the session's scope; its `Drop` joins the thread.
pub(crate) struct PhysicsSession {
    shared: Arc<Shared>,
    /// The simulation thread, a persistent task in the engine's thread
    /// registry (the Tasks window's Threads and Services views).
    thread: Option<ServiceHandle<()>>,
    /// The component instances that began play and have not ended. The
    /// thread lives while this is not empty.
    members: HashSet<Entity>,
    streams: Streams,
    coming: Coming,
    /// The hub the physics events are registered on, and their ids there.
    events: Option<(EventHub, EventIds)>,
    /// Reports a change of the project's physics settings.
    settings: Watch,
    /// How long the first read has waited for a mesh collider's geometry.
    geometry_wait: f32,
}

impl PhysicsSession {
    fn spawn() -> Self {
        let shared = Arc::new(Shared::default());
        let worker = Arc::clone(&shared);
        let config = settings();
        let thread = editor_task_queue::spawn_service(
            ServiceDescription::new(
                "Physics simulation",
                "physics",
                "Pulsar-Physics",
                ThreadRole::Service,
            )
            .owner("physics_plugin")
            // Idle between frames with nothing to do; a busy step beats
            // at least this often.
            .heartbeat(Duration::from_secs(5)),
            move |ctx| simulation_thread(worker, ctx, config),
        )
        .map_err(|error| tracing::error!("could not start the physics thread: {error}"))
        .ok();
        Self {
            shared,
            thread,
            members: HashSet::new(),
            streams: Streams::default(),
            coming: Coming::default(),
            events: None,
            geometry_wait: 0.0,
            settings: Watch::new(
                engine_state::settings::global_config(),
                crate::settings::OWNER,
            ),
        }
    }
}

/// The project's physics settings now.
fn settings() -> (SimConfig, String) {
    let config = engine_state::settings::global_config();
    (
        SimConfig::from_config(config),
        crate::settings::collision_layers(config),
    )
}

/// Read the layer table at `path` for the simulation and for queries.
fn read_layers(sim: &mut Sim, handle: &Handle, path: &str) {
    sim.layers = Layers::default();
    if !path.is_empty() {
        match Layers::load(path) {
            Ok(layers) => sim.layers = layers,
            Err(error) => sim.problems.table(path, &error),
        }
    }
    handle.set_layers(sim.layers.clone());
}

/// A simulation as the project sets it up.
fn new_sim(handle: &Handle, config: &(SimConfig, String)) -> Sim {
    let mut sim = Sim::default();
    sim.configure(config.0);
    // The last one's problems go with it.
    sim.problems.clear();
    read_layers(&mut sim, handle, &config.1);
    sim
}

impl Drop for PhysicsSession {
    fn drop(&mut self) {
        // What was overlapping no longer is, to whoever outlives the session.
        if let Some((hub, _)) = &self.events {
            hub.end_contacts(PRODUCER);
        }
        lock(&self.shared.inbox).shutdown = true;
        self.shared.wake.notify_all();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn simulation_thread(shared: Arc<Shared>, ctx: &TaskContext, mut config: (SimConfig, String)) {
    profiling::set_thread_name("Pulsar-Physics");
    let mut files = crate::project_files::changes();
    let mut sim = new_sim(&shared.handle, &config);
    let mut cadence = crate::cadence::Cadence::new(Instant::now());
    let mut ongoing = Ongoing::default();
    let mut panics: Vec<Instant> = Vec::new();
    // The simulation is a new one after a panic: what changes in the level
    // means nothing to it before it has all of it.
    let mut empty = false;
    // One phase for the task's life: a step runs ~100 times a second and a
    // phase change is a task-log line, a lock and a UI wake-up each. Whether
    // the thread waits or works is `set_idle`.
    ctx.set_phase("Simulating");
    loop {
        ctx.set_idle(true);
        let (parts, whole, placed, were, pushes, around, drivers, changed, dt, handled) = {
            let mut inbox = lock(&shared.inbox);
            while inbox.parts.is_empty()
                && inbox.pushes.is_empty()
                && inbox.dt == 0.0
                && !inbox.shutdown
            {
                // A frame of a paused game asks for nothing, so it is done. All
                // before it is too: this thread took that and is through with it.
                let submitted = shared.submitted.load(Ordering::Acquire);
                if std::mem::replace(&mut *lock(&shared.processed), submitted) != submitted {
                    shared.settled.notify_all();
                }
                inbox = shared
                    .wake
                    .wait(inbox)
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
            }
            if inbox.shutdown {
                return;
            }
            // Submissions are counted under the inbox lock, so this covers
            // exactly what is taken here.
            let handled = shared.submitted.load(Ordering::Acquire);
            (
                std::mem::take(&mut inbox.parts),
                std::mem::take(&mut inbox.whole),
                std::mem::take(&mut inbox.placed),
                std::mem::take(&mut inbox.were),
                std::mem::take(&mut inbox.pushes),
                inbox.around.take(),
                inbox.drivers.take(),
                inbox.config.take(),
                std::mem::take(&mut inbox.dt),
                handled,
            )
        };

        ctx.set_idle(false);
        let files_now = crate::project_files::changes();
        let table_changed = changed.as_ref().is_some_and(|c| c.1 != config.1);
        if let Some(changed) = changed {
            config = changed;
            sim.configure(config.0);
        }
        let edited = files_now != files || table_changed;
        if edited {
            files = files_now;
            sim.problems.clear();
            sim.surfaces.forget();
            read_layers(&mut sim, &shared.handle, &config.1);
            sim.refresh = true;
        }
        empty &= !whole;
        if empty || panics.len() == MAX_PANICS {
            *lock(&shared.processed) = handled;
            shared.settled.notify_all();
            continue;
        }
        sim.placed = placed;
        sim.pushes = pushes;
        let started = Instant::now();
        let told = !parts.is_empty() || edited;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            profiling::profile_scope!("Physics::Frame");
            if let Some(around) = around {
                sim.ground.show(around.solids, around.coming);
                sim.ground.came_from(&were);
                sim.loose.show(around.loose);
                sim.pull(around.gravity);
                Floating::show(&mut sim, around.waters);
                sim.soft = around.soft;
                sim.passages = around.passages;
            }
            if let Some(drivers) = drivers {
                sim.drivers = drivers;
            }
            let (output, snapshot) = (sim.run(parts, dt), sim.snapshot());
            profiling::profile_scope!("Physics::Publish");
            ongoing.note(&output.events);
            publish(&shared, output, snapshot, handled);
            sim.problems.publish();
            shared.debug.set(if config.0.debug_draw {
                sim.debug_segments()
            } else {
                Vec::new()
            });
            *lock(&shared.counts) = sim.counts();
            if told {
                shared.solids.note(&sim);
            }
            shared.solids.note_movers(&sim);
        }));
        if let Err(payload) = result {
            panics.retain(|at| at.elapsed() < PANICS_WITHIN);
            panics.push(Instant::now());
            report_panic(&*payload, panics.len() == MAX_PANICS);
            // Its state may be anything: nothing of it is used again.
            let broken = std::mem::replace(&mut sim, new_sim(&shared.handle, &config));
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(broken)));
            empty = true;
            lock(&shared.outbox).events.extend(ongoing.end());
            shared.lost.store(true, Ordering::Release);
        }
        if let Some(report) = cadence.record(started, started.elapsed()) {
            tracing::info!(
                target: "physics_plugin::cadence",
                runs_per_second = report.runs,
                longest_gap_ms = report.longest_gap.as_secs_f32() * 1000.0,
                longest_run_ms = report.longest_run.as_secs_f32() * 1000.0,
                "physics cadence"
            );
        }
        ctx.tick(started.elapsed());
        *lock(&shared.processed) = handled;
        shared.settled.notify_all();
    }
}

/// Log a panic of the simulation where the editor hears of it. The panic's own
/// place and message are in the log before it.
fn report_panic(payload: &(dyn std::any::Any + Send), stopped: bool) {
    let message = payload
        .downcast_ref::<&str>()
        .copied()
        .or_else(|| payload.downcast_ref::<String>().map(String::as_str))
        .and_then(|message| message.lines().next())
        .unwrap_or("no message");
    if stopped {
        tracing::error!(
            target: SURVIVED_PANIC,
            "Physics panicked {MAX_PANICS} times in a few seconds and stands still until the next \
             play: {message}"
        );
    } else {
        tracing::error!(
            target: SURVIVED_PANIC,
            "Physics panicked and started again from the level: {message}"
        );
    }
}

fn publish(shared: &Shared, output: Output, snapshot: Option<Arc<Snapshot>>, seq: u64) {
    let mut outbox = lock(&shared.outbox);
    if snapshot.is_some() {
        outbox.snapshot = snapshot;
    }
    outbox.batches.extend(
        output
            .batches
            .into_iter()
            .map(|(name, batch)| (seq, name, batch)),
    );
    outbox.events.extend(output.events);
    outbox.contacts.extend(output.contacts);
    outbox.crossings.extend(output.crossings);
    let excess = outbox.crossings.len().saturating_sub(MAX_PENDING_EVENTS);
    outbox.crossings.drain(..excess);
    let excess = outbox.events.len().saturating_sub(MAX_PENDING_EVENTS);
    outbox.events.drain(..excess);
}

// ---------------------------------------------------------------------------
// The session's simulation: registered by the components' lifecycle
// ---------------------------------------------------------------------------

/// Whether the level simulates physics (World Settings' `physics_enabled`,
/// on by default).
fn physics_enabled(scope: &SessionScope) -> bool {
    scope
        .setting("physics_enabled")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true)
}

/// A physics component began play: register it, starting the session's
/// simulation if it is the first. Registers nothing when the level turned
/// physics off.
pub(crate) fn begin(cx: &mut ActorCx<'_>, instance: Entity) {
    profiling::profile_scope!("Physics::Begin");
    let scope = cx.session();
    if !physics_enabled(scope) {
        return;
    }
    session_of(scope).members.insert(instance);
}

/// The session's simulation, started if there is none; it takes over the components a level switch carried over.
fn session_of(scope: &mut SessionScope) -> &mut PhysicsSession {
    let carried = if scope.resource::<PhysicsSession>().is_none() {
        scope.remove_resource::<CarriedMembers>()
    } else {
        None
    };
    let session = scope.get_or_insert_with(PhysicsSession::spawn);
    if let Some(CarriedMembers(members)) = carried {
        session.members.extend(members);
    }
    session
}

/// Components that outlived a level (the game instance's): they join the next
/// level's simulation.
struct CarriedMembers(HashSet<Entity>);

/// The game left a level for another one: the simulation, read of that
/// level's objects, ends (its thread is joined). The
/// next level's starts afresh, so it waits for its own mesh collider geometry
/// again; components that persist join it.
pub(crate) fn level_ended(world: &mut World, scope: &mut SessionScope) {
    let shown = world
        .query::<&PhysicsHere>()
        .next()
        .map(|(entity, _)| entity);
    if let Some(entity) = shown {
        world.remove::<PhysicsHere>(entity);
    }
    let Some(mut session) = scope.remove_resource::<PhysicsSession>() else {
        return;
    };
    let members = std::mem::take(&mut session.members);
    drop(session);
    if !members.is_empty() {
        scope.insert_resource(CarriedMembers(members));
    }
}

/// A physics component ended play: forget it. The last one stops the
/// simulation thread (joined here); the next `begin` starts a new one.
pub(crate) fn end(world: &mut World, cx: &mut ActorCx<'_>) {
    profiling::profile_scope!("Physics::End");
    let Some(instance) = cx.instance else {
        return;
    };
    if world.is_alive(instance) {
        world.remove::<SolidsHere>(instance);
        world.remove::<PhysicsHere>(instance);
    }
    let scope = cx.session();
    if let Some(carried) = scope.resource_mut::<CarriedMembers>() {
        carried.0.remove(&instance);
    }
    let Some(session) = scope.resource_mut::<PhysicsSession>() else {
        return;
    };
    session.members.remove(&instance);
    if session.members.is_empty() {
        scope.remove_resource::<PhysicsSession>();
    }
}

// ---------------------------------------------------------------------------
// The system
// ---------------------------------------------------------------------------

/// One frame of the driver over the whole `World`: the `pulsar.physics.step`
/// system of the rigid body class (`crate::registrations`). A no-op while the
/// session has no simulation (nothing began play, or the level disabled
/// physics).
pub(crate) fn run(ctx: &mut SystemContext<'_>) {
    profiling::profile_scope!("Physics::Tick");
    let world: &mut World = &mut *ctx.world;
    let events: &EventHub = ctx.events;
    let delta_seconds = ctx.delta_seconds;
    let scope = ctx.runtime.scope_mut();
    let gravity = Gravity::of(world, scope);
    // Carried over a level switch with no new physics component to start the
    // simulation for them.
    if scope.resource::<CarriedMembers>().is_some() && physics_enabled(scope) {
        session_of(scope);
    }
    // What falls needs no physics component in the level.
    if scope.resource::<PhysicsSession>().is_none() && physics_enabled(scope) && falls(world) {
        session_of(scope);
    }
    let before = scope.remove_resource::<GroundsBefore>();
    let Some(session) = scope.resource_mut::<PhysicsSession>() else {
        let now = frames_of(&pulsar_solids::sources(world));
        keep_grounds(scope, OnTheWay::new(before, now));
        return;
    };
    show(world, session);
    show_debug(world, session);
    if holds_for_geometry(world, session, delta_seconds) {
        // Nothing moves yet, and what pushes meanwhile must not add up.
        session.shared.handle.take_pushes(0.0);
        // And nothing goes along before it is over.
        if let Some(before) = before {
            scope.insert_resource(before);
        }
        return;
    }
    if !session
        .events
        .as_ref()
        .is_some_and(|(hub, _)| hub.ptr_eq(events))
    {
        session.events = Some((events.clone(), physics_events::register_all(events)));
    }

    show_solids(world, session);
    // In this order: what broke off the ground is told of once that is.
    let solids = pulsar_solids::sources(world);
    let mut coming = session.coming.of(&solids);
    let grounds = coming.grounds(&solids).into_iter();
    let is_in_frame = |ground| {
        let mut around = std::iter::successors(Some(ground), |&at| world.parent_of(at));
        around.any(|at| world.get::<RigidFrame>(at).is_some())
    };
    let frame = |ground| GroundFrame {
        id: crate::grids::frame_id(world.stable_id_of(ground).unwrap_or_default()),
        is_rigid: is_in_frame(ground),
    };
    coming.frames = grounds.map(|ground| (ground, frame(ground))).collect();
    let around = Around {
        coming,
        solids,
        loose: pulsar_solids::loose::sources(world),
        gravity,
        waters: Liquids::with_waves(world),
        soft: SoftGrounds::of(world),
        passages: pulsar_solids::passages(world),
    };

    let PhysicsSession {
        shared,
        streams,
        events: hub,
        settings,
        ..
    } = session;
    let ids = hub.as_ref().map(|(_, ids)| ids);
    // Read before the outbox, which has all of the lost one's by then.
    let lost = shared.lost.swap(false, Ordering::AcqRel);
    let is_first = !streams.opened;
    let (moved, mut rescan_all) = {
        profiling::profile_scope!("Physics::Moves");
        read_moves(world, streams)
    };
    rescan_all |= lost;
    {
        profiling::profile_scope!("Physics::Apply");
        let mut finished = std::mem::take(&mut *lock(&shared.outbox));
        if let Some(snapshot) = finished.snapshot.take() {
            shared.handle.show(snapshot);
        }
        // Before the events are heard, so who hears them finds it so.
        shared.handle.note(&finished.events);
        if let Some(ids) = ids {
            apply(world, events, ids, finished, streams, &moved);
        }
        if lost {
            // The new one finds what still overlaps, and says so again.
            events.end_contacts(PRODUCER);
        }
        go_along(world, streams, &around.solids, &moved);
    }
    let carried = {
        profiling::profile_scope!("Physics::Carry");
        carry(world, streams, &moved, &mut rescan_all)
    };
    let parts = {
        profiling::profile_scope!("Physics::Read");
        read_parts(world, streams, &moved, &carried, rescan_all)
    };
    if settings.take() {
        lock(&shared.inbox).config = Some(self::settings());
    }
    // A new simulation has not seen the ground move: without where it was, it
    // would stand in its first run, and what goes with it would go on alone.
    let were = before
        .as_ref()
        .filter(|_| is_first && delta_seconds > 0.0)
        .map_or_else(HashMap::new, GroundsBefore::moving);
    // Once it is read where they were put.
    let grounds = OnTheWay::new(before, frames_of(&around.solids));
    let placed = if is_first {
        let all = bodies(world);
        go_along_at_once(world, streams, &grounds, &around.gravity, &all)
    } else {
        go_along_at_once(world, streams, &grounds, &around.gravity, &moved)
    };
    let drivers = physics_api::drive::drivers(world);
    let seq = shared.submit(
        parts,
        rescan_all,
        placed,
        were,
        around,
        drivers,
        delta_seconds,
    );
    for owner in &moved {
        streams.fences.insert(*owner, seq);
    }
    keep_grounds(scope, grounds);
}

fn keep_grounds(scope: &mut SessionScope, grounds: OnTheWay) {
    let OnTheWay { now, moving, .. } = grounds;
    if !now.is_empty() {
        scope.insert_resource(GroundsBefore { at: now, moving });
    }
}

/// Every object with a body that may go with its ground.
fn bodies(world: &World) -> HashSet<Entity> {
    let bodies = world.query::<(&RigidBodyComponent, &ComponentOwner)>();
    let walkers = world.query::<(&CharacterControllerComponent, &ComponentOwner)>();
    let bodies = bodies.map(|(_, (_, link))| link.entity());
    bodies
        .chain(walkers.map(|(_, (_, link))| link.entity()))
        .collect()
}

/// Whether something of another plugin falls by itself.
fn falls(world: &World) -> bool {
    let _ = pulsar_solids::sources(world);
    let mut falling = Vec::new();
    for placed in pulsar_solids::loose::sources(world) {
        placed.source.falling(&mut falling);
    }
    !falling.is_empty()
}

/// Keeps the session's fixed colliders on one of its components, where other
/// plugins look for them. Nothing to do on most frames.
fn show_solids(world: &mut World, session: &PhysicsSession) {
    let solids = &session.shared.solids;
    let shown = world
        .query::<&SolidsHere>()
        .next()
        .map(|(entity, here)| (entity, Arc::ptr_eq(&here.0, solids)));
    match shown {
        Some((_, true)) => return,
        // The last level's, on a component that outlived it.
        Some((entity, false)) => drop(world.remove::<SolidsHere>(entity)),
        None => {}
    }
    // The same member in every run: where it is put moves that entity in the
    // world's storage.
    if let Some(member) = session
        .members
        .iter()
        .copied()
        .filter(|&member| world.is_alive(member))
        .min_by_key(|member| member.bits())
    {
        world.insert(member, SolidsHere(solids.clone()));
    }
}

/// Keep the simulation on one of its components, where others find it
/// ([`physics_api::world::of`]). Nothing to do on most frames.
fn show(world: &mut World, session: &PhysicsSession) {
    let handle: Arc<dyn physics_api::world::Physics> = session.shared.handle.clone();
    let shown = world
        .query::<&PhysicsHere>()
        .next()
        .map(|(entity, here)| (entity, Arc::ptr_eq(&here.0, &handle)));
    match shown {
        Some((_, true)) => return,
        // The last level's, on a component that outlived it.
        Some((entity, false)) => drop(world.remove::<PhysicsHere>(entity)),
        None => {}
    }
    let alive = session.members.iter().copied();
    let member = alive
        .filter(|&m| world.is_alive(m))
        .min_by_key(|m| m.bits());
    if let Some(member) = member {
        world.insert(member, PhysicsHere(handle));
    }
}

/// Keep where the simulation says what to draw on one of its components, where
/// the physics debug lines find it (`crate::outline`).
fn show_debug(world: &mut World, session: &PhysicsSession) {
    let debug = &session.shared.debug;
    let shown = world
        .query::<&DebugHere>()
        .next()
        .map(|(entity, here)| (entity, Arc::ptr_eq(&here.0, debug)));
    match shown {
        Some((_, true)) => return,
        Some((entity, false)) => drop(world.remove::<DebugHere>(entity)),
        None => {}
    }
    let alive = session.members.iter().copied();
    let member = alive
        .filter(|&m| world.is_alive(m))
        .min_by_key(|m| m.bits());
    if let Some(member) = member {
        world.insert(member, DebugHere(Arc::clone(debug)));
    }
}

/// Whether the simulation must not start yet: a mesh collider is made from the
/// geometry its object shows, which a level may still be loading when play
/// begins. Starting then would build a floor with holes and drop everything
/// through them, so nothing is simulated until the assets are in.
fn holds_for_geometry(world: &World, session: &mut PhysicsSession, seconds: f32) -> bool {
    // Only before the first read: it is the one that gathers a level's colliders.
    if session.streams.opened
        || !world.asset_work_pending()
        || !crate::components::any_collider_uses_own_geometry(world)
    {
        return false;
    }
    session.geometry_wait += seconds;
    if session.geometry_wait < MAX_GEOMETRY_WAIT_SECONDS {
        return true;
    }
    tracing::warn!(
        "physics starts after {MAX_GEOMETRY_WAIT_SECONDS} s with assets still loading: a mesh \
         collider may be missing geometry"
    );
    false
}

// ---------------------------------------------------------------------------
// SceneDB <-> messages
// ---------------------------------------------------------------------------

/// What moved in this frame, by whoever, now that the results are applied, for
/// what is under it. Puts the bodies that go their own way under something back
/// to where they are.
fn carry(
    world: &mut World,
    streams: &mut Streams,
    moved: &HashSet<Entity>,
    rescan_all: &mut bool,
) -> Vec<Entity> {
    for &owner in moved {
        streams.apart.remove(owner);
    }
    let followers = world.extension::<Mutex<Followers>>();
    if streams.apart.is_empty() && lock(&followers).is_empty() {
        return Vec::new();
    }
    let mut carried: Vec<Entity> = moved.iter().copied().collect();
    carried.sort_unstable_by_key(|object| object.bits());
    carried.extend(&streams.reparented);
    if let Some(cursor) = streams.transforms.as_mut() {
        streams.scratch.clear();
        match world.read_changes(cursor, &mut streams.scratch) {
            ChangeRead::Overflowed => *rescan_all = true,
            ChangeRead::Complete => {
                for change in &streams.scratch {
                    let object = change.entity;
                    let now = world.get::<Transform>(object).map(|t| t.load());
                    if streams.self_writes.get(&object) != now.as_ref() {
                        streams.unread.push(object);
                    }
                    carried.push(object);
                }
            }
        }
    }
    let written = &mut streams.self_writes;
    carried.extend(streams.apart.show(world, &carried, written));
    carried
}

/// Open the journals on first use and return the objects someone other than
/// physics moved this frame, and whether everything must be re-read.
fn read_moves(world: &World, streams: &mut Streams) -> (HashSet<Entity>, bool) {
    let mut rescan_all = false;
    if !streams.opened {
        streams.opened = true;
        rescan_all = true;
        streams.components = behaviors()
            .iter()
            .map(|b| world.open_change_cursor_id((b.component)()))
            .collect();
        streams.links = Some(world.open_change_cursor::<ComponentOwner>());
        streams.parents = Some(world.open_change_cursor::<Parent>());
        streams.transforms = Some(world.open_change_cursor_coalesced::<Transform>());
    }
    let mut moved = HashSet::new();
    // What goes with its parent has another one, and a grid holds what is under
    // it.
    streams.reparented.clear();
    if let Some(cursor) = streams.parents.as_mut() {
        streams.scratch.clear();
        match world.read_changes(cursor, &mut streams.scratch) {
            ChangeRead::Overflowed => rescan_all = true,
            ChangeRead::Complete => {
                let objects = streams.scratch.iter().map(|change| change.entity);
                streams.reparented.extend(objects);
            }
        }
    }
    // The `Transform` of a body or a character says another place under another
    // parent.
    let bodies = streams.reparented.iter().copied();
    moved.extend(bodies.filter(|&object| has_body(world, object)));
    let Some(cursor) = streams.transforms.as_mut() else {
        return (moved, rescan_all);
    };
    streams.scratch.clear();
    match world.read_changes(cursor, &mut streams.scratch) {
        ChangeRead::Overflowed => rescan_all = true,
        ChangeRead::Complete => {
            let changed = streams.scratch.iter();
            let changed = changed.filter(|change| change.kind != ComponentChangeKind::Removed);
            let unread = std::mem::take(&mut streams.unread);
            for entity in unread
                .into_iter()
                .chain(changed.map(|change| change.entity))
            {
                let now = world.get::<Transform>(entity).map(|t| t.load());
                if now.is_some() && streams.self_writes.get(&entity) != now.as_ref() {
                    // A character's facing is gameplay's: turning it (the view, or the body
                    // toward its walk, every frame) is not a move. Counting it as one fenced
                    // the object, dropped the simulation's results for it as stale and sent
                    // the capsule back to the position SceneDB still held, so walking or
                    // falling stalled while the view turned.
                    if let (Some(now), Some(before)) =
                        (now, streams.self_writes.get(&entity).copied())
                    {
                        if turned_character(world, entity, &before, &now) {
                            streams.self_writes.insert(entity, now);
                            streams.apart.turned(world, entity);
                            continue;
                        }
                    }
                    moved.insert(entity);
                }
            }
        }
    }
    (moved, rescan_all)
}

/// Whether `now` differs from `before` only in rotation and `entity` is a character
/// controller's capsule, which the simulation never rotates.
fn turned_character(
    world: &World,
    entity: Entity,
    before: &TransformValue,
    now: &TransformValue,
) -> bool {
    before.position == now.position && before.scale == now.scale && walks(world, entity)
}

fn apply(
    world: &mut World,
    events: &EventHub,
    ids: &EventIds,
    finished: Outbox,
    streams: &mut Streams,
    moved: &HashSet<Entity>,
) {
    let mut applied_through = 0;
    for (seq, name, batch) in finished.batches {
        applied_through = applied_through.max(seq);
        let Some(write_back) = behaviors()
            .iter()
            .find(|b| b.name == name)
            .and_then(|b| b.write_back)
        else {
            continue;
        };
        // Moved by someone else since the run this batch comes from began.
        let fences = &streams.fences;
        let stale = |owner: Entity| {
            moved.contains(&owner) || fences.get(&owner).is_some_and(|&fence| seq < fence)
        };
        let mut ctx = WriteCtx {
            stale: &stale,
            written: &mut streams.self_writes,
            rides: &mut streams.rides,
            apart: &mut streams.apart,
            component_writes: &mut streams.self_component_writes,
        };
        write_back(world, batch, &mut ctx);
    }
    // Batches arrive in run order: a fence the applied runs have reached
    // can no longer make anything stale.
    streams.fences.retain(|_, fence| *fence > applied_through);
    if streams.self_writes.len() > 100_000 {
        streams.self_writes.retain(|e, _| world.is_alive(*e));
    }
    for event in &finished.events {
        physics_events::publish(events, ids, event);
    }
    events.report_contacts(PRODUCER, &finished.contacts);
    for crossing in &finished.crossings {
        pulsar_solids::crossed(world, events, crossing);
    }
}

/// Where the ground of each object is.
fn frames_of(solids: &Sources) -> HashMap<Entity, Placement> {
    let of = |placed: &PlacedSource| Some((placed.of?.object, placed.source.frame()?));
    solids.iter().filter_map(|(_, placed)| of(placed)).collect()
}

/// Where the ground of objects was in the last frame, and is in this one.
struct OnTheWay {
    before: HashMap<Entity, Placement>,
    now: HashMap<Entity, Placement>,
    /// Those that have moved, in this frame or an earlier one: the simulation may
    /// have them behind still.
    moving: HashSet<Entity>,
}

impl OnTheWay {
    fn new(before: Option<GroundsBefore>, now: HashMap<Entity, Placement>) -> Self {
        let GroundsBefore { at, mut moving } = before.unwrap_or_default();
        moving.retain(|ground| now.contains_key(ground));
        let moves = now.iter().filter(|(ground, now)| {
            let before = at.get(*ground);
            before.is_some_and(|before| before != *now)
        });
        moving.extend(moves.map(|(ground, _)| *ground));
        Self {
            before: at,
            now,
            moving,
        }
    }

    fn of(&self, object: Entity) -> Option<(&Placement, &Placement)> {
        Some((self.before.get(&object)?, self.now.get(&object)?))
    }
}

/// What was `moved` since the last frame was put somewhere on the ground as it
/// was then. Where that pulls it, it goes along from now on, not only once the
/// simulation has it: ground may go far in a frame. Returns where on the ground
/// each was put, also where the ground is as it was, as in a second frame of one
/// tick: the simulation may have it further back. What another machine moves is
/// put on it as it is now.
fn go_along_at_once(
    world: &mut World,
    streams: &mut Streams,
    grounds: &OnTheWay,
    gravity: &Gravity,
    moved: &HashSet<Entity>,
) -> HashMap<Entity, Option<Ride>> {
    let mut pull = gravity.clone();
    for well in &mut pull.wells {
        if let Some((before, now)) = grounds.of(well.object) {
            well.centre = before.to_world(now.to_local(well.centre));
        }
    }
    let mut placed = HashMap::new();
    for &owner in moved {
        if !goes_with_ground(world, owner) {
            continue;
        }
        placed.insert(owner, None);
        if world.parent_of(owner).is_some() {
            continue;
        }
        let Some(at) = world.get::<Transform>(owner).map(|t| t.load()) else {
            continue;
        };
        let is_along = is_put_along(world, owner);
        let pull = if is_along { gravity } else { &pull };
        let Some(well) = pull.puller(at.position.into()) else {
            continue;
        };
        let Some((before, now)) = grounds.of(well.object) else {
            continue;
        };
        if !grounds.moving.contains(&well.object) {
            continue;
        }
        let ground = if is_along { now } else { before };
        let ride = Ride {
            ground: well.object,
            at: ground.sees(&At::of(&at).into()),
        };
        placed.insert(owner, Some(ride));
        let turns = !walks(world, owner);
        let riding = Riding { ride, turns };
        if before != now {
            put_along(world, &mut streams.self_writes, owner, &riding, now);
        }
        streams.rides.insert(owner, riding);
    }
    placed
}

/// Whether the network puts `object` where its ground is, before physics runs: on
/// a player's machine, until they walk by themselves.
fn is_put_along(world: &World, object: Entity) -> bool {
    let mirrored = world.get::<Mirrored>(object);
    let piloted = world.get::<Piloted>(object);
    mirrored.is_some_and(|mirrored| mirrored.goes_along)
        || piloted.is_some_and(|piloted| piloted.is_ahead() && !piloted.walks())
}

/// Writes where `owner` is on its ground, which is at `ground`. False if it is
/// nowhere.
fn put_along(
    world: &mut World,
    written: &mut HashMap<Entity, TransformValue>,
    owner: Entity,
    riding: &Riding,
    ground: &Placement,
) -> bool {
    let at = ground.then(&riding.ride.at);
    let Some(mut transform) = world.get_mut::<Transform>(owner) else {
        return false;
    };
    let mut value = transform.load();
    value.position = at.position.to_array();
    if riding.turns {
        value.rotation = euler_degrees_from_quat(at.rotation.as_quat().to_array());
    }
    if value != transform.load() {
        *transform.get_mut() = value;
        written.insert(owner, value);
    }
    true
}

/// Puts what is on moving ground where it is on it now: the simulation has
/// both a little behind the scene.
fn go_along(world: &mut World, streams: &mut Streams, solids: &Sources, moved: &HashSet<Entity>) {
    if streams.rides.is_empty() {
        return;
    }
    let mut frames = frames_of(solids);
    let ships: Vec<Entity> = world
        .query::<(&PhysicsGridComponent, &ComponentOwner)>()
        .filter(|(_, (grid, link))| grid.enabled && link.is_enabled())
        .map(|(_, (_, link))| link.entity())
        .collect();
    let (written, apart) = (&mut streams.self_writes, &mut streams.apart);
    // Ground first: a grid's object may ride it.
    let in_grid = |ground: &Entity| ships.contains(ground);
    ride_along(
        world,
        &mut streams.rides,
        apart,
        written,
        moved,
        &frames,
        |ground| !in_grid(ground),
    );
    // One in another goes along with that before what is in it does.
    let mut places: Vec<Option<TransformValue>> = Vec::new();
    for _ in 0..=crate::grids::DEEPEST {
        let place = |ship: &Entity| world_transform_of(world, *ship);
        let now: Vec<_> = ships.iter().map(place).collect();
        if now == places {
            break;
        }
        for (ship, at) in ships.iter().zip(&now) {
            if let Some(at) = at {
                frames.insert(*ship, At::of(at).into());
            }
        }
        places = now;
        ride_along(
            world,
            &mut streams.rides,
            apart,
            written,
            moved,
            &frames,
            in_grid,
        );
    }
}

/// Put what rides on one of the grounds `these` where that ground's frame has
/// it, and forget those that have no frame or were moved.
fn ride_along(
    world: &mut World,
    rides: &mut StableMap<Entity, Riding>,
    apart: &mut Places,
    written: &mut HashMap<Entity, TransformValue>,
    moved: &HashSet<Entity>,
    frames: &HashMap<Entity, Placement>,
    these: impl Fn(&Entity) -> bool,
) {
    rides.retain(|&owner, riding| {
        if !these(&riding.ride.ground) {
            return true;
        }
        let Some(ground) = frames.get(&riding.ride.ground) else {
            return false;
        };
        if moved.contains(&owner) {
            return false;
        }
        let at = ground.then(&riding.ride.at);
        let position = at.position.to_array();
        let turn = || euler_degrees_from_quat(at.rotation.as_quat().to_array());
        if apart.take_along(owner, position, riding.turns.then(turn)) {
            return true;
        }
        put_along(world, written, owner, riding, ground)
    });
}

fn read_parts(
    world: &mut World,
    streams: &mut Streams,
    moved: &HashSet<Entity>,
    carried: &[Entity],
    rescan_all: bool,
) -> Vec<(usize, Part)> {
    // Instances whose owner link changed, for every behavior.
    let mut links = Vec::new();
    let mut rescan = rescan_all;
    if let Some(cursor) = streams.links.as_mut() {
        streams.scratch.clear();
        match world.read_changes(cursor, &mut streams.scratch) {
            ChangeRead::Overflowed => rescan = true,
            ChangeRead::Complete => links.extend(streams.scratch.iter().map(|c| c.entity)),
        }
    }

    let mut parts = Vec::new();
    for (index, behavior) in behaviors().iter().enumerate() {
        let mut touched = Touched {
            rescan,
            changed: Vec::new(),
            removed: Vec::new(),
            relinked: &links,
            reparented: &streams.reparented,
            moved,
            carried,
        };
        streams.scratch.clear();
        match world.read_changes(&mut streams.components[index], &mut streams.scratch) {
            ChangeRead::Overflowed => touched.rescan = true,
            ChangeRead::Complete => {
                // The write-backs this frame made to this behavior's components, per
                // instance. Built only here (never on a rescan, which re-reads
                // everything anyway), so the write path pays one `Vec::push` each.
                let mut own: HashMap<Entity, u32> = HashMap::new();
                for (name, instance) in &streams.self_component_writes {
                    if *name == behavior.name {
                        *own.entry(*instance).or_insert(0) += 1;
                    }
                }
                // Entries per instance that are plain mutations, and instances with any
                // other entry (insert, remove): those are never physics' own write-back.
                let mut mutations: HashMap<Entity, u32> = HashMap::new();
                let mut other: HashSet<Entity> = HashSet::new();
                if !own.is_empty() {
                    for change in &streams.scratch {
                        if change.kind == ComponentChangeKind::Mutated {
                            *mutations.entry(change.entity).or_insert(0) += 1;
                        } else {
                            other.insert(change.entity);
                        }
                    }
                }
                for change in &streams.scratch {
                    match change.kind {
                        ComponentChangeKind::Removed => touched.removed.push(change.entity),
                        // Every entry of this instance is a write-back this frame made: the
                        // simulation already has these values, so do not read the row again.
                        ComponentChangeKind::Mutated
                            if own.get(&change.entity).is_some_and(|ours| {
                                mutations.get(&change.entity) == Some(ours)
                                    && !other.contains(&change.entity)
                            }) => {}
                        _ => touched.changed.push(change.entity),
                    }
                }
            }
        }
        if let Some(part) = (behavior.read)(world, &touched) {
            parts.push((index, part));
        }
        // What `read` noted in its own components is not news.
        streams.scratch.clear();
        let _ = world.read_changes(&mut streams.components[index], &mut streams.scratch);
    }
    streams.self_component_writes.clear();
    parts
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

/// Number of bodies and colliders simulated in `state`'s session after the
/// last completed run (for tests and diagnostics); `(0, 0)` while it has no
/// simulation.
pub fn simulated_counts(state: &ComponentRuntimeState) -> (usize, usize) {
    state
        .scope()
        .resource::<PhysicsSession>()
        .map_or((0, 0), |session| {
            let counts = *lock(&session.shared.counts);
            (counts.0, counts.1)
        })
}

/// Whether `state`'s session has a running simulation thread.
pub fn simulation_running(state: &ComponentRuntimeState) -> bool {
    state
        .scope()
        .resource::<PhysicsSession>()
        .is_some_and(|session| session.thread.is_some())
}

/// Block until the simulation thread of `state`'s session has handled
/// everything submitted so far. Headless tools and tests use it to make the
/// one-frame-late results deterministic; the game never calls it.
pub fn wait_idle(state: &ComponentRuntimeState) {
    let shared = state
        .scope()
        .resource::<PhysicsSession>()
        .map(|session| Arc::clone(&session.shared));
    if let Some(shared) = shared {
        let target = shared.submitted.load(Ordering::Acquire);
        let mut processed = lock(&shared.processed);
        let deadline = Instant::now() + Duration::from_secs(10);
        while *processed < target && Instant::now() < deadline {
            processed = shared
                .settled
                .wait_timeout(processed, Duration::from_millis(50))
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .0;
        }
    }
}

#[cfg(test)]
mod gameplay_tests;

#[cfg(test)]
mod writeback_bench;

#[cfg(test)]
mod shared_micro;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::{
        BodyType, CharacterControllerComponent, ColliderComponent, JointComponent, JointKind,
        PhysicsGridComponent, RigidBodyComponent,
    };
    use pulsar_events::gamma::{Channel, DynValue, SubscribeOptions};
    use pulsar_scenedb::Component;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
    use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, SpawnObject};
    use pulsar_world_registry::{tick_live_components, ComponentRuntimeState};
    use std::sync::atomic::AtomicUsize;

    /// A component instance entity attached to `owner`.
    fn attach<T: Component>(world: &mut World, owner: Entity, value: T) -> Entity {
        let instance = attachments::spawn_instance(world, owner, NewInstance::new("test")).unwrap();
        world.insert(instance, value);
        instance
    }

    fn object(world: &mut World, position: [f64; 3]) -> Entity {
        let e = world.spawn();
        world.insert(
            e,
            Transform::new(TransformValue {
                position,
                ..TransformValue::default()
            }),
        );
        e
    }

    /// Frames of 1/60 s, waiting for the simulation thread after each so
    /// results arrive deterministically.
    fn run(world: &mut World, state: &mut ComponentRuntimeState, hub: &EventHub, seconds: f32) {
        for _ in 0..(seconds * 60.0) as usize {
            tick_live_components(world, hub, 1.0 / 60.0, 1, state);
            wait_idle(state);
            hub.flush(pulsar_events::FlushPoint::AfterSystems);
        }
    }

    fn y(world: &World, e: Entity) -> f64 {
        world.get::<Transform>(e).unwrap().load().position[1]
    }

    /// Between two results of the simulation, what is on moving ground goes
    /// with it, and what someone moves is let go.
    #[test]
    fn what_is_put_on_moving_ground_goes_along_at_once() {
        let mut world = World::new();
        let ground = object(&mut world, [0.0; 3]);
        let (near, far) = (
            falling_box(&mut world, 12.0),
            falling_box(&mut world, 900.0),
        );
        let at = |x: f64| Placement {
            position: glam::DVec3::new(x, 0.0, 0.0),
            ..Placement::IDENTITY
        };
        let grounds = |before: Option<GroundsBefore>, x: f64| {
            OnTheWay::new(before, HashMap::from([(ground, at(x))]))
        };
        let kept = |grounds: OnTheWay| {
            Some(GroundsBefore {
                at: grounds.now,
                moving: grounds.moving,
            })
        };
        let rests = grounds(kept(grounds(None, 0.0)), 0.0);
        let well = pulsar_gravity::Well {
            object: ground,
            centre: glam::DVec3::new(500.0, 0.0, 0.0),
            radius: 10.0,
            pull: 9.81,
            reach: 20.0,
        };
        let gravity = Gravity {
            level: glam::DVec3::ZERO,
            wells: vec![well],
        };
        let mut streams = Streams::default();
        let moved = HashSet::from([near, far, ground]);
        let still = Gravity {
            wells: vec![pulsar_gravity::Well {
                centre: glam::DVec3::ZERO,
                ..gravity.wells[0]
            }],
            ..gravity.clone()
        };
        let placed = go_along_at_once(&mut world, &mut streams, &rests, &still, &moved);
        assert!(placed[&near].is_none(), "this ground never moved");

        let flies = grounds(kept(rests), 500.0);
        let placed = go_along_at_once(&mut world, &mut streams, &flies, &gravity, &moved);
        let ride = placed[&near].expect("it is on the ground");
        assert_eq!(ride.at.position, glam::DVec3::new(0.0, 12.0, 0.0));
        assert!(placed[&far].is_none() && !placed.contains_key(&ground));
        let load = |world: &World, e| world.get::<Transform>(e).unwrap().load();
        assert_eq!(load(&world, near).position, [500.0, 12.0, 0.0]);
        assert_eq!(load(&world, far).position, [0.0, 900.0, 0.0]);
        assert_eq!(streams.self_writes.get(&near), Some(&load(&world, near)));

        // Put there again before the ground goes on: the simulation may have the
        // ground where it was, so it must know where on it that is.
        let same = grounds(kept(flies), 500.0);
        let placed = go_along_at_once(&mut world, &mut streams, &same, &gravity, &moved);
        let ride = placed[&near].expect("it is on ground that flies");
        assert_eq!(ride.at.position, glam::DVec3::new(0.0, 12.0, 0.0));
        assert_eq!(load(&world, near).position, [500.0, 12.0, 0.0]);
    }

    #[test]
    fn what_rides_goes_where_its_ground_goes() {
        use pulsar_solids::{ColumnArea, Owner, PlacedSource, Region, SolidColumns, SolidSource};
        struct Moving(Placement);
        impl SolidSource for Moving {
            fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
                true
            }
            fn changes(&self, _: u64, _: &mut Vec<Region>) -> u64 {
                1
            }
            fn frame(&self) -> Option<Placement> {
                Some(self.0)
            }
        }
        let mut world = World::new();
        let ground = object(&mut world, [0.0; 3]);
        let [body, walker] = [0, 1].map(|_| object(&mut world, [0.0; 3]));
        let mut streams = Streams::default();
        for (owner, turns) in [(body, true), (walker, false)] {
            let at = Placement {
                position: glam::DVec3::Z,
                ..Placement::IDENTITY
            };
            let ride = crate::ground::Ride { ground, at };
            streams.rides.insert(owner, Riding { ride, turns });
        }
        let at = |x: f64, degrees: f64| {
            let at = Placement {
                position: glam::DVec3::new(x, 0.0, 0.0),
                rotation: glam::DQuat::from_rotation_y(degrees.to_radians()),
            };
            let of = Some(Owner {
                object: ground,
                component: ground,
            });
            let source = Arc::new(Moving(at));
            vec![("moving", PlacedSource { id: 1, of, source })] as Sources
        };
        let load = |world: &World, e| world.get::<Transform>(e).unwrap().load();
        go_along(&mut world, &mut streams, &at(1.0e7, 90.0), &HashSet::new());
        for (owner, yaw) in [(body, 90.0), (walker, 0.0)] {
            let value = load(&world, owner);
            assert!((value.position[0] - (1.0e7 + 1.0)).abs() < 1.0e-6);
            assert!((value.rotation[1] - yaw).abs() < 1.0e-3, "{value:?}");
            assert_eq!(streams.self_writes.get(&owner), Some(&value));
        }
        let moved = HashSet::from([body]);
        go_along(&mut world, &mut streams, &at(5.0, 0.0), &moved);
        assert!(load(&world, body).position[0] > 1.0e6);
        assert_eq!(load(&world, walker).position, [5.0, 0.0, 1.0]);
        assert_eq!(streams.rides.len(), 1);
    }

    /// A scene object, as one of the hierarchy.
    fn placed(world: &mut World, position: [f64; 3], parent: Option<Entity>) -> Entity {
        let transform = TransformValue {
            position,
            ..TransformValue::default()
        };
        let spec = SpawnObject::new("test")
            .with_parent(parent)
            .with_transform(transform);
        world.spawn_object(spec).unwrap()
    }

    /// Through SceneDB: a ship moved by its transform, with a floor under it
    /// in the hierarchy, takes a box along.
    #[test]
    fn a_box_in_a_physics_grid_goes_with_the_object() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ship = placed(&mut world, [0.0; 3], None);
        attach(&mut world, ship, PhysicsGridComponent::default());
        let floor = placed(&mut world, [0.0, -0.5, 0.0], Some(ship));
        let mut slab = ColliderComponent::default();
        slab.half_extents = [5.0, 0.5, 10.0];
        attach(&mut world, floor, slab);
        let crate_ = placed(&mut world, [1.0, 2.0, 0.0], None);
        attach(&mut world, crate_, ColliderComponent::default());
        attach(&mut world, crate_, RigidBodyComponent::default());
        run(&mut world, &mut state, &hub, 2.0);
        assert!(
            (y(&world, crate_) - 0.5).abs() < 0.02,
            "{}",
            y(&world, crate_)
        );

        let at = |world: &World, e| world.get::<Transform>(e).unwrap().load();
        let mut speed = 0.0;
        for frame in 0..180 {
            speed += 0.5;
            let mut value = at(&world, ship);
            value.position[0] += if frame == 90 { 1.0e5 } else { speed / 60.0 };
            *world.get_mut::<Transform>(ship).unwrap().get_mut() = value;
            run(&mut world, &mut state, &hub, 1.0 / 60.0);
            let (ship, crate_) = (at(&world, ship), at(&world, crate_));
            let off = crate_.position[0] - ship.position[0] - 1.0;
            assert!(off.abs() < 0.05, "frame {frame}: {off} m");
            assert!((crate_.position[1] - 0.5).abs() < 0.02, "frame {frame}");
        }
        // The interior is the hierarchy's to move: physics does not write it.
        assert_eq!(at(&world, floor).position, [0.0, -0.5, 0.0]);
    }

    /// Through SceneDB: what is in a rover in a flying ship is shown where it is
    /// in the rover, and not where the rover was a frame ago.
    #[test]
    fn what_is_in_a_grid_in_a_grid_is_shown_there() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let body = |world: &mut World, x: f64, speed: f32| {
            let object = placed(world, [x, 0.0, 0.0], None);
            let mut body = RigidBodyComponent::default();
            (body.gravity_scale, body.linear_damping) = (0.0, 0.0);
            body.linear_velocity = [speed, 0.0, 0.0];
            attach(world, object, body);
            object
        };
        // The load is the first, so nothing puts it in the right order.
        let load = body(&mut world, 3.5, 0.0);
        let rover = body(&mut world, 3.0, 0.0);
        let ship = body(&mut world, 0.0, 200.0);
        attach(&mut world, ship, grid());
        let mut cabin = grid();
        cabin.half_extents = [1.0; 3];
        attach(&mut world, rover, cabin);
        let x = |world: &World, e| world.get::<Transform>(e).unwrap().load().position[0];
        for frame in 0..60 {
            run(&mut world, &mut state, &hub, 1.0 / 60.0);
            let ship = x(&world, ship);
            let (rover, load) = (x(&world, rover) - ship, x(&world, load) - ship);
            assert!((rover - 3.0).abs() < 1.0e-3, "frame {frame}: {rover}");
            assert!((load - 3.5).abs() < 1.0e-3, "frame {frame}: {load}");
        }
        assert!(x(&world, ship) > 190.0);
    }

    /// A weightless box of a kilogram under `ship`, tied to the object `to` a
    /// metre away.
    fn tied(world: &mut World, ship: Entity, position: [f64; 3], name: &str, to: &str) -> Entity {
        let spec = SpawnObject::new(name)
            .with_parent(Some(ship))
            .with_transform(TransformValue {
                position,
                ..TransformValue::default()
            });
        let object = world.spawn_object(spec).unwrap();
        let mut body = RigidBodyComponent::default();
        (body.mass, body.gravity_scale) = (1.0, 0.0);
        attach(world, object, body);
        if !to.is_empty() {
            let mut joint = JointComponent::default();
            joint.kind = JointKind::BallSocket;
            joint.anchor = [1.0, 0.0, 0.0];
            joint.connected_object = to.into();
            attach(world, object, joint);
        }
        object
    }

    fn grid() -> PhysicsGridComponent {
        PhysicsGridComponent {
            gravity: crate::components::GridGravity::Weightless,
            ..PhysicsGridComponent::default()
        }
    }

    /// Moves `ship` for a frame, by its transform.
    fn sail(world: &mut World, ship: Entity, by: [f64; 3], turn: f32) {
        let mut transform = world.get_mut::<Transform>(ship).unwrap();
        let value = transform.get_mut();
        for (at, by) in value.position.iter_mut().zip(by) {
            *at += by;
        }
        value.rotation[1] += turn;
    }

    /// Through SceneDB: what a ship has under it and is tied to the dock is
    /// shown at the dock while the ship leaves, awake or asleep.
    #[test]
    fn what_is_tied_to_the_dock_is_shown_there_when_its_ship_leaves() {
        for smooth in [false, true] {
            let mut world = World::new();
            let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
            let ship = placed(&mut world, [10.0, 0.0, 0.0], None);
            attach(&mut world, ship, grid());
            let post = SpawnObject::new("post").with_transform(TransformValue {
                position: [13.0, 0.0, 0.0],
                ..TransformValue::default()
            });
            let post = world.spawn_object(post).unwrap();
            let mut stands = RigidBodyComponent::default();
            stands.body_type = BodyType::Static;
            attach(&mut world, post, stands);
            let cargo = tied(&mut world, ship, [2.0, 0.0, 0.0], "cargo", "post");
            let body = attachments::instances(&world, cargo)[0];
            world
                .get_mut::<RigidBodyComponent>(body)
                .unwrap()
                .smooth_motion = smooth;
            run(&mut world, &mut state, &hub, 0.1);
            for frame in 0..240 {
                sail(&mut world, ship, [0.05, 0.1, 0.0], 0.5);
                run(&mut world, &mut state, &hub, 1.0 / 60.0);
                let shown = world_transform_of(&world, cargo).unwrap();
                let off = glam::DVec3::from(shown.position).distance(glam::DVec3::X * 12.0);
                assert!(off < 0.02, "frame {frame}, smooth {smooth}: {off} m");
                let turned = shown.rotation.map(f32::abs).into_iter().sum::<f32>();
                assert!(turned < 0.5, "frame {frame}: {:?}", shown.rotation);
            }
            // Its body gone, it is the ship's again.
            world.remove::<RigidBodyComponent>(body);
            run(&mut world, &mut state, &hub, 0.1);
            let at = world.get::<Transform>(cargo).unwrap().load();
            sail(&mut world, ship, [1.0, 0.0, 0.0], 0.0);
            run(&mut world, &mut state, &hub, 0.1);
            assert_eq!(world.get::<Transform>(cargo).unwrap().load(), at);
        }
    }

    /// Cargo of two ships that is joined is in one of their grids: both ends
    /// are shown together, wherever the ships go.
    #[test]
    fn the_joined_cargo_of_two_ships_is_shown_together() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ships = [0.0, 6.0].map(|x| {
            let ship = placed(&mut world, [x, 0.0, 0.0], None);
            attach(&mut world, ship, grid());
            ship
        });
        let ends = [
            tied(&mut world, ships[0], [2.0, 0.0, 0.0], "one", "other"),
            tied(&mut world, ships[1], [-3.0, 0.0, 0.0], "other", ""),
        ];
        run(&mut world, &mut state, &hub, 0.1);
        for frame in 0..120 {
            sail(&mut world, ships[0], [0.0, 0.05, 0.0], 0.0);
            sail(&mut world, ships[1], [0.0, 0.05, 0.0], 0.0);
            run(&mut world, &mut state, &hub, 1.0 / 60.0);
            let [one, other] = ends.map(|end| {
                let at = world_transform_of(&world, end).unwrap();
                glam::DVec3::from(at.position)
            });
            let apart = one.distance(other);
            assert!((apart - 1.0).abs() < 0.05, "frame {frame}: {apart} m");
            let behind = world_transform_of(&world, ships[0]).unwrap().position[1] - one.y;
            assert!(behind.abs() < 0.2, "frame {frame}: {behind} m");
        }
    }

    fn slab(world: &mut World) -> Entity {
        let ground = object(world, [0.0, 0.0, 0.0]);
        let mut slab = ColliderComponent::default();
        slab.half_extents = [50.0, 0.5, 50.0];
        attach(world, ground, slab);
        ground
    }

    #[test]
    fn a_dynamic_box_falls_onto_a_static_collider_through_scenedb() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = slab(&mut world);

        let crate_ = object(&mut world, [0.0, 5.0, 0.0]);
        attach(&mut world, crate_, ColliderComponent::default()); // 1 m box
        let body = attach(&mut world, crate_, RigidBodyComponent::default());

        run(&mut world, &mut state, &hub, 3.0);

        // Slab top at 0.5, box half-height 0.5: resting centre near 1.0.
        let rest = y(&world, crate_);
        assert!(
            (0.9..1.1).contains(&rest),
            "box rests on the slab, y = {rest}"
        );
        assert_eq!(
            world.get::<Transform>(ground).unwrap().load().position,
            [0.0; 3]
        );
        let v = world
            .get::<RigidBodyComponent>(body)
            .unwrap()
            .linear_velocity;
        assert!(v[1].abs() < 0.5, "settled: {v:?}");
        assert_eq!(simulated_counts(&state), (1, 2));
    }

    #[test]
    fn a_static_collider_is_solid_ground_while_it_is_in_play() {
        use pulsar_solids::{ColumnArea, SolidColumns};
        use pulsar_world_registry::pulsar_scene_model::SceneWorldExt;
        let sources = |world: &World| {
            let mut out = Vec::new();
            crate::solids::sources(world, &mut out);
            out
        };
        let top = |world: &World| {
            let area = ColumnArea {
                min: [0.0; 2],
                cell: 1.0,
                size: [1; 2],
            };
            let (mut solids, mut top) = (SolidColumns::default(), None);
            let [here] = &sources(world)[..] else {
                panic!("one source")
            };
            assert!(here.source.columns(&area, &mut solids));
            solids.open(1, |spans| top = spans.first().map(|span| span[0]));
            top
        };
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = slab(&mut world);
        run(&mut world, &mut state, &hub, 0.1);
        assert_eq!(top(&world), Some(0.5));

        world
            .get_mut::<Transform>(ground)
            .unwrap()
            .get_mut()
            .position[1] = 2.0;
        run(&mut world, &mut state, &hub, 0.1);
        assert_eq!(top(&world), Some(2.5));

        world.despawn_tree(ground);
        run(&mut world, &mut state, &hub, 0.1);
        assert!(sources(&world).is_empty());
    }

    #[test]
    fn removing_the_body_component_ends_its_simulation() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let owner = object(&mut world, [0.0, 10.0, 0.0]);
        attach(&mut world, owner, ColliderComponent::default());
        let body = attach(&mut world, owner, RigidBodyComponent::default());
        run(&mut world, &mut state, &hub, 0.2);
        assert_eq!(simulated_counts(&state).0, 1);

        world.remove::<RigidBodyComponent>(body);
        run(&mut world, &mut state, &hub, 0.1);
        assert_eq!(simulated_counts(&state).0, 0);
        let before = y(&world, owner);
        run(&mut world, &mut state, &hub, 0.5);
        assert_eq!(y(&world, owner), before, "frozen");
    }

    #[test]
    fn editing_a_component_updates_its_physics_partner() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let owner = object(&mut world, [0.0, 50.0, 0.0]);
        attach(&mut world, owner, ColliderComponent::default());
        let body = attach(&mut world, owner, RigidBodyComponent::default());
        run(&mut world, &mut state, &hub, 0.5);
        assert!(y(&world, owner) < 50.0);

        // Zero gravity: the body should now coast, not accelerate.
        world
            .get_mut::<RigidBodyComponent>(body)
            .unwrap()
            .gravity_scale = 0.0;
        run(&mut world, &mut state, &hub, 0.1);
        let v1 = world
            .get::<RigidBodyComponent>(body)
            .unwrap()
            .linear_velocity[1];
        run(&mut world, &mut state, &hub, 0.5);
        let v2 = world
            .get::<RigidBodyComponent>(body)
            .unwrap()
            .linear_velocity[1];
        assert!(
            (v1 - v2).abs() < 0.2,
            "no longer accelerating: {v1} -> {v2}"
        );

        // Teleporting the object moves the body there.
        world
            .get_mut::<Transform>(owner)
            .unwrap()
            .get_mut()
            .position = [7.0, 100.0, 0.0];
        run(&mut world, &mut state, &hub, 0.1);
        let t = world.get::<Transform>(owner).unwrap().load().position;
        assert!((t[0] - 7.0).abs() < 0.01 && t[1] > 90.0, "moved: {t:?}");

        // Making it static freezes it.
        world.get_mut::<RigidBodyComponent>(body).unwrap().body_type = BodyType::Static;
        run(&mut world, &mut state, &hub, 0.2);
        let frozen = y(&world, owner);
        run(&mut world, &mut state, &hub, 0.3);
        assert_eq!(y(&world, owner), frozen);
    }

    #[test]
    fn colliders_and_bodies_find_each_other_in_either_order() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);

        // Body first, collider added later (a body with mass but no shape falls
        // through everything).
        let late_collider = object(&mut world, [-5.0, 3.0, 0.0]);
        let mut body = RigidBodyComponent::default();
        body.mass = 1.0;
        attach(&mut world, late_collider, body);
        run(&mut world, &mut state, &hub, 0.3);
        assert!(y(&world, late_collider) < 3.0, "falls without a shape");
        attach(&mut world, late_collider, ColliderComponent::default());
        world
            .get_mut::<Transform>(late_collider)
            .unwrap()
            .get_mut()
            .position = [-5.0, 3.0, 0.0];

        // Collider first (a static fixture), body added later.
        let late_body = object(&mut world, [5.0, 3.0, 0.0]);
        attach(&mut world, late_body, ColliderComponent::default());
        run(&mut world, &mut state, &hub, 0.3);
        assert_eq!(y(&world, late_body), 3.0, "a lone collider does not move");
        attach(&mut world, late_body, RigidBodyComponent::default());

        run(&mut world, &mut state, &hub, 3.0);
        for e in [late_collider, late_body] {
            let rest = y(&world, e);
            assert!((0.9..1.1).contains(&rest), "rests on the slab: {rest}");
        }
    }

    #[test]
    fn collisions_reach_subscribers_in_the_physics_namespace() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let _ = physics_events::register_all(&hub);
        let ground = slab(&mut world);
        let crate_ = object(&mut world, [0.0, 3.0, 0.0]);
        attach(&mut world, crate_, ColliderComponent::default());
        attach(&mut world, crate_, RigidBodyComponent::default());

        let spec = crate::components::COLLISION_ENTER;
        let id = hub
            .descriptor_by_name(&spec.qualified_name())
            .expect("registered in the physics namespace")
            .id;
        // Not reachable without the namespace.
        assert!(hub.descriptor_by_name(&spec.local_name()).is_none());

        let hits = Arc::new(AtomicUsize::new(0));
        let seen = Arc::clone(&hits);
        let other = ground.bits();
        let _sub = hub.bus().subscribe_dyn(
            id,
            SubscribeOptions::channel(Channel::Entity(crate_.bits())),
            move |event| {
                assert_eq!(event.fields[2], DynValue::U64(other));
                seen.fetch_add(1, Ordering::SeqCst);
            },
        );
        run(&mut world, &mut state, &hub, 2.0);
        assert_eq!(
            hits.load(Ordering::SeqCst),
            1,
            "one collision_enter for the crate"
        );
    }

    #[test]
    fn a_trigger_reports_who_entered_it() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let _ = physics_events::register_all(&hub);

        let zone = object(&mut world, [0.0, 0.0, 0.0]);
        let mut sensor = ColliderComponent::default();
        sensor.is_trigger = true;
        sensor.half_extents = [5.0, 5.0, 5.0];
        attach(&mut world, zone, sensor);
        let mut fixed = RigidBodyComponent::default();
        fixed.body_type = BodyType::Static;
        attach(&mut world, zone, fixed);

        let ball = object(&mut world, [0.0, 20.0, 0.0]);
        let mut shape = ColliderComponent::default();
        shape.shape = crate::components::ColliderShape::Sphere;
        attach(&mut world, ball, shape);
        attach(&mut world, ball, RigidBodyComponent::default());

        let id = hub
            .descriptor_by_name(&crate::components::TRIGGER_ENTER.qualified_name())
            .unwrap()
            .id;
        let entered = Arc::new(Mutex::new(Vec::new()));
        let log = Arc::clone(&entered);
        let _sub = hub.bus().subscribe_dyn(
            id,
            SubscribeOptions::channel(Channel::Entity(zone.bits())),
            move |event| log.lock().unwrap().push(event.fields[2].clone()),
        );
        run(&mut world, &mut state, &hub, 3.0);
        assert_eq!(
            entered.lock().unwrap().as_slice(),
            [DynValue::U64(ball.bits())]
        );
    }

    /// A pickup: a trigger with no body, walked into by a character. The
    /// character is kinematic and the trigger fixed, a pair Rapier skips
    /// unless the sensor asks for it; and the walk must not be blocked.
    #[test]
    fn a_character_walks_through_a_pickup_trigger_and_is_reported() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let _ = physics_events::register_all(&hub);
        slab(&mut world);

        let pickup = object(&mut world, [3.0, 1.4, 0.0]);
        let mut sensor = ColliderComponent::default();
        sensor.shape = crate::components::ColliderShape::Sphere;
        sensor.radius = 0.6;
        sensor.is_trigger = true;
        let collider = attach(&mut world, pickup, sensor);

        let hero = object(&mut world, [0.0, 1.5, 0.0]);
        let mut walker = CharacterControllerComponent::default();
        walker.desired_velocity = [2.0, 0.0, 0.0];
        attach(&mut world, hero, walker);

        let heard = |name: String| {
            let id = hub.descriptor_by_name(&name).unwrap().id;
            let log = Arc::new(Mutex::new(Vec::new()));
            let sink = Arc::clone(&log);
            let sub = hub.bus().subscribe_dyn(
                id,
                SubscribeOptions::channel(Channel::Entity(pickup.bits())),
                move |event| sink.lock().unwrap().push(event.fields[2].clone()),
            );
            (log, sub)
        };
        let (entered, _enter) = heard(crate::components::TRIGGER_ENTER.qualified_name());
        let (exited, _exit) = heard(crate::components::TRIGGER_EXIT.qualified_name());
        // A Blueprint's "On Component" node listens on the component's own
        // channel, not the object's.
        let by_component = Arc::new(Mutex::new(0));
        let sink = Arc::clone(&by_component);
        let _component = hub.bus().subscribe_dyn(
            hub.descriptor_by_name(&crate::components::TRIGGER_ENTER.qualified_name())
                .unwrap()
                .id,
            SubscribeOptions::channel(Channel::Entity(collider.bits())),
            move |_| *sink.lock().unwrap() += 1,
        );
        run(&mut world, &mut state, &hub, 3.0);

        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(t[0] > 4.5, "walked through the trigger: {t:?}");
        let visitor = [DynValue::U64(hero.bits())];
        assert_eq!(entered.lock().unwrap().as_slice(), visitor);
        assert_eq!(exited.lock().unwrap().as_slice(), visitor);
        assert_eq!(
            *by_component.lock().unwrap(),
            1,
            "heard on the component's channel"
        );
    }

    #[test]
    fn a_joint_keeps_a_body_attached_to_the_world() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let pendulum = object(&mut world, [0.0, 10.0, 0.0]);
        attach(&mut world, pendulum, ColliderComponent::default());
        attach(&mut world, pendulum, RigidBodyComponent::default());
        let mut joint = JointComponent::default();
        joint.kind = JointKind::BallSocket;
        joint.anchor = [0.0, 2.0, 0.0]; // pivot above the body
        joint.connected_anchor = [0.0, 12.0, 0.0]; // world point
        attach(&mut world, pendulum, joint);
        run(&mut world, &mut state, &hub, 2.0);
        let t = world.get::<Transform>(pendulum).unwrap().load().position;
        // Without the joint it would have fallen ~19 m.
        assert!(t[1] > 7.0, "held by the joint: {t:?}");
    }

    /// A prop: a dynamic body of the given shape and mass, resting on the slab.
    fn prop(
        world: &mut World,
        x: f64,
        shape: crate::components::ColliderShape,
        mass: f32,
    ) -> Entity {
        let e = object(world, [x, 1.0, 0.0]);
        let mut collider = ColliderComponent::default();
        collider.shape = shape;
        attach(world, e, collider);
        let mut body = RigidBodyComponent::default();
        body.mass = mass;
        attach(world, e, body);
        e
    }

    /// Walking into dynamic props pushes them; a light ball is shoved
    /// further than a heavy crate, and the character is held back by
    /// neither for good.
    #[test]
    fn a_character_pushes_dynamic_props_by_their_mass() {
        let walk = |shape: crate::components::ColliderShape, mass: f32| {
            let mut world = World::new();
            let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
            slab(&mut world);
            let thing = prop(&mut world, 2.0, shape, mass);
            // Let it settle on the slab first.
            run(&mut world, &mut state, &hub, 1.0);
            let rest = world.get::<Transform>(thing).unwrap().load().position;
            assert!((0.9..1.1).contains(&rest[1]), "rests on the slab: {rest:?}");

            let hero = object(&mut world, [0.0, 1.5, 0.0]);
            let mut walker = CharacterControllerComponent::default();
            walker.desired_velocity = [3.0, 0.0, 0.0];
            attach(&mut world, hero, walker);
            run(&mut world, &mut state, &hub, 2.0);
            let moved = world.get::<Transform>(thing).unwrap().load().position[0] - rest[0];
            let hero_x = world.get::<Transform>(hero).unwrap().load().position[0];
            (moved, hero_x)
        };
        let (ball, hero_ball) = walk(crate::components::ColliderShape::Sphere, 2.0);
        let (light_crate, _) = walk(crate::components::ColliderShape::Box, 20.0);
        let (crate_, _) = walk(crate::components::ColliderShape::Box, 500.0);
        assert!(ball > 1.5, "the ball was pushed away: {ball}");
        assert!(hero_ball > 2.0, "the character kept walking: {hero_ball}");
        assert!(light_crate > 1.0, "a light crate slides: {light_crate}");
        assert!(
            crate_ < ball * 0.5,
            "a heavy crate moves less: {crate_} vs {ball}"
        );
    }

    #[test]
    fn a_character_controller_walks_and_lands() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        let hero = object(&mut world, [0.0, 3.0, 0.0]);
        let mut walker = CharacterControllerComponent::default();
        walker.desired_velocity = [2.0, 0.0, 0.0];
        let controller = attach(&mut world, hero, walker);
        run(&mut world, &mut state, &hub, 2.0);

        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(t[0] > 1.5, "walked: {t:?}");
        // Capsule 1.8 tall standing on a slab whose top is 0.5.
        assert!((1.3..1.6).contains(&t[1]), "stands on the ground: {t:?}");
        assert!(
            world
                .get::<CharacterControllerComponent>(controller)
                .unwrap()
                .grounded
        );
    }

    /// `launch` throws a standing controller into the air and along until it
    /// lands, and `teleport` puts it somewhere else with no speed left.
    #[test]
    fn a_character_controller_is_launched_and_teleported() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        let hero = object(&mut world, [0.0, 1.45, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        run(&mut world, &mut state, &hub, 0.5);
        let ask = |world: &mut World, method: &str, [x, y, z]: [f32; 3]| {
            let cid = pulsar_scenedb::component_id::<CharacterControllerComponent>();
            let mut args: Vec<Box<dyn std::any::Any>> = vec![Box::new(x), Box::new(y), Box::new(z)];
            world
                .call_component_method(controller, cid, method, &mut args)
                .unwrap();
        };
        ask(&mut world, "launch", [3.0, 6.0, 0.0]);
        run(&mut world, &mut state, &hub, 0.3);
        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(t[1] > 2.0 && t[0] > 0.5, "thrown up and along: {t:?}");
        run(&mut world, &mut state, &hub, 2.0);
        let landed = world.get::<Transform>(hero).unwrap().load().position;
        run(&mut world, &mut state, &hub, 0.5);
        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(
            (t[0] - landed[0]).abs() < 0.01,
            "stops where it lands: {t:?}"
        );

        ask(&mut world, "teleport", [-4.0, 1.45, 2.0]);
        run(&mut world, &mut state, &hub, 0.5);
        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(
            (t[0] + 4.0).abs() < 0.05 && (t[2] - 2.0).abs() < 0.05,
            "put there: {t:?}"
        );
    }

    /// A `teleport` in the middle of a fall, and of a throw, leaves no speed:
    /// it falls from rest again where it was put, and does not drift.
    #[test]
    fn a_falling_character_is_teleported_with_no_speed_left() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        let hero = object(&mut world, [0.0, 40.0, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        run(&mut world, &mut state, &hub, 0.2);
        let ask = |world: &mut World, method: &str, [x, y, z]: [f32; 3]| {
            let cid = pulsar_scenedb::component_id::<CharacterControllerComponent>();
            let mut args: Vec<Box<dyn std::any::Any>> = vec![Box::new(x), Box::new(y), Box::new(z)];
            world
                .call_component_method(controller, cid, method, &mut args)
                .unwrap();
        };
        let speed = |world: &World| {
            let walker = world.get::<CharacterControllerComponent>(controller);
            walker.unwrap().vertical_velocity
        };
        // In the air already, the launch replaces its vertical speed.
        ask(&mut world, "launch", [3.0, -5.0, 0.0]);
        run(&mut world, &mut state, &hub, 1.0);
        assert!(speed(&world) < -10.0, "falling at {}", speed(&world));

        ask(&mut world, "teleport", [-4.0, 30.0, 2.0]);
        run(&mut world, &mut state, &hub, 0.1);
        let t = world.get::<Transform>(hero).unwrap().load().position;
        assert!(speed(&world) > -1.5, "still at {}", speed(&world));
        assert!(t[1] > 29.8 && t[1] <= 30.0, "barely fallen: {t:?}");
        assert!(
            (t[0] + 4.0).abs() < 0.01 && (t[2] - 2.0).abs() < 0.01,
            "no drift: {t:?}"
        );
    }

    /// Both feet when it lands, then a foot for each stride it walks, on top of
    /// the ground, and none before it lands or once it stands.
    #[test]
    fn the_feet_of_a_controller_come_down() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        pulsar_treads::listen(&mut world);
        let hero = object(&mut world, [0.0, 3.0, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        let mut cursor = 0;
        let mut go = |world: &mut World, speed: f32, seconds: f32| {
            let mut walker = world.get_mut::<CharacterControllerComponent>(controller);
            walker.as_mut().unwrap().desired_velocity = [speed, 0.0, 0.0];
            drop(walker);
            run(world, &mut state, &hub, seconds);
            let mut treads = Vec::new();
            pulsar_treads::of(world)
                .unwrap()
                .read(&mut cursor, |tread| treads.push(*tread));
            treads
        };
        let landed = go(&mut world, 0.0, 1.5);
        assert_eq!(landed.iter().map(|t| t.part).collect::<Vec<_>>(), [0, 1]);
        assert!(landed.iter().all(|t| t.speed > 3.0), "{landed:?}");
        let steps = go(&mut world, 1.4, 3.0);
        // 4.2 m of 75 cm each, and the first at once.
        assert!((5..=7).contains(&steps.len()), "{steps:?}");
        for (n, step) in steps.iter().enumerate() {
            assert!(step.who == hero && usize::from(step.part) == n % 2);
            assert!((step.at.y - 0.5).abs() < 0.02, "on the slab: {step:?}");
            assert!((step.at.z.abs() - 0.1).abs() < 0.01, "{step:?}");
            assert!(step.forward.x > 0.99 && step.up == glam::Vec3::Y);
            // 80 kg.
            assert!((780.0..1000.0).contains(&step.load), "{step:?}");
        }
        go(&mut world, 0.0, 0.3);
        assert!(go(&mut world, 0.0, 1.0).is_empty());
    }

    /// A character that stands about is told how it walks: its next steps are
    /// those of its new build, and its old ones when that is taken away.
    #[test]
    fn a_standing_character_takes_the_steps_of_its_new_build() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        pulsar_treads::listen(&mut world);
        let hero = object(&mut world, [-10.0, 2.0, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        let mut cursor = 0;
        let mut steps = |world: &mut World| {
            run(world, &mut state, &hub, 1.5);
            pulsar_treads::of(world).unwrap().read(&mut cursor, |_| ());
            for (speed, seconds) in [(1.5, 4.0), (0.0, 0.3)] {
                let mut walker = world.get_mut::<CharacterControllerComponent>(controller);
                walker.as_mut().unwrap().desired_velocity = [speed, 0.0, 0.0];
                drop(walker);
                run(world, &mut state, &hub, seconds);
            }
            let mut steps = 0u32;
            pulsar_treads::of(world)
                .unwrap()
                .read(&mut cursor, |_| steps += 1);
            steps
        };
        let person = steps(&mut world);
        let long = pulsar_treads::strides::Build {
            stride: 1.5,
            ..Default::default()
        };
        world.insert(hero, long);
        let giant = steps(&mut world);
        world.remove::<pulsar_treads::strides::Build>(hero);
        let again = steps(&mut world);
        assert!((7..=10).contains(&person), "{person}");
        assert!((3..=6).contains(&giant), "{giant}");
        assert!(again.abs_diff(person) <= 1, "{again} of {person}");
    }

    /// The frames that `asks_reach` runs: `rate` a second, each result shown
    /// `late` frames after the one it is due in.
    struct Late {
        rate: usize,
        late: usize,
        held_up: std::collections::VecDeque<Outbox>,
    }

    impl Late {
        fn new(rate: usize, late: usize) -> Self {
            Self {
                rate,
                late,
                held_up: Default::default(),
            }
        }

        fn frame(&mut self, world: &mut World, state: &mut ComponentRuntimeState, hub: &EventHub) {
            tick_live_components(world, hub, 1.0 / self.rate as f32, 1, state);
            wait_idle(state);
            let shared = Arc::clone(&state.scope().resource::<PhysicsSession>().unwrap().shared);
            let mut outbox = lock(&shared.outbox);
            self.held_up.push_back(std::mem::take(&mut *outbox));
            if self.held_up.len() > self.late {
                *outbox = self.held_up.pop_front().unwrap();
            }
        }
    }

    /// How high a walking character gets that jumps at 5 m/s after `walked`
    /// frames, and how long it is off the ground.
    fn jump_of(rate: usize, late: usize, walked: usize) -> (f64, f32) {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        let hero = object(&mut world, [0.0, 1.45, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        let mut frames = Late::new(rate, late);
        let (mut ground, mut highest, mut aloft) = (0.0, f64::MIN, 0);
        for frame in 0..rate * 3 {
            let asks = frame == rate / 2 + walked;
            let mut c = world
                .get_mut::<CharacterControllerComponent>(controller)
                .unwrap();
            c.desired_velocity = [2.0, 0.0, 0.0];
            if asks {
                assert!(c.grounded, "it stands before it jumps");
                c.vertical_velocity = 5.0;
            }
            drop(c);
            if asks {
                ground = y(&world, hero);
            }
            frames.frame(&mut world, &mut state, &hub);
            let grounded = world
                .get::<CharacterControllerComponent>(controller)
                .unwrap()
                .grounded;
            highest = highest.max(y(&world, hero));
            aloft += usize::from(frame > rate / 2 + walked && !grounded);
        }
        (highest - ground, aloft as f32 / rate as f32)
    }

    /// A jump is taken whatever the frames and the steps do, also when a step's
    /// result comes in the frame that asks for it, and it is taken once: as high
    /// and as long as 5 m/s goes.
    #[test]
    fn a_jump_while_walking_is_never_lost() {
        std::thread::scope(|scope| {
            for (rate, late) in [(60, 0), (60, 3), (30, 0), (144, 0), (144, 4)] {
                scope.spawn(move || {
                    for walked in 0..4 {
                        let (height, seconds) = jump_of(rate, late, walked);
                        let of = format!("{rate} a second, {late} late, after {walked}");
                        // 5² / 2g = 1.27 m and 2 · 5 / g = 1.02 s, less what steps of 1/60 s take.
                        assert!((1.1..1.3).contains(&height), "{of}: {height} m");
                        assert!((0.9..1.15).contains(&seconds), "{of}: {seconds} s");
                    }
                });
            }
        });
    }

    /// Whatever sets the speed is heard: a launch pad under a falling character,
    /// and something that holds it at a speed.
    #[test]
    fn a_falling_character_takes_the_speed_it_is_given() {
        for late in [0, 3] {
            let mut world = World::new();
            let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
            let hero = object(&mut world, [0.0, 100.0, 0.0]);
            let controller = attach(&mut world, hero, CharacterControllerComponent::default());
            let mut frames = Late::new(60, late);
            let mut go = |world: &mut World, count, speed: Option<f32>| {
                for _ in 0..count {
                    if let Some(speed) = speed {
                        world
                            .get_mut::<CharacterControllerComponent>(controller)
                            .unwrap()
                            .vertical_velocity = speed;
                    }
                    frames.frame(world, &mut state, &hub);
                }
                y(world, hero)
            };
            let low = go(&mut world, 60, None);
            assert!(low < 97.0, "it falls: {low}");
            go(&mut world, 1, Some(12.0));
            let thrown = go(&mut world, 60, None) - low;
            // 12 t - g t² / 2 after a second, give or take the frames it is late.
            assert!(
                (6.0..8.0).contains(&thrown),
                "{late} late: thrown {thrown} m"
            );

            let from = go(&mut world, 10, Some(3.0));
            let climbed = go(&mut world, 120, Some(3.0)) - from;
            // Gravity has a step or so of it before it is set again.
            assert!((4.8..6.1).contains(&climbed), "{late} late: {climbed} m");
        }
    }

    /// A body takes a velocity that is written while it moves, and keeps the
    /// other one as the simulation has it.
    #[test]
    fn a_velocity_written_to_a_moving_body_is_never_lost() {
        for late in [0, 3] {
            for wait in 0..3 {
                let mut world = World::new();
                let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
                let ball = object(&mut world, [0.0, 100.0, 0.0]);
                let mut body = RigidBodyComponent::default();
                body.mass = 1.0;
                body.gravity_scale = 0.0;
                body.linear_damping = 0.1;
                body.angular_damping = 0.0;
                body.linear_velocity = [1.0, 0.0, 0.0];
                body.angular_velocity = [0.0, 1.0, 0.0];
                let body = attach(&mut world, ball, body);
                attach(&mut world, ball, ColliderComponent::default());
                let mut frames = Late::new(60, late);
                for _ in 0..30 + wait {
                    frames.frame(&mut world, &mut state, &hub);
                }
                world
                    .get_mut::<RigidBodyComponent>(body)
                    .unwrap()
                    .linear_velocity = [0.0, 8.0, 0.0];
                let from = y(&world, ball);
                for _ in 0..60 {
                    frames.frame(&mut world, &mut state, &hub);
                    let now = world.get::<RigidBodyComponent>(body).unwrap();
                    // It never shows what it was before.
                    assert!(now.linear_velocity[1] > 7.0, "{:?}", now.linear_velocity);
                    assert!((now.angular_velocity[1] - 1.0).abs() < 0.01);
                }
                let risen = y(&world, ball) - from;
                assert!((7.0..8.0).contains(&risen), "{late} late: {risen} m");
            }
        }
    }

    /// A shorter controller keeps its feet and its origin: nothing falls, nothing
    /// jumps. Under a beam it cannot grow back; past it, it does by itself.
    #[test]
    fn a_controller_gets_shorter_from_the_top_and_grows_back_where_there_is_room() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        slab(&mut world);
        // A beam over x = 1..3 whose underside is 1.4 m above the slab's top (0.5):
        // lower than the standing capsule (1.8 m), higher than the short one (1.2 m).
        let beam = object(&mut world, [2.0, 2.4, 0.0]);
        let mut collider = ColliderComponent::default();
        collider.half_extents = [1.0, 0.5, 5.0];
        attach(&mut world, beam, collider);
        let hero = object(&mut world, [-1.0, 1.45, 0.0]);
        let controller = attach(&mut world, hero, CharacterControllerComponent::default());
        let at = |world: &World| world.get::<Transform>(hero).unwrap().load().position;
        let mut set = |world: &mut World,
                       state: &mut ComponentRuntimeState,
                       height: f32,
                       speed: f32,
                       seconds| {
            let mut c = world
                .get_mut::<CharacterControllerComponent>(controller)
                .unwrap();
            c.height = height;
            c.desired_velocity = [speed, 0.0, 0.0];
            drop(c);
            run(world, state, &hub, seconds);
            let c = world
                .get::<CharacterControllerComponent>(controller)
                .unwrap();
            (at(world), c.grounded, c.capsule_height)
        };

        let (standing, grounded, height) = set(&mut world, &mut state, 1.8, 0.0, 1.0);
        assert!(grounded && height == 1.8, "{standing:?} {height}");
        let (blocked, _, _) = set(&mut world, &mut state, 1.8, 2.0, 2.0);
        assert!(blocked[0] < 1.0, "standing, the beam stops it: {blocked:?}");

        let (short, grounded, height) = set(&mut world, &mut state, 1.2, 0.0, 0.3);
        assert!(grounded && height == 1.2, "{short:?} {height}");
        assert!(
            (short[1] - standing[1]).abs() < 0.01,
            "its origin stays: {standing:?} {short:?}"
        );
        let (under, grounded, _) = set(&mut world, &mut state, 1.2, 2.0, 0.75);
        assert!(
            grounded && (1.2..2.8).contains(&under[0]),
            "under the beam: {under:?}"
        );

        let (under, grounded, height) = set(&mut world, &mut state, 1.8, 0.0, 0.3);
        assert!(
            grounded && height == 1.2,
            "no room to stand: {under:?} {height}"
        );
        assert!(
            (under[1] - standing[1]).abs() < 0.01,
            "and not pushed down: {under:?}"
        );
        let (out, grounded, height) = set(&mut world, &mut state, 1.8, 2.0, 1.5);
        assert!(
            out[0] > 3.3 && grounded && height == 1.8,
            "stands by itself: {out:?} {height}"
        );
        assert!((out[1] - standing[1]).abs() < 0.01, "{out:?}");
    }

    #[test]
    fn an_idle_scene_sends_nothing_to_the_simulation() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = slab(&mut world);
        run(&mut world, &mut state, &hub, 0.2);
        // Nothing changed since the first frames: the journals are empty, so
        // a frame's parts are empty and only time is submitted.
        let mut streams = state
            .scope_mut()
            .resource_mut::<PhysicsSession>()
            .map(|s| std::mem::take(&mut s.streams))
            .unwrap();
        let (moved, rescan) = read_moves(&world, &mut streams);
        assert!(moved.is_empty() && !rescan);
        assert!(read_parts(&mut world, &mut streams, &moved, &[], rescan).is_empty());
        // Touching one component sends exactly that component.
        world
            .get_mut::<Transform>(ground)
            .unwrap()
            .get_mut()
            .position = [1.0, 0.0, 0.0];
        let (moved, rescan) = read_moves(&world, &mut streams);
        assert!(moved.contains(&ground));
        assert!(!read_parts(&mut world, &mut streams, &moved, &[], rescan).is_empty());
    }

    #[test]
    fn the_simulation_thread_is_in_the_engine_thread_registry() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let owner = object(&mut world, [0.0, 10.0, 0.0]);
        attach(&mut world, owner, RigidBodyComponent::default());
        tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        wait_idle(&state);
        let found = editor_task_queue::thread_snapshots()
            .into_iter()
            .any(|t| t.name == "Pulsar-Physics" && t.owner == "physics_plugin");
        assert!(found, "the Pulsar-Physics thread is not registered");
    }

    /// A headless session whose level settings are `settings`.
    fn level(settings: serde_json::Value) -> ComponentRuntimeState {
        let mut state = ComponentRuntimeState::default();
        state.set_settings(settings);
        state
    }

    fn falling_box(world: &mut World, height: f64) -> Entity {
        let owner = object(world, [0.0, height, 0.0]);
        attach(world, owner, ColliderComponent::default());
        attach(world, owner, RigidBodyComponent::default());
        owner
    }

    /// A test kind's content: a 20 m floor quad on objects carrying it.
    #[derive(Clone, Copy)]
    struct TestFloor;

    inventory::submit! {
        engine_backend::scene::pick::PickRegistration {
            origin: pulsar_plugins::engine_origin!(),
            name: "physics.test_floor",
            shape: |_, _| None,
            hit: None,
            triangles: Some(|world, _wanted, visit| {
                for (object, _) in world.query::<&TestFloor>() {
                    let at = |x: f32, z: f32| glam::Vec3::new(x, 0.0, z);
                    for triangle in [
                        [at(-10.0, -10.0), at(-10.0, 10.0), at(10.0, 10.0)],
                        [at(-10.0, -10.0), at(10.0, 10.0), at(10.0, -10.0)],
                    ] {
                        if !visit(object, triangle) {
                            return;
                        }
                    }
                }
            }),
            sub_objects: None,
        }
    }

    #[test]
    fn a_mesh_collider_collides_with_the_geometry_under_its_object() {
        use pulsar_world_registry::pulsar_scene_model::components::{Parent, StableId};
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        // The collider is on a folder; the floor is a child 0.5 m above it,
        // so the ground the character finds must be at the child's height.
        let folder = object(&mut world, [0.0, 1.0, 0.0]);
        let floor = object(&mut world, [0.0, 0.5, 0.0]);
        world.insert(floor, StableId("floor".into()));
        world.insert(floor, Parent(folder));
        world.insert(floor, TestFloor);
        let mut collider = ColliderComponent::default();
        collider.shape = crate::components::ColliderShape::TriangleMesh;
        attach(&mut world, folder, collider);

        let walker = object(&mut world, [1.0, 4.0, 1.0]);
        let controller = attach(&mut world, walker, CharacterControllerComponent::default());
        run(&mut world, &mut state, &hub, 2.0);

        // The floor is at 1.5; the capsule is 1.8 m tall around its centre.
        let height = y(&world, walker);
        assert!((height - 2.4).abs() < 0.1, "stands on the floor: {height}");
        assert!(
            world
                .get::<CharacterControllerComponent>(controller)
                .unwrap()
                .grounded
        );
    }

    /// Another kind's content: the same floor, once it is loaded.
    #[derive(Clone, Copy)]
    struct LateFloor {
        is_loaded: bool,
    }

    inventory::submit! {
        engine_backend::scene::pick::PickRegistration {
            origin: pulsar_plugins::engine_origin!(),
            name: "physics.late_floor",
            shape: |_, _| None,
            hit: None,
            triangles: Some(|_, _, _| panic!("it is not gone through in a frame")),
            sub_objects: None,
        }
    }

    inventory::submit! {
        engine_backend::scene::content::ContentRegistration {
            origin: pulsar_plugins::engine_origin!(),
            name: "physics.late_floor",
            of: |world, object| {
                use engine_backend::scene::content::{Content, Triangles};
                let Some(floor) = world.get::<LateFloor>(object) else {
                    return Content::There(Vec::new());
                };
                if !floor.is_loaded {
                    return Content::Arriving;
                }
                let at = |x: f32, z: f32| glam::Vec3::new(x, 0.0, z);
                let all: Triangles = Arc::new(move |visit| {
                    visit([at(-10.0, -10.0), at(-10.0, 10.0), at(10.0, 10.0)]);
                    visit([at(-10.0, -10.0), at(10.0, 10.0), at(10.0, -10.0)]);
                });
                Content::There(vec![all])
            },
        }
    }

    /// What its object shows is loaded some time after the collider is there.
    #[test]
    fn a_mesh_collider_is_made_once_all_its_object_shows_is_loaded() {
        use crate::components::ColliderShape;
        use pulsar_world_registry::pulsar_scene_model::components::{Parent, StableId};
        for shape in [ColliderShape::TriangleMesh, ColliderShape::ConvexHull] {
            let mut world = World::new();
            let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
            let folder = object(&mut world, [0.0, 1.0, 0.0]);
            let mut collider = ColliderComponent::default();
            collider.shape = shape;
            attach(&mut world, folder, collider);
            // Two of them, one loaded: half of it is not made. A hull needs a
            // volume.
            let parts = [(0.0, true), (0.5, false)].map(|(height, is_loaded)| {
                let part = object(&mut world, [0.0, height, 0.0]);
                world.insert(part, StableId(format!("part at {height}")));
                world.insert(part, Parent(folder));
                world.insert(part, LateFloor { is_loaded });
                part
            });
            run(&mut world, &mut state, &hub, 0.2);
            assert_eq!(simulated_counts(&state).1, 0, "{shape:?}");
            // It goes on elsewhere meanwhile.
            world
                .get_mut::<Transform>(folder)
                .unwrap()
                .get_mut()
                .position = [0.0, 3.0, 0.0];
            run(&mut world, &mut state, &hub, 0.1);

            world.get_mut::<LateFloor>(parts[1]).unwrap().is_loaded = true;
            run(&mut world, &mut state, &hub, 0.1);
            assert_eq!(simulated_counts(&state).1, 1, "{shape:?}");
            let ball = object(&mut world, [1.0, 5.0, 1.0]);
            let mut round = ColliderComponent::default();
            round.shape = ColliderShape::Sphere;
            attach(&mut world, ball, round);
            attach(&mut world, ball, RigidBodyComponent::default());
            run(&mut world, &mut state, &hub, 2.0);
            let height = y(&world, ball);
            assert!(
                (height - 4.0).abs() < 0.05,
                "{shape:?}: it lies at {height}"
            );
        }
    }

    #[test]
    fn the_levels_gravity_changes_the_motion() {
        let fall = |settings: serde_json::Value| {
            let mut world = World::new();
            let (mut state, hub) = (level(settings), EventHub::new());
            let owner = falling_box(&mut world, 100.0);
            run(&mut world, &mut state, &hub, 1.0);
            100.0 - y(&world, owner)
        };
        let earth = fall(serde_json::json!({}));
        let moon = fall(serde_json::json!({ "gravity": [0.0, -1.62, 0.0] }));
        let none = fall(serde_json::json!({ "gravity": [0.0, 0.0, 0.0] }));
        assert!(earth > 3.0, "default gravity: fell {earth}");
        assert!(
            moon < earth * 0.4 && moon > 0.1,
            "weaker gravity: {moon} vs {earth}"
        );
        assert!(none < 0.01, "no gravity: fell {none}");
    }

    /// A level switch restarts the simulation with the next level's gravity;
    /// a body that persists joins it.
    #[test]
    fn a_level_switch_restarts_the_simulation_with_the_new_gravity() {
        let mut world = World::new();
        let (mut state, hub) = (level(serde_json::json!({})), EventHub::new());
        let kept = falling_box(&mut world, 100.0);
        run(&mut world, &mut state, &hub, 0.3);
        assert!(simulation_running(&state));

        state.set_settings(serde_json::Value::Null);
        level_ended(&mut world, state.scope_mut());
        assert!(!simulation_running(&state), "the old simulation is gone");

        state.set_settings(serde_json::json!({ "gravity": [0.0, 0.0, 0.0] }));
        run(&mut world, &mut state, &hub, 0.2);
        assert!(
            simulation_running(&state),
            "the kept body is simulated again"
        );
        assert_eq!(simulated_counts(&state), (1, 1));
        // The body keeps its velocity; without gravity it no longer speeds up.
        let mut travelled = || {
            let before = y(&world, kept);
            run(&mut world, &mut state, &hub, 0.25);
            y(&world, kept) - before
        };
        let (first, second) = (travelled(), travelled());
        assert!(first < -0.1, "it keeps falling at its speed: {first}");
        assert!(
            (second - first).abs() < 0.1,
            "no gravity in the new level: {first} then {second}"
        );
    }

    #[test]
    fn physics_disabled_registers_nothing() {
        let mut world = World::new();
        let (mut state, hub) = (
            level(serde_json::json!({ "physics_enabled": false })),
            EventHub::new(),
        );
        let owner = falling_box(&mut world, 10.0);
        run(&mut world, &mut state, &hub, 0.5);
        assert!(!simulation_running(&state));
        assert_eq!(state.scope().resource_count(), 0);
        assert_eq!(simulated_counts(&state), (0, 0));
        assert_eq!(y(&world, owner), 10.0, "nothing moved it");
    }

    #[test]
    fn two_sessions_in_one_process_do_not_share_a_simulation() {
        let (mut world_a, mut world_b) = (World::new(), World::new());
        let (mut a, mut b) = (
            ComponentRuntimeState::default(),
            ComponentRuntimeState::default(),
        );
        let hub = EventHub::new();
        let owner_a = falling_box(&mut world_a, 50.0);
        run(&mut world_a, &mut a, &hub, 0.2);
        assert!(simulation_running(&a) && !simulation_running(&b));
        assert_eq!(simulated_counts(&a), (1, 1));
        assert_eq!(simulated_counts(&b), (0, 0));

        // B has a body of its own, and A's is not B's.
        let owner_b = falling_box(&mut world_b, 50.0);
        run(&mut world_b, &mut b, &hub, 0.2);
        assert_eq!(simulated_counts(&b), (1, 1));
        let before = y(&world_a, owner_a);
        run(&mut world_b, &mut b, &hub, 0.5);
        assert_eq!(y(&world_a, owner_a), before, "A did not run while B did");
        assert!(y(&world_b, owner_b) < 50.0);
    }

    fn physics_threads() -> usize {
        editor_task_queue::thread_snapshots()
            .into_iter()
            .filter(|t| t.name == "Pulsar-Physics" && t.owner == "physics_plugin")
            .count()
    }

    #[test]
    fn a_frame_of_a_paused_game_is_waited_for_no_longer_than_it_takes() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        falling_box(&mut world, 10.0);
        run(&mut world, &mut state, &hub, 0.2);
        let started = Instant::now();
        for _ in 0..10 {
            tick_live_components(&mut world, &hub, 0.0, 1, &mut state);
            wait_idle(&state);
        }
        assert!(simulation_running(&state));
        // It gives up on a frame after ten seconds.
        assert!(started.elapsed() < Duration::from_secs(5));
    }

    #[test]
    fn ending_the_session_joins_the_simulation_thread() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        falling_box(&mut world, 10.0);
        run(&mut world, &mut state, &hub, 0.2);
        assert!(simulation_running(&state));

        pulsar_world_registry::end_session(&mut world, &hub, &mut state);
        assert!(!simulation_running(&state), "the resource is gone");
        assert_eq!(state.scope().resource_count(), 0);
        assert_eq!(simulated_counts(&state), (0, 0));
    }

    #[test]
    fn the_last_component_ends_the_thread_and_the_next_one_restarts_it() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let owner = object(&mut world, [0.0, 10.0, 0.0]);
        let collider = attach(&mut world, owner, ColliderComponent::default());
        let body = attach(&mut world, owner, RigidBodyComponent::default());
        run(&mut world, &mut state, &hub, 0.2);
        assert!(simulation_running(&state));

        // One component left: the simulation stays.
        world.remove::<RigidBodyComponent>(body);
        run(&mut world, &mut state, &hub, 0.1);
        assert!(simulation_running(&state));

        // The last one ends: the thread is stopped and joined.
        world.remove::<ColliderComponent>(collider);
        run(&mut world, &mut state, &hub, 0.1);
        assert!(!simulation_running(&state));
        assert_eq!(simulated_counts(&state), (0, 0));

        // A new first begin_play starts a new one.
        let again = falling_box(&mut world, 20.0);
        run(&mut world, &mut state, &hub, 0.3);
        assert!(simulation_running(&state));
        assert_eq!(simulated_counts(&state), (1, 1));
        assert!(y(&world, again) < 20.0, "the restarted simulation moves it");
        let _ = physics_threads();
    }
}
