//! A kinematic capsule mover (player or NPC) with step and slope handling.

use std::collections::{HashMap, HashSet};

use engine_class_derive::{engine_class, world_component};
use glam::DVec3;
use physics_api::world::Filter;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_treads::soft::{Foot, ICE};
use pulsar_treads::strides::{Build, Strides, Went};
use pulsar_treads::Tread;
use pulsar_world_registry::pulsar_scene_model::attachments::ComponentOwner;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;
use pulsar_world_registry::pulsar_scene_model::motion::{ensure_can_move, Drawn, Mirrored, Stance};
use pulsar_world_registry::pulsar_scene_model::piloted::{
    Gait, Orders, Piloted, Stand, Step, STEP_SECONDS,
};
use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, Transform};
use rapier3d::control::{
    CharacterAutostep, CharacterCollision, CharacterLength, KinematicCharacterController,
};
use rapier3d::parry::query::{DefaultQueryDispatcher, ShapeCastOptions};
use rapier3d::pipeline::QueryFilter;
use rapier3d::prelude::*;

use crate::asked::Asked;
use crate::assets::material::SurfaceType;
use crate::behavior::{
    read_rows, say_rejected, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched, WriteCtx,
};
use crate::declare_events;
use crate::grids::{self, Crossed};
use crate::ground::Ride;
use crate::groups::DEFAULT_LAYER;
use crate::hierarchy::place_of;
use crate::math::{metres, single, vector, At, StableMap};
use crate::sim::{ColliderInfo, Sim};
use crate::space::{is_bone, is_bone_of, is_in, Group};
use crate::sweep::Sweeps;
use pulsar_solids::{Crossing, Passage};

/// The class name scripts and level files use.
pub const CHARACTER_CONTROLLER_CLASS_NAME: &str = "CharacterControllerComponent";

#[engine_class(
    category = "Physics",
    clone,
    debug,
    serialize,
    deserialize,
    version = 2
)]
#[category("Capsule", category_color = "#FF6B6B")]
#[category("Movement", category_color = "#F4C542")]
#[category("Water", category_color = "#4A90D9")]
#[category("Motion", category_color = "#4ECDC4")]
#[serde(default)]
pub struct CharacterControllerComponent {
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Capsule")]
    pub radius: f32,
    /// Total height including both caps. While it changes the feet and the
    /// object's origin stay where they are: the capsule gets shorter from the
    /// top, and grows back once there is room above it (see `capsule_height`).
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Capsule")]
    pub height: f32,
    /// The object's origin is where its feet are, as for a mesh modelled
    /// standing on its origin, so the capsule is above it. Off: the origin is
    /// the middle of the capsule.
    #[property(category = "Capsule")]
    #[added(in = 2)]
    pub feet_at_origin: bool,
    /// Gap kept between the capsule and surfaces.
    #[property(min = 0.0, max = 1.0, step = 0.001, category = "Capsule")]
    pub skin_width: f32,
    /// Tallest ledge it walks up without jumping.
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub step_height: f32,
    /// Steepest slope, in degrees, it can walk up.
    #[property(min = 0.0, max = 89.0, step = 0.5, category = "Movement")]
    pub slope_limit_degrees: f32,
    /// Distance below its feet it still counts as grounded and snaps down.
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub snap_to_ground: f32,
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub gravity_scale: f32,
    /// A layer of the project's collision layers (Project Settings, Physics),
    /// which decides what it walks into and what hits it.
    #[property(category = "Capsule")]
    pub layer: String,
    /// Is not stopped by other controllers that have this set too: something
    /// else keeps them apart, as an NPC plugin does those of a crowd. Everything
    /// else, a player's controller too, still stops it.
    #[property(category = "Capsule")]
    pub in_crowd: bool,
    /// Pushes dynamic bodies it walks into.
    #[property(category = "Movement")]
    pub push_dynamic_bodies: bool,
    /// Kilograms the controller pushes with: a body much lighter than this
    /// takes the character's speed, a heavier one shares it.
    #[property(min = 0.0, max = 100000.0, step = 1.0, category = "Movement")]
    pub mass: f32,
    /// The most force, in newtons, it pushes a body with. A body whose
    /// friction holds more than this does not move, and one that does move
    /// gains speed by its mass, so a heavy crate is slow to get going.
    #[property(min = 0.0, max = 1000000.0, step = 10.0, category = "Movement")]
    pub push_force: f32,
    /// How much it goes slower where it sinks in snow, mud or sand: 1 as a
    /// person does for the same effort, 0 not at all.
    #[property(min = 0.0, max = 10.0, step = 0.1, category = "Movement")]
    pub slowed_by_soft_ground: f32,
    /// How much it slides on ice: 1 as a person does who can only push off as
    /// hard as shoes hold there, 0 not at all.
    #[property(min = 0.0, max = 10.0, step = 0.1, category = "Movement")]
    pub slides_on_ice: f32,
    /// Swims where water reaches its chest: it goes up and down as
    /// `desired_velocity` says, and floats with its head out when that says
    /// neither. Off: it walks on the floor under water.
    #[property(category = "Water")]
    pub swims: bool,
    /// Where the controller should move in the world, in metres per second
    /// (walking over the ground; scripts write it every frame). Gravity and
    /// jumping act on `vertical_velocity`, not here.
    #[property(category = "Motion")]
    pub desired_velocity: [f32; 3],
    /// Speed away from the ground in metres per second. Gravity changes it;
    /// set it positive to jump, or to any speed at any time: the simulation
    /// takes it once and goes on from it. Zeroed while grounded and falling.
    #[property(min = -1000.0, max = 1000.0, step = 0.1, category = "Motion")]
    pub vertical_velocity: f32,
    /// Whether the controller stood on ground after its last move (written
    /// by the simulation).
    #[property(category = "Motion")]
    pub grounded: bool,
    /// How far its feet are under water, metres; 0 out of it (written by the
    /// simulation).
    #[property(min = 0.0, max = 100000.0, step = 0.1, category = "Motion")]
    pub water_depth: f32,
    /// Whether it swims (written by the simulation).
    #[property(category = "Motion")]
    pub swimming: bool,
    /// The capsule's height now (written by the simulation): `height`, or
    /// less while something overhead keeps it from growing to that.
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Motion")]
    pub capsule_height: f32,
    /// Shows the character between its moves, which are a physics step apart,
    /// so it and a camera on it move evenly at any frame rate. Its `Transform`
    /// position is then up to one step behind the capsule.
    #[property(category = "Motion")]
    pub smooth_motion: bool,
    /// It is [`Piloted`] or [`Mirrored`], and the simulation was told.
    #[serde(skip)]
    guided: bool,
    /// How its object says that it walks ([`Build`]).
    #[serde(skip)]
    walks: Option<Build>,
    /// Which `vertical_velocity` the simulation has.
    #[serde(skip)]
    asked: Asked<f32>,
    /// Where [`launch`](Self::launch) asked to throw it, until the simulation
    /// is told, m/s in the world.
    #[serde(skip)]
    launched: Option<[f32; 3]>,
    /// Where [`teleport`](Self::teleport) asked to put it, until it is there.
    #[serde(skip)]
    teleported: Option<[f32; 3]>,
}

impl Default for CharacterControllerComponent {
    fn default() -> Self {
        Self {
            radius: 0.35,
            height: 1.8,
            skin_width: 0.02,
            step_height: 0.35,
            slope_limit_degrees: 45.0,
            snap_to_ground: 0.2,
            gravity_scale: 1.0,
            layer: DEFAULT_LAYER.into(),
            in_crowd: false,
            feet_at_origin: false,
            push_dynamic_bodies: true,
            mass: 80.0,
            push_force: 600.0,
            slowed_by_soft_ground: 1.0,
            slides_on_ice: 1.0,
            swims: true,
            desired_velocity: [0.0; 3],
            vertical_velocity: 0.0,
            grounded: false,
            water_depth: 0.0,
            swimming: false,
            capsule_height: 1.8,
            smooth_motion: false,
            guided: false,
            walks: None,
            asked: Asked::default(),
            launched: None,
            teleported: None,
        }
    }
}

impl CharacterControllerComponent {
    /// The capsule it asks for.
    /// How far below its object's origin the feet of a controller that stands
    /// `height` tall are.
    fn feet_below_origin(&self, height: f32) -> f32 {
        if self.feet_at_origin {
            0.0
        } else {
            height * 0.5
        }
    }

    fn capsule(&self) -> Size {
        let radius = self.radius.max(0.01);
        Size {
            radius,
            height: self.height.max(2.0 * radius),
        }
    }
}

/// A capsule's size: the height includes both caps.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Size {
    radius: f32,
    height: f32,
}

impl Size {
    /// Half the straight part between the caps.
    fn half_cylinder(&self) -> f32 {
        self.height * 0.5 - self.radius
    }

    /// The capsule standing on the point `feet` below the object's origin, as
    /// its body has it: +Y is up.
    fn standing(&self, feet: f32) -> Capsule {
        let low = Vector::Y * (self.radius - feet);
        Capsule::new(
            low,
            low + Vector::Y * (2.0 * self.half_cylinder()),
            self.radius,
        )
    }
}

#[world_component]
impl CharacterControllerComponent {}

#[pulsar_scenedb::component_methods]
impl CharacterControllerComponent {
    /// Throw it: at `x`, `y`, `z` metres per second in the world (y up). The
    /// upward part replaces its vertical speed, and the rest carries it along,
    /// on top of where it walks, until it lands. With nothing upward one that
    /// stands on ground is not thrown. One that a player controls over the
    /// network, or that another machine moves, is not thrown.
    #[reflect_method(category = "Movement")]
    fn launch(&mut self, x: f32, y: f32, z: f32) {
        if [x, y, z].iter().all(|v| v.is_finite()) {
            self.launched = Some([x, y, z]);
        }
    }

    /// Put its object at `x`, `y`, `z` in the world at once, with no speed
    /// left: it does not collide with what is between. Nothing happens to an
    /// object that may not move.
    #[reflect_method(category = "Movement")]
    fn teleport(&mut self, x: f32, y: f32, z: f32) {
        if [x, y, z].iter().all(|v| v.is_finite()) {
            self.teleported = Some([x, y, z]);
        }
    }
}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// The controller landed on ground.
    pub const GROUNDED = (CHARACTER_CONTROLLER_CLASS_NAME, "grounded");
    /// The controller left the ground (walked off, jumped).
    pub const AIRBORNE = (CHARACTER_CONTROLLER_CLASS_NAME, "airborne");
}

impl CharacterControllerComponent {
    fn controller(&self, up: Vector) -> KinematicCharacterController {
        KinematicCharacterController {
            up,
            offset: CharacterLength::Absolute(self.skin_width.max(0.001)),
            slide: true,
            autostep: (self.step_height > 0.0).then(|| CharacterAutostep {
                max_height: CharacterLength::Absolute(self.step_height),
                min_width: CharacterLength::Absolute((self.radius * 0.5).max(0.01)),
                // A body it pushes is not climbed onto.
                include_dynamic_bodies: !self.push_dynamic_bodies,
            }),
            max_slope_climb_angle: self.slope_limit_degrees.to_radians(),
            min_slope_slide_angle: self.slope_limit_degrees.to_radians(),
            snap_to_ground: (self.snap_to_ground > 0.0)
                .then_some(CharacterLength::Absolute(self.snap_to_ground)),
            ..KinematicCharacterController::default()
        }
    }
}

/// What the simulation thread remembers about one controller. `cfg` is the
/// working copy the per-run movement reads (no `World` there); every edit in
/// SceneDB replaces it.
struct Tracked {
    owner: Entity,
    collider: ColliderHandle,
    cfg: CharacterControllerComponent,
    /// The capsule it has now: what `cfg` asks for, or the last one while
    /// that does not fit.
    capsule: Size,
    /// The height it started with: how tall it stands.
    stands: f32,
    /// How far below the object's origin its feet are
    /// ([`CharacterControllerComponent::feet_below_origin`] of `stands`). A
    /// change of size keeps it, so the object (its mesh, its camera) does not
    /// jump when the capsule gets shorter.
    feet: f32,
    /// How it is turned from standing level in the level ([`Stance`]).
    stance: Rotation,
    /// The grid it was last shown in, and how that was turned then: what is
    /// asked of it in the world's axes was said from that.
    seen: Option<(Group, Rotation)>,
    /// Vertical speed the simulation carries between runs.
    vertical: f32,
    /// The last speed it was asked to have ([`Asked::number`]).
    heard: u64,
    grounded: bool,
    /// The vertical speed of its last move, before what it landed on took it.
    fell: f32,
    /// How far its feet were under water in its last move, and whether it swam.
    water_depth: f32,
    swimming: bool,
    /// How deep its feet sink in soft ground, metres.
    sinks: f32,
    /// How fast it went over the ground in its last move, and whether that was
    /// a slide on ice.
    glide: Vector,
    slides: bool,
    /// The kinematic body it stood on after its last move.
    platform: Option<RigidBodyHandle>,
    /// Where it was then, in the world: put elsewhere, it stands there no more.
    stood: DVec3,
    /// How fast what it jumped or fell off took it along, m/s.
    drift: Vector,
    pilot: Option<Pilot>,
    /// Another machine moves it ([`Mirrored`]), this fast.
    mirrored: Option<[f32; 3]>,
    /// Where the scene last put it, in the world.
    told: Option<At>,
    /// [`CharacterControllerComponent::smooth_motion`]: the last move to
    /// show it along; `None` when it was put somewhere since, goes with
    /// moving ground, or is not smoothed.
    stride: Option<Stride>,
    /// It went through a passage while being asked to walk this way, turned
    /// like this: asked the same again, from before whoever asks heard of it,
    /// it walks on as it came out.
    through: Option<(Vector, Rotation)>,
    /// The object was last shown short of where its capsule is.
    behind: bool,
    /// When its feet come down.
    strides: Strides,
    /// What its animation has taken it and no run has walked (root motion),
    /// in the world's axes. A piloted one has it in its steps instead.
    drawn: Vector,
}

/// Where a controller was shown before and after its last move, in the world,
/// and the seconds of steps that move covered.
#[derive(Clone, Copy)]
struct Stride {
    from: DVec3,
    to: DVec3,
    seconds: f32,
}

impl Stride {
    /// Where to show it when the frame reaches `part` (0 to 1) into the next
    /// step of `step` seconds: one step behind the capsule's time, as a
    /// smoothed rigid body is.
    fn at(&self, part: f32, step: f32) -> DVec3 {
        let along = 1.0 - (1.0 - part) * step / self.seconds.max(step);
        self.from.lerp(self.to, f64::from(along.clamp(0.0, 1.0)))
    }
}

/// How fast a controller turns to a new up, radians per second.
const TURNS: f32 = 3.0;
/// A smaller turn than this waits until there is more of it, radians.
const LEAST_TURN: f32 = 1.0e-5;
/// The cosine of the lean below which a body is upright: a thousandth of a radian.
const STRAIGHT: f32 = 0.999_999_5;

/// A controller swims where this share of its height is under water, and
/// floats at rest with this share under.
const SWIMS: f32 = 0.7;
const FLOATS: f32 = 0.85;
/// How fast it comes up, and how fast it goes the last bit, a second of the way
/// left, m/s and 1/s.
const COMES_UP: f32 = 0.6;
const SETTLES: f32 = 5.0;
/// Stroking up against something, it climbs out where that is at most this far
/// over the water, m, and gets this far over it.
const CLIMBS: f32 = 0.8;
const CLEARS: f32 = 0.15;
/// How much of the difference to the speed it swims at is gone in a second.
/// Something that falls in at 20 m/s stops after 5 m.
const WATER_SLOWS: f32 = 4.0;

impl Tracked {
    fn up(&self) -> Vector {
        self.stance * Vector::Y
    }
}

/// The water a controller is in.
struct Afloat {
    /// How far its feet are under the surface.
    depth: f32,
    swims: bool,
    flow: Vector,
}

/// The water a controller at `position` is in, if any.
fn water(sim: &Sim, t: &Tracked, group: Group, position: &Pose) -> Option<Afloat> {
    // The scene's waters are not in a grid.
    if sim.floating.waters.is_empty() || group.is_grid() {
        return None;
    }
    let feet = position.translation - t.up() * t.feet;
    let wet = sim.floating.waters.at(sim.space.world(group, feet))?;
    let depth = wet.depth as f32;
    (depth > 0.0).then(|| Afloat {
        depth,
        swims: t.cfg.swims && depth > SWIMS * t.capsule.height,
        flow: single(wet.flow),
    })
}

/// How long it takes to go as slow as the ground makes it, seconds: about half a
/// step, for a foot sinks and the next stands on firmer ground.
const WADES: f32 = 0.3;

/// What a shoe holds on dry ground, as a share of the weight on it.
const SHOE: f32 = 0.8;

/// What `velocity` over the ground becomes in snow, mud or sand, and on ice.
fn waded(
    sim: &Sim,
    t: &mut Tracked,
    group: Group,
    position: &Pose,
    (velocity, seconds): (Vector, f32),
) -> Vector {
    t.slides = false;
    // The scene's ground is not in a grid.
    if sim.soft.is_empty() || group.is_grid() {
        t.sinks = 0.0;
        return velocity;
    }
    let mut slides = None;
    if t.grounded {
        let feet = position.translation - t.up() * t.feet;
        let build = t.cfg.walks.unwrap_or(Build::of_height(t.stands));
        let weight = t.cfg.mass * t.cfg.gravity_scale * sim.pull_at(group, feet).length();
        // A foot is round at both ends.
        let pressure = weight / (build.foot[0] * build.foot[1] * std::f32::consts::FRAC_PI_4);
        let foot = Foot {
            place: sim.space.world(group, feet),
            normal: sim.space.out_axes(group, t.up()),
            pascals: pressure,
        };
        let filter = Filter {
            ignore: &[t.owner],
            ..Filter::default()
        };
        let is_open = || sim.shown().is_open(foot.place, foot.normal, &filter);
        if let Some(soft) = sim.soft.at(&foot, &is_open) {
            t.sinks += (soft.sinks - t.sinks) * (1.0 - (-seconds / WADES).exp());
            slides = (soft.surface == ICE && t.cfg.slides_on_ice > 0.0)
                .then(|| soft.grip * SHOE * weight / t.cfg.mass / t.cfg.slides_on_ice);
        }
    }
    let wanted = velocity * pulsar_treads::soft::walks(t.sinks * t.cfg.slowed_by_soft_ground);
    let Some(most) = slides else {
        return wanted;
    };
    // It can only push off, turn and stop as hard as its shoes hold.
    t.slides = true;
    t.glide + (wanted - t.glide).clamp_length_max(most * seconds)
}

/// The vertical speed after `seconds` of swimming, `now` before, for one that
/// wants to go up at `wanted`. It does not get higher than it floats.
fn swum(t: &Tracked, depth: f32, now: f32, wanted: f32, seconds: f32) -> f32 {
    let highest = (depth - FLOATS * t.capsule.height) * SETTLES;
    let target = if wanted == 0.0 {
        highest.clamp(-COMES_UP, COMES_UP)
    } else {
        wanted.min(highest)
    };
    target + (now - target) * (-WATER_SLOWS * seconds).exp()
}

/// How high over a swimmer's feet the ground is that it has in front of it, going
/// along `ahead`, if it can stand there and it is at most `most` up.
fn ledge(
    t: &Tracked,
    queries: &QueryPipeline<'_>,
    position: &Pose,
    ahead: Vector,
    most: f32,
) -> Option<f32> {
    let above = Pose::from_parts(
        position.translation + t.up() * most + ahead * (2.0 * t.capsule.radius),
        position.rotation,
    );
    let shape = t.capsule.standing(t.feet);
    let options = ShapeCastOptions {
        max_time_of_impact: most,
        ..ShapeCastOptions::default()
    };
    let (_, hit) = queries.cast_shape(&above, -t.up(), &shape, options)?;
    let level = t.cfg.slope_limit_degrees.to_radians().cos();
    let stands = hit.time_of_impact > 0.0 && hit.normal1.dot(t.up()) > level;
    stands.then_some(most - hit.time_of_impact)
}

/// The turn from `up` toward where gravity says up is at `at` (world), by at
/// most `most` radians; none where nothing pulls or it is there. `up` and the
/// turn are in the axes of `group`.
fn turn_up(sim: &Sim, group: Group, up: Vector, at: DVec3, most: f32) -> Option<Rotation> {
    let target = if group.is_grid() {
        let point = sim.space.local(group, at);
        (-sim.pull_at(group, point)).try_normalize()?
    } else {
        single(sim.gravity.up(at)?)
    };
    let axis = up.cross(target);
    let angle = axis.length().atan2(up.dot(target));
    if angle < LEAST_TURN {
        return None;
    }
    // Any way round when it is upside down.
    let axis = axis
        .try_normalize()
        .unwrap_or_else(|| up.any_orthonormal_vector());
    Some(Rotation::from_axis_angle(axis, angle.min(most)))
}

/// Turn a controller at `position` toward the up there.
fn stand_up(sim: &Sim, t: &mut Tracked, group: Group, position: &mut Pose, most: f32) {
    let at = sim.space.world(group, position.translation);
    if let Some(turn) = turn_up(sim, group, t.up(), at, most) {
        t.stance = (turn * t.stance).normalize();
        position.rotation = (turn * position.rotation).normalize();
    }
}

/// Puts the body of a controller upright where it does not stand as that does:
/// whoever put it somewhere turned it as its object is.
fn straighten(t: &Tracked, position: &mut Pose) {
    let is = position.rotation * Vector::Y;
    if is.dot(t.up()) < STRAIGHT {
        let turn = Rotation::from_rotation_arc(is.normalize(), t.up());
        position.rotation = (turn * position.rotation).normalize();
    }
}

/// `at`, turned so that its own +Y is `up`.
fn upright(at: At, up: Vector) -> At {
    let turn = Rotation::from_rotation_arc((at.rotation * Vector::Y).normalize(), up);
    At {
        rotation: (turn * at.rotation).normalize(),
        ..at
    }
}

/// A controller that moves by the steps of a player over the network
/// ([`Piloted`]), and by nothing else.
#[derive(Default)]
struct Pilot {
    orders: Orders,
    /// The newest step it took: those up to it are taken again.
    newest: u32,
    /// Its speed over the ground, x and z as if it stood level.
    velocity: [f32; 2],
    /// Where it is shown, seen from where it is: after it went back it is
    /// brought there smoothly.
    offset: Vector,
}

/// Half of the way to where it is after this long.
const OFFSET_HALF_LIFE: f32 = 0.1;
/// Further than this, in metres, it is there at once.
const FARTHEST_OFFSET: f32 = 3.0;

impl Pilot {
    fn follow(&mut self, orders: Orders) {
        self.orders.branch = orders.branch;
        if orders.back_to.is_some() {
            self.orders.back_to = orders.back_to;
            self.orders.steps.clear();
        }
        self.orders.steps.extend(orders.steps);
    }

    /// It was at `before`, and that was wrong: it is at `now`.
    fn moved_back(&mut self, before: Vector, now: Vector) {
        self.offset += before - now;
        if self.offset.length() > FARTHEST_OFFSET {
            self.offset = Vector::ZERO;
        }
    }

    fn settle(&mut self, seconds: f32) {
        self.offset *= 0.5_f32.powf(seconds / OFFSET_HALF_LIFE);
        if self.offset.length() < 0.001 {
            self.offset = Vector::ZERO;
        }
    }
}

/// What the game thread tells the simulation.
struct News {
    rows: Option<Rows<CharacterControllerComponent>>,
    /// The objects that are piloted, all of them, and what each does.
    piloted: Vec<(Entity, Orders)>,
    /// The controllers that another machine moves, all of them, and where those
    /// are whose objects are under others: these may take them along.
    mirrored: HashMap<Entity, (Mirrored, Option<At>)>,
    /// The controllers whose objects walk otherwise than before.
    walks: Vec<(Entity, Option<Build>)>,
    /// How far animations took controllers that nothing pilots since the last
    /// time, in the world's axes ([`Drawn`]).
    drawn: HashMap<Entity, Vector>,
}

/// The most that waits to be walked, metres ([`Drawn`] has the same bound).
const MOST_DRAWN: f32 = 5.0;

/// Mark the objects a controller walks with [`Drawn`], so that what animates
/// them leaves the way to it, and take what waits there. A piloted one keeps
/// it: what makes its steps takes it into them.
fn take_drawn(world: &mut World, walked: &HashSet<Entity>) -> HashMap<Entity, Vector> {
    let stale: Vec<Entity> = world
        .query::<&Drawn>()
        .map(|(object, _)| object)
        .filter(|object| !walked.contains(object))
        .collect();
    for object in stale {
        world.remove::<Drawn>(object);
    }
    let mut taken = HashMap::new();
    for &object in walked {
        let piloted = world.get::<Piloted>(object).is_some();
        if world.get::<Drawn>(object).is_none() {
            world.insert(object, Drawn::default());
        } else if !piloted {
            let by = world.get_mut::<Drawn>(object).map(|mut drawn| drawn.take());
            if let Some(by) = by.filter(|&by| by != Default::default()) {
                taken.insert(object, vector(by.to_array()));
            }
        }
    }
    taken
}

#[derive(Default)]
struct State {
    controllers: StableMap<Entity, Tracked>,
    /// Where each stood-on platform was before the first step of this run.
    platform_starts: HashMap<RigidBodyHandle, Pose>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let mut rows = read_rows::<CharacterControllerComponent>(world, touched, |_| true);
    for row in rows.iter_mut().flat_map(|rows| &mut rows.upsert) {
        if let Some((place, _)) = place_of(world, row.owner) {
            row.transform = place;
        }
        take_asks(world, row);
        reject_velocities(world, row);
        row.cfg.walks = world.get::<Build>(row.owner).copied();
        if row.cfg.asked.note(row.cfg.vertical_velocity) {
            if let Some(mut held) = world.get_mut::<CharacterControllerComponent>(row.instance) {
                held.asked = row.cfg.asked;
            }
        }
    }
    if let Some(rows) = &mut rows {
        rows.reject_unplaceable(world);
        rows.upsert.retain(|row| {
            let sized = row.cfg.radius.is_finite() && row.cfg.height.is_finite();
            if !sized {
                say_rejected(
                    world,
                    row.owner,
                    "its character controller radius or height is not finite",
                );
            }
            sized
        });
    }
    #[expect(
        clippy::needless_collect,
        reason = "the query borrows the world the orders are taken from"
    )]
    let piloted: Vec<Entity> = world.query::<&Piloted>().map(|(owner, _)| owner).collect();
    let orders = piloted.into_iter().filter_map(|owner| {
        let mut piloted = world.get_mut::<Piloted>(owner)?;
        Some((owner, piloted.take_orders()))
    });
    let piloted: Vec<(Entity, Orders)> = orders.collect();
    let mut mirrored = HashMap::new();
    let mut changed = Vec::new();
    let mut walked = HashSet::new();
    let controllers = world.query::<(&CharacterControllerComponent, &ComponentOwner)>();
    for (instance, (controller, link)) in controllers {
        let owner = link.entity();
        let theirs = world.get::<Mirrored>(owner);
        if theirs.is_none() && link.is_enabled() {
            walked.insert(owner);
        }
        mirrored.extend(theirs.map(|theirs| {
            let taken = world.parent_of(owner).is_some();
            let place = taken.then(|| world_transform_of(world, owner)).flatten();
            (owner, (*theirs, place.map(|place| At::of(&place))))
        }));
        let guided = theirs.is_some() || world.get::<Piloted>(owner).is_some();
        let walks = world.get::<Build>(owner).copied();
        if (controller.guided, controller.walks) != (guided, walks) {
            changed.push((instance, guided, walks));
        }
    }
    for &(instance, guided, walks) in &changed {
        if let Some(mut controller) = world.get_mut::<CharacterControllerComponent>(instance) {
            (controller.guided, controller.walks) = (guided, walks);
        }
    }
    let drawn = take_drawn(world, &walked);
    if rows.is_none()
        && piloted.is_empty()
        && mirrored.is_empty()
        && changed.is_empty()
        && drawn.is_empty()
    {
        return None;
    }
    let walks = changed
        .into_iter()
        .map(|(instance, _, walks)| (instance, walks));
    Some(Box::new(News {
        rows,
        piloted,
        mirrored,
        walks: walks.collect(),
        drawn,
    }))
}

/// A velocity that is not finite is not taken: the component gets back the
/// vertical speed it had, and walks nowhere.
fn reject_velocities(world: &mut World, row: &mut Row<CharacterControllerComponent>) {
    let walks = row.cfg.desired_velocity.iter().all(|v| v.is_finite());
    let falls = row.cfg.vertical_velocity.is_finite();
    if walks && falls {
        return;
    }
    say_rejected(
        world,
        row.owner,
        "a character controller velocity is not finite",
    );
    if !walks {
        row.cfg.desired_velocity = [0.0; 3];
    }
    if !falls {
        row.cfg.vertical_velocity = row.cfg.asked.known().unwrap_or(0.0);
    }
    if let Some(mut held) = world.get_mut::<CharacterControllerComponent>(row.instance) {
        held.desired_velocity = row.cfg.desired_velocity;
        held.vertical_velocity = row.cfg.vertical_velocity;
    }
}

/// A `launch` and a `teleport` are asked once: they go to the simulation with
/// this row and leave the component. A teleport moves the object here.
fn take_asks(world: &mut World, row: &mut Row<CharacterControllerComponent>) {
    if row.cfg.launched.is_none() && row.cfg.teleported.is_none() {
        return;
    }
    if let Some(mut held) = world.get_mut::<CharacterControllerComponent>(row.instance) {
        (held.launched, held.teleported) = (None, None);
    }
    let Some(to) = row.cfg.teleported else {
        return;
    };
    if ensure_can_move(world, row.owner).is_err() {
        row.cfg.teleported = None;
        return;
    }
    if let Some(mut transform) = world.get_mut::<Transform>(row.owner) {
        let value = transform.get_mut();
        value.position = to.map(f64::from);
        row.transform = *value;
        row.moved = true;
    }
}

/// What a `teleport` and a `launch` do to a controller the simulation has.
fn thrown(sim: &Sim, t: &mut Tracked, row: &CharacterControllerComponent) {
    if row.teleported.is_some() {
        (t.vertical, t.drift) = (0.0, Vector::ZERO);
        (t.grounded, t.platform) = (false, None);
    }
    let Some(velocity) = row.launched else {
        return;
    };
    if t.pilot.is_some() || t.mirrored.is_some() {
        return;
    }
    let body = sim.owner_body.get(&t.owner).copied();
    let group = body.map_or(Group::HOME, |body| group_of(sim, body));
    let velocity = sim.space.into_axes(group, vector(velocity));
    let upward = velocity.dot(t.up());
    if t.grounded && upward <= 0.0 {
        return;
    }
    t.vertical = upward;
    t.drift = velocity - t.up() * upward;
    (t.grounded, t.platform) = (false, None);
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(t) = state.controllers.remove(&instance) {
        sim.forget_info(t.collider);
        sim.colliders
            .remove(t.collider, &mut sim.islands, &mut sim.bodies, true);
        sim.remove_body(t.owner);
    }
}

/// Marks the collider of a controller that is `in_crowd` (`user_data`).
const CROWD: u128 = 2;

/// Put the capsule on its layer, and in or out of the crowd.
fn dress(sim: &mut Sim, t: &Tracked) {
    let layer = &t.cfg.layer;
    if !sim.layers.knows(layer) {
        sim.problems.layer(layer, sim.layers.on());
    }
    let groups = sim.layers.groups(layer);
    if let Some(collider) = sim.colliders.get_mut(t.collider) {
        collider.set_collision_groups(groups);
        collider.user_data &= !CROWD;
        if t.cfg.in_crowd {
            collider.user_data |= CROWD;
        }
    }
}

fn settle(sim: &mut Sim) {
    if sim.refresh {
        sim.with_state::<State, _>(|state, sim| {
            state.controllers.values().for_each(|t| dress(sim, t));
        });
    }
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(news) = part.downcast::<News>() else {
        return;
    };
    if let Some(rows) = news.rows {
        apply_rows(sim, rows);
    }
    let (mirrored, walks) = (news.mirrored, news.walks);
    let mut piloted: HashMap<Entity, Orders> = news.piloted.into_iter().collect();
    sim.with_state::<State, _>(|state, sim| {
        for (instance, walks) in walks {
            if let Some(t) = state.controllers.get_mut(&instance) {
                t.cfg.walks = walks;
            }
        }
        for t in state.controllers.values_mut() {
            match piloted.remove(&t.owner) {
                Some(orders) => t.pilot.get_or_insert_default().follow(orders),
                None => t.pilot = None,
            }
            let mirrored = mirrored.get(&t.owner);
            t.mirrored = mirrored.map(|(mirrored, _)| mirrored.velocity);
            if let Some(&by) = news.drawn.get(&t.owner) {
                t.drawn = (t.drawn + by).clamp_length_max(MOST_DRAWN);
            }
            let place = mirrored.and_then(|(_, place)| *place);
            if let Some(at) =
                place.filter(|at| t.told.map(|told| told.position) != Some(at.position))
            {
                put(sim, t, at);
            }
        }
    });
}

/// The scene has a controller at `at` now.
fn put(sim: &mut Sim, t: &mut Tracked, at: At) {
    t.told = Some(at);
    let body = sim.owner_body.get(&t.owner).copied();
    let group = body.map_or(Group::HOME, |body| group_of(sim, body));
    let turn = turn_up(sim, group, t.up(), at.position, f32::MAX);
    if let Some(turn) = turn {
        t.stance = (turn * t.stance).normalize();
    }
    if let Some(body) = body {
        sim.put(body, &upright(at, sim.space.out_axes(group, t.up())));
        sim.grids.unsettle(body);
    }
    if let Some(pilot) = &mut t.pilot {
        pilot.offset = Vector::ZERO;
    }
    // Not shown on the way there.
    t.stride = None;
}

fn apply_rows(sim: &mut Sim, rows: Rows<CharacterControllerComponent>) {
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: HashSet<Entity> = rows.upsert.iter().map(|r| r.instance).collect();
            let stale: Vec<Entity> = state
                .controllers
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
            if let Some(t) = state.controllers.get_mut(&row.instance) {
                if row.moved {
                    put(sim, t, At::of(&row.transform));
                }
                if row.cfg.asked.number() != t.heard {
                    t.vertical = row.cfg.vertical_velocity;
                    t.heard = row.cfg.asked.number();
                }
                thrown(sim, t, &row.cfg);
                // A new size is taken by the next run, where it fits.
                let before = std::mem::replace(&mut t.cfg, row.cfg);
                if before.layer != t.cfg.layer || before.in_crowd != t.cfg.in_crowd {
                    dress(sim, t);
                }
                if before.feet_at_origin != t.cfg.feet_at_origin {
                    t.feet = t.cfg.feet_below_origin(t.stands);
                    set_capsule(sim, t, t.capsule);
                }
                continue;
            }
            // One body per object.
            if sim.owner_body.contains_key(&row.owner) {
                continue;
            }
            let at = At::of(&row.transform);
            // Outside every grid at first: the grids take it from there.
            let stance = turn_up(sim, Group::HOME, Vector::Y, at.position, f32::MAX);
            let stance = stance.unwrap_or(Rotation::IDENTITY);
            let up = stance * Vector::Y;
            let body = RigidBodyBuilder::kinematic_position_based().build();
            let body = sim.insert_body(row.owner, &upright(at, up), body);
            sim.walking.insert(body, up * row.cfg.vertical_velocity);
            let capsule = row.cfg.capsule();
            let feet = row.cfg.feet_below_origin(capsule.height);
            let collider = ColliderBuilder::new(SharedShape::new(capsule.standing(feet)))
                .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS)
                .build();
            let handle = sim
                .colliders
                .insert_with_parent(collider, body, &mut sim.bodies);
            sim.collider_info.insert(
                handle,
                ColliderInfo {
                    instance: row.instance,
                    owner: row.owner,
                    sensor: false,
                    surface: SurfaceType::Default,
                },
            );
            let mut tracked = Tracked {
                owner: row.owner,
                collider: handle,
                capsule,
                stands: capsule.height,
                feet,
                stance,
                vertical: row.cfg.vertical_velocity,
                heard: row.cfg.asked.number(),
                grounded: row.cfg.grounded,
                fell: 0.0,
                water_depth: 0.0,
                swimming: false,
                sinks: 0.0,
                glide: Vector::ZERO,
                slides: false,
                platform: None,
                stood: DVec3::ZERO,
                seen: None,
                drift: Vector::ZERO,
                pilot: None,
                mirrored: None,
                told: Some(at),
                drawn: Vector::ZERO,
                stride: None,
                through: None,
                behind: false,
                strides: Strides::default(),
                cfg: row.cfg.clone(),
            };
            dress(sim, &tracked);
            thrown(sim, &mut tracked, &row.cfg);
            state.controllers.insert(row.instance, tracked);
        }
    });
}

/// What the controller of `body`, in `group`, can meet there: not its own bones
/// or what it carries.
fn met_by(
    sim: &Sim,
    t: &Tracked,
    body: RigidBodyHandle,
    group: Group,
) -> impl Fn(ColliderHandle, &Collider) -> bool + use<> {
    let passed = if t.cfg.in_crowd { CROWD } else { 0 };
    let owner = t.owner;
    let carried = sim.borne.with(body);
    move |_, collider| {
        is_in(collider, group)
            && collider.user_data & passed == 0
            && !is_bone_of(collider, owner)
            && !collider.parent().is_some_and(|on| carried.contains(&on))
    }
}

/// What stops a controller: the solid colliders its layer collides with.
/// Triggers are walked through, not into.
fn walls<'a>(
    sim: &Sim,
    t: &Tracked,
    body: RigidBodyHandle,
    here: &'a dyn Fn(ColliderHandle, &Collider) -> bool,
) -> QueryFilter<'a> {
    let groups = sim
        .colliders
        .get(t.collider)
        .map_or_else(InteractionGroups::all, Collider::collision_groups);
    QueryFilter {
        // Its own ragdoll's bones are not in its way, nor what it carries.
        predicate: (t.cfg.in_crowd
            || !sim.space.is_simple()
            || !sim.borne.is_empty()
            || sim.bone_owners.contains_key(&t.owner))
        .then_some(here),
        ..QueryFilter::default()
            .exclude_rigid_body(body)
            .exclude_sensors()
            .groups(groups)
    }
}

fn group_of(sim: &Sim, body: RigidBodyHandle) -> Group {
    sim.bodies
        .get(body)
        .map_or(Group::HOME, |body| Group::of(body.user_data))
}

/// Give a controller at `position` the capsule `wanted`, if that fits there.
/// A smaller one always does; a taller one needs the room above (it is asked
/// again every run until there is), so a character stays low under a ceiling.
fn resize(sim: &mut Sim, t: &mut Tracked, handle: RigidBodyHandle, position: &Pose, wanted: Size) {
    if wanted == t.capsule {
        return;
    }
    if wanted.radius > t.capsule.radius || wanted.height > t.capsule.height {
        // What it stands on and leans against is not in the way: the sides
        // and the feet are tested in by the gap the controller keeps.
        let gap = t.cfg.skin_width.clamp(0.001, wanted.radius * 0.5);
        let mut room = wanted.standing(t.feet);
        room.radius -= gap;
        room.segment.b.y += gap;
        let dispatcher = DefaultQueryDispatcher;
        let here = met_by(sim, t, handle, group_of(sim, handle));
        let filter = walls(sim, t, handle, &here);
        let queries =
            sim.broad_phase
                .as_query_pipeline(&dispatcher, &sim.bodies, &sim.colliders, filter);
        if queries.intersect_shape(*position, &room).next().is_some() {
            return;
        }
    }
    set_capsule(sim, t, wanted);
}

fn set_capsule(sim: &mut Sim, t: &mut Tracked, size: Size) {
    if let Some(collider) = sim.colliders.get_mut(t.collider) {
        collider.set_shape(SharedShape::new(size.standing(t.feet)));
        t.capsule = size;
    }
}

/// Push the dynamic bodies a controller walked into this run, at `velocity`
/// over ground that goes at `ground`.
///
/// Rapier's own push tops a body up to the character's speed on every run,
/// whatever its mass, so a crate of half a tonne moves like a ball. Here each
/// body gets the impulse that would bring it to the character's walking speed
/// (shared by the two masses), but never more than `push_force` over the
/// run: friction and mass then decide how far it goes. The push is along the
/// ground, at the character's side, so a box can tip and a ball rolls.
fn push(
    sim: &mut Sim,
    cfg: &CharacterControllerComponent,
    up: Vector,
    (velocity, ground): (Vector, Vector),
    hits: &[CharacterCollision],
    seconds: f32,
) {
    if cfg.mass <= 0.0 || cfg.push_force <= 0.0 || seconds <= 0.0 {
        return;
    }
    let walk = velocity.reject_from_normalized(up);
    let mut pushed: HashSet<RigidBodyHandle> = HashSet::new();
    for hit in hits {
        let Some(collider) = sim.colliders.get(hit.handle) else {
            continue;
        };
        let Some(parent) = collider.parent() else {
            continue;
        };
        let bounds = collider.compute_aabb();
        let Some(body) = sim.bodies.get_mut(parent) else {
            continue;
        };
        // Once per body, the first contact (a slide reports it again).
        if !body.is_dynamic() || !pushed.insert(parent) {
            continue;
        }
        // The hit's normal is the obstacle's, facing the character; the push
        // runs the other way.
        let normal = -hit.hit.normal1.reject_from_normalized(up);
        // Standing on it, or touching it from above: no push.
        if normal.length() < 0.3 {
            continue;
        }
        let normal = normal.normalize();
        let speed = walk.dot(normal);
        if speed <= 0.0 {
            continue;
        }
        // At the character's side, at its height clamped to the body's, half
        // way to the body's centre of mass: enough leverage to tip a box
        // without spinning a ball in place.
        let mut centre = hit.character_pos.translation;
        if cfg.feet_at_origin {
            centre += up * (cfg.height * 0.5);
        }
        let side = centre + normal * cfg.radius.max(0.01);
        let mass_centre = body.center_of_mass();
        let (middle, half) = (bounds.center().dot(up), bounds.half_extents().dot(up.abs()));
        let height = centre.dot(up).clamp(middle - half, middle + half);
        let level = mass_centre.dot(up);
        let point = side.reject_from_normalized(up) + up * (level + 0.5 * (height - level));
        let shortfall = speed - (body.velocity_at_point(point) - ground).dot(normal);
        if shortfall <= 0.0 {
            continue;
        }
        let body_mass = body.mass();
        let shared = if body_mass > 0.0 {
            body_mass * cfg.mass / (body_mass + cfg.mass)
        } else {
            cfg.mass
        };
        let impulse = (shortfall * shared).min(cfg.push_force * seconds);
        body.apply_impulse_at_point(normal * impulse, point, true);
    }
}

/// `point` of `group` as it stays while nothing moves it there: in the world,
/// or in a grid's own axes, which the world moves under it.
fn anchor(sim: &Sim, group: Group, point: Vector) -> DVec3 {
    if group.is_grid() {
        metres(point)
    } else {
        sim.space.world(group, point)
    }
}

/// Where `body` is on its way to ([`anchor`]): where it was put, if it was.
fn place(sim: &Sim, body: RigidBodyHandle) -> Option<DVec3> {
    let at = sim.bodies.get(body)?.next_position().translation;
    Some(anchor(sim, group_of(sim, body), at))
}

/// Another machine says where a mirrored controller is in the world: put it
/// there in its grid as the grid stands now, not as it stood when that was
/// read.
pub(crate) fn placed(sim: &mut Sim) {
    sim.with_state::<State, _>(|state, sim| {
        for t in state.controllers.values() {
            let (Some(_), Some(at)) = (t.mirrored, t.told) else {
                continue;
            };
            let Some(&handle) = sim.owner_body.get(&t.owner) else {
                continue;
            };
            let group = group_of(sim, handle);
            if group.is_grid() {
                let at = upright(at, sim.space.out_axes(group, t.up()));
                let pose = sim.space.pose(group, &at);
                if let Some(body) = sim.bodies.get_mut(handle) {
                    body.set_position(pose, true);
                    sim.colliders.touch_body(body);
                }
            }
        }
    });
}

/// What a controller remembers, seen from the frame it went into. All that a
/// piloted one goes on by is in its `pilot` and its `Stand`, so what it goes
/// faster by there is put into those.
fn turned_over(t: &mut Tracked, pilot: &mut Pilot, crossed: &Crossed) {
    t.stance = (crossed.turn * t.stance).normalize();
    // Its speed over the ground is said as if it stood level: turning the
    // frame leaves that as it is.
    let added = t.stance.inverse() * crossed.added;
    pilot.velocity[0] += added.x;
    pilot.velocity[1] += added.z;
    pilot.offset = crossed.turn * pilot.offset;
    t.vertical += added.y;
    t.drift = crossed.turn * t.drift;
    // Much faster than before is off the ground.
    if crossed.added.length() > 0.5 {
        t.grounded = false;
    }
    t.platform = None;
    t.stride = None;
    t.stood = DVec3::ZERO;
}

/// The controller of `handle` went into another frame outside its own steps:
/// `turn` takes a direction of the old one to the new one, `group`, and
/// `added` is what it now goes faster by there. One that was `placed` stands
/// the way of its new frame at once.
pub(crate) fn crossed(
    sim: &mut Sim,
    handle: RigidBodyHandle,
    group: Group,
    turn: Rotation,
    added: Vector,
    placed: bool,
) {
    sim.with_state::<State, _>(|state, sim| {
        let owned = |t: &&mut Tracked| sim.owner_body.get(&t.owner) == Some(&handle);
        let Some(t) = state.controllers.values_mut().find(owned) else {
            return;
        };
        let pilot = t.pilot.take();
        let piloted = pilot.is_some();
        let velocity = turn * (t.up() * t.vertical + t.drift) + added;
        if let Some(mut pilot) = pilot {
            let to = group;
            turned_over(t, &mut pilot, &Crossed { to, turn, added });
            t.pilot = Some(pilot);
        } else {
            t.stance = (turn * t.stance).normalize();
        }
        if placed {
            if let Some(position) = sim.bodies.get(handle).map(|body| *body.position()) {
                let at = sim.space.world(group, position.translation);
                if let Some(turn) = turn_up(sim, group, t.up(), at, f32::MAX) {
                    t.stance = (turn * t.stance).normalize();
                }
            }
        }
        if !piloted {
            // What was a fall or a jump goes on, seen from here. Much faster
            // than before is off the ground.
            t.vertical = velocity.dot(t.up());
            t.drift = velocity.reject_from_normalized(t.up());
            if added.length() > 0.5 {
                t.grounded = false;
            }
            t.platform = None;
            t.stride = None;
            t.stood = DVec3::ZERO;
        }
    });
}

/// Note where the platforms are before they move, and weigh on them: a raft
/// goes down under who stands on it, on that side.
fn before_step(sim: &mut Sim, _out: &mut Output) {
    sim.stands.clear();
    sim.with_state::<State, _>(|state, sim| {
        for t in state.controllers.values_mut() {
            let handle = sim.owner_body.get(&t.owner).copied();
            t.platform = t.platform.filter(|_| {
                let at = handle.and_then(|handle| place(sim, handle));
                at.is_some_and(|at| at.distance(t.stood) < 0.01)
            });
            let Some((platform, body)) = t.platform.and_then(|at| Some((at, sim.bodies.get(at)?)))
            else {
                continue;
            };
            state
                .platform_starts
                .entry(platform)
                .or_insert(*body.position());
            let stands = handle.and_then(|handle| Some((handle, sim.bodies.get(handle)?)));
            if let Some((handle, on)) = stands.filter(|_| body.is_dynamic()) {
                let at = on.position().translation;
                let weight = sim.pull_at(group_of(sim, handle), at) * t.cfg.gravity_scale;
                let feet = at - t.up() * t.feet;
                sim.push_at(platform, weight * t.cfg.mass, feet);
                sim.stands.insert(handle, platform);
            }
        }
    });
}

/// How far the platform under the point `feet` took it in this run's steps, and
/// how much of that the controller's own move adds.
///
/// Rapier carries a character by a kinematic platform's velocity now. One
/// moved by its transform reaches its target in the first step of a run and is
/// still in the rest, so after two steps or more that velocity is zero.
fn carry(body: &RigidBody, start: &Pose, feet: Vector, seconds: f32) -> (Vector, Vector) {
    let at = start.inverse_transform_point(feet);
    let moved = body.position().transform_point(at) - feet;
    let added = if body.is_kinematic() {
        body.velocity_at_point(feet) * seconds
    } else {
        Vector::ZERO
    };
    (moved, added)
}

/// Take a controller at `position` along with the ground that moves under it,
/// in the air above it too, and turn it as that turns. Returns how far.
fn go_along(sim: &Sim, t: &mut Tracked, handle: RigidBodyHandle, position: &mut Pose) -> Vector {
    let Some(motion) = sim.ground.carried(sim, handle) else {
        return Vector::ZERO;
    };
    let from = sim.space.world(group_of(sim, handle), position.translation);
    let (to, turn) = motion.carried(from);
    let (by, turn) = (single(to - from), turn.as_quat());
    position.translation += by;
    position.rotation = (turn * position.rotation).normalize();
    t.stance = (turn * t.stance).normalize();
    by
}

/// The body that moves right under a capsule standing at `position`.
fn platform_under(
    sim: &Sim,
    t: &Tracked,
    body: RigidBodyHandle,
    position: &Pose,
) -> Option<RigidBodyHandle> {
    let dispatcher = Sweeps;
    let here = met_by(sim, t, body, group_of(sim, body));
    let queries = sim.broad_phase.as_query_pipeline(
        &dispatcher,
        &sim.bodies,
        &sim.colliders,
        walls(sim, t, body, &here),
    );
    let (under, _) = queries.cast_shape(
        position,
        -t.up(),
        &t.capsule.standing(t.feet),
        ShapeCastOptions {
            max_time_of_impact: t.cfg.skin_width.max(0.001) + 0.05,
            ..ShapeCastOptions::default()
        },
    )?;
    let platform = sim.colliders.get(under)?.parent()?;
    (!sim.bodies.get(platform)?.is_fixed()).then_some(platform)
}

/// Whether ground that moves takes along what `t` stands on. A platform that is
/// moved from outside goes its own way. In a grid the grid moves all of them.
fn goes_with_ground(sim: &Sim, t: &Tracked) -> bool {
    let on = t.platform.and_then(|platform| sim.bodies.get(platform));
    on.is_none_or(|on| on.is_dynamic())
}

/// One controller's results.
struct MoveOut {
    owner: Entity,
    instance: Entity,
    position: [f64; 3],
    stance: Rotation,
    /// Where it is on ground that moves.
    ride: Option<Ride>,
    vertical: f32,
    /// [`Tracked::heard`].
    heard: u64,
    grounded: bool,
    water_depth: f32,
    swimming: bool,
    capsule_height: f32,
    /// Which time a piloted one went back, and how it stood after each step.
    stood: Option<(u32, Vec<(u32, Stand)>)>,
    /// Another machine says where it is; how fast its grid carries it, m/s.
    mirrored: Option<[f32; 3]>,
}

/// One move of a controller.
struct Walk {
    /// Metres per second; gravity and jumps come on top.
    velocity: Vector,
    /// How far what it stands on takes it.
    carried: Vector,
    /// How fast the ground it is on goes: it was taken along already.
    ground: Vector,
    /// How far its animation takes it besides (root motion).
    drawn: Vector,
    seconds: f32,
    /// It pushes what it walks into.
    pushes: bool,
}

/// How close to `up` the normal of ground is that nothing slides down or climbs
/// (cosine; 2.5 degrees).
const FLAT: f32 = 0.999;
/// How far over the ground the walk that [`held_by_flat_ground`] asks for
/// starts, so that it does not meet the ground it goes along, m.
const LIFT: f32 = 1.0e-3;

/// Whether rapier held a walk back on flat ground. A normal it finds there can
/// be shorter than 1 by a rounding (that of a turned collider is), and then it
/// takes the downward pull for a slide down a slope too gentle to slide on, and
/// drops the whole way along the ground with it.
fn held_by_flat_ground(
    up: Vector,
    desired: Vector,
    moved: Vector,
    hits: &[CharacterCollision],
) -> bool {
    let along = desired - up * desired.dot(up);
    desired.dot(up) < 0.0
        && along.length_squared() > 1.0e-10
        && !hits.is_empty()
        && hits.iter().all(|hit| hit.hit.normal1.dot(up) > FLAT)
        && moved.dot(along) < 0.9 * along.length_squared()
}

/// Whether `hit` is on ground that is on the move by itself. Rapier takes a
/// character along with it where a walk meets it, so what that walk moved says
/// nothing of having been held back, and a second one that starts over the
/// ground would leave the platform's share out.
fn on_the_move(sim: &Sim, hit: &CharacterCollision) -> bool {
    let collider = sim.colliders.get(hit.handle);
    let body = collider.and_then(|collider| sim.bodies.get(collider.parent()?));
    body.is_some_and(|body| {
        body.is_kinematic() && (body.linvel() != Vector::ZERO || body.angvel() != Vector::ZERO)
    })
}

/// How far a controller that is squeezed looks to the sides for room, m.
const ESCAPES: f32 = 4.0;

/// How far to move a controller at `position` out of the kinematic bodies that
/// moved into it (a door, a lift, a crusher): a walk only stops at what is in
/// the way of the controller's own motion. It does not go through what stands
/// still on the way; squeezed against that, it gets out to a side.
fn pushed_out(sim: &Sim, t: &Tracked, queries: QueryPipeline<'_>, position: &Pose) -> Vector {
    let shape = t.capsule.standing(t.feet);
    let skin = t.cfg.skin_width.clamp(0.001, t.capsule.radius * 0.5);
    // What it keeps its gap to does not count as in it.
    let mut room = t.capsule.standing(t.feet);
    room.radius -= skin;
    // Other controllers and animated bones move with those they are part of.
    let moves_in = |collider: &Collider| {
        !is_bone(collider)
            && collider.parent().is_some_and(|parent| {
                !sim.walking.contains_key(&parent)
                    && sim.bodies.get(parent).is_some_and(RigidBody::is_kinematic)
            })
    };
    let mut at = *position;
    let mut into = Vec::new();
    // Where they want it to go.
    let mut wanted = Vector::ZERO;
    for _ in 0..4 {
        let met: Vec<(ColliderHandle, Vector)> = queries
            .intersect_shape(at, &shape)
            .filter(|(_, collider)| moves_in(collider))
            .filter_map(|(handle, collider)| {
                let apart = at.inv_mul(collider.position());
                let contact = queries
                    .dispatcher
                    .contact(&apart, &shape, collider.shape(), 0.0)
                    .ok()??;
                let out = -(at.rotation * contact.normal1) * (skin - contact.dist);
                (contact.dist < -1.0e-4).then_some((handle, out))
            })
            .collect();
        if met.is_empty() {
            break;
        }
        for (handle, out) in met {
            into.push(handle);
            wanted += out;
            let Some(way) = out.try_normalize() else {
                continue;
            };
            // Not stopped by what it gets out of.
            let others = |handle: ColliderHandle, collider: &Collider| {
                !into.contains(&handle)
                    && queries
                        .filter
                        .predicate
                        .is_none_or(|meets| meets(handle, collider))
            };
            let beside = QueryPipeline {
                filter: QueryFilter {
                    predicate: Some(&others),
                    ..queries.filter
                },
                ..queries
            };
            let options = ShapeCastOptions {
                max_time_of_impact: out.length(),
                stop_at_penetration: false,
                ..ShapeCastOptions::default()
            };
            let goes = beside
                .cast_shape(&at, way, &shape, options)
                .map_or(out.length(), |(_, hit)| hit.time_of_impact);
            at.translation += way * goes;
        }
    }
    let squeezed = queries
        .intersect_shape(at, &room)
        .any(|(_, collider)| moves_in(collider));
    if squeezed {
        let up = t.up();
        let side = up.any_orthonormal_vector();
        let other = up.cross(side);
        let wanted = (wanted - up * wanted.dot(up)).normalize_or_zero();
        // Not against what pushes it, which would take it through.
        let mut ways: Vec<Vector> = [
            side,
            -side,
            other,
            -other,
            (side + other).normalize(),
            (side - other).normalize(),
            (other - side).normalize(),
            -(side + other).normalize(),
        ]
        .into_iter()
        .filter(|way| way.dot(wanted) > -0.01)
        .collect();
        let stride = t.capsule.radius * 0.5;
        for strides in 1..=(ESCAPES / stride).ceil() as u32 {
            let far = stride * strides as f32;
            let mut found = None;
            ways.retain(|&way| {
                let there = Pose::from_parts(at.translation + way * far, at.rotation);
                let mut free = true;
                for (handle, _) in queries.intersect_shape(there, &room) {
                    // Through what stands in the way it does not go.
                    if !into.contains(&handle) {
                        return false;
                    }
                    free = false;
                }
                if free && found.is_none() {
                    found = Some(there.translation);
                }
                true
            });
            if let Some(found) = found {
                return found - position.translation;
            }
        }
    }
    at.translation - position.translation
}

/// Move a controller from `position`, collide, and push. Its vertical speed
/// and whether it stands on something are kept in `t`, which turns to the up
/// there. Returns where it is.
fn walk(
    sim: &mut Sim,
    t: &mut Tracked,
    handle: RigidBodyHandle,
    position: &Pose,
    walk: &Walk,
) -> Pose {
    let seconds = walk.seconds;
    let group = group_of(sim, handle);
    let mut position = *position;
    stand_up(sim, t, group, &mut position, TURNS * seconds);
    let water = water(sim, t, group, &position);
    let swims = water.as_ref().filter(|water| water.swims);
    let mut velocity = walk.velocity;
    if swims.is_none() {
        velocity = waded(sim, t, group, &position, (velocity, seconds));
    }
    t.glide = velocity - t.up() * velocity.dot(t.up());
    let (cfg, up) = (&t.cfg, t.up());
    if t.grounded && t.vertical < 0.0 {
        t.vertical = 0.0;
    }
    let mut controller = cfg.controller(up);
    if let Some(water) = swims {
        let wanted = velocity.dot(up);
        t.vertical = swum(t, water.depth, t.vertical, wanted, seconds);
        velocity += water.flow - up * wanted;
        controller.snap_to_ground = None;
    } else {
        let pull = sim.pull_at(group, position.translation);
        t.vertical += pull.dot(up) * cfg.gravity_scale * seconds;
    }
    t.fell = t.vertical;
    let desired = (velocity + up * t.vertical) * seconds + walk.carried + walk.drawn;
    let shape = t.capsule.standing(t.feet);
    let dispatcher = Sweeps;
    let here = met_by(sim, t, handle, group);
    let queries = sim.broad_phase.as_query_pipeline(
        &dispatcher,
        &sim.bodies,
        &sim.colliders,
        walls(sim, t, handle, &here),
    );
    let mut hits = Vec::new();
    let mut movement =
        controller.move_shape(seconds, &queries, &shape, &position, desired, |hit| {
            hits.push(hit)
        });
    let carried_by_it = hits.iter().any(|hit| on_the_move(sim, hit));
    if !carried_by_it && held_by_flat_ground(up, desired, movement.translation, &hits) {
        // The way down is done: walk what is left along the ground from where
        // that ended. It starts just over the ground and goes a hair down, so
        // the ground is not met and no rounding reads as a slide. Not a hair
        // up: that asks rapier to climb, up any slope too steep to walk.
        let level = |v: Vector| v - up * v.dot(up);
        let rest = level(desired) - level(movement.translation) - up * 1.0e-6;
        let lifted = movement.translation + up * LIFT;
        let from = Pose::from_parts(position.translation + lifted, position.rotation);
        let on =
            controller.move_shape(seconds, &queries, &shape, &from, rest, |hit| hits.push(hit));
        movement.translation = lifted + on.translation;
        movement.grounded = on.grounded;
    }
    let moved_to = Pose::from_parts(
        position.translation + movement.translation,
        position.rotation,
    );
    movement.translation += pushed_out(sim, t, queries, &moved_to);
    // A stroke up beside a boat or a quay takes it out of the water.
    let level = |v: Vector| v - up * v.dot(up);
    let ahead = level(walk.velocity).normalize_or_zero();
    let stopped = level(movement.translation).dot(ahead) < 0.5 * level(desired).dot(ahead);
    let leap = swims
        .filter(|_| stopped && t.vertical > COMES_UP)
        .and_then(|water| ledge(t, &queries, &position, ahead, water.depth + CLIMBS))
        .map(|height| {
            let pulls = sim.pull_at(group, position.translation).length() * cfg.gravity_scale;
            // The water does not slow it: it has hold of what it climbs on.
            (2.0 * pulls * (height + CLEARS)).sqrt() * (WATER_SLOWS * seconds).exp()
        });
    // What it walked into takes the push (the move above only stops
    // at it), applied before the next step.
    if walk.pushes && cfg.push_dynamic_bodies {
        push(sim, cfg, up, (walk.velocity, walk.ground), &hits, seconds);
    }
    // Rapier finds no contact right above a seam of two pieces of ground, but
    // the way down ended there.
    let steepest = cfg.slope_limit_degrees.to_radians().cos();
    let landed = || {
        let mut hits = hits.iter();
        desired.dot(up) < 0.0 && hits.any(|hit| hit.hit.normal1.dot(up) > steepest)
    };
    let grounded = movement.grounded || landed();
    // Landing or hitting a ceiling stops vertical motion.
    if (grounded && t.vertical < 0.0)
        || (!grounded && movement.translation.dot(up) < desired.dot(up) - 1e-4 && t.vertical > 0.0)
    {
        t.vertical = 0.0;
    }
    if let Some(leap) = leap {
        t.vertical = t.vertical.max(leap);
    }
    if t.slides {
        // What it slid into stopped it.
        let went = level(movement.translation - walk.carried).length() / seconds.max(1.0e-6);
        t.glide = t.glide.clamp_length_max(went);
    }
    t.grounded = grounded;
    t.swimming = swims.is_some();
    t.water_depth = water.map_or(0.0, |water| water.depth);
    Pose::from_parts(
        position.translation + movement.translation,
        position.rotation,
    )
}

/// The way it is asked to walk, turned if that was asked before it went
/// through a passage and nobody has asked for another since.
fn asked_way(through: &mut Option<(Vector, Rotation)>, wanted: Vector) -> Vector {
    let Some((before, turn)) = *through else {
        return wanted;
    };
    if wanted.normalize_or_zero().dot(before.normalize_or_zero()) > 0.99 {
        return turn * wanted;
    }
    *through = None;
    wanted
}

/// A walking controller comes out of a passage at least this far in front of
/// it, m: it does not go straight back in before it is turned.
const COMES_OUT: f64 = 0.1;

/// Take a controller whose centre walked from `from` to `to` (of its group)
/// into a passage out of the other end: `to` becomes where it is there, and
/// what it goes by is turned with it. It stays upright. Nothing in a physics
/// grid goes through.
fn walked_through(
    sim: &mut Sim,
    t: &mut Tracked,
    handle: RigidBodyHandle,
    from: Vector,
    to: &mut Pose,
) -> Option<(Passage, Rotation)> {
    let group = group_of(sim, handle);
    if sim.passages.is_empty() || group.is_grid() {
        return None;
    }
    let from = sim.space.world(group, from);
    let end = sim.space.world(group, to.translation);
    let passage = pulsar_solids::entered(&sim.passages, from, end)?;
    let out = passage.cleared(passage.carried(end), COMES_OUT);
    let turn = passage.turn().as_quat();
    to.translation = sim.space.local(group, out);
    let velocity = turn * (t.up() * t.vertical + t.drift);
    t.vertical = velocity.dot(t.up());
    t.drift = velocity.reject_from_normalized(t.up());
    t.glide = turn * t.glide;
    t.through = Some((vector(t.cfg.desired_velocity), turn));
    t.platform = None;
    t.stride = None;
    t.stood = DVec3::ZERO;
    let mut ground = std::mem::take(&mut sim.ground);
    ground.forget(sim, handle);
    sim.ground = ground;
    if let Some(body) = sim.bodies.get_mut(handle) {
        body.set_position(*to, true);
        sim.colliders.touch_body(body);
    }
    Some((passage, turn))
}

/// The drift of `t`, x and z as if it stood level ([`Stand::drift`]).
fn level_drift(t: &Tracked) -> [f32; 2] {
    let drift = t.stance.inverse() * t.drift;
    [drift.x, drift.z]
}

/// Move a piloted controller by the steps it was told, from `position`.
/// Returns where it is, and how it stood after each step.
fn follow(
    sim: &mut Sim,
    t: &mut Tracked,
    pilot: &mut Pilot,
    handle: RigidBodyHandle,
    mut position: Pose,
    (mut carried, mut ground): (Vector, Vector),
    crossings: &mut Vec<Crossing>,
) -> (Pose, Vec<(u32, Stand)>) {
    let started = group_of(sim, handle);
    let mut before = position.translation;
    let orders = std::mem::take(&mut pilot.orders);
    pilot.orders.branch = orders.branch;
    let mut went_back = orders.back_to.is_some();
    if let Some(stand) = orders.back_to {
        let now = group_of(sim, handle);
        // On ground that moves it stands in the ground's axes, and is where that
        // is here.
        let ground_at = stand.frame.and_then(|frame| sim.ground.frame_at(frame));
        let place = match &ground_at {
            Some(ground) => ground.to_world(stand.position.into()),
            None => stand.position.into(),
        };
        let frame = match stand.frame {
            Some(_) if ground_at.is_some() && !now.is_grid() => Some(now),
            Some(_) if ground_at.is_some() => Some(sim.space.group_at(place)),
            Some(frame) => sim.grids.group_of_frame(frame),
            None if now.is_grid() => Some(sim.space.group_at(stand.position.into())),
            None => Some(now),
        };
        // A grid that is not here (yet): it stays where it is, and the server
        // says it again.
        if let Some(to) = frame {
            if let Some(crossed) = grids::bring(sim, handle, to, &mut position) {
                before = reframed(sim, before, now, to);
                pilot.offset = crossed.turn * pilot.offset;
                t.stance = (crossed.turn * t.stance).normalize();
                (carried, ground) = (Vector::ZERO, Vector::ZERO);
                t.platform = None;
            }
            position.translation = match stand.frame {
                Some(_) if ground_at.is_none() => to.from_axes(place),
                _ => sim.space.local(to, place),
            };
            let stance = stand
                .stance
                .map_or(Rotation::IDENTITY, Rotation::from_array);
            let stance = match &ground_at {
                Some(ground) => (ground.rotation.as_quat() * stance).normalize(),
                None => stance,
            };
            position.rotation = (stance * t.stance.inverse() * position.rotation).normalize();
            t.stance = stance;
            pilot.velocity = stand.velocity;
            (t.vertical, t.grounded) = (stand.vertical, stand.grounded);
            let [x, z] = stand.drift;
            t.drift = t.stance * Vector::new(x, 0.0, z);
            t.sinks = stand.sinks;
            let height = stand.height.max(2.0 * t.capsule.radius);
            set_capsule(
                sim,
                t,
                Size {
                    height,
                    ..t.capsule
                },
            );
            if let Some(body) = sim.bodies.get_mut(handle) {
                body.set_position(position, true);
                sim.colliders.bring(body);
            }
        } else {
            went_back = false;
        }
    }
    let mut stood = Vec::with_capacity(orders.steps.len());
    for step in &orders.steps {
        let again = step.number <= pilot.newest && went_back;
        if went_back && !again {
            went_back = false;
            pilot.moved_back(before, position.translation);
        }
        let along = (&mut carried, again, ground);
        let from_here = position.translation;
        position = take(sim, t, pilot, handle, position, step, along);
        if let Some((passage, turn)) = walked_through(sim, t, handle, from_here, &mut position) {
            // Its speed is said as if it stood level.
            let [x, z] = pilot.velocity;
            let way = t.stance.inverse() * (turn * (t.stance * Vector::new(x, 0.0, z)));
            pilot.velocity = [way.x, way.z];
            pilot.offset = turn * pilot.offset;
            before = position.translation;
            carried = Vector::ZERO;
            // Steps played again go through again, and it is told of once.
            if !again {
                crossings.push(Crossing {
                    traveller: t.owner,
                    passage,
                });
            }
        }
        pilot.newest = pilot.newest.max(step.number);
        // Step by step, so that steps played again cross where they did.
        let from = group_of(sim, handle);
        if let Some(crossed) = grids::board(sim, t.owner, handle, &mut position) {
            turned_over(t, pilot, &crossed);
            before = reframed(sim, before, from, crossed.to);
            (carried, ground) = (Vector::ZERO, Vector::ZERO);
        }
        let group = group_of(sim, handle);
        let grid = sim.grids.frame_of(group);
        let ground = match grid {
            Some(_) => None,
            None => sim.ground.frame_under(sim, handle),
        };
        let (frame, at, stance) = match (grid, ground) {
            (Some(grid), _) => (Some(grid), group.in_axes(position.translation), t.stance),
            (None, Some((frame, ground))) => {
                let at = sim.space.world(group, position.translation);
                let stance = ground.rotation.as_quat().inverse() * t.stance;
                (Some(frame), ground.to_local(at), stance.normalize())
            }
            (None, None) => {
                let at = sim.space.world(group, position.translation);
                (None, at, t.stance)
            }
        };
        let stand = Stand {
            frame,
            position: at.to_array(),
            stance: (stance != Rotation::IDENTITY).then(|| stance.to_array()),
            velocity: pilot.velocity,
            vertical: t.vertical,
            drift: level_drift(t),
            grounded: t.grounded,
            height: t.capsule.height,
            sinks: t.sinks,
        };
        stood.push((step.number, stand));
    }
    if went_back {
        pilot.moved_back(before, position.translation);
    }
    if orders.steps.is_empty() && carried != Vector::ZERO {
        // Between two steps what it stands on goes on.
        position.translation += carried;
    }
    // Once for the whole of them, whatever was played again on the way.
    let ended = group_of(sim, handle);
    grids::report(sim, Some(t.owner), (started, ended));
    (position, stood)
}

/// `point` of the group `from` as `to` has it.
fn reframed(sim: &Sim, point: Vector, from: Group, to: Group) -> Vector {
    sim.space.local(to, sim.space.world(from, point))
}

/// A controller that another machine moves: here it only takes its size and
/// says whether it stands on something. Returns how it is turned.
fn stay(
    sim: &mut Sim,
    t: &mut Tracked,
    handle: RigidBodyHandle,
    position: &Pose,
    velocity: Vector,
    seconds: f32,
) -> Rotation {
    resize(sim, t, handle, position, t.cfg.capsule());
    t.vertical = 0.0;
    t.glide = Vector::ZERO;
    let still = Walk {
        velocity: Vector::ZERO,
        carried: Vector::ZERO,
        ground: Vector::ZERO,
        drawn: Vector::ZERO,
        seconds,
        pushes: false,
    };
    let rotation = walk(sim, t, handle, position, &still).rotation;
    t.fell = velocity.dot(t.up());
    if !t.grounded {
        t.vertical = t.fell;
    }
    rotation
}

/// One step of a piloted controller. `again`: it took it before, so nobody
/// is pushed and nothing carries it a second time.
fn take(
    sim: &mut Sim,
    t: &mut Tracked,
    pilot: &mut Pilot,
    handle: RigidBodyHandle,
    position: Pose,
    step: &Step,
    (carried, again, ground): (&mut Vector, bool, Vector),
) -> Pose {
    let radius = t.cfg.radius.max(0.01);
    let water = water(sim, t, group_of(sim, handle), &position);
    let swims = water.is_some_and(|water| water.swims);
    // Swimming it goes down where walking it crouches.
    let height = if swims {
        step.standing_height
    } else {
        step.height
    };
    let height = height.max(2.0 * radius);
    resize(sim, t, handle, &position, Size { radius, height });
    let low = t.capsule.height < step.standing_height - 0.001;
    let gait = match (swims, step.crouch || low) {
        (true, _) => Gait::Swims,
        (false, true) => Gait::Crouches,
        (false, false) => Gait::Walks,
    };
    let jumps = match gait {
        Gait::Swims => true,
        Gait::Crouches => false,
        Gait::Walks => t.grounded,
    };
    if step.jump > 0.0 && jumps {
        t.vertical = step.jump;
    }
    // How up and its momentum were, for one in the air.
    let airborne = (!t.grounded && !swims).then(|| t.up());
    let drifted = airborne.map_or(Vector::ZERO, |_| t.drift * STEP_SECONDS);
    let over = |[x, z]: [f32; 2]| Vector::new(x, 0.0, z);
    t.glide = t.stance * over(pilot.velocity);
    pilot.velocity = step.velocity(pilot.velocity, gait);
    let [x, z] = pilot.velocity;
    let rise = if swims { step.swim[1] } else { 0.0 };
    let next = Walk {
        velocity: t.stance * Vector::new(x, rise, z),
        carried: drifted
            + if again {
                Vector::ZERO
            } else {
                std::mem::replace(carried, Vector::ZERO)
            },
        ground,
        drawn: t.stance * Vector::from(step.drawn),
        seconds: STEP_SECONDS,
        pushes: !again,
    };
    let stands = walk(sim, t, handle, &position, &next);
    if t.grounded || swims {
        t.drift = Vector::ZERO;
    } else if let Some(from) = airborne.filter(|&from| from != t.up()) {
        keep_momentum(t, from);
    }
    if t.slides {
        let glides = t.stance.inverse() * t.glide;
        pilot.velocity = [glides.x, glides.z];
    }
    stands
}

/// In the air its momentum does not turn with it, as it does on the way from
/// one body to another, where up turns right over from `from`.
fn keep_momentum(t: &mut Tracked, from: Vector) {
    let momentum = from * t.vertical + t.drift;
    t.vertical = momentum.dot(t.up());
    t.drift = momentum - t.up() * t.vertical;
}

/// The feet of a controller that came down in a run of `seconds`, in which it
/// went `by` by itself to where it is now, `at`.
fn tread(
    sim: &Sim,
    t: &mut Tracked,
    handle: RigidBodyHandle,
    (at, by): (Vector, Vector),
    seconds: f32,
    out: &mut Vec<Tread>,
) {
    if t.swimming {
        t.strides.put();
        return;
    }
    let group = group_of(sim, handle);
    // It is kept its skin over the ground.
    let feet = at - t.up() * (t.feet + t.cfg.skin_width.max(0.001));
    let up = sim.space.out_axes(group, t.up());
    let went = Went {
        at: sim.space.world(group, feet),
        up,
        by: sim.space.out_axes(group, by),
        seconds,
        stands: t.grounded,
    };
    // As tall as it stands: who crouches has the same feet.
    let build = t.cfg.walks.unwrap_or(Build::of_height(t.stands));
    let weight = t.cfg.mass * t.cfg.gravity_scale * sim.pull_at(group, at).length();
    let who = t.owner;
    t.strides.follow(&build, &went, |down| {
        out.push(down.tread(who, up, &build, weight));
    });
}

/// Move every controller by what it wants this run, collide, and report.
fn after_steps(sim: &mut Sim, seconds: f32, out: &mut Output) {
    let mut results = Vec::new();
    let mut treads = Vec::new();
    sim.with_state::<State, _>(|state, sim| {
        if state.controllers.is_empty() {
            return;
        }
        sim.ground.hold(&mut sim.bodies, true);
        sim.carriers.hold(&sim.ground, &mut sim.bodies, true);
        for (&instance, t) in &mut state.controllers {
            let Some(&handle) = sim.owner_body.get(&t.owner) else {
                continue;
            };
            let Some(mut position) = sim.bodies.get(handle).map(|body| *body.position()) else {
                continue;
            };
            // Ground that goes too fast for the steps took it along before them.
            if let Some(turn) = sim.turned_along.remove(&handle) {
                t.stance = (turn * t.stance).normalize();
            }
            straighten(t, &mut position);
            let ground = if t.platform.is_none() {
                go_along(sim, t, handle, &mut position) / seconds
            } else {
                Vector::ZERO
            };
            let was_grounded = t.grounded;
            // It crossed a grid's boundary after this run's steps: where it is
            // now already has this run's share of what it goes faster by here.
            let went = sim.grids.crossed.remove(&handle);
            // A piloted one moves by the steps it takes now, at most for as
            // long as was simulated; one another machine moves not at all.
            let moves = match &t.pilot {
                Some(pilot) => {
                    let steps = pilot.orders.steps.len() as f32 * STEP_SECONDS;
                    steps.min(seconds)
                }
                None if t.mirrored.is_some() => 0.0,
                None => seconds,
            };
            let lead = went.map_or(Vector::ZERO, |added| added * moves);
            let before = position.translation + t.pilot.as_ref().map_or(Vector::ZERO, |p| p.offset);
            let before = before - lead;
            // Said in the world at once: its steps may take it to another frame.
            let before = sim.space.world(group_of(sim, handle), before);
            let feet = position.translation - t.up() * t.feet;
            let ridden = t.platform.and_then(|platform| {
                let start = state.platform_starts.get(&platform)?;
                Some(carry(sim.bodies.get(platform)?, start, feet, seconds))
            });
            let on_platform = ridden.is_some();
            // Off it, it goes on as fast as that went, until it lands. A
            // piloted one takes that step by step ([`take`]).
            let drifts = match t.pilot {
                Some(_) => Vector::ZERO,
                None => t.drift * seconds,
            };
            let (ridden, added) = ridden.unwrap_or((drifts, Vector::ZERO));
            let carried = ridden - added;
            // Its ground is not there: it stays where it is on it.
            if sim.held.contains(&handle) {
                position.translation += carried;
                if let Some(body) = sim.bodies.get_mut(handle) {
                    body.set_next_kinematic_position(position);
                }
                results.push(stays(sim, t, instance, handle, &position));
                continue;
            }
            let mut offset = Vector::ZERO;
            let mut borne = DVec3::ZERO;
            // How up was for one in the air before its move.
            let mut turned_from = None;
            let (mut moved, mut velocity, mut stood) = if let Some(mut pilot) = t.pilot.take() {
                let carried = (carried - lead, ground);
                let (moved, stood) = follow(
                    sim,
                    t,
                    &mut pilot,
                    handle,
                    position,
                    carried,
                    &mut out.crossings,
                );
                pilot.settle(seconds);
                offset = pilot.offset;
                let [x, z] = pilot.velocity;
                let velocity = t.stance * Vector::new(x, 0.0, z);
                let stood = (pilot.orders.branch, stood);
                t.pilot = Some(pilot);
                (moved, velocity, Some(stood))
            } else if let Some(velocity) = t.mirrored {
                // What its grid carries it by is not its own.
                let group = group_of(sim, handle);
                let at = sim.space.world(group, position.translation);
                borne = sim.grids.velocity_at(group, at);
                let shown = vector(velocity);
                let velocity = if shown == Vector::ZERO {
                    shown
                } else {
                    sim.space.into_axes(group, shown - single(borne))
                };
                let rotation = stay(sim, t, handle, &position, velocity, seconds);
                let along = velocity.reject_from_normalized(t.up());
                (
                    Pose {
                        rotation,
                        ..position
                    },
                    along,
                    None,
                )
            } else {
                resize(sim, t, handle, &position, t.cfg.capsule());
                turned_from = (!was_grounded).then(|| t.up());
                // Asked in the world's axes, and in a grid from how it was
                // shown: the grid may have turned since.
                let wanted = asked_way(&mut t.through, vector(t.cfg.desired_velocity));
                let group = group_of(sim, handle);
                let velocity = match t.seen.filter(|&(seen, _)| seen == group) {
                    Some((_, turn)) => turn.inverse() * wanted,
                    None => sim.space.into_axes(group, wanted),
                };
                let drawn = std::mem::take(&mut t.drawn);
                let next = Walk {
                    velocity,
                    carried: carried - lead,
                    ground,
                    // In the world's axes, as what is asked of it.
                    drawn: sim.space.into_axes(group, drawn),
                    seconds,
                    pushes: true,
                };
                let moved = walk(sim, t, handle, &position, &next);
                let went = if t.slides { t.glide } else { next.velocity };
                (moved, went, None)
            };
            let by = if t.pilot.is_some() || t.mirrored.is_some() {
                // Put right or taken to another frame, it did not walk there.
                (velocity + t.up() * t.fell) * seconds
            } else {
                moved.translation - position.translation - (ridden - lead)
            };
            // A piloted one goes through step by step ([`follow`]), and one
            // another machine moves is put where that says.
            if t.pilot.is_none() && t.mirrored.is_none() {
                let from = position.translation;
                if let Some((passage, turn)) = walked_through(sim, t, handle, from, &mut moved) {
                    velocity = turn * velocity;
                    out.crossings.push(Crossing {
                        traveller: t.owner,
                        passage,
                    });
                }
            }
            sim.walking.insert(
                handle,
                velocity + t.up() * t.fell + carried / seconds + ground,
            );
            tread(
                sim,
                t,
                handle,
                (moved.translation, by),
                seconds,
                &mut treads,
            );
            t.platform = if t.grounded {
                platform_under(sim, t, handle, &moved)
            } else {
                None
            };
            if t.grounded || t.swimming {
                t.drift = Vector::ZERO;
            } else if t.pilot.is_none() || on_platform {
                t.drift = ridden.reject_from_normalized(t.up()) / seconds;
            }
            // What the server says of its last step has what it goes on by.
            if let Some((_, last)) = stood.as_mut().and_then(|(_, steps)| steps.last_mut()) {
                last.drift = level_drift(t);
            }
            // In the air its momentum does not turn with it, as it does on the
            // way from one body to another, where up turns right over.
            if let Some(from) = turned_from.filter(|&from| from != t.up()) {
                if !t.grounded && !t.swimming {
                    let velocity = from * t.vertical + ridden / seconds;
                    t.vertical = velocity.dot(t.up());
                    t.drift = velocity - t.up() * t.vertical;
                }
            }
            t.stood = anchor(sim, group_of(sim, handle), moved.translation);
            if let Some(body) = sim.bodies.get_mut(handle) {
                body.set_next_kinematic_position(moved);
            }

            if t.grounded != was_grounded {
                out.events.push(PhysEvent {
                    spec: if t.grounded { GROUNDED } else { AIRBORNE },
                    owner: t.owner,
                    component: instance,
                    other: None,
                });
            }
            let group = group_of(sim, handle);
            t.seen = group.is_grid().then(|| (group, sim.space.turn(group)));
            let shown = sim.space.at(
                group,
                &Pose::from_parts(moved.translation + offset, moved.rotation),
            );
            let ride = sim.ride(handle, shown);
            // What rides moving ground is placed with the ground.
            let crossed = out.crossings.iter().any(|c| c.traveller == t.owner);
            let smooth = t.cfg.smooth_motion && ride.is_none() && t.mirrored.is_none() && !crossed;
            t.stride = smooth.then_some(Stride {
                from: before,
                to: shown.position,
                seconds,
            });
            results.push(MoveOut {
                owner: t.owner,
                instance,
                position: shown.position.to_array(),
                ride: ride.filter(|_| group.is_grid() || goes_with_ground(sim, t)),
                // As it stands in the world.
                stance: if group.is_grid() {
                    (sim.space.turn(group) * t.stance).normalize()
                } else {
                    t.stance
                },
                vertical: t.vertical,
                heard: t.heard,
                grounded: t.grounded,
                water_depth: t.water_depth,
                swimming: t.swimming,
                capsule_height: t.capsule.height,
                stood,
                mirrored: t.mirrored.map(|_| borne.as_vec3().to_array()),
            });
        }
        sim.ground.hold(&mut sim.bodies, false);
        sim.carriers.hold(&sim.ground, &mut sim.bodies, false);
        state.platform_starts.clear();
    });
    if !results.is_empty() {
        out.batches.push((NAME, Box::new(results)));
    }
    if !treads.is_empty() {
        out.batches.push((NAME, Box::new(treads)));
    }
}

/// What a controller at `position` that does not move for a run reports.
fn stays(
    sim: &Sim,
    t: &mut Tracked,
    instance: Entity,
    handle: RigidBodyHandle,
    position: &Pose,
) -> MoveOut {
    let group = group_of(sim, handle);
    let offset = t.pilot.as_ref().map_or(Vector::ZERO, |p| p.offset);
    let shown = At {
        position: sim.space.world(group, position.translation + offset),
        rotation: position.rotation,
    };
    t.stood = sim.space.world(group, position.translation);
    t.stride = None;
    MoveOut {
        owner: t.owner,
        instance,
        position: shown.position.to_array(),
        ride: sim
            .ground
            .ride(sim, handle, shown)
            .filter(|_| goes_with_ground(sim, t)),
        stance: t.stance,
        vertical: t.vertical,
        heard: t.heard,
        grounded: t.grounded,
        water_depth: t.water_depth,
        swimming: t.swimming,
        capsule_height: t.capsule.height,
        stood: None,
        // Only what is outside the grids waits, and nothing carries it.
        mirrored: t.mirrored.map(|_| [0.0; 3]),
    }
}

/// A smoothed controller's position between two moves.
struct Between {
    owner: Entity,
    instance: Entity,
    position: [f64; 3],
}

/// Show each smoothed controller along its last move.
fn between_steps(sim: &mut Sim, part: f32, out: &mut Output) {
    let step = sim.step_seconds();
    let mut shown = Vec::new();
    sim.with_state::<State, _>(|state, _| {
        for (&instance, t) in &mut state.controllers {
            let Some(stride) = t.stride else { continue };
            let moved = stride.from != stride.to;
            if !moved && !t.behind {
                continue;
            }
            t.behind = moved;
            shown.push(Between {
                owner: t.owner,
                instance,
                position: stride.at(part, step).to_array(),
            });
        }
    });
    if !shown.is_empty() {
        out.batches.push((NAME, Box::new(shown)));
    }
}

/// Game thread: write the controllers' new positions and state into SceneDB.
fn write_back(world: &mut World, batch: Part, ctx: &mut WriteCtx) {
    let results = match batch.downcast::<Vec<MoveOut>>() {
        Ok(results) => results,
        Err(batch) => {
            let shown = match batch.downcast::<Vec<Between>>() {
                Ok(shown) => shown,
                Err(batch) => {
                    if let Ok(treads) = batch.downcast::<Vec<Tread>>() {
                        pulsar_treads::press(world, *treads);
                    }
                    return;
                }
            };
            for one in *shown {
                ctx.place_unturned(world, one.owner, one.instance, one.position);
            }
            return;
        }
    };
    for r in *results {
        if let Some((branch, stood)) = r.stood {
            if let Some(mut piloted) = world.get_mut::<Piloted>(r.owner) {
                piloted.finish(branch, stood);
            }
        }
        let place = r.position;
        stand(world, r.owner, r.stance);
        if let Some(borne) = r.mirrored {
            let theirs = world.get::<Mirrored>(r.owner);
            if theirs.is_some_and(|theirs| theirs.carried != borne) {
                if let Some(mut theirs) = world.get_mut::<Mirrored>(r.owner) {
                    theirs.carried = borne;
                }
            }
        } else if ctx.place_unturned(world, r.owner, r.instance, place) {
            ctx.ride(r.owner, r.ride, false);
        } else {
            continue;
        }
        if let Some(mut c) = world.get_mut::<CharacterControllerComponent>(r.instance) {
            let mut speed = c.vertical_velocity;
            let mut asked = c.asked;
            if asked.show(&mut speed, r.vertical, r.heard) {
                (c.vertical_velocity, c.asked) = (speed, asked);
            }
            if c.grounded != r.grounded {
                c.grounded = r.grounded;
            }
            if c.water_depth != r.water_depth {
                c.water_depth = r.water_depth;
            }
            if c.swimming != r.swimming {
                c.swimming = r.swimming;
            }
            if c.capsule_height != r.capsule_height {
                c.capsule_height = r.capsule_height;
            }
        }
    }
}

/// Whether the controller `instance` still moves `object`.
pub(crate) fn moves(world: &World, instance: Entity, object: Entity) -> bool {
    let link = world.get::<ComponentOwner>(instance);
    link.is_some_and(|link| link.is_enabled() && link.entity() == object)
        && world
            .get::<CharacterControllerComponent>(instance)
            .is_some()
        && world.get::<Mirrored>(object).is_none()
}

/// Says how `object` stands where that is not level.
fn stand(world: &mut World, object: Entity, stance: Rotation) {
    if Stance::of(world, object) == stance || !world.is_alive(object) {
        return;
    }
    if stance == Rotation::IDENTITY {
        world.remove::<Stance>(object);
    } else {
        world.insert(object, Stance(stance));
    }
}

const NAME: &str = "character_controller";

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        order: 5,
        component: component_id::<CharacterControllerComponent>,
        read,
        apply,
        settle: Some(settle),
        before_step: Some(before_step),
        after_steps: Some(after_steps),
        every_run: Some(between_steps),
        write_back: Some(write_back),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::behavior::Row;
    use crate::components::PhysicsGridComponent;
    use pulsar_treads::soft::{IsOpen, Soft, SoftGround};
    use pulsar_world_registry::pulsar_scene_model::piloted::{Ask, Held};

    fn row(instance: Entity, owner: Entity, vertical_velocity: f32) -> News {
        let rows = Rows {
            replace: false,
            upsert: vec![Row {
                instance,
                owner,
                transform: Default::default(),
                moved: false,
                cfg: CharacterControllerComponent {
                    vertical_velocity,
                    ..Default::default()
                },
            }],
            remove: Vec::new(),
        };
        News {
            rows: Some(rows),
            piloted: Vec::new(),
            mirrored: HashMap::new(),
            walks: Vec::new(),
            drawn: HashMap::new(),
        }
    }

    fn standing(instance: Entity, owner: Entity, at: [f64; 3]) -> News {
        let mut start = row(instance, owner, 0.0);
        if let Some(rows) = &mut start.rows {
            rows.upsert[0].transform.position = at;
        }
        start
    }

    /// A piloted controller on a wide floor at 0, and what it does each run.
    struct Piloting {
        sim: Sim,
        owner: Entity,
        piloted: Piloted,
        /// How far its animation takes it in each step.
        drawn: [f32; 3],
        /// Where it was shown after the last run.
        shown: [f64; 3],
        /// How fast it jumps off, m/s.
        jump: f32,
    }

    impl Piloting {
        fn new(at: [f64; 3], piloted: Piloted) -> Self {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let floor = sim.insert_body(
                world.spawn(),
                &At::upright([0.0; 3]),
                RigidBodyBuilder::fixed().build(),
            );
            let slab = ColliderBuilder::cuboid(50.0, 0.5, 50.0).translation(-Vector::Y * 0.5);
            sim.colliders
                .insert_with_parent(slab.build(), floor, &mut sim.bodies);
            apply(&mut sim, Box::new(standing(instance, owner, at)));
            Self {
                sim,
                owner,
                piloted,
                drawn: [0.0; 3],
                shown: at,
                jump: 5.0,
            }
        }

        /// One tick: the player asks for `ask`.
        fn tick(&mut self, ask: Ask) {
            for (number, ask) in self.piloted.next_asks(STEP_SECONDS, ask) {
                let [x, _, z] = ask.direction();
                self.piloted.step(Step {
                    number,
                    direction: [x, z],
                    speed: 4.0,
                    crouched_speed: 2.0,
                    swim: [1.5 * x, 0.5 * ask.pitch() / 90.0, 1.5 * z],
                    acceleration: 20.0,
                    jump: if ask.jump() { self.jump } else { 0.0 },
                    crouch: ask.crouch(),
                    height: if ask.crouch() { 1.2 } else { 1.8 },
                    standing_height: 1.8,
                    drawn: self.drawn,
                });
            }
            let news = News {
                rows: None,
                piloted: vec![(self.owner, self.piloted.take_orders())],
                mirrored: HashMap::new(),
                walks: Vec::new(),
                drawn: HashMap::new(),
            };
            apply(&mut self.sim, Box::new(news));
            let out = self.sim.run(Vec::new(), STEP_SECONDS + 1e-5);
            for (name, batch) in out.batches {
                if name == NAME {
                    let Ok(results) = batch.downcast::<Vec<MoveOut>>() else {
                        // Where its feet came down.
                        continue;
                    };
                    for moved in *results {
                        self.shown = moved.position;
                        let (branch, stood) = moved.stood.expect("it is piloted");
                        self.piloted.finish(branch, stood);
                    }
                }
            }
        }
    }

    /// Walks, jumps, crouches and stops.
    fn play(tick: u32) -> Ask {
        let direction = match tick / 40 % 4 {
            0 => [1.0, 0.0, 0.0],
            1 => [0.0, 0.0, -1.0],
            2 => [-0.4, 0.0, 0.3],
            _ => [0.0; 3],
        };
        let held = Held {
            jump: tick % 70 == 10,
            crouch: tick % 90 > 70,
            sprint: false,
        };
        Ask::new(direction, 0.0, 0.0, held)
    }

    #[test]
    fn what_an_animation_takes_a_piloted_controller_is_walked_on_both_machines() {
        let start = [0.0, 0.95, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        (here.drawn, there.drawn) = ([0.02, 0.0, 0.0], [0.02, 0.0, 0.0]);
        let still = Ask::new([0.0; 3], 0.0, 0.0, Held::default());
        for tick in 0..120 {
            here.tick(still);
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            there.tick(Ask::default());
            if let Some((number, stand)) = there.piloted.stand() {
                assert!(!here.piloted.answer(number, stand), "at {tick}");
            }
        }
        assert!((here.shown[0] - 2.4).abs() < 0.05, "{:?}", here.shown);
        assert_eq!(here.shown, there.shown);
    }

    /// A character on the top of a ball of radius 20 m, under one of radius
    /// 10 m whose middle is 50 m up, each with its own gravity.
    fn between_worlds(piloted: Piloted) -> (Piloting, DVec3) {
        let moon = DVec3::new(0.0, 50.0, 0.0);
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let wells = [(DVec3::ZERO, 20.0), (moon, 10.0)]
            .map(|(centre, radius)| pulsar_gravity::Well {
                object: world.spawn(),
                centre,
                radius,
                pull: 9.81,
                reach: 200.0,
            })
            .to_vec();
        sim.pull(pulsar_gravity::Gravity {
            level: DVec3::ZERO,
            wells,
        });
        for (centre, radius) in [(Vector::ZERO, 20.0), (Vector::Y * 50.0, 10.0)] {
            let ball = ColliderBuilder::ball(radius).translation(centre);
            sim.colliders.insert(ball.build(), Group::HOME);
        }
        let at = [0.0, 20.95, 0.0];
        apply(&mut sim, Box::new(standing(instance, owner, at)));
        let there = Piloting {
            sim,
            owner,
            piloted,
            drawn: [0.0; 3],
            shown: at,
            jump: 10.2,
        };
        (there, moon)
    }

    /// Jumping past where the two pull alike, a character that a player steers
    /// lands on the other world, on the server as on the player's machine.
    #[test]
    fn a_piloted_character_jumps_from_one_world_to_a_nearby_one() {
        let (mut here, moon) = between_worlds(Piloted::ahead());
        let (mut there, _) = between_worlds(Piloted::followed());
        // In the air for under 4 s after the jump at 1 s.
        for tick in 0..300 {
            let held = Held {
                jump: tick == 60,
                ..Held::default()
            };
            here.tick(Ask::new([0.0; 3], 0.0, 0.0, held));
            let asks: Vec<_> = here.piloted.unanswered().collect();
            if let Some(&(first, _)) = asks.first() {
                there.piloted.hear(first, asks.iter().map(|(_, ask)| *ask));
            }
            there.tick(Ask::default());
            if let Some((number, stand)) = there.piloted.stand() {
                assert!(!here.piloted.answer(number, stand), "at {tick}");
            }
        }
        for game in [&here, &there] {
            let from_moon = DVec3::from(game.shown).distance(moon);
            assert!(
                (from_moon - 10.92).abs() < 0.15,
                "{from_moon}, {:?}",
                game.shown
            );
        }
    }

    /// What an attack or a dodge does to a controller that nothing pilots: its
    /// animation takes it 10 cm in every tick for two seconds. Returns where it
    /// is then. The floor ends at x = 3, and `wall` stands there.
    fn lunge(wall: bool) -> [f64; 3] {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let ground = sim.insert_body(
            world.spawn(),
            &At::upright([0.0; 3]),
            RigidBodyBuilder::fixed().build(),
        );
        let slab = ColliderBuilder::cuboid(5.0, 0.5, 5.0).translation(Vector::new(-2.0, -0.5, 0.0));
        sim.colliders
            .insert_with_parent(slab.build(), ground, &mut sim.bodies);
        if wall {
            let up = ColliderBuilder::cuboid(0.1, 2.0, 5.0).translation(Vector::new(3.0, 2.0, 0.0));
            sim.colliders
                .insert_with_parent(up.build(), ground, &mut sim.bodies);
        }
        apply(
            &mut sim,
            Box::new(standing(instance, owner, [0.0, 0.95, 0.0])),
        );
        let mut shown = [0.0; 3];
        for _ in 0..120 {
            let news = News {
                rows: None,
                piloted: Vec::new(),
                mirrored: HashMap::new(),
                walks: Vec::new(),
                drawn: HashMap::from([(owner, Vector::new(0.1, 0.0, 0.0))]),
            };
            apply(&mut sim, Box::new(news));
            let out = sim.run(Vec::new(), STEP_SECONDS + 1e-5);
            for (name, batch) in out.batches {
                if name != NAME {
                    continue;
                }
                if let Ok(results) = batch.downcast::<Vec<MoveOut>>() {
                    for moved in *results {
                        shown = moved.position;
                    }
                }
            }
        }
        shown
    }

    /// With its feet at its origin, an object rests on the floor's level and
    /// not half a capsule over it, and moving the setting moves the capsule.
    #[test]
    fn a_controller_with_its_feet_at_its_origin_rests_on_the_floor() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let ground = sim.insert_body(
            world.spawn(),
            &At::upright([0.0; 3]),
            RigidBodyBuilder::fixed().build(),
        );
        let slab = ColliderBuilder::cuboid(5.0, 0.5, 5.0).translation(Vector::new(0.0, -0.5, 0.0));
        sim.colliders
            .insert_with_parent(slab.build(), ground, &mut sim.bodies);
        let mut news = standing(instance, owner, [0.0, 0.5, 0.0]);
        if let Some(rows) = &mut news.rows {
            rows.upsert[0].cfg.feet_at_origin = true;
        }
        apply(&mut sim, Box::new(news));
        let mut shown = [0.0; 3];
        for _ in 0..120 {
            for (name, batch) in sim.run(Vec::new(), STEP_SECONDS + 1e-5).batches {
                if name != NAME {
                    continue;
                }
                if let Ok(results) = batch.downcast::<Vec<MoveOut>>() {
                    for moved in *results {
                        shown = moved.position;
                    }
                }
            }
        }
        assert!(shown[1].abs() < 0.05, "{shown:?}");
    }

    #[test]
    fn root_motion_stops_at_a_wall() {
        let [x, y, _] = lunge(true);
        assert!(x > 2.0 && x < 2.9, "{x}");
        assert!((y - 0.95).abs() < 0.1, "{y}");
    }

    #[test]
    fn root_motion_past_a_ledge_falls() {
        // 12 m of lunging over a floor that ends 3 m ahead.
        let [x, y, _] = lunge(false);
        assert!(x > 8.0, "{x}");
        assert!(y < -1.0, "{y}");
    }

    #[test]
    fn a_walked_object_is_marked_and_what_waits_is_taken_once() {
        let mut world = World::new();
        let (walked, piloted, gone) = (world.spawn(), world.spawn(), world.spawn());
        world.insert(gone, Drawn::default());
        world.insert(piloted, Piloted::ahead());
        let all = HashSet::from([walked, piloted]);
        assert!(take_drawn(&mut world, &all).is_empty());
        assert!(world.get::<Drawn>(gone).is_none(), "nothing walks it");
        for object in [walked, piloted] {
            let mut drawn = world.get_mut::<Drawn>(object).expect("marked");
            drawn.add([0.5, 0.0, 0.0]);
        }
        let taken = take_drawn(&mut world, &all);
        assert_eq!(taken, HashMap::from([(walked, Vector::new(0.5, 0.0, 0.0))]));
        assert!(take_drawn(&mut world, &all).is_empty());
        let mut steps = world.get_mut::<Drawn>(piloted).expect("marked");
        assert_eq!(steps.take().to_array(), [0.5, 0.0, 0.0], "for its steps");
    }

    /// The player's machine and the server's play the same steps to the same
    /// place, bit for bit, and where the server says something else the player
    /// is brought there without a jump.
    #[test]
    fn a_piloted_controller_goes_where_the_server_says() {
        let start = [0.0, 0.95, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        let (mut corrections, mut farthest) = (0, 0.0_f64);
        let mut late = std::collections::VecDeque::new();
        for tick in 0..400 {
            let before = here.shown;
            here.tick(play(tick));
            let moved = DVec3::from(here.shown) - DVec3::from(before);
            // 4 m/s, a jump, and half a metre away over a few ticks.
            farthest = farthest.max(moved.length());
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            if tick == 200 {
                let body = there.sim.owner_body[&there.owner];
                let mut at = *there.sim.bodies[body].position();
                at.translation.x += 0.5;
                there.sim.bodies[body].set_position(at, true);
            }
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 8 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    corrections += u32::from(here.piloted.answer(number, stand));
                }
            }
        }
        assert_eq!(corrections, 1, "the shove alone");
        assert!(farthest < 0.2, "{farthest}");
        // 160 ticks later nothing is left of it.
        let (_, stand) = here.piloted.stand().expect("it walked");
        let (_, servers) = there.piloted.stand().expect("it walked");
        let apart = DVec3::from(stand.position) - DVec3::from(servers.position);
        assert!(
            apart.length() < 0.15,
            "a few steps ahead at most: {apart:?}"
        );
        assert_eq!(here.shown, stand.position);
    }

    /// A ship at `at` whose deck is where the floor of [`Piloting`] is.
    struct Deck {
        instance: Entity,
        object: Entity,
        at: At,
    }

    impl Deck {
        fn new(sim: &mut Sim, at: [f64; 3]) -> Self {
            let mut world = World::new();
            // Not the entities of the controller and the floor.
            for _ in 0..8 {
                world.spawn();
            }
            let ship = Self {
                instance: world.spawn(),
                object: world.spawn(),
                at: At::upright(at),
            };
            ship.tell(sim);
            let top = At {
                position: ship.at.position - DVec3::Y * 1.5,
                ..ship.at
            };
            let group = Group::grid(0);
            let pose = sim.space.pose(group, &top);
            let slab = ColliderBuilder::cuboid(5.0, 0.5, 10.0).position(pose);
            sim.colliders.insert(slab.build(), group);
            ship
        }

        fn tell(&self, sim: &mut Sim) {
            let cfg = PhysicsGridComponent::default();
            let frame = grids::frame_id("ship");
            grids::upsert(sim, self.instance, self.object, cfg, self.at, frame);
        }
    }

    fn walking(direction: [f32; 3]) -> Ask {
        Ask::new(direction, 0.0, 0.0, Held::default())
    }

    /// The server is half a second behind with what it says, so the player is
    /// brought back to before the doorway and walks through it again.
    #[test]
    fn steps_played_again_through_a_doorway_give_what_they_gave() {
        let start = [0.0, 0.95, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        // Its box begins at x = 3.
        Deck::new(&mut here.sim, [8.0, 1.0, 0.0]);
        Deck::new(&mut there.sim, [8.0, 1.0, 0.0]);
        let (mut corrections, mut farthest) = (0, 0.0_f64);
        let mut late = std::collections::VecDeque::new();
        for tick in 0..300 {
            let speed = if tick < 130 { 1.0 } else { 0.0 };
            let before = here.shown;
            here.tick(walking([speed, 0.0, 0.0]));
            farthest = farthest.max(DVec3::from(here.shown).distance(before.into()));
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            if tick == 40 {
                // Still outside.
                let body = there.sim.owner_body[&there.owner];
                assert!(!group_of(&there.sim, body).is_grid());
                let mut at = *there.sim.bodies[body].position();
                at.translation.z += 0.5;
                there.sim.bodies[body].set_position(at, true);
            }
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 30 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    corrections += u32::from(here.piloted.answer(number, stand));
                }
            }
        }
        assert_eq!(corrections, 1, "the shove alone");
        assert!(farthest < 0.2, "{farthest}");
        let (_, stand) = here.piloted.stand().expect("it walked");
        let (_, servers) = there.piloted.stand().expect("it walked");
        assert_eq!(stand.frame, Some(grids::frame_id("ship")));
        assert_eq!(servers.frame, stand.frame);
        assert!(stand.grounded && servers.grounded);
        let apart = DVec3::from(stand.position).distance(servers.position.into());
        assert!(apart < 0.15, "{apart}");
    }

    /// Each machine shows the ship somewhere else. What the character does in
    /// it is the same on both.
    #[test]
    fn aboard_the_two_machines_agree_wherever_they_show_the_ship() {
        let start = [0.0, 0.95, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        let mut shown_ship = Deck::new(&mut here.sim, [8.0, 1.0, 0.0]);
        Deck::new(&mut there.sim, [8.0, 1.0, 0.0]);
        let mut corrections = 0;
        for tick in 0..360 {
            let ask = match tick {
                0..=129 => walking([1.0, 0.0, 0.0]),
                200..=259 => walking([0.0, 0.0, -1.0]),
                _ => walking([0.0; 3]),
            };
            if tick == 160 {
                shown_ship.at.position = DVec3::new(900.0, 40.0, -300.0);
                shown_ship.at.rotation = Rotation::from_rotation_y(1.0);
                shown_ship.tell(&mut here.sim);
            }
            here.tick(ask);
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            there.tick(Ask::default());
            if let Some((number, stand)) = there.piloted.stand() {
                corrections += u32::from(here.piloted.answer(number, stand));
            }
        }
        assert_eq!(corrections, 0);
        let (_, stand) = here.piloted.stand().expect("it walked");
        assert_eq!(stand.frame, Some(grids::frame_id("ship")));
        let in_ship = DVec3::from(stand.position);
        let on_screen = pulsar_solids::Placement::from(shown_ship.at).to_world(in_ship);
        assert!(on_screen.distance(here.shown.into()) < 0.01, "{on_screen}");
    }

    /// A planet flies as fast as the Earth and turns, and the player's machine
    /// shows it 0.1 s behind the server's. Who walks and jumps on it is where the
    /// server says, and only a shove there sets them back, half a second later.
    /// That, and once which way they look: at first each machine takes that from
    /// the world, and the planet is turned otherwise there.
    #[test]
    fn on_a_flying_planet_the_two_machines_agree() {
        use crate::space::tests::{show, FAR, RADIUS};
        let planet = |tick: i32| {
            let seconds = f64::from(tick) / 60.0;
            pulsar_solids::Placement {
                position: FAR + DVec3::new(20_000.0, 10_000.0, -19_700.0) * seconds,
                rotation: glam::DQuat::from_rotation_y(0.05 * seconds),
            }
        };
        const BEHIND: i32 = 6;
        const SHOVED: i32 = 400;
        let start = DVec3::new(0.6, 0.0, 0.8) * (f64::from(RADIUS) + 1.0);
        let on = |tick| planet(tick).to_world(start).to_array();
        let mut here = Piloting::new(on(-BEHIND), Piloted::ahead());
        let mut there = Piloting::new(on(0), Piloted::followed());
        let (mut corrections, mut farthest) = (0, 0.0_f64);
        let mut late = std::collections::VecDeque::new();
        let mut looked = None;
        for tick in 0..600 {
            show(&mut here.sim, planet(tick - BEHIND));
            show(&mut there.sim, planet(tick));
            here.tick(play(tick as u32));
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            if tick == SHOVED {
                let body = there.sim.owner_body[&there.owner];
                let mut at = *there.sim.bodies[body].position();
                at.translation += at.rotation * Vector::Z * 0.5;
                there.sim.bodies[body].set_position(at, true);
            }
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 30 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    let corrected = here.piloted.answer(number, stand);
                    let expected = !(120..SHOVED).contains(&tick);
                    assert!(!corrected || expected, "set back in tick {tick}");
                    corrections += u32::from(corrected);
                }
            }
            if tick == 120 {
                let (_, stand) = here.piloted.stand().expect("it walks");
                looked = stand.stance.map(Rotation::from_array);
            }
            if let (Some((n, a)), Some((m, b))) = (here.piloted.stand(), there.piloted.stand()) {
                let together = n == m
                    && a.frame == b.frame
                    && tick > 120
                    && !(SHOVED..SHOVED + 40).contains(&tick);
                if together {
                    let apart = DVec3::from(a.position).distance(b.position.into());
                    farthest = farthest.max(apart);
                }
            }
        }
        assert_eq!(corrections, 2);
        assert!(farthest < 0.05, "{farthest} m apart");
        let (_, stand) = here.piloted.stand().expect("it walked");
        assert_eq!(stand.frame, Some(grids::frame_id("1")));
        // It is not turned on it by how that turns.
        let stance = Rotation::from_array(stand.stance.expect("it is on the side of it"));
        let turned = stance.angle_between(looked.expect("it stood in tick 120"));
        assert!(turned < 0.03, "{turned} radians");
        let height = DVec3::from(stand.position).length() - f64::from(RADIUS);
        assert!((0.0..3.0).contains(&height), "{height} m over the ground");
        assert!(
            DVec3::from(stand.position).distance(start) > 3.0,
            "it walked"
        );
    }

    /// A ship flies over a piloted character that stands: taken aboard, it
    /// does not take a step back by how fast the ship goes.
    #[test]
    fn a_ship_that_passes_over_a_piloted_controller_does_not_shift_it() {
        let mut here = Piloting::new([0.0, 0.95, 0.0], Piloted::ahead());
        let mut ship = Deck::new(&mut here.sim, [-20.0, 1.0, 0.0]);
        let mut aboard = false;
        for tick in 0..120 {
            ship.at.position.x += 20.0 * f64::from(STEP_SECONDS);
            ship.tell(&mut here.sim);
            let before = here.shown[0];
            here.tick(Ask::default());
            let body = here.sim.owner_body[&here.owner];
            if group_of(&here.sim, body).is_grid() {
                let went = here.shown[0] - before;
                assert!(went.abs() < 0.1, "tick {tick}: {went}");
                aboard = true;
                break;
            }
        }
        assert!(aboard);
    }

    /// The network says where it is in the world. It stands on the deck of a
    /// ship that goes, and how fast the ship goes is not its own.
    #[test]
    fn a_mirrored_controller_rides_in_a_ship() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let mut ship = Deck::new(&mut sim, [0.0, 1.0, 0.0]);
        let mut carried = None;
        for _ in 0..60 {
            ship.at.position.x += 20.0 * f64::from(STEP_SECONDS);
            ship.tell(&mut sim);
            let at = ship.at.position - DVec3::Y * 0.08;
            let mut news = standing(instance, owner, at.to_array());
            if let Some(rows) = &mut news.rows {
                rows.upsert[0].moved = true;
            }
            let mirrored = Mirrored {
                velocity: [20.0, 0.0, 0.0],
                ..Mirrored::default()
            };
            news.mirrored.insert(owner, (mirrored, None));
            apply(&mut sim, Box::new(news));
            let out = sim.run(Vec::new(), STEP_SECONDS + 1e-5);
            for (name, batch) in out.batches {
                if name == NAME {
                    let Ok(results) = batch.downcast::<Vec<MoveOut>>() else {
                        // Where its feet came down.
                        continue;
                    };
                    carried = results.first().and_then(|result| result.mirrored);
                }
            }
        }
        let body = sim.owner_body[&owner];
        assert_eq!(group_of(&sim, body), Group::grid(0));
        let carried = carried.expect("it is mirrored");
        assert!((carried[0] - 20.0).abs() < 0.1, "{carried:?}");
        sim.with_state::<State, _>(|state, _| {
            assert!(state.controllers[&instance].grounded);
        });
    }

    /// The surface at `height` over everything.
    fn flood(sim: &mut Sim, height: f64) {
        use pulsar_liquids::{Liquid, Liquids, Pool, Surface};
        let water = Pool {
            object: Entity::DANGLING,
            liquid: Liquid::named("water"),
            surface: Surface::Flat(height),
            basin: None,
            flow: DVec3::ZERO,
            density: 1000.0,
        };
        let waters = Liquids {
            still: vec![water],
            ..Liquids::default()
        };
        crate::floating::Floating::show(sim, waters);
    }

    /// In water too, going in, down, up and out.
    #[test]
    fn a_piloted_controller_swims_the_same_on_both_machines() {
        let start = [0.0, 6.0, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        for machine in [&mut here, &mut there] {
            flood(&mut machine.sim, 4.0);
        }
        let mut late = std::collections::VecDeque::new();
        for tick in 0..400u32 {
            let pitch = if tick % 200 < 100 { -60.0 } else { 50.0 };
            let held = Held {
                jump: tick % 70 == 10,
                crouch: tick % 90 > 70,
                sprint: false,
            };
            here.tick(Ask::new([1.0, 0.0, 0.0], 0.0, pitch, held));
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 8 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    assert!(!here.piloted.answer(number, stand), "at {tick}");
                }
            }
        }
        assert!(here.shown[0] > 5.0 && here.shown[1] > 1.0 && here.shown[1] < 5.0);
    }

    /// Snow that anything sinks 20 cm into, past x = 2.
    struct Snow;

    impl SoftGround for Snow {
        fn at(&self, foot: &Foot, _: IsOpen<'_>) -> Option<Soft> {
            let Foot { place, pascals, .. } = *foot;
            assert!((25_000.0..60_000.0).contains(&pascals), "{pascals}");
            Some(Soft {
                depth: 0.3,
                sinks: if place.x > 2.0 { 0.2 } else { 0.0 },
                ..Default::default()
            })
        }
    }

    /// It slows down where it sinks, on the machine of the player and on the
    /// server alike.
    #[test]
    fn a_controller_goes_slower_in_deep_snow_the_same_on_both_machines() {
        let start = [0.0, 0.91, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        for machine in [&mut here, &mut there] {
            machine.sim.soft.0.push(std::sync::Arc::new(Snow));
        }
        let mut late = std::collections::VecDeque::new();
        let mut went = Vec::new();
        for tick in 0..240u32 {
            let before = here.shown[0];
            here.tick(Ask::new([1.0, 0.0, 0.0], 0.0, 0.0, Held::default()));
            went.push((here.shown[0] - before) as f32 / STEP_SECONDS);
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 8 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    assert!(!here.piloted.answer(number, stand), "at {tick}");
                }
            }
        }
        let fast = went.iter().copied().fold(0.0, f32::max);
        assert!((fast - 4.0).abs() < 0.1, "{fast} before the snow");
        let last = went[went.len() - 1];
        let slow = 4.0 * pulsar_treads::soft::walks(0.2);
        assert!((last - slow).abs() < 0.05, "{last}, not {slow}");
    }

    /// Ice where nothing is over it, past x = 2.
    struct Frozen;

    impl SoftGround for Frozen {
        fn at(&self, foot: &Foot, is_open: IsOpen<'_>) -> Option<Soft> {
            Some(if foot.place.x > 2.0 && is_open() {
                Soft {
                    depth: 0.008,
                    surface: ICE,
                    grip: 0.125,
                    ..Soft::default()
                }
            } else {
                Soft::default()
            })
        }
    }

    /// It runs onto the ice, cannot stop there, and the server has it slide as
    /// far. Shoes hold a tenth of the weight there: from 4 m/s that is about
    /// 8 m.
    #[test]
    fn a_controller_slides_on_ice_the_same_on_both_machines() {
        let start = [0.0, 0.91, 0.0];
        let mut here = Piloting::new(start, Piloted::ahead());
        let mut there = Piloting::new(start, Piloted::followed());
        for machine in [&mut here, &mut there] {
            machine.sim.soft.0.push(std::sync::Arc::new(Frozen));
        }
        let mut late = std::collections::VecDeque::new();
        let mut let_go = None;
        for tick in 0..420u32 {
            let runs = here.shown[0] < 2.2 && let_go.is_none();
            if !runs && let_go.is_none() {
                let_go = Some(here.shown[0]);
            }
            let way = if runs { 1.0 } else { 0.0 };
            here.tick(Ask::new([way, 0.0, 0.0], 0.0, 0.0, Held::default()));
            let asks: Vec<_> = here.piloted.unanswered().collect();
            there
                .piloted
                .hear(asks[0].0, asks.iter().map(|(_, ask)| *ask));
            there.tick(Ask::default());
            late.push_back(there.piloted.stand());
            if late.len() > 8 {
                if let Some((number, stand)) = late.pop_front().flatten() {
                    assert!(!here.piloted.answer(number, stand), "at {tick}");
                }
            }
        }
        let slid = here.shown[0] - let_go.expect("it got to the ice");
        assert!((6.5..9.0).contains(&slid), "{slid} m");
        let (_, stand) = here.piloted.stand().expect("it walked");
        assert_eq!(stand.velocity, [0.0; 2], "it stopped in the end");
    }

    /// A controller in water 4 m deep, by its component alone.
    struct Swimmer {
        sim: Sim,
        instance: Entity,
        owner: Entity,
        cfg: CharacterControllerComponent,
    }

    impl Swimmer {
        fn new(at: [f64; 3], cfg: CharacterControllerComponent) -> Self {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let floor = ColliderBuilder::cuboid(50.0, 0.5, 50.0).translation(Vector::Y * -0.5);
            sim.colliders.insert(floor.build(), Group::HOME);
            // A quay half a metre over the water.
            let quay =
                ColliderBuilder::cuboid(5.0, 2.25, 5.0).translation(Vector::new(10.0, 2.25, 0.0));
            sim.colliders.insert(quay.build(), Group::HOME);
            flood(&mut sim, 4.0);
            let mut start = standing(instance, owner, at);
            start.rows.as_mut().unwrap().upsert[0].cfg = cfg.clone();
            apply(&mut sim, Box::new(start));
            Self {
                sim,
                instance,
                owner,
                cfg,
            }
        }

        /// Goes at `velocity`, starting with `jump`.
        fn go(&mut self, velocity: [f32; 3], jump: Option<f32>, seconds: f32) {
            let (instance, owner) = (self.instance, self.owner);
            if let Some(speed) = jump {
                self.cfg.vertical_velocity = speed;
                self.cfg.asked.note(speed);
            }
            self.cfg.desired_velocity = velocity;
            let mut news = row(instance, owner, 0.0);
            news.rows.as_mut().unwrap().upsert[0].cfg = self.cfg.clone();
            apply(&mut self.sim, Box::new(news));
            for _ in 0..(seconds * 60.0) as u32 {
                self.sim.run(Vec::new(), STEP_SECONDS + 1e-5);
            }
        }

        fn tracked<R>(&mut self, read: impl Fn(&Tracked) -> R) -> R {
            let instance = self.instance;
            let state = |state: &mut State, _: &mut Sim| read(&state.controllers[&instance]);
            self.sim.with_state::<State, _>(state)
        }

        /// How far its feet are over the floor.
        fn feet(&self) -> f32 {
            let body = self.sim.owner_body[&self.owner];
            self.sim.bodies[body].translation().y - 0.9
        }
    }

    #[test]
    fn a_controller_walks_through_a_passage_and_keeps_going() {
        let mut swimmer = Swimmer::new([0.0, 0.9, 1.0], CharacterControllerComponent::default());
        swimmer.sim.floating = Default::default();
        // In going -Z, out 10 m east going +X.
        let opening = |x: f64, yaw: f64| pulsar_solids::Opening {
            centre: DVec3::new(x, 1.0, 0.0),
            turn: glam::DQuat::from_rotation_y(yaw),
            half: glam::DVec2::new(1.0, 1.0),
        };
        swimmer.sim.passages = vec![Passage {
            entry: opening(0.0, 0.0),
            exit: opening(-10.0, std::f64::consts::FRAC_PI_2),
        }];
        // Asked the same way all along, as by one who has not heard of it.
        swimmer.go([0.0, 0.0, -3.0], None, 1.0);
        let body = swimmer.sim.owner_body[&swimmer.owner];
        let at = swimmer.sim.bodies[body].translation();
        assert!(
            at.x > -9.0 && at.x < -7.0,
            "walked on out of the exit: {at}"
        );
        assert!(at.z.abs() < 0.05, "{at}");
    }

    #[test]
    fn a_controller_floats_with_its_head_out() {
        for from in [12.0, 4.0, 1.5] {
            let mut it = Swimmer::new([0.0, from, 0.0], Default::default());
            it.go([0.0; 3], None, 12.0);
            // 0.85 of 1.8 m under.
            assert!((it.feet() - (4.0 - 1.53)).abs() < 0.02, "{}", it.feet());
            assert!(it.tracked(|t| t.swimming && !t.grounded));
            assert!((it.tracked(|t| t.water_depth) - 1.53).abs() < 0.02);
        }
    }

    #[test]
    fn a_controller_dives_and_comes_up_but_not_out() {
        let mut it = Swimmer::new([0.0, 3.4, 0.0], Default::default());
        it.go([0.0, -1.0, 0.0], None, 1.5);
        assert!((it.feet() - 1.3).abs() < 0.5, "{}", it.feet());
        it.go([0.0, -1.0, 0.0], None, 3.0);
        assert!(
            it.feet() < 0.05 && it.tracked(|t| t.swimming),
            "on the floor"
        );
        it.go([0.0, 3.0, 0.0], None, 3.0);
        assert!((it.feet() - 2.47).abs() < 0.02, "{}", it.feet());
    }

    #[test]
    fn a_stroke_up_takes_a_controller_out_onto_a_quay() {
        let mut it = Swimmer::new([4.0, 3.4, 0.0], Default::default());
        it.go([2.0, 0.0, 0.0], None, 3.0);
        assert!(
            it.tracked(|t| t.swimming),
            "the quay is too high to step on"
        );
        it.go([2.0, 0.0, 0.0], Some(5.0), 1.5);
        assert!((it.feet() - 4.5).abs() < 0.05, "{}", it.feet());
        assert!(it.tracked(|t| t.grounded && !t.swimming && t.water_depth == 0.0));
    }

    #[test]
    fn a_controller_wades_where_it_can_stand_and_one_that_cannot_swim_walks() {
        let mut it = Swimmer::new([0.0, 0.95, 0.0], Default::default());
        flood(&mut it.sim, 1.0);
        it.go([1.0, 0.0, 0.0], None, 2.0);
        assert!(it.tracked(|t| t.grounded && !t.swimming));
        assert!((it.tracked(|t| t.water_depth) - 1.0).abs() < 0.05);
        let walks = CharacterControllerComponent {
            swims: false,
            ..Default::default()
        };
        let mut it = Swimmer::new([0.0, 0.95, 0.0], walks);
        it.go([1.0, 0.0, 0.0], None, 2.0);
        assert!(it.tracked(|t| t.grounded && !t.swimming));
    }

    /// Someone on the bow of a fast raft does not press it under.
    #[test]
    fn a_raft_stays_level_under_a_rider_at_speed() {
        let mut it = Swimmer::new([-10.0, 5.6, 1.8], Default::default());
        let raft = RigidBodyBuilder::dynamic().build();
        let raft = it.sim.insert_free(&At::upright([-10.0, 4.2, 0.0]), raft);
        let planks = ColliderBuilder::cuboid(1.6, 0.35, 2.6).mass(2200.0);
        it.sim
            .colliders
            .insert_with_parent(planks, raft, &mut it.sim.bodies);
        it.go([0.0; 3], None, 3.0);
        for step in 0..900 {
            it.sim.bodies[raft].apply_impulse(Vector::Z * 5000.0 / 60.0, true);
            it.go([0.0; 3], None, 1.0 / 60.0 + 1.0e-3);
            let bow = (*it.sim.bodies[raft].rotation() * Vector::Z).y;
            assert!(bow.abs() < 0.01, "after {step} steps the bow is at {bow}");
        }
        let raft = &it.sim.bodies[raft];
        assert!(raft.linvel().z > 4.5, "it is fast: {}", raft.linvel());
        assert!(it.tracked(|t| t.grounded && t.platform.is_some()));
    }

    /// On a raft that sails it goes along, and does in a jump as well; the raft
    /// lies deeper under it, on the side where it stands.
    #[test]
    fn a_controller_sails_on_a_raft() {
        let mut it = Swimmer::new([-10.8, 5.4, 0.0], Default::default());
        let raft = RigidBodyBuilder::dynamic().build();
        let raft = it.sim.insert_free(&At::upright([-10.0, 4.0, 0.0]), raft);
        let planks = ColliderBuilder::cuboid(1.5, 0.2, 1.5).density(500.0);
        it.sim
            .colliders
            .insert_with_parent(planks, raft, &mut it.sim.bodies);
        it.go([0.0; 3], None, 5.0);
        assert!(it.tracked(|t| t.grounded && t.platform.is_some()));
        // The planks are half under, and 80 kg on 9 m² take them deeper.
        let lies = |it: &Swimmer| *it.sim.bodies[raft].position();
        let deep = 4.0 - lies(&it).translation.y;
        assert!((deep - 0.08 / 9.0).abs() < 0.005, "{deep}");
        let west = lies(&it).transform_point(Vector::X * -1.5).y;
        let east = lies(&it).transform_point(Vector::X * 1.5).y;
        assert!(
            east - west > 0.02,
            "lists to where it stands: {west} {east}"
        );

        // Along z, past the quay.
        let place = |it: &Swimmer| {
            let body = it.sim.owner_body[&it.owner];
            it.sim.bodies[body].translation().z - lies(it).translation.z
        };
        let before = place(&it);
        let sail = |it: &mut Swimmer, jump: Option<f32>| {
            for step in 0..60 {
                it.sim.bodies[raft].set_linvel(Vector::Z * 4.0, true);
                it.go([0.0; 3], jump.filter(|_| step == 0), 1.0 / 60.0 + 1.0e-3);
            }
        };
        sail(&mut it, None);
        assert!(lies(&it).translation.z > 3.0, "it sails");
        assert!((place(&it) - before).abs() < 0.1, "{}", place(&it));
        sail(&mut it, Some(3.0));
        assert!((place(&it) - before).abs() < 0.3, "{}", place(&it));
        assert!(it.tracked(|t| t.grounded && t.platform.is_some()));

        // Put far away from it while it turns, the raft has no hold on it.
        it.sim.bodies[raft].set_angvel(Vector::new(0.0, 1.0, 0.3), true);
        let body = it.sim.owner_body[&it.owner];
        let there = Vector::new(0.0, 30.0, -400.0);
        it.sim.bodies[body].set_position(Pose::from_translation(there), true);
        it.go([0.0; 3], None, 0.5);
        let is = it.sim.bodies[body].translation();
        assert!(
            (is.x - there.x).abs() + (is.z - there.z).abs() < 0.01,
            "{is}"
        );
    }

    /// One that another machine moves stays where it is put, in the air too,
    /// and says whether it stands on something.
    #[test]
    fn a_mirrored_controller_moves_nowhere_by_itself() {
        for (height, stands) in [(5.0, false), (0.92, true)] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let floor = ColliderBuilder::cuboid(5.0, 0.5, 5.0).translation(Vector::Y * -0.5);
            sim.colliders.insert(floor.build(), Group::HOME);
            let mut news = standing(instance, owner, [0.0, height, 0.0]);
            let mirrored = Mirrored {
                velocity: [3.0, -2.0, 0.0],
                ..Mirrored::default()
            };
            news.mirrored.insert(owner, (mirrored, None));
            apply(&mut sim, Box::new(news));
            for _ in 0..30 {
                sim.run(Vec::new(), STEP_SECONDS + 1e-5);
            }
            let body = sim.owner_body[&owner];
            let at = sim.bodies[body].position().translation;
            assert_eq!([at.x, at.y, at.z], [0.0, height as f32, 0.0]);
            sim.with_state::<State, _>(|state, _| {
                let t = &state.controllers[&instance];
                assert_eq!(t.grounded, stands);
                assert_eq!(t.vertical, if stands { 0.0 } else { -2.0 });
            });
        }
    }

    /// The component lags the simulation by a run (the thread was late): the
    /// old speed it still holds must not replace the newer one, while a speed
    /// a script writes must.
    #[test]
    fn a_late_run_keeps_gravity_and_a_jump_still_applies() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let speed = |sim: &mut Sim| {
            sim.with_state::<State, _>(|state, _| state.controllers[&instance].vertical)
        };
        apply(&mut sim, Box::new(row(instance, owner, 0.0)));
        after_steps(&mut sim, 0.1, &mut Output::default());
        // Nothing came back yet: the component is rewritten, still at 0.
        apply(&mut sim, Box::new(row(instance, owner, 0.0)));
        after_steps(&mut sim, 0.1, &mut Output::default());
        assert!(
            (speed(&mut sim) + 0.2 * 9.81).abs() < 1e-4,
            "{}",
            speed(&mut sim)
        );
        // A script jumps.
        let mut jumps = row(instance, owner, 5.0);
        let cfg = &mut jumps.rows.as_mut().unwrap().upsert[0].cfg;
        cfg.asked.note(5.0);
        apply(&mut sim, Box::new(jumps));
        assert_eq!(speed(&mut sim), 5.0);
    }

    /// A kinematic box, and the body that moves it.
    fn mover(sim: &mut Sim, world: &mut World, at: [f64; 3], half: Vector) -> RigidBodyHandle {
        let body = sim.insert_body(
            world.spawn(),
            &At::upright(at),
            RigidBodyBuilder::kinematic_position_based().build(),
        );
        let slab = ColliderBuilder::cuboid(half.x, half.y, half.z).build();
        sim.colliders
            .insert_with_parent(slab, body, &mut sim.bodies);
        body
    }

    fn floored() -> Sim {
        let mut sim = Sim::default();
        let floor = ColliderBuilder::cuboid(20.0, 0.5, 20.0).translation(Vector::Y * -0.5);
        sim.colliders.insert(floor.build(), Group::HOME);
        sim
    }

    /// A door that closes on a standing character takes it along.
    #[test]
    fn a_door_pushes_a_standing_character_out_of_its_way() {
        let mut sim = floored();
        let mut world = World::new();
        let door = mover(
            &mut sim,
            &mut world,
            [-2.0, 1.5, 0.0],
            Vector::new(0.1, 1.5, 1.0),
        );
        let start = DVec3::new(0.0, 0.92, 0.0);
        let mut walker = character_tests::Walker::new(&mut sim, &mut world, start);
        for step in 1..=120 {
            // 2 m/s for two seconds.
            let x = -2.0 + 2.0 * step as f32 / 60.0;
            let to = Vector::new(x, 1.5, 0.0);
            sim.bodies[door].set_next_kinematic_translation(to);
            walker.go(&mut sim, Vector::ZERO);
            let ahead = walker.at.x - f64::from(x);
            assert!(ahead > 0.3, "step {step}: {ahead} ahead of the door");
        }
        assert!(walker.at.x > 2.4, "{}", walker.at);
        assert!((walker.at.y - 0.92).abs() < 0.05, "{}", walker.at);
    }

    /// Squeezed against a wall it gets out beside the door, not through either.
    #[test]
    fn a_character_squeezed_by_a_door_gets_out_to_a_side() {
        let mut sim = floored();
        let mut world = World::new();
        let wall = ColliderBuilder::cuboid(0.5, 1.5, 5.0).translation(Vector::new(1.5, 1.5, 0.0));
        sim.colliders.insert(wall.build(), Group::HOME);
        let door = mover(
            &mut sim,
            &mut world,
            [-1.5, 1.5, 0.0],
            Vector::new(0.1, 1.5, 0.5),
        );
        let start = DVec3::new(0.0, 0.92, 0.0);
        let mut walker = character_tests::Walker::new(&mut sim, &mut world, start);
        for step in 1..=120 {
            // Up to 0.15 m from the wall.
            let x = (-1.5 + step as f32 / 60.0).min(0.75);
            let to = Vector::new(x, 1.5, 0.0);
            sim.bodies[door].set_next_kinematic_translation(to);
            walker.go(&mut sim, Vector::ZERO);
            assert!(walker.at.x < 0.7, "step {step}: in the wall, {}", walker.at);
        }
        for _ in 0..30 {
            sim.bodies[door].set_next_kinematic_translation(Vector::new(0.9, 1.5, 0.0));
            walker.go(&mut sim, Vector::ZERO);
        }
        assert!(walker.at.z.abs() > 0.8, "{}", walker.at);
        assert!(walker.at.x < 0.7, "{}", walker.at);
    }

    /// A lift that comes down on a character does not press it into the floor
    /// or keep it under itself.
    #[test]
    fn a_descending_lift_pushes_a_character_out_from_under_it() {
        let mut sim = floored();
        let mut world = World::new();
        let lift = mover(
            &mut sim,
            &mut world,
            [0.0, 3.2, 0.0],
            Vector::new(0.6, 0.2, 0.6),
        );
        let start = DVec3::new(0.0, 0.92, 0.0);
        let mut walker = character_tests::Walker::new(&mut sim, &mut world, start);
        for step in 1..=200 {
            // 1 m/s, down to the floor.
            let y = (3.2 - step as f32 / 60.0).max(0.2);
            sim.bodies[lift].set_next_kinematic_translation(Vector::new(0.0, y, 0.0));
            walker.go(&mut sim, Vector::ZERO);
            assert!(
                (walker.at.y - 0.92).abs() < 0.1,
                "step {step}: {}",
                walker.at
            );
        }
        let beside = walker.at.x.abs().max(walker.at.z.abs());
        assert!(beside > 0.9, "{}", walker.at);
    }

    /// A character rides a kinematic platform whether a run has one step or
    /// two.
    #[test]
    fn a_character_rides_a_moving_platform_at_any_frame_rate() {
        for frame in [1.0 / 60.0, 1.0 / 30.0] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let platform = sim.insert_body(
                world.spawn(),
                &At::upright([0.0; 3]),
                RigidBodyBuilder::kinematic_position_based().build(),
            );
            let slab = ColliderBuilder::cuboid(20.0, 0.5, 5.0).build();
            sim.colliders
                .insert_with_parent(slab, platform, &mut sim.bodies);
            // Standing on the slab's top, at 0.5.
            apply(
                &mut sim,
                Box::new(standing(instance, owner, [-10.0, 1.42, 0.0])),
            );
            let body = sim.owner_body[&owner];
            for _ in 0..30 {
                sim.run(Vec::new(), frame);
            }
            let from = sim.bodies[body].translation().x;
            // 3 m/s for two seconds.
            let frames = (2.0 / frame).round() as usize;
            for i in 1..=frames {
                let to = Vector::new(3.0 * frame * i as f32, 0.0, 0.0);
                sim.bodies[platform].set_next_kinematic_translation(to);
                sim.run(Vec::new(), frame);
            }
            for _ in 0..5 {
                sim.run(Vec::new(), frame);
            }
            let ridden = sim.bodies[body].translation().x - from;
            assert!((5.4..6.4).contains(&ridden), "{frame}: rode {ridden}");
        }
    }
}

/// A controller on its own, for tests of what it walks on.
#[cfg(test)]
pub(crate) mod character_tests {
    use super::*;
    use crate::behavior::Row;

    pub struct Walker {
        instance: Entity,
        owner: Entity,
        pub at: DVec3,
        pub stance: Rotation,
        pub grounded: bool,
        pub ride: Option<Ride>,
        /// Where its feet came down.
        pub treads: Vec<Tread>,
    }

    impl Walker {
        pub fn new(sim: &mut Sim, world: &mut World, at: DVec3) -> Self {
            let mut walker = Self {
                instance: world.spawn(),
                owner: world.spawn(),
                at,
                stance: Rotation::IDENTITY,
                grounded: false,
                ride: None,
                treads: Vec::new(),
            };
            walker.tell(sim, Vector::ZERO, true);
            walker
        }

        fn tell(&mut self, sim: &mut Sim, velocity: Vector, moved: bool) {
            let mut transform =
                pulsar_world_registry::pulsar_scene_model::TransformValue::default();
            transform.position = self.at.to_array();
            let rows = Rows {
                replace: false,
                upsert: vec![Row {
                    instance: self.instance,
                    owner: self.owner,
                    transform,
                    moved,
                    cfg: CharacterControllerComponent {
                        desired_velocity: velocity.to_array(),
                        ..Default::default()
                    },
                }],
                remove: Vec::new(),
            };
            let news = News {
                rows: Some(rows),
                piloted: Vec::new(),
                mirrored: HashMap::new(),
                walks: Vec::new(),
                drawn: HashMap::new(),
            };
            apply(sim, Box::new(news));
        }

        pub fn jump(&self, sim: &mut Sim, speed: f32) {
            sim.with_state::<State, _>(|state, _| {
                if let Some(t) = state.controllers.get_mut(&self.instance) {
                    t.vertical = speed;
                }
            });
        }

        /// Walk at `velocity` with smoothing for `frames` frames of 1/150 s;
        /// the x it was shown at.
        pub fn shown_at_150(&mut self, sim: &mut Sim, velocity: Vector, frames: usize) -> Vec<f64> {
            self.tell(sim, velocity, false);
            sim.with_state::<State, _>(|state, _| {
                if let Some(t) = state.controllers.get_mut(&self.instance) {
                    t.cfg.smooth_motion = true;
                }
            });
            let mut shown = Vec::new();
            for _ in 0..frames {
                for (_, batch) in sim.run(Vec::new(), 1.0 / 150.0).batches {
                    if let Ok(batch) = batch.downcast::<Vec<Between>>() {
                        shown.extend(batch.iter().map(|one| one.position[0]));
                    }
                }
            }
            shown
        }

        /// One step at `velocity`, as if it stood level.
        pub fn go(&mut self, sim: &mut Sim, velocity: Vector) {
            self.tell(sim, self.stance * velocity, false);
            for (name, batch) in sim.run(Vec::new(), STEP_SECONDS + 1e-6).batches {
                if name != NAME {
                    continue;
                }
                let results = match batch.downcast::<Vec<MoveOut>>() {
                    Ok(results) => results,
                    Err(batch) => {
                        let treads = batch.downcast::<Vec<Tread>>().expect("its treads");
                        self.treads.extend(*treads);
                        continue;
                    }
                };
                for out in *results {
                    if out.owner == self.owner {
                        self.at = out.position.into();
                        (self.stance, self.grounded) = (out.stance, out.grounded);
                        self.ride = out.ride;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod smooth_tests {
    use super::*;

    #[test]
    fn a_smoothed_character_walks_evenly_between_steps() {
        let mut sim = Sim::default();
        let mut world = World::new();
        let shown = character_tests::Walker::new(&mut sim, &mut world, DVec3::ZERO).shown_at_150(
            &mut sim,
            Vector::new(6.0, 0.0, 0.0),
            12,
        );
        assert!(shown.len() >= 8, "{shown:?}");
        // 6 m/s at 150 frames a second is 4 cm a frame.
        for pair in shown.windows(2) {
            assert!((pair[1] - pair[0] - 0.04).abs() < 0.002, "{shown:?}");
        }
    }

    #[test]
    fn a_stride_is_shown_one_step_behind() {
        let step = 1.0 / 60.0;
        let one = Stride {
            from: DVec3::ZERO,
            to: DVec3::X,
            seconds: step,
        };
        for part in [0.0, 0.25, 1.0] {
            assert!((one.at(part, step).x - f64::from(part)).abs() < 1e-6);
        }
        // A run that took three steps at once: still one step behind.
        let three = Stride {
            seconds: 3.0 * step,
            ..one
        };
        assert!((three.at(0.0, step).x - 2.0 / 3.0).abs() < 1e-6);
        assert!((three.at(1.0, step).x - 1.0).abs() < 1e-6);
    }
}

/// Stairs, slopes and other worlds.
#[cfg(test)]
mod terrain_tests {
    use super::character_tests::Walker;
    use super::*;
    use pulsar_gravity::{Gravity, Well};

    /// A wide floor whose top is at 0.
    fn floored() -> Sim {
        let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
        let floor = ColliderBuilder::cuboid(20.0, 0.5, 20.0).translation(Vector::Y * -0.5);
        sim.colliders.insert(floor.build(), Group::HOME);
        sim
    }

    /// Walk toward +x for two seconds, from over the origin, at 2 m/s; where it
    /// rested at first and where it ended.
    fn walk_from_rest(mut sim: Sim) -> (DVec3, DVec3) {
        let mut world = World::new();
        let start = DVec3::new(0.0, 0.95, 0.0);
        let mut walker = Walker::new(&mut sim, &mut world, start);
        for _ in 0..30 {
            walker.go(&mut sim, Vector::ZERO);
        }
        let rest = walker.at;
        for _ in 0..120 {
            walker.go(&mut sim, Vector::new(2.0, 0.0, 0.0));
        }
        assert!(walker.grounded, "{}", walker.at);
        (rest, walker.at)
    }

    /// A block from x = 1 on, `height` tall.
    fn step(sim: &mut Sim, height: f32) {
        let block = ColliderBuilder::cuboid(5.0, height * 0.5, 5.0).translation(Vector::new(
            6.0,
            height * 0.5,
            0.0,
        ));
        sim.colliders.insert(block.build(), Group::HOME);
    }

    #[test]
    fn a_step_under_step_height_is_walked_up() {
        let mut sim = floored();
        step(&mut sim, 0.3);
        let (rest, end) = walk_from_rest(sim);
        assert!(end.x > 2.0, "{end}");
        assert!((end.y - rest.y - 0.3).abs() < 0.05, "{rest} {end}");
    }

    #[test]
    fn a_step_over_step_height_stops_the_character() {
        let mut sim = floored();
        step(&mut sim, 0.5);
        let (rest, end) = walk_from_rest(sim);
        assert!(end.x < 1.0, "{end}");
        assert!((end.y - rest.y).abs() < 0.05, "{rest} {end}");
    }

    #[test]
    fn stairs_are_walked_up() {
        let mut sim = floored();
        for (i, height) in [0.25_f32, 0.5, 0.75].into_iter().enumerate() {
            // Treads of 0.6 m, the last one long.
            let from = 1.0 + 0.6 * i as f32;
            let block = ColliderBuilder::cuboid(3.0, height * 0.5, 5.0).translation(Vector::new(
                from + 3.0,
                height * 0.5,
                0.0,
            ));
            sim.colliders.insert(block.build(), Group::HOME);
        }
        let (rest, end) = walk_from_rest(sim);
        assert!(end.x > 2.8, "{end}");
        assert!((end.y - rest.y - 0.75).abs() < 0.05, "{rest} {end}");
    }

    #[test]
    fn a_slope_under_the_limit_is_walked_up() {
        let mut sim = floored();
        // 30 degrees from the floor at x = 1 up toward +x.
        let slope = 30.0_f32.to_radians();
        let along = Vector::new(slope.cos(), slope.sin(), 0.0);
        let out = Vector::new(-slope.sin(), slope.cos(), 0.0);
        let foot = Vector::new(1.0, 0.0, 0.0);
        let ramp = ColliderBuilder::cuboid(5.0, 0.1, 5.0).position(Pose::from_parts(
            foot + along * 5.0 - out * 0.1,
            Rotation::from_rotation_z(slope),
        ));
        sim.colliders.insert(ramp.build(), Group::HOME);
        let (rest, end) = walk_from_rest(sim);
        assert!(end.x > 2.5, "{end}");
        assert!(end.y - rest.y > 0.7, "{rest} {end}");
    }

    /// Two round bodies with their own gravity, 50 m apart, and between them
    /// nothing: jumping off the one, a character lands on the other, feet first.
    #[test]
    fn a_character_jumps_from_one_world_to_a_nearby_one() {
        let mut sim = Sim::default();
        let mut world = World::new();
        let moon = DVec3::new(0.0, 50.0, 0.0);
        let wells = [(DVec3::ZERO, 20.0), (moon, 10.0)]
            .map(|(centre, radius)| Well {
                object: world.spawn(),
                centre,
                radius,
                pull: 9.81,
                reach: 200.0,
            })
            .to_vec();
        sim.pull(Gravity {
            level: DVec3::ZERO,
            wells,
        });
        for (centre, radius) in [(Vector::ZERO, 20.0), (Vector::new(0.0, 50.0, 0.0), 10.0)] {
            let ball = ColliderBuilder::ball(radius).translation(centre);
            sim.colliders.insert(ball.build(), Group::HOME);
        }
        let mut walker = Walker::new(&mut sim, &mut world, DVec3::Y * 20.95);
        for _ in 0..60 {
            walker.go(&mut sim, Vector::ZERO);
        }
        assert!(walker.grounded, "{}", walker.at);
        // Past where the two pull alike, a third of the way from the moon.
        walker.jump(&mut sim, 10.2);
        for _ in 0..600 {
            walker.go(&mut sim, Vector::ZERO);
        }
        assert!(walker.grounded, "{}", walker.at);
        let from_moon = walker.at.distance(moon);
        assert!(
            (from_moon - 10.92).abs() < 0.1,
            "{from_moon}, {}",
            walker.at
        );
        let up = walker.stance * Vector::Y;
        assert!(up.y < -0.99, "{up}");
    }
}
