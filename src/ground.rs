//! The solid things of other plugins (a voxel terrain) as colliders, where
//! bodies are.
//!
//! What is solid comes from the engine's contract ([`pulsar_solids`]): a
//! source cuts its surface into blocks and answers each as triangles, so
//! physics names no kind of ground. Only blocks near a dynamic body or a
//! character are colliders, so a planet costs what stands on it.
//!
//! Each body keeps the blocks around it, asked for again once it nears the
//! end of them; a sleeping body keeps its own. A block that changes keeps its
//! collider until the new surface is known, then the bodies near it wake. A
//! body never falls through ground that is still loading: it is held where it is
//! ([`Ground::lacking`], [`crate::holds`]), as it is in every place where a
//! source says that something solid is still to come ([`Coming`]). Everything
//! else goes on.
//!
//! # Ground that moves
//!
//! Blocks are in their source's own frame. Their colliders hang on
//! [`Anchor`]s, bodies that are where a part of the source is, so a planet
//! that turns or travels moves a few bodies and no block. An anchor of ground
//! that moves pushes and rubs as any moving body does, which takes along what
//! lies on it. What is close to such ground, or in the air of what pulls it
//! ([`Ground::carrier`]), is shown where it is on it ([`Ride`]).

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use glam::{DVec3, IVec3, Vec3};
use pulsar_gravity::{Gravity, Well};
use pulsar_scenedb::Entity;
use pulsar_solids::{
    Block, BlockId, Owner, PlacedSource, Placement, Region, SolidSource, Surface, UNNAMED,
};
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::groups::DEFAULT_LAYER;
use crate::math::{metres, single, At, StableMap, StableSet};
use crate::motion::{Aim, Motion};
use crate::sim::{ColliderInfo, Sim};
use crate::space::{Group, Space, NEAR};

/// The seconds of its motion for which a body's blocks are asked in advance,
/// and the metres around it beyond that. They are asked for again once those
/// it has last for no more than `RENEWED_SECONDS`: what is new then has that
/// long to load before the body is there.
const AHEAD_SECONDS: f32 = 0.5;
const RENEWED_SECONDS: f32 = 0.25;
const AROUND: f64 = 1.0;

/// How long the parts are, in metres, that a way ahead is asked for in. The way
/// of a fast body is long and thin: one box around it is mostly ground that it
/// never comes near, and grows with the cube of its speed. A body larger than
/// this has parts as long as itself.
const PART: f64 = 4.0;
/// How long they are where a way is held against those: none is then partly in
/// one and partly in the next.
const CHECKED: f64 = 0.5;
/// The most parts of one way.
const MAX_PARTS: f64 = 1024.0;

/// How long a block's collider is kept with no body near: one that turns
/// about, or bounces, is back at once, and a collider takes long to make.
const KEPT_SECONDS: f32 = 1.0;
/// Of the blocks a body waits for, only so many are asked for at a time, those
/// it comes to first: a source makes what it was asked for, and a body that
/// turned would wait for all that lay on its old way.
const ASKED_AT_ONCE: usize = 256;

/// How close to a body, beyond what it moves in the run, ground must be known.
const TOUCH: f64 = 0.1;

/// How long a body waits, at most, for a block that its source says is loading:
/// one that never comes must not hold it for good. Where a source says that
/// something is still to come ([`Coming`]), it waits for as long as that is
/// said: without it, it would fall out of the level.
const MAX_WAIT_SECONDS: f32 = 30.0;

/// The share of what an anchor is off, by rounding, that a step corrects: all
/// of it at once would shake what lies on it.
const CORRECTED: f64 = 0.1;

/// The sources of a scene, by registration name and their own id.
pub type Sources = Vec<(&'static str, PlacedSource)>;

/// Where something solid is still to come in the scene
/// ([`SolidSource::all_coming`]). Read on the game's thread with the rest of its
/// tick: what comes in a place may be a collider of an object, and a simulation
/// that is a tick behind must not hear that it is there before it has that.
#[derive(Default)]
pub struct Coming {
    places: Arc<[Place]>,
    /// Kept for the next tick's.
    found: Vec<Place>,
    regions: Vec<Region>,
}

/// A place something is still to come in, and the object that takes it along,
/// if one does ([`SolidSource::comes_with`]).
pub type Place = (Region, Option<Entity>);

/// What is still to come in a tick.
#[derive(Clone, Default)]
pub struct Arrivals {
    pub places: Arc<[Place]>,
    /// The objects that take such places along, and where they are
    /// ([`SolidSource::spaces`]).
    pub spaces: Vec<(Entity, Placement)>,
    /// The frames of the objects that take ground along.
    pub frames: HashMap<Entity, GroundFrame>,
    /// Where each source's blocks were when this was made
    /// ([`SolidSource::frame`]), by its name and id; nothing for one that has
    /// none. The simulation runs later and must not ask again: the ground may
    /// have gone on since, further than the time it is given for the run.
    pub stand: HashMap<(&'static str, u64), Placement>,
}

/// How places on ground are said between machines.
#[derive(Clone, Copy, Debug)]
pub struct GroundFrame {
    /// What every machine calls it ([`crate::grids::frame_id`]).
    pub id: u64,
    /// It is a rigid frame: places on it are said in it while it rests as well,
    /// so two machines agree about that when only one has seen it move.
    pub is_rigid: bool,
}

impl Arrivals {
    /// The objects that take `sources` or what is to come along.
    pub fn grounds(&self, sources: &Sources) -> Vec<Entity> {
        let of = sources.iter().filter_map(|(_, placed)| placed.of);
        let spaces = self.spaces.iter().map(|(object, _)| *object);
        of.map(|of| of.object).chain(spaces).collect()
    }
}

impl Coming {
    /// What is to come of all `sources` now. The places are the last ones, while
    /// they are the same.
    pub fn of(&mut self, sources: &Sources) -> Arrivals {
        self.found.clear();
        let mut spaces = Vec::new();
        let mut stand = HashMap::new();
        for (name, placed) in sources {
            let source = &placed.source;
            if let Some(frame) = source.frame() {
                stand.insert((*name, placed.id), frame);
            }
            self.regions.clear();
            source.all_coming(&mut self.regions);
            let places = self.regions.iter();
            self.found
                .extend(places.map(|place| (*place, source.comes_with(place))));
            source.spaces(&mut spaces);
        }
        if *self.places != *self.found {
            self.places = self.found.as_slice().into();
        }
        Arrivals {
            places: self.places.clone(),
            spaces,
            frames: HashMap::new(),
            stand,
        }
    }
}

/// A block, as this module names it: its source's place in
/// [`Ground::sources`], its own id and the group whose bodies it is there
/// for.
type Key = (u32, BlockId, Group);

/// A part of a source, [`NEAR`] long, for the bodies of a group.
type Part = (u32, IVec3, Group);

struct Source {
    name: &'static str,
    id: u64,
    of: Option<Owner>,
    source: Arc<dyn SolidSource>,
    /// Which changes were heard.
    cursor: u64,
    motion: Motion,
    /// It said where it is; before that it has no blocks.
    there: bool,
}

impl Source {
    fn object(&self) -> Option<Entity> {
        self.of.map(|of| of.object)
    }
}

struct Held {
    /// In its source's frame.
    bounds: Region,
    /// The part of its source it hangs on.
    cell: IVec3,
    collider: Option<ColliderHandle>,
    /// The bodies near it.
    bodies: StableSet<RigidBodyHandle>,
    /// Its surface has been answered once since the last of them came.
    known: bool,
    /// Seconds since a body was near.
    left: f32,
}

/// The body a part of a source hangs on, in the middle of that part: its
/// colliders are close to it, so f32 holds them.
struct Anchor {
    body: RigidBodyHandle,
    /// Colliders on it.
    blocks: usize,
}

/// The blocks of one source around a body.
struct Near {
    /// Where they were asked for, in the source's frame. Nowhere: they are to
    /// be asked for again.
    parts: Vec<Region>,
    blocks: Vec<BlockId>,
}

/// Blocks to ask for, in that order: a source makes those first that it is
/// asked for first.
#[derive(Default)]
struct Asked {
    blocks: StableSet<Key>,
    /// Those and some that are not to be asked for any more.
    order: Vec<Key>,
}

impl Asked {
    fn contains(&self, key: &Key) -> bool {
        self.blocks.contains(key)
    }

    fn insert(&mut self, key: Key) {
        if self.blocks.insert(key) {
            self.order.push(key);
        }
    }

    fn remove(&mut self, key: &Key) {
        self.blocks.remove(key);
    }

    fn iter(&self) -> impl Iterator<Item = &Key> {
        self.blocks.iter()
    }

    /// Goes on with those that `asks` says are still to be asked for.
    fn retain(&mut self, mut asks: impl FnMut(&Key) -> bool) {
        let blocks = &mut self.blocks;
        // One that was taken out and put in again is there twice.
        self.order.retain(|key| blocks.remove(key) && asks(key));
        blocks.extend(&self.order);
    }

    /// Asks for `first` before the others.
    fn put_first(&mut self, mut first: Vec<Key>) {
        first.append(&mut self.order);
        self.order = first;
    }
}

/// The ground around a session's bodies.
#[derive(Default)]
pub struct Ground {
    // Walking these makes colliders and bodies, and the solver takes them in
    // the order they were made: a seeded hash would make the same level run
    // differently every time.
    sources: StableMap<u32, Source>,
    next_source: u32,
    /// Where something is still to come, as of the tick of `sources`.
    coming: Arc<[Place]>,
    /// [`Arrivals::frames`].
    frames: HashMap<Entity, GroundFrame>,
    /// How the objects go that take such places along.
    spaces: StableMap<Entity, Motion>,
    /// The bodies that wait in such a place, and what takes that along.
    waits_on: HashMap<RigidBodyHandle, Entity>,
    blocks: StableMap<Key, Held>,
    anchors: StableMap<Part, Anchor>,
    near: HashMap<(RigidBodyHandle, u32), Near>,
    /// Blocks to ask for: new ones and changed ones.
    asked: Asked,
    /// What it collides with: ground is on the default layer.
    groups: InteractionGroups,
    /// How long each body has waited for a block.
    waited: HashMap<RigidBodyHandle, f32>,
}

/// What moves and takes a body along: the ground it is over, by its key, or the
/// object that the ground it waits for goes with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Carrier {
    Source(u32),
    Space(Entity),
}

/// A source of ground where a run left it, as scene queries see it.
#[derive(Clone)]
pub struct Shown {
    /// Its key in [`Ground::sources`].
    pub key: u32,
    pub source: Arc<dyn SolidSource>,
    pub of: Option<Owner>,
    pub at: Placement,
}

impl Shown {
    /// The surface type at `point` of the world, where `out` faces out of it.
    pub fn surface(&self, point: DVec3, out: Vec3) -> &'static str {
        made_of(&*self.source, &self.at, point, out)
    }
}

/// What `source`, which is `at`, is made of at `point` of the world: the
/// default surface type where it does not say.
fn made_of(source: &dyn SolidSource, at: &Placement, point: DVec3, out: Vec3) -> &'static str {
    let out = (at.rotation.inverse() * out.as_dvec3()).as_vec3();
    match source.surface_at(at.to_local(point), out) {
        UNNAMED => SurfaceType::Default.id(),
        surface => surface,
    }
}

impl PartialEq for Shown {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.source, &other.source)
            && (self.key, self.of, self.at) == (other.key, other.of, other.at)
    }
}

/// Where something is on ground that moves, for whoever shows both: the
/// simulation is a little behind the scene, and they must not part.
#[derive(Clone, Copy, Debug)]
pub struct Ride {
    /// The object the ground moves with.
    pub ground: Entity,
    /// In the ground's frame.
    pub at: Placement,
}

pub(crate) fn grown(region: Region, by: f64) -> Region {
    Region {
        min: region.min - by,
        max: region.max + by,
    }
}

fn joined(a: Region, b: Region) -> Region {
    Region {
        min: a.min.min(b.min),
        max: a.max.max(b.max),
    }
}

/// A body on its way.
pub(crate) struct Mover {
    /// In the world, with what its driver asks of the ground.
    pub bounds: Region,
    pub velocity: DVec3,
}

impl Mover {
    /// `None` when `handle` collides with nothing and nobody drives it.
    pub fn of(sim: &Sim, handle: RigidBodyHandle) -> Option<Self> {
        let body = sim.bodies.get(handle)?;
        let group = Group::of(body.user_data);
        // A character's own place is a step behind the ground it goes with,
        // and where it goes is not.
        let (from, to) = (body.position(), body.next_position());
        let ahead = metres(to.translation - from.translation);
        let touches = body
            .colliders()
            .iter()
            .filter_map(|&collider| sim.colliders.get(collider))
            .filter(|collider| !collider.is_sensor() && collider.is_enabled())
            .map(|collider| {
                let bounds = collider.compute_aabb();
                Region {
                    min: sim.space.world(group, bounds.mins) + ahead,
                    max: sim.space.world(group, bounds.maxs) + ahead,
                }
            })
            .reduce(joined);
        let driven = sim.reaches.get(&handle).map(|&around| {
            let at = sim.space.world(group, body.translation());
            Region::around(at, DVec3::splat(f64::from(around)))
        });
        let bounds = match (touches, driven) {
            (Some(touches), Some(driven)) => joined(touches, driven),
            (touches, driven) => touches.or(driven)?,
        };
        // Gravity's share of the fall is inside the margins its callers add.
        let velocity = sim.walking.get(&handle).copied().unwrap_or(body.linvel());
        Some(Self {
            bounds,
            velocity: metres(velocity),
        })
    }

    /// Where it may be within `seconds`.
    pub fn sweeps(&self, seconds: f32) -> Region {
        let moves = self.velocity * f64::from(seconds);
        joined(
            self.bounds,
            Region {
                min: self.bounds.min + moves,
                max: self.bounds.max + moves,
            },
        )
    }

    /// Its way over ground that goes by `motion` within `seconds`.
    fn way(&self, motion: &Motion, seconds: f32) -> Way {
        let seconds = f64::from(seconds);
        let moves = self.velocity * seconds;
        let then = Region {
            min: self.bounds.min + moves,
            max: self.bounds.max + moves,
        };
        Way {
            from: motion.now().around(&self.bounds),
            to: motion.after(seconds).around(&then),
        }
    }
}

/// The way of a body over ground, in the ground's frame.
struct Way {
    from: Region,
    to: Region,
}

impl Way {
    /// Boxes along it, one after the other, that hold it together with `around`
    /// metres of what is beside it. Each has about `long` metres of it.
    fn parts(&self, long: f64, around: f64) -> impl Iterator<Item = Region> + '_ {
        let moves = [self.to.min - self.from.min, self.to.max - self.from.max];
        let goes = moves.map(|by| by.length()).into_iter().fold(0.0, f64::max);
        let count = (goes / long).ceil().clamp(1.0, MAX_PARTS);
        let at = move |share: f64| Region {
            min: self.from.min + moves[0] * share,
            max: self.from.max + moves[1] * share,
        };
        (0..count as u32).map(move |n| {
            let [starts, ends] = [n, n + 1].map(|n| at(f64::from(n) / count));
            grown(joined(starts, ends), around)
        })
    }

    /// The parts to ask for.
    fn asked(&self) -> Vec<Region> {
        let size = (self.from.max - self.from.min).max_element();
        self.parts(PART.max(size), AROUND).collect()
    }

    /// Whether `asked` has all of it.
    fn is_in(&self, asked: &[Region]) -> bool {
        self.parts(CHECKED, TOUCH)
            .all(|part| asked.iter().any(|asked| asked.holds(&part)))
    }
}

/// The part of a source `origin` (its frame) is in, and its middle.
fn part(origin: DVec3) -> (IVec3, DVec3) {
    let cell = (origin / NEAR).floor();
    (cell.as_ivec3(), (cell + 0.5) * NEAR)
}

fn middle(cell: IVec3) -> DVec3 {
    (cell.as_dvec3() + 0.5) * NEAR
}

/// Where `group` has the anchor of the part `cell` of ground at `at`.
fn anchored(space: &Space, group: Group, at: &Placement, cell: IVec3) -> Pose {
    Pose::from_parts(
        space.local(group, at.to_world(middle(cell))),
        at.rotation.as_quat(),
    )
}

/// A run that begins with `aim` changes this for `handle`, which goes with
/// what goes by `motion`.
fn take_along(sim: &mut Sim, handle: RigidBodyHandle, aim: &Aim, motion: &Motion) {
    let Some(body) = sim.bodies.get_mut(handle) else {
        return;
    };
    let mut at: Placement = sim
        .space
        .at(Group::of(body.user_data), body.next_position())
        .into();
    let walks = sim.walking.get_mut(&handle);
    let velocity = walks.as_ref().map_or(body.linvel(), |walks| **walks);
    let (mut velocity, mut spin) = (metres(velocity), metres(body.angvel()));
    if aim.halts {
        velocity -= aim.was.velocity_at(at.position);
        spin -= aim.was.spin();
    }
    let turn = motion.now().rotation * aim.was.now().rotation.inverse();
    let turn = aim.jumped.then_some(turn);
    if let Some(turn) = turn {
        at = motion.now().then(&aim.was.now().sees(&at));
        (velocity, spin) = (turn * velocity, turn * spin);
    }
    if aim.starts {
        velocity += motion.velocity_at(at.position);
        spin += motion.spin();
    }
    match walks {
        Some(walks) => {
            *walks = single(velocity);
            if let Some(turn) = turn {
                let turned = sim.turned_along.entry(handle).or_default();
                *turned = (turn.as_quat() * *turned).normalize();
            }
        }
        None => {
            body.set_linvel(single(velocity), aim.starts);
            body.set_angvel(single(spin), aim.starts);
        }
    }
    if aim.jumped {
        sim.put(handle, &at.into());
    }
}

impl Ground {
    /// The scene's sources in a tick, and what is still to come in it
    /// ([`Coming::of`]).
    pub fn show(&mut self, sources: Sources, coming: Arrivals) {
        self.coming = coming.places;
        self.frames = coming.frames;
        for (object, at) in &coming.spaces {
            let known = self.spaces.entry(*object);
            known.or_insert_with(|| Motion::new(*at)).next = *at;
        }
        let told = |object: &Entity| coming.spaces.iter().any(|(of, _)| of == object);
        self.spaces.retain(|object, _| told(object));
        for (name, placed) in &sources {
            let frame = coming.stand.get(&(*name, placed.id)).copied();
            let at = frame.unwrap_or(Placement::IDENTITY);
            let known = self
                .sources
                .values_mut()
                .find(|s| s.name == *name && s.id == placed.id);
            let Some(known) = known else {
                self.sources.insert(
                    self.next_source,
                    Source {
                        name,
                        id: placed.id,
                        of: placed.of,
                        source: placed.source.clone(),
                        cursor: 0,
                        motion: Motion::new(at),
                        there: frame.is_some(),
                    },
                );
                self.next_source += 1;
                continue;
            };
            // Another one in its place: everything it holds changed.
            if !Arc::ptr_eq(&known.source, &placed.source) {
                known.source = placed.source.clone();
                known.cursor = 0;
            }
            if !known.there {
                known.motion = Motion::new(at);
            }
            if frame.is_some() {
                known.there = true;
                known.motion.next = at;
            }
        }
        self.sources.retain(|_, s| {
            sources
                .iter()
                .any(|(name, p)| s.name == *name && s.id == p.id)
        });
    }

    /// Where moving grounds were a tick before they were first shown here
    /// ([`Motion::came_from`]). Only for a simulation that has not run yet: in
    /// one that has, what lies on ground is where that is now.
    pub fn came_from(&mut self, were: &HashMap<Entity, Placement>) {
        for source in self.sources.values_mut().filter(|source| source.there) {
            if let Some(&was) = source.object().and_then(|object| were.get(&object)) {
                source.motion.came_from(was);
            }
        }
    }

    /// Sends ground that moves on its way for a run that ends `seconds` from
    /// now; `late` as [`Motion::aim`] has it.
    pub fn aim(&mut self, sim: &mut Sim, seconds: f32, late: Option<f32>) {
        let (seconds, late) = (f64::from(seconds), late.map(f64::from));
        self.aim_spaces(sim, seconds, late);
        let sources = self.sources.iter_mut();
        let news: HashMap<u32, Aim> = sources
            .filter_map(|(&key, source)| Some((key, source.motion.aim(seconds, late)?)))
            .collect();
        if news.is_empty() {
            return;
        }
        // All of them before any is moved: one that comes to where another
        // was does not take what that took along.
        let pull = self.pull_before(&sim.told, &news);
        let on_it: Vec<_> = sim
            .bodies
            .iter()
            .map(|(handle, _)| handle)
            .filter(|&handle| needs_ground(sim, handle))
            .filter_map(|handle| {
                let key = self.over(sim, &pull, handle)?;
                Some((handle, news.get(&key)?, &self.sources[&key].motion))
            })
            .collect();
        for (handle, aim, motion) in on_it {
            take_along(sim, handle, aim, motion);
        }
        for (&(key, cell, group), anchor) in &self.anchors {
            if !news.contains_key(&key) {
                continue;
            }
            let motion = &self.sources[&key].motion;
            if let Some(body) = sim.bodies.get_mut(anchor.body) {
                body.set_body_type(kind(motion), false);
                body.set_position(anchored(&sim.space, group, motion.now(), cell), false);
                sim.colliders.touch_body(body);
            }
        }
    }

    /// The same for the objects that what is still to come goes with, and the
    /// bodies that wait for that.
    fn aim_spaces(&mut self, sim: &mut Sim, seconds: f64, late: Option<f64>) {
        for (object, motion) in &mut self.spaces {
            let Some(aim) = motion.aim(seconds, late) else {
                continue;
            };
            for (handle, _) in self.waits_on.iter().filter(|(_, on)| *on == object) {
                take_along(sim, *handle, &aim, motion);
            }
        }
    }

    /// What pulled where before the `news`; `told` has it where the scene has
    /// the ground.
    fn pull_before(&self, told: &Gravity, news: &HashMap<u32, Aim>) -> Gravity {
        let mut pull = told.clone();
        for (key, aim) in news {
            let source = &self.sources[key];
            for well in &mut pull.wells {
                if source.object() == Some(well.object) {
                    let local = source.motion.next.to_local(well.centre);
                    well.centre = aim.was.now().to_world(local);
                }
            }
        }
        pull
    }

    /// Ground that moves goes on for a step of `seconds`, which the anchors do
    /// in it.
    pub fn step(&mut self, sim: &mut Sim, seconds: f32) {
        let long = f64::from(seconds);
        for motion in self.spaces.values_mut() {
            motion.step(long);
        }
        for (&key, source) in &mut self.sources {
            if !source.motion.moves() {
                source.motion.step(long);
                continue;
            }
            // It came to a halt: what lies on it may sleep.
            let halts = !source.motion.goes();
            let from = source.motion.step(long);
            let (to, spin) = (*source.motion.now(), source.motion.spin());
            for (&(_, cell, group), anchor) in self.anchors.iter().filter(|(part, _)| part.0 == key)
            {
                let Some(body) = sim.bodies.get_mut(anchor.body) else {
                    continue;
                };
                if halts {
                    if body.is_moving() {
                        body.set_linvel(Vector::ZERO, false);
                        body.set_angvel(Vector::ZERO, false);
                    }
                    continue;
                }
                let (from_at, to_at) = (from.to_world(middle(cell)), to.to_world(middle(cell)));
                let is = sim.space.world(group, body.translation());
                let velocity = (to_at - from_at + (from_at - is) * CORRECTED) / long;
                let off = from.rotation * body.rotation().as_dquat().inverse();
                let off = if off.w < 0.0 { -off } else { off };
                let spin = spin + off.normalize().to_scaled_axis() * CORRECTED / long;
                body.set_linvel(single(velocity), true);
                body.set_angvel(single(spin), true);
                sim.colliders.touch_body(body);
            }
        }
    }

    /// Where the pull of ground that moves comes from now: `told` has it where
    /// the scene has the ground.
    pub fn draw_along(&self, told: &[Well], wells: &mut [Well]) {
        for source in self.sources.values().filter(|s| s.motion.moves()) {
            for (told, well) in told.iter().zip(&mut *wells) {
                if source.object() == Some(told.object) {
                    let local = source.motion.next.to_local(told.centre);
                    well.centre = source.motion.now().to_world(local);
                }
            }
        }
    }

    /// Whether the ground that moves with `object` takes along who is near it.
    pub fn takes_along(&self, object: Entity) -> bool {
        self.sources
            .values()
            .any(|source| source.motion.moves() && source.object() == Some(object))
    }

    /// While `held`, between two steps, ground that moves is as ground that
    /// does not: what walks was taken along ([`Self::carried`]), and Rapier's
    /// controller would do it again, its own way.
    pub fn hold(&self, bodies: &mut RigidBodySet, held: bool) {
        for (part, anchor) in &self.anchors {
            let source = self.sources.get(&part.0);
            let Some(motion) = source.map(|s| &s.motion).filter(|m| m.moves()) else {
                continue;
            };
            if let Some(body) = bodies.get_mut(anchor.body) {
                let kind = if held {
                    RigidBodyType::Fixed
                } else {
                    kind(motion)
                };
                body.set_body_type(kind, false);
            }
        }
    }

    /// The source `handle` is close to, or whose pull it is in.
    /// `pull` is the gravity there.
    fn over(&self, sim: &Sim, pull: &Gravity, handle: RigidBodyHandle) -> Option<u32> {
        let close = self
            .sources
            .keys()
            .filter_map(|&source| Some((source, self.near.get(&(handle, source))?)))
            .filter(|(_, near)| !near.blocks.is_empty())
            .map(|(source, _)| source)
            .min();
        close.or_else(|| {
            let puller = pull.puller(sim.at(sim.bodies.get(handle)?).position)?;
            let pulls = |source: &Source| source.object() == Some(puller.object);
            self.sources
                .iter()
                .find(|(_, source)| pulls(source))
                .map(|(&key, _)| key)
        })
    }

    /// What moves and takes `handle` with it, if anything does.
    pub fn carrier(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<Carrier> {
        let moves = |carrier: &Carrier| self.motion(*carrier).is_some_and(Motion::moves);
        let space = self.waits_on.get(&handle).copied().map(Carrier::Space);
        if let Some(space) = space.filter(moves) {
            return Some(space);
        }
        if !self.sources.values().any(|s| s.motion.moves()) {
            return None;
        }
        let source = self.over(sim, &sim.gravity, handle).map(Carrier::Source);
        source.filter(moves)
    }

    /// How `carrier` goes.
    pub fn motion(&self, carrier: Carrier) -> Option<&Motion> {
        match carrier {
            Carrier::Source(key) => self.sources.get(&key).map(|source| &source.motion),
            Carrier::Space(object) => self.spaces.get(&object),
        }
    }

    /// The object that `carrier` is or goes with.
    fn object_of(&self, carrier: Carrier) -> Option<Entity> {
        match carrier {
            Carrier::Source(key) => self.sources.get(&key)?.object(),
            Carrier::Space(object) => Some(object),
        }
    }

    /// The ground that `handle` is on or over, as every machine calls it, and
    /// where that is: one that moves, else a rigid frame.
    pub fn frame_under(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<(u64, Placement)> {
        if self.frames.is_empty() {
            return None;
        }
        let frame_of = |carrier| self.frames.get(&self.object_of(carrier)?);
        let resting = || {
            if !self.frames.values().any(|frame| frame.is_rigid) {
                return None;
            }
            let space = self.waits_on.get(&handle).copied().map(Carrier::Space);
            let source = || self.over(sim, &sim.gravity, handle).map(Carrier::Source);
            let ground = space.or_else(source)?;
            frame_of(ground)?.is_rigid.then_some(ground)
        };
        let carrier = self.carrier(sim, handle).or_else(resting)?;
        Some((frame_of(carrier)?.id, *self.motion(carrier)?.now()))
    }

    /// Where the ground is that every machine calls `frame`.
    pub fn frame_at(&self, frame: u64) -> Option<Placement> {
        let is_it = |object: Entity| self.frames.get(&object).is_some_and(|its| its.id == frame);
        let mut sources = self.sources.values();
        let source = sources.find(|source| source.object().is_some_and(is_it));
        let space = || self.spaces.iter().find(|(object, _)| is_it(**object));
        let motion = source.map(|source| &source.motion);
        let motion = motion.or_else(|| space().map(|(_, motion)| motion));
        motion.map(|motion| *motion.now())
    }

    /// `other` hangs together with `body`, which waits: it goes where that goes.
    pub fn wait_with(&mut self, other: RigidBodyHandle, body: RigidBodyHandle) {
        if let Some(space) = self.waits_on.get(&body).copied() {
            self.waits_on.entry(other).or_insert(space);
        }
    }

    /// How moving ground takes `handle` along.
    pub fn carried(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<&Motion> {
        self.motion(self.carrier(sim, handle)?)
    }

    /// Where what is at `ride` is in the simulation, which is a little behind the
    /// scene. Its ground moved since the last frame.
    pub fn place(&mut self, ride: &Ride) -> Option<At> {
        let mut sources = self.sources.values_mut();
        let source = sources.find(|source| source.object() == Some(ride.ground))?;
        source.motion.in_flight();
        Some(source.motion.now().then(&ride.at).into())
    }

    /// Where something at `at` that goes with `handle` is on moving ground.
    pub fn ride(&self, sim: &Sim, handle: RigidBodyHandle, at: At) -> Option<Ride> {
        let carrier = self.carrier(sim, handle)?;
        Some(Ride {
            ground: self.object_of(carrier)?,
            at: self.motion(carrier)?.now().sees(&at.into()),
        })
    }

    /// Bring the colliders up to what bodies are near, for a run that ends
    /// `seconds` from now and `long` after the last. Returns the bodies that
    /// may touch something in it that is not known yet.
    pub fn lacking(&mut self, sim: &mut Sim, seconds: f32, long: f32) -> HashSet<RigidBodyHandle> {
        profiling::profile_scope!("Physics::Ground");
        if self.sources.is_empty() && self.blocks.is_empty() {
            self.waited.clear();
            self.waits_on.clear();
            return HashSet::new();
        }
        self.dress(sim);
        self.hear_changes();
        self.follow(sim, seconds);
        self.drop_unused(sim, long);
        self.ask(sim);
        self.anchors.retain(|_, anchor| {
            let used = anchor.blocks > 0;
            if !used {
                sim.remove(anchor.body);
            }
            used
        });
        let mut lacking = self.awaits(sim, seconds);
        let mut loading = self.loads(sim, seconds, &lacking);
        self.waited.retain(|body, _| loading.contains(body));
        let waited = &mut self.waited;
        loading.retain(|&body| {
            let waited = waited.entry(body).or_default();
            let before = *waited;
            *waited += long;
            if before < MAX_WAIT_SECONDS && *waited >= MAX_WAIT_SECONDS {
                tracing::warn!(
                    "a body goes on after {MAX_WAIT_SECONDS} s with its ground still loading: it \
                     may fall through it"
                );
            }
            *waited < MAX_WAIT_SECONDS
        });
        lacking.extend(loading);
        lacking
    }

    /// The project's layers may have changed.
    fn dress(&mut self, sim: &mut Sim) {
        let groups = sim.layers.groups(DEFAULT_LAYER);
        if groups == self.groups {
            return;
        }
        self.groups = groups;
        for handle in self.blocks.values().filter_map(|held| held.collider) {
            if let Some(collider) = sim.colliders.get_mut(handle) {
                collider.set_collision_groups(groups);
            }
        }
    }

    /// Blocks whose source changed there are asked for again.
    fn hear_changes(&mut self) {
        let mut changed = Vec::new();
        for (&at, source) in &mut self.sources {
            changed.clear();
            source.cursor = source.source.block_changes(source.cursor, &mut changed);
            if changed.is_empty() {
                continue;
            }
            for (key, held) in self.blocks.iter().filter(|(key, _)| key.0 == at) {
                if changed.iter().any(|region| region.meets(&held.bounds)) {
                    self.asked.insert(*key);
                }
            }
            // Its blocks may be elsewhere now.
            if changed.iter().any(|region| !region.min.is_finite()) {
                for (_, near) in self.near.iter_mut().filter(|((_, of), _)| *of == at) {
                    near.parts.clear();
                }
            }
        }
    }

    /// The blocks around the bodies that are awake.
    fn follow(&mut self, sim: &Sim, seconds: f32) {
        let gone: Vec<_> = self
            .near
            .keys()
            .filter(|(body, source)| {
                !needs_ground(sim, *body) || !self.sources.contains_key(source)
            })
            .copied()
            .collect();
        for near in gone {
            self.leave(sim, near);
        }
        let mut found = Vec::new();
        let mut first = Vec::new();
        for (handle, body) in sim.bodies.iter() {
            if !needs_ground(sim, handle) {
                continue;
            }
            // Ground that moves comes to a body that sleeps.
            let looks = |near: Option<&Near>, source: &Source| {
                source.there
                    && (!body.is_sleeping()
                        || source.motion.moves()
                        || near.is_none_or(|near| near.parts.is_empty()))
            };
            let sources: Vec<u32> = self
                .sources
                .iter()
                .filter(|(&at, source)| looks(self.near.get(&(handle, at)), source))
                .map(|(&at, _)| at)
                .collect();
            if sources.is_empty() {
                continue;
            }
            let mover = Mover::of(sim, handle);
            for at in sources {
                let near = (handle, at);
                let Some(mover) = &mover else {
                    self.leave(sim, near);
                    continue;
                };
                let source = &self.sources[&at];
                let now = mover.way(&source.motion, seconds.max(RENEWED_SECONDS));
                if self
                    .near
                    .get(&near)
                    .is_some_and(|near| now.is_in(&near.parts))
                {
                    continue;
                }
                let ahead = mover.way(&source.motion, seconds.max(AHEAD_SECONDS));
                let parts = ahead.asked();
                found.clear();
                for part in &parts {
                    source.source.blocks(part, &mut found);
                }
                // One may be in several.
                let mut kept = HashSet::with_capacity(found.len());
                found.retain(|&(id, _)| kept.insert(id));
                let group = Group::of(body.user_data);
                for &(id, bounds) in &found {
                    let key = (at, id, group);
                    let held = self.blocks.entry(key).or_insert_with(|| {
                        self.asked.insert(key);
                        Held {
                            bounds,
                            cell: IVec3::ZERO,
                            collider: None,
                            bodies: StableSet::default(),
                            known: false,
                            left: 0.0,
                        }
                    });
                    if self.asked.contains(&key) {
                        first.push(key);
                    }
                    held.bounds = bounds;
                    // Ground that changed is not as it was for a body that
                    // comes to it: it may be what broke off there.
                    if held.bodies.insert(handle) && self.asked.contains(&key) {
                        held.known = false;
                    }
                }
                let blocks: Vec<_> = found.iter().map(|&(id, _)| id).collect();
                if let Some(old) = self.near.insert(near, Near { parts, blocks }) {
                    for id in old.blocks.iter().filter(|id| !kept.contains(*id)) {
                        if let Some(held) = self.blocks.get_mut(&(at, *id, group)) {
                            held.bodies.remove(&handle);
                        }
                    }
                }
            }
        }
        // In the order a body comes to them.
        self.asked.put_first(first);
    }

    /// `handle` is near no ground any more. Before its group changes.
    pub fn forget(&mut self, sim: &Sim, handle: RigidBodyHandle) {
        let near: Vec<_> = self
            .near
            .keys()
            .filter(|(body, _)| *body == handle)
            .copied()
            .collect();
        for near in near {
            self.leave(sim, near);
        }
    }

    fn leave(&mut self, sim: &Sim, near: (RigidBodyHandle, u32)) {
        let (handle, source) = near;
        let Some(left) = self.near.remove(&near) else {
            return;
        };
        match sim.bodies.get(handle) {
            Some(body) => {
                let group = Group::of(body.user_data);
                for id in left.blocks {
                    if let Some(held) = self.blocks.get_mut(&(source, id, group)) {
                        held.bodies.remove(&handle);
                    }
                }
            }
            // Nobody knows its group any more.
            None => {
                let of_source = self.blocks.iter_mut().filter(|(key, _)| key.0 == source);
                of_source.for_each(|(_, held)| {
                    held.bodies.remove(&handle);
                });
            }
        }
    }

    fn drop_unused(&mut self, sim: &mut Sim, long: f32) {
        let Self {
            sources,
            blocks,
            anchors,
            asked,
            ..
        } = self;
        blocks.retain(|key, held| {
            let source_gone = !sources.contains_key(&key.0);
            if !source_gone {
                held.left = if held.bodies.is_empty() {
                    held.left + long
                } else {
                    0.0
                };
                let kept = held.collider.is_some() && held.left < KEPT_SECONDS;
                if kept || !held.bodies.is_empty() {
                    return true;
                }
            }
            asked.remove(key);
            take_off(sim, anchors, key, held);
            if source_gone {
                sim.wake(held.bodies.iter().copied());
            }
            false
        });
    }

    /// Take the blocks that are known by now.
    fn ask(&mut self, sim: &mut Sim) {
        let Self {
            sources,
            blocks,
            anchors,
            asked,
            groups,
            ..
        } = self;
        let mut loading: HashMap<RigidBodyHandle, usize> = HashMap::new();
        asked.retain(|key| {
            let (Some(source), Some(held)) = (sources.get(&key.0), blocks.get_mut(key)) else {
                return false;
            };
            // One that is only kept, with no body near, waits until one comes.
            let is_next = |body| {
                loading
                    .get(body)
                    .is_none_or(|&loading| loading < ASKED_AT_ONCE)
            };
            if !held.bodies.iter().any(is_next) {
                return true;
            }
            let surface = match source.source.block(key.1) {
                Block::Loading => {
                    for &body in &held.bodies {
                        *loading.entry(body).or_default() += 1;
                    }
                    return true;
                }
                Block::Open => None,
                Block::Surface(surface) => Some(surface),
            };
            take_off(sim, anchors, key, held);
            if let Some(surface) = surface {
                let (cell, middle) = part(surface.origin);
                let at = single(surface.origin - middle);
                if let Some(collider) = collider(surface, at, *groups, key.0) {
                    let on = anchor(sim, anchors, &source.motion, (key.0, cell, key.2));
                    let handle = sim
                        .colliders
                        .insert_with_parent(collider, on, &mut sim.bodies);
                    if let Some(Owner { object, component }) = source.of {
                        let info = ColliderInfo {
                            instance: component,
                            owner: object,
                            sensor: false,
                            // It has one for each place.
                            surface: SurfaceType::Default,
                        };
                        sim.collider_info.insert(handle, info);
                    }
                    held.cell = cell;
                    held.collider = Some(handle);
                }
            }
            if std::mem::replace(&mut held.known, true) {
                sim.wake(held.bodies.iter().copied());
            }
            false
        });
    }

    /// The bodies that may be, within `seconds`, where something solid is still
    /// to come.
    fn awaits(&mut self, sim: &Sim, seconds: f32) -> HashSet<RigidBodyHandle> {
        let waited_on = std::mem::take(&mut self.waits_on);
        let mut awaiting = HashSet::new();
        if self.coming.is_empty() {
            return awaiting;
        }
        let handles = sim.bodies.iter().map(|(handle, _)| handle);
        for handle in handles.filter(|&handle| needs_ground(sim, handle)) {
            // Once for each body: it goes over all its colliders.
            let Some(sweeps) = Mover::of(sim, handle).map(|mover| mover.sweeps(seconds)) else {
                continue;
            };
            // Where places of several objects meet, it stays with the one it is on.
            let before = waited_on.get(&handle);
            let places = self.coming.iter();
            let mut places = places.filter(|(place, _)| sweeps.meets(place)).peekable();
            let Some(&&(_, first)) = places.peek() else {
                continue;
            };
            let is_same = places.any(|(_, with)| with.is_some() && with.as_ref() == before);
            if let Some(with) = if is_same { before.copied() } else { first } {
                self.waits_on.insert(handle, with);
            }
            awaiting.insert(handle);
        }
        awaiting
    }

    /// The bodies that may touch, within `seconds`, a block not known yet, but
    /// for those that wait anyway (`awaiting`).
    fn loads(
        &self,
        sim: &Sim,
        seconds: f32,
        awaiting: &HashSet<RigidBodyHandle>,
    ) -> HashSet<RigidBodyHandle> {
        let mut loading = HashSet::new();
        // Of a body over a source: what it touches in the run.
        let mut touched: HashMap<(RigidBodyHandle, u32), Vec<Region>> = HashMap::new();
        for key in self.asked.iter() {
            let (Some(held), Some(source)) = (self.blocks.get(key), self.sources.get(&key.0))
            else {
                continue;
            };
            if held.known {
                continue;
            }
            for &handle in &held.bodies {
                if awaiting.contains(&handle) || loading.contains(&handle) {
                    continue;
                }
                let touched = touched.entry((handle, key.0)).or_insert_with(|| {
                    let way = Mover::of(sim, handle).map(|m| m.way(&source.motion, seconds));
                    way.map_or(Vec::new(), |way| way.parts(PART, TOUCH).collect())
                });
                if touched.iter().any(|part| part.meets(&held.bounds)) {
                    loading.insert(handle);
                }
            }
        }
        loading
    }

    /// The bodies are in the groups they are in now, and the groups where they
    /// are now.
    pub fn regroup(&mut self, sim: &mut Sim) {
        let group = |sim: &Sim, handle: &RigidBodyHandle| {
            sim.bodies
                .get(*handle)
                .map(|body| Group::of(body.user_data))
        };
        for (&(source, cell, group), anchor) in &self.anchors {
            let source = self.sources.get(&source);
            if let (Some(source), Some(body)) = (source, sim.bodies.get_mut(anchor.body)) {
                let pose = anchored(&sim.space, group, source.motion.now(), cell);
                if pose != *body.position() {
                    body.set_position(pose, false);
                    sim.colliders.touch_body(body);
                }
            }
        }
        let asked = std::mem::take(&mut self.asked);
        let mut renamed = HashMap::new();
        for (key, mut held) in std::mem::take(&mut self.blocks) {
            // Bodies that share a block are near each other.
            let to = held.bodies.iter().find_map(|body| group(sim, body));
            let to = to.unwrap_or(key.2);
            let new = (key.0, key.1, to);
            if let (true, Some(collider)) = (to != key.2, held.collider) {
                if let Some(source) = self.sources.get(&key.0) {
                    let part = (key.0, held.cell, to);
                    let on = anchor(sim, &mut self.anchors, &source.motion, part);
                    release(&mut self.anchors, &(key.0, held.cell, key.2));
                    sim.colliders
                        .set_parent(collider, Some(on), &mut sim.bodies);
                }
            }
            if asked.contains(&key) {
                renamed.insert(key, new);
            }
            match self.blocks.entry(new) {
                Entry::Vacant(entry) => drop(entry.insert(held)),
                // Two groups had it, and are one now.
                Entry::Occupied(mut entry) => {
                    let kept = entry.get_mut();
                    kept.bodies.extend(held.bodies.drain());
                    kept.known |= held.known;
                    if kept.collider.is_none() {
                        (kept.collider, kept.cell) = (held.collider, held.cell);
                    } else {
                        take_off(sim, &mut self.anchors, &new, &mut held);
                    }
                }
            }
        }
        // Still in the order the bodies come to them.
        for new in asked.order.iter().filter_map(|key| renamed.get(key)) {
            self.asked.insert(*new);
        }
    }

    /// The surface type of `collider` at `point` of the world, where `out`
    /// faces out of it; `None` when it is no ground.
    pub fn surface(&self, collider: &Collider, point: DVec3, out: Vec3) -> Option<&'static str> {
        let source = self.sources.get(&source_of(collider.user_data)?)?;
        Some(made_of(&*source.source, source.motion.now(), point, out))
    }

    /// The sources, for lines that go on past the colliders, each where it is
    /// now.
    pub fn shown(&self) -> Vec<Shown> {
        let shown = |(&key, source): (&u32, &Source)| Shown {
            key,
            source: source.source.clone(),
            of: source.of,
            at: *source.motion.now(),
        };
        self.sources.iter().map(shown).collect()
    }

    /// Blocks that are colliders now.
    #[cfg(test)]
    pub fn colliders(&self) -> usize {
        self.blocks
            .values()
            .filter(|held| held.collider.is_some())
            .count()
    }
}

/// What marks these colliders and the bodies they hang on (`user_data`): they
/// are no component's.
pub const GROUND: u128 = 1;
/// Where a collider's `user_data` has the key of its source.
const SOURCE: u32 = 32;

/// The key of the source that a collider of ground is of.
pub fn source_of(user_data: u128) -> Option<u32> {
    is_ground(user_data).then_some((user_data >> SOURCE) as u32)
}

pub fn is_ground(user_data: u128) -> bool {
    user_data & GROUND != 0
}

fn kind(motion: &Motion) -> RigidBodyType {
    if motion.moves() {
        RigidBodyType::KinematicVelocityBased
    } else {
        RigidBodyType::Fixed
    }
}

/// The anchor for one more collider of `part`, whose source goes by `motion`.
fn anchor(
    sim: &mut Sim,
    anchors: &mut StableMap<Part, Anchor>,
    motion: &Motion,
    part: Part,
) -> RigidBodyHandle {
    let (_, cell, group) = part;
    let anchor = anchors.entry(part).or_insert_with(|| {
        let mut body = RigidBodyBuilder::new(kind(motion))
            .user_data(group.tag(GROUND))
            .build();
        body.set_position(anchored(&sim.space, group, motion.now(), cell), false);
        Anchor {
            body: sim.bodies.insert(body),
            blocks: 0,
        }
    });
    anchor.blocks += 1;
    anchor.body
}

/// One collider less is on `part`.
fn release(anchors: &mut StableMap<Part, Anchor>, part: &Part) {
    if let Some(anchor) = anchors.get_mut(part) {
        anchor.blocks -= 1;
    }
}

/// Takes away the collider of the block `key`.
fn take_off(sim: &mut Sim, anchors: &mut StableMap<Part, Anchor>, key: &Key, held: &mut Held) {
    if let Some(collider) = held.collider.take() {
        sim.forget_info(collider);
        sim.remove_collider(collider);
        release(anchors, &(key.0, held.cell, key.2));
    }
}

/// Dynamic bodies rest on ground and characters walk on it. Other kinematic
/// bodies go where they are told.
pub(crate) fn needs_ground(sim: &Sim, handle: RigidBodyHandle) -> bool {
    sim.bodies.get(handle).is_some_and(|body| {
        body.is_enabled()
            && (body.is_dynamic() || sim.walking.contains_key(&handle))
            // What is in a physics grid stands on the grid's object.
            && !Group::of(body.user_data).is_grid()
    })
}

fn collider(
    surface: Surface,
    at: Vector,
    groups: InteractionGroups,
    source: u32,
) -> Option<Collider> {
    let Surface {
        vertices,
        triangles,
        ..
    } = surface;
    let vertices = vertices
        .into_iter()
        .map(|v| Vector::new(v.x, v.y, v.z))
        .collect();
    Some(
        ColliderBuilder::new(self::surface(vertices, triangles)?)
            .translation(at)
            .density(0.0)
            .collision_groups(groups)
            .user_data(GROUND | u128::from(source) << SOURCE)
            .build(),
    )
}

/// What stands on and slides over these triangles. None when they are none.
pub fn surface(vertices: Vec<Vector>, triangles: Vec<[u32; 3]>) -> Option<SharedShape> {
    // No triangle's edge catches what slides over it into the next one.
    let flags = TriMeshFlags::FIX_INTERNAL_EDGES;
    match SharedShape::trimesh_with_flags(vertices, triangles, flags) {
        Ok(shape) => Some(shape),
        Err(error) => {
            tracing::warn!("a surface is no collider: {error}");
            None
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::math::{vector, At};
    use glam::Vec3;
    use physics_api::world::{Filter, LayerMask, Ray as WorldRay};
    use pulsar_events::contacts::ContactChange;
    use pulsar_scenedb::Entity;
    use pulsar_solids::{ChangeLog, ColumnArea, Met, Ray, SolidColumns};
    use std::sync::Mutex;

    const SIZE: f64 = 2.0;

    /// A floor at y = 0 in blocks of 2 m, with blocks taken out.
    #[derive(Default)]
    pub(crate) struct Floor(Mutex<FloorState>);

    struct FloorState {
        at: Placement,
        /// The places it will be in, while there is none of it.
        coming: Vec<Region>,
        loading: bool,
        /// A block is made only once it was asked for.
        slow: bool,
        made: HashSet<[i32; 2]>,
        holes: HashSet<[i32; 2]>,
        changes: ChangeLog,
        answered: usize,
    }

    impl Default for FloorState {
        fn default() -> Self {
            Self {
                at: Placement::IDENTITY,
                coming: Vec::new(),
                loading: false,
                slow: false,
                made: HashSet::new(),
                holes: HashSet::new(),
                changes: ChangeLog::default(),
                answered: 0,
            }
        }
    }

    fn bounds([x, z]: [i32; 2]) -> Region {
        let min = DVec3::new(f64::from(x) * SIZE, -0.5, f64::from(z) * SIZE);
        Region {
            min,
            max: min + DVec3::new(SIZE, 1.0, SIZE),
        }
    }

    impl Floor {
        /// Its blocks load from now on, or are there.
        pub(crate) fn load(&self, loading: bool) {
            self.0.lock().unwrap().loading = loading;
        }

        /// There is none of it, and it comes in `places`; or it is there.
        fn comes(&self, places: &[Region]) {
            self.0.lock().unwrap().coming = places.to_vec();
        }

        fn dig(&self, at: [i32; 2]) {
            let mut state = self.0.lock().unwrap();
            state.holes.insert(at);
            state.changes.push(bounds(at));
        }
    }

    impl SolidSource for Floor {
        fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
            false
        }

        fn changes(&self, _: u64, _: &mut Vec<Region>) -> u64 {
            1
        }

        fn frame(&self) -> Option<Placement> {
            let state = self.0.lock().unwrap();
            state.coming.is_empty().then_some(state.at)
        }

        fn coming(&self) -> Option<Region> {
            let state = self.0.lock().unwrap();
            state.coming.iter().copied().reduce(joined)
        }

        fn all_coming(&self, out: &mut Vec<Region>) {
            out.extend(&self.0.lock().unwrap().coming);
        }

        fn block_changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
            self.0.lock().unwrap().changes.since(cursor, out)
        }

        fn blocks(&self, region: &Region, out: &mut Vec<(BlockId, Region)>) {
            let cells = |axis: usize| {
                let cell = |v: f64| (v / SIZE).floor() as i32;
                cell(region.min[axis])..=cell(region.max[axis])
            };
            for x in cells(0) {
                for z in cells(2) {
                    if bounds([x, z]).meets(region) {
                        out.push((BlockId([x, z, 0, 0]), bounds([x, z])));
                    }
                }
            }
        }

        fn block(&self, BlockId([x, z, ..]): BlockId) -> Block {
            let mut state = self.0.lock().unwrap();
            if state.loading || (state.slow && state.made.insert([x, z])) {
                return Block::Loading;
            }
            state.answered += 1;
            if state.holes.contains(&[x, z]) {
                return Block::Open;
            }
            let size = SIZE as f32;
            Block::Surface(Surface {
                origin: DVec3::new(f64::from(x) * SIZE, 0.0, f64::from(z) * SIZE),
                vertices: vec![
                    Vec3::ZERO,
                    Vec3::new(0.0, 0.0, size),
                    Vec3::new(size, 0.0, size),
                    Vec3::new(size, 0.0, 0.0),
                ],
                triangles: vec![[0, 1, 2], [0, 2, 3]],
            })
        }

        fn raycast(&self, ray: &Ray) -> Option<Met> {
            let distance = -ray.from.y / ray.way.y;
            let at = ray.at(distance);
            let cell = [at.x, at.z].map(|v| (v / SIZE).floor() as i32);
            let there = (0.0..=ray.reach).contains(&distance)
                && !self.0.lock().unwrap().holes.contains(&cell);
            there.then_some(Met {
                distance,
                normal: DVec3::Y,
            })
        }

        /// Planks, and snow from an x of 0 down.
        fn surface_at(&self, point: DVec3, out: Vec3) -> &'static str {
            assert!(out.y > 0.99 && point.y.abs() < 0.05, "{point} {out}");
            if point.x < 0.0 {
                "snow"
            } else {
                "wood"
            }
        }
    }

    fn floors_owner() -> Owner {
        Owner {
            object: Entity::from_bits(7),
            component: Entity::from_bits(8),
        }
    }

    pub(crate) fn scene() -> (Arc<Floor>, Sim) {
        let floor = Arc::new(Floor::default());
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        (floor, sim)
    }

    fn sources(floor: &Arc<Floor>) -> Sources {
        let placed = PlacedSource {
            id: 1,
            of: Some(floors_owner()),
            source: floor.clone(),
        };
        vec![("floor", placed)]
    }

    fn show(sim: &mut Sim, floor: &Arc<Floor>) {
        let sources = sources(floor);
        let coming = Coming::default().of(&sources);
        sim.ground.show(sources, coming);
    }

    pub(crate) fn body(
        sim: &mut Sim,
        at: [f32; 3],
        velocity: [f32; 3],
        shape: ColliderBuilder,
    ) -> RigidBodyHandle {
        let body = RigidBodyBuilder::dynamic().linvel(vector(velocity)).build();
        let at = At::upright(at.map(f64::from));
        let handle = sim.insert_body(Entity::DANGLING, &at, body);
        sim.colliders
            .insert_with_parent(shape.build(), handle, &mut sim.bodies);
        handle
    }

    pub(crate) fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * 60.0) as usize {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
    }

    fn at(sim: &Sim, body: RigidBodyHandle) -> Vector {
        sim.bodies[body].translation()
    }

    /// A ray meets ground at any distance, where nobody is and no block was
    /// asked for, wherever the ground is by now; where it is a collider as
    /// well it is met once.
    #[test]
    fn a_ray_meets_ground_that_is_no_collider() {
        let ray = |from: DVec3, way: Vec3, length: f32| physics_api::world::Ray {
            origin: from,
            direction: way,
            length,
        };
        let everything = Filter::default();
        let (floor, mut sim) = scene();
        run(&mut sim, 0.02);
        let snapshot = sim.snapshot().expect("there is ground");
        assert_eq!(sim.ground.colliders(), 0);
        let from = DVec3::new(1.0, 300.0, 1.0);
        let slanted = ray(from, Vec3::new(40.0, -3.0, 0.0), 10_000.0);
        let hit = snapshot.raycast(&slanted, &everything).expect("ground");
        assert!(
            hit.point.distance(DVec3::new(4001.0, 0.0, 1.0)) < 0.01,
            "{hit:?}"
        );
        assert_eq!(
            (hit.object, hit.normal),
            (Some(floors_owner().object), Vec3::Y)
        );
        assert_eq!(snapshot.raycast_all(&slanted, &everything).len(), 1);
        let nothing = [
            Filter {
                only_dynamic: true,
                ..everything
            },
            Filter {
                ignore: &[floors_owner().object],
                ..everything
            },
            Filter::on(LayerMask::NONE),
        ];
        for filter in &nothing {
            assert!(snapshot.raycast(&slanted, filter).is_none(), "{filter:?}");
        }
        assert!(snapshot
            .raycast(&ray(from, slanted.direction, 3_000.0), &everything)
            .is_none());
        run(&mut sim, 0.02);
        assert!(sim.snapshot().is_none(), "nothing changed");

        // Under a body it is a collider too, and past the body's own.
        let cube = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], cube);
        run(&mut sim, 0.1);
        assert!(sim.ground.colliders() > 0);
        let snapshot = sim.snapshot().expect("a body");
        let down = ray(DVec3::new(1.1, 5.0, 1.1), -Vec3::Y, 50.0);
        let hits = snapshot.raycast_all(&down, &everything);
        let at: Vec<f32> = hits.iter().map(|hit| hit.distance).collect();
        assert_eq!(at.len(), 2, "{at:?}");
        assert!((at[0] - 4.5).abs() < 0.02 && (at[1] - 5.0).abs() < 0.02);
        assert_eq!(hits[1].object, Some(floors_owner().object));
        let first = snapshot.raycast(&down, &everything).expect("the body");
        assert_eq!(first.distance, at[0]);

        // Ground that was put elsewhere, on its side.
        let (floor, mut sim) = {
            drop((floor, sim));
            scene()
        };
        run(&mut sim, 0.02);
        sim.snapshot();
        floor.0.lock().unwrap().at = Placement {
            position: DVec3::new(500.0, 0.0, 0.0),
            rotation: glam::DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2),
        };
        show(&mut sim, &floor);
        run(&mut sim, 0.5);
        let snapshot = sim.snapshot().expect("it moved");
        let hit = snapshot
            .raycast(&ray(DVec3::ZERO, Vec3::X, 1_000.0), &everything)
            .expect("ground");
        assert!((hit.distance - 500.0).abs() < 0.01, "{hit:?}");
        assert!(hit.normal.distance(-Vec3::X) < 1.0e-3, "{hit:?}");
    }

    /// Nothing falls where ground is still being made; elsewhere it does.
    #[test]
    fn a_body_waits_for_ground_that_is_being_made() {
        let floor = Arc::new(Floor::default());
        let place = Region::around(DVec3::ZERO, DVec3::splat(50.0));
        floor.comes(&[place]);
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let cube = || ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let there = body(&mut sim, [1.0, 2.0, 1.0], [0.0; 3], cube());
        run(&mut sim, 1.0);
        assert_eq!(at(&sim, there).y, 2.0);

        floor.comes(&[]);
        show(&mut sim, &floor);
        run(&mut sim, 2.0);
        assert!((at(&sim, there).y - 0.25).abs() < 0.02);

        // Far from where another one comes, bodies move.
        floor.comes(&[place]);
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let away = body(&mut sim, [90.0, 2.0, 1.0], [0.0; 3], cube());
        run(&mut sim, 0.5);
        assert!(at(&sim, away).y < 1.5);
    }

    /// Ground that comes in two places, for the tests below.
    fn two_places() -> [Region; 2] {
        [-100.0, 100.0].map(|x| Region::around(DVec3::X * x, DVec3::splat(10.0)))
    }

    fn falls(sim: &mut Sim, x: f32) -> RigidBodyHandle {
        let ball = ColliderBuilder::ball(0.25);
        body(sim, [x, 2.0, 1.0], [0.0; 3], ball)
    }

    /// Bodies wait in each place where ground is to come, and none between them.
    #[test]
    fn a_body_between_two_places_does_not_wait() {
        let floor = Arc::new(Floor::default());
        floor.comes(&two_places());
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let [low, between, high] = [-100.0, 0.0, 100.0].map(|x| falls(&mut sim, x));
        run(&mut sim, 1.0);
        assert_eq!([low, high].map(|body| at(&sim, body).y), [2.0; 2]);
        assert!(at(&sim, between).y < -1.0, "{}", at(&sim, between));
    }

    /// The simulation goes by the tick it was given, not by what is there since:
    /// it does not have what came yet.
    #[test]
    fn a_body_waits_until_its_tick_has_the_ground() {
        let floor = Arc::new(Floor::default());
        floor.comes(&two_places());
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let there = falls(&mut sim, 100.0);
        run(&mut sim, 0.5);
        floor.comes(&[]);
        run(&mut sim, 0.5);
        assert_eq!(at(&sim, there).y, 2.0, "it runs on an older tick");
        show(&mut sim, &floor);
        run(&mut sim, 2.0);
        assert!((at(&sim, there).y - 0.25).abs() < 0.02);
    }

    /// Only a block that never comes is given up.
    #[test]
    fn a_body_waits_for_as_long_as_ground_is_to_come() {
        let floor = Arc::new(Floor::default());
        floor.comes(&two_places());
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let there = falls(&mut sim, 100.0);
        run(&mut sim, MAX_WAIT_SECONDS + 5.0);
        assert_eq!(at(&sim, there).y, 2.0);
        floor.comes(&[]);
        show(&mut sim, &floor);
        run(&mut sim, 2.0);
        assert!((at(&sim, there).y - 0.25).abs() < 0.02);

        let (floor, mut sim) = scene();
        floor.load(true);
        let there = falls(&mut sim, 1.0);
        run(&mut sim, MAX_WAIT_SECONDS - 5.0);
        assert!(at(&sim, there).y > 0.0, "{}", at(&sim, there));
        run(&mut sim, 10.0);
        assert!(at(&sim, there).y < -1.0, "{}", at(&sim, there));
    }

    /// A planet that flies and turns, and has no ground of its own but what is to
    /// come around `place` on it.
    struct Planet {
        at: Mutex<Placement>,
        place: Option<DVec3>,
    }

    impl Planet {
        const SPEED: f64 = 900.0;

        fn object() -> Entity {
            Entity::from_bits(9)
        }

        /// Where it is after `frames`.
        fn after(frames: u32) -> Placement {
            let seconds = f64::from(frames) / 60.0;
            Placement {
                position: DVec3::new(seconds * Self::SPEED, 0.0, 0.0),
                rotation: glam::DQuat::from_rotation_y(0.2 * seconds),
            }
        }
    }

    impl SolidSource for Planet {
        fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
            true
        }

        fn changes(&self, _: u64, _: &mut Vec<Region>) -> u64 {
            1
        }

        fn all_coming(&self, out: &mut Vec<Region>) {
            let at = self.at.lock().unwrap();
            let around = |place| Region::around(at.to_world(place), DVec3::splat(20.0));
            out.extend(self.place.map(around));
        }

        fn spaces(&self, out: &mut Vec<(Entity, Placement)>) {
            out.push((Self::object(), *self.at.lock().unwrap()));
        }

        fn comes_with(&self, _: &Region) -> Option<Entity> {
            Some(Self::object())
        }
    }

    /// The ground of a planet can be colliders that are still on the disk. Who
    /// waits for them stays where it is on the planet, not in the level, and goes
    /// on with it afterwards. What hangs together with it does too.
    #[test]
    fn a_body_goes_along_with_what_its_ground_comes_with() {
        let place = DVec3::new(30.0, 2.0, 1.0);
        let mut sim = Sim::default();
        let cube = || ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let waits = body(&mut sim, [30.0, 2.0, 1.0], [0.0; 3], cube());
        let joined = body(&mut sim, [30.0, 60.0, 1.0], [0.0; 3], cube());
        let joint = FixedJointBuilder::new().local_anchor1(Vector::new(0.0, 58.0, 0.0));
        sim.impulse_joints.insert(waits, joined, joint, true);

        let show = |sim: &mut Sim, frame: u32, place: Option<DVec3>| {
            let planet = Planet {
                at: Mutex::new(Planet::after(frame)),
                place,
            };
            let source: Arc<dyn SolidSource> = Arc::new(planet);
            let (id, of) = (3, None);
            let sources = vec![("planet", PlacedSource { id, of, source })];
            let coming = Coming::default().of(&sources);
            sim.ground.show(sources, coming);
            sim.run(Vec::new(), 1.0 / 60.0);
        };
        show(&mut sim, 0, Some(place));
        for frame in 1..=120 {
            show(&mut sim, frame, Some(place));
            for (body, y) in [(waits, 2.0), (joined, 60.0)] {
                let wanted = Planet::after(frame).to_world(DVec3::new(30.0, y, 1.0));
                let is = sim.at(&sim.bodies[body]).position;
                assert!(is.distance(wanted) < 0.1, "{frame}: at {is}, not {wanted}");
            }
        }
        let ride = sim.ground.ride(&sim, waits, sim.at(&sim.bodies[waits]));
        let ride = ride.expect("it goes along");
        assert_eq!(ride.ground, Planet::object());
        assert!(ride.at.position.distance(place) < 0.1);

        show(&mut sim, 121, None);
        let velocity = metres(sim.bodies[waits].linvel());
        assert!((velocity.x - Planet::SPEED).abs() < 10.0, "{velocity}");
        assert!(velocity.y < 0.0, "it falls: {velocity}");
        for frame in 122..150 {
            show(&mut sim, frame, None);
        }
        assert!(at(&sim, waits).y < 1.5);
    }

    /// A simulation that starts with the ground already on its way, as on a
    /// server that a crate comes to, does not let the ground stand for a run
    /// while the crate goes on: that left it a tick's way off, 15 m at 900 m/s.
    #[test]
    fn what_goes_with_ground_already_in_flight_stays_on_it_from_the_first_run() {
        const SPEED: f64 = 900.0;
        let after = |frames: u32| Placement {
            position: DVec3::new(f64::from(frames) * SPEED / 60.0, 0.0, 0.0),
            ..Placement::IDENTITY
        };
        let floor = Arc::new(Floor::default());
        floor.0.lock().unwrap().at = after(1);
        let mut sim = Sim::default();
        let place = DVec3::new(1.0, 0.25, 1.0);
        let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let there = after(1).to_world(place).as_vec3().to_array();
        let handle = body(&mut sim, there, [SPEED as f32, 0.0, 0.0], shape);
        show(&mut sim, &floor);
        let object = floors_owner().object;
        sim.ground.came_from(&HashMap::from([(object, after(0))]));
        let at = Placement {
            position: place,
            ..Placement::IDENTITY
        };
        sim.owner_body.insert(Entity::DANGLING, handle);
        let ride = Ride { ground: object, at };
        sim.placed.insert(Entity::DANGLING, Some(ride));
        sim.run(Vec::new(), 1.0 / 60.0);
        let wanted = after(1).to_world(place);
        let is = sim.at(&sim.bodies[handle]).position;
        assert!(is.distance(wanted) < 0.5, "at {is}, not {wanted}");
    }

    /// The simulation runs on its own thread, and the scene may have moved the
    /// ground again before it does. It goes to where the ground was when it
    /// was asked, in the time it was given: to where it is by now, what stands
    /// on it was left a tick's way off when the next run found the ground
    /// where it already was.
    #[test]
    fn ground_goes_where_it_was_when_the_run_was_asked_for() {
        const SPEED: f64 = 900.0;
        let after = |frames: u32| Placement {
            position: DVec3::new(f64::from(frames) * SPEED / 60.0, 0.0, 0.0),
            ..Placement::IDENTITY
        };
        let floor = Arc::new(Floor::default());
        floor.0.lock().unwrap().at = after(0);
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let handle = body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], shape);
        run(&mut sim, 0.5);
        let place = after(0).to_local(sim.at(&sim.bodies[handle]).position);
        let sources = sources(&floor);
        for frame in 1..=30 {
            floor.0.lock().unwrap().at = after(frame);
            let coming = Coming::default().of(&sources);
            // The scene goes on before the simulation gets to it.
            floor.0.lock().unwrap().at = after(frame + 1);
            sim.ground.show(sources.clone(), coming);
            sim.run(Vec::new(), 1.0 / 60.0);
            let wanted = after(frame).to_world(place);
            let is = sim.at(&sim.bodies[handle]).position;
            assert!(is.distance(wanted) < 0.5, "{frame}: at {is}, not {wanted}");
        }
    }

    /// A tick in which nothing changed hands the last one's places on.
    #[test]
    fn places_are_made_anew_only_when_they_change() {
        let floor = Arc::new(Floor::default());
        let sources = sources(&floor);
        let mut coming = Coming::default();
        floor.comes(&two_places());
        let first = coming.of(&sources).places;
        let regions = |places: &[Place]| places.iter().map(|it| it.0).collect::<Vec<_>>();
        assert_eq!(regions(&first), two_places());
        assert!(Arc::ptr_eq(&first, &coming.of(&sources).places));
        floor.comes(&two_places()[..1]);
        assert_eq!(regions(&coming.of(&sources).places), two_places()[..1]);
        floor.comes(&[]);
        assert!(coming.of(&sources).places.is_empty());
    }

    /// Ground that jumps on every run and is made where it is asked for: what
    /// lies on it went along, so it asks for the ground it has, and nothing
    /// waits.
    #[test]
    fn ground_that_goes_on_jumping_does_not_stop_the_simulation() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().slow = true;
        let cube = || ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let rests = body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], cube());
        run(&mut sim, 0.5);
        let falls = body(&mut sim, [1.0, 1000.0, 1.0], [0.0; 3], cube());
        run(&mut sim, 0.1);
        let height = |sim: &Sim| sim.at(&sim.bodies[falls]).position.y;
        let before = height(&sim);

        const JUMP: f64 = 500.0;
        for jump in 1..=60 {
            floor.0.lock().unwrap().at.position.x = f64::from(jump) * JUMP;
            show(&mut sim, &floor);
            run(&mut sim, 0.02);
            let off = sim.at(&sim.bodies[rests]).position.x - f64::from(jump) * JUMP;
            assert!((off - 1.0).abs() < 0.1, "{off} m on it after {jump} jumps");
        }
        let fell = before - height(&sim);
        assert!(fell > 4.0, "it fell {fell} m in a second");
        let y = sim.at(&sim.bodies[rests]).position.y;
        assert!((y - 0.25).abs() < 0.05, "it lies at {y}");
    }

    /// A body that was put elsewhere, however fast it is, waits for the ground
    /// there.
    #[test]
    fn a_body_put_elsewhere_waits_for_the_ground_there() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().slow = true;
        let ball = ColliderBuilder::ball(0.25);
        let ball = body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], ball);
        run(&mut sim, 0.5);
        sim.put(ball, &At::upright([101.0, 0.3, 1.0]));
        sim.bodies[ball].set_linvel(Vector::Y * -30.0, true);
        run(&mut sim, 1.0);
        let y = at(&sim, ball).y;
        assert!((y - 0.25).abs() < 0.02, "it lies at {y}");
    }

    /// Ground that travels along x, a cube that lies on it and the time.
    struct Travels {
        floor: Arc<Floor>,
        sim: Sim,
        cube: RigidBodyHandle,
        from: f64,
        seconds: f64,
    }

    impl Travels {
        const SPEED: f64 = 900.0;

        fn new() -> Self {
            let (floor, mut sim) = scene();
            floor.0.lock().unwrap().slow = true;
            let cube = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
            let cube = body(&mut sim, [1.0, 0.25, 1.0], [0.0; 3], cube);
            run(&mut sim, 0.5);
            Self {
                floor,
                sim,
                cube,
                from: -4000.0,
                seconds: 0.0,
            }
        }

        fn frame(&mut self, long: f32) {
            self.seconds += f64::from(long);
            let x = self.from + self.seconds * Self::SPEED;
            self.floor.0.lock().unwrap().at.position.x = x;
            show(&mut self.sim, &self.floor);
            self.sim.run(Vec::new(), long);
        }

        /// Goes on for `frames`; how many of them took no step.
        fn go(&mut self, frames: u64) -> u64 {
            let steps = self.sim.steps();
            for _ in 0..frames {
                self.frame(1.0 / 60.0);
            }
            (steps + frames).saturating_sub(self.sim.steps())
        }

        /// Where the cube is on the ground.
        fn on(&self) -> DVec3 {
            let at = self.sim.at(&self.sim.bodies[self.cube]);
            let ride = self.sim.ground.ride(&self.sim, self.cube, at);
            ride.expect("it goes along").at.position
        }

        fn is_still_on(&self, before: DVec3) {
            let now = self.on();
            assert!(now.distance(before) < 0.1, "at {now}, was at {before}");
            let speed = f64::from(self.sim.bodies[self.cube].linvel().x);
            assert!((speed - Self::SPEED).abs() < 1.0, "it goes at {speed} m/s");
        }
    }

    /// While a body waits for ground that moves, it and what lies there go on
    /// with that as one, and after it as they went before.
    #[test]
    fn what_lies_on_moving_ground_stays_there_while_a_body_waits() {
        let mut it = Travels::new();
        it.go(60);
        let before = it.on();
        let x = it.sim.at(&it.sim.bodies[it.cube]).position.x as f32;
        it.floor.0.lock().unwrap().loading = true;
        let ball = ColliderBuilder::ball(0.25);
        let velocity = [Travels::SPEED as f32, 0.0, 0.0];
        let ball = body(&mut it.sim, [x + 50.0, 0.5, 1.0], velocity, ball);
        it.go(1);
        let over = |it: &Travels| {
            let at = it.sim.at(&it.sim.bodies[ball]);
            let ride = it.sim.ground.ride(&it.sim, ball, at);
            ride.expect("it goes along").at.position
        };
        let held = over(&it);
        assert_eq!(it.go(20), 0, "runs that waited");
        assert!(over(&it).distance(held) < 0.01, "{held} {}", over(&it));
        it.is_still_on(before);
        it.floor.0.lock().unwrap().loading = false;
        assert_eq!(it.go(60), 0, "runs that waited");
        assert!(
            (over(&it).y - 0.25).abs() < 0.02,
            "it lies at {}",
            over(&it)
        );
        it.is_still_on(before);
    }

    /// The same after a frame longer than the steps of a run, and longer than
    /// a run may be.
    #[test]
    fn what_lies_on_moving_ground_stays_there_after_a_long_frame() {
        let mut it = Travels::new();
        it.go(60);
        let before = it.on();
        for long in [0.2, 1.0] {
            it.frame(long);
            assert_eq!(it.go(30), 0, "runs that waited after {long} s");
            it.is_still_on(before);
        }
    }

    /// The same when moving ground is put elsewhere and goes on from there.
    #[test]
    fn what_lies_on_moving_ground_stays_there_when_it_jumps() {
        let mut it = Travels::new();
        it.go(60);
        let before = it.on();
        for jump in [3000.0, -2000.0] {
            it.from += jump;
            let waited = it.go(30);
            assert_eq!(waited, 0, "runs that waited after {jump} m");
            it.is_still_on(before);
        }
    }

    /// A character goes along as well, and needs no more ground than a body.
    #[test]
    fn a_character_on_moving_ground_waits_for_none_when_it_jumps() {
        use crate::components::character_tests::Walker;
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().slow = true;
        let mut world = pulsar_scenedb::World::new();
        let mut walker = Walker::new(&mut sim, &mut world, DVec3::new(1.0, 1.0, 1.0));
        let mut go = |from: f64, frames: std::ops::Range<u32>| {
            let steps = sim.steps();
            for frame in frames.clone() {
                let x = from + f64::from(frame) / 60.0 * Travels::SPEED;
                floor.0.lock().unwrap().at.position.x = x;
                show(&mut sim, &floor);
                walker.go(&mut sim, Vector::ZERO);
            }
            let ride = walker.ride.map(|ride| ride.at.position);
            let waited = u64::from(frames.end - frames.start) - (sim.steps() - steps);
            (waited, ride.unwrap_or(walker.at), walker.grounded)
        };
        go(0.0, 0..1);
        let (waited, before, _) = go(0.0, 1..60);
        assert!(waited <= 1, "{waited} runs waited when it started");
        let (waited, after, grounded) = go(3000.0, 60..90);
        assert_eq!(waited, 0, "runs that waited");
        assert!(grounded && after.distance(before) < 0.1, "{before} {after}");
    }

    /// A body comes to rest on ground made only around it, which stays while
    /// it sleeps and opens under it when it is dug.
    #[test]
    fn a_body_rests_on_ground_until_it_is_dug() {
        let (floor, mut sim) = scene();
        let cube = body(
            &mut sim,
            [1.0, 3.0, 1.0],
            [0.0; 3],
            ColliderBuilder::cuboid(0.25, 0.25, 0.25),
        );
        run(&mut sim, 5.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
        assert!(sim.bodies[cube].is_sleeping());
        let around = sim.ground.colliders();
        assert!((1..=9).contains(&around), "{around} blocks");
        let answered = floor.0.lock().unwrap().answered;
        run(&mut sim, 1.0);
        assert_eq!(
            floor.0.lock().unwrap().answered,
            answered,
            "still ground is not asked again"
        );

        floor.dig([5, 5]);
        run(&mut sim, 0.1);
        assert!(sim.bodies[cube].is_sleeping(), "a change elsewhere");
        floor.dig([0, 0]);
        run(&mut sim, 1.0);
        assert!(at(&sim, cube).y < -1.0, "{}", at(&sim, cube));
        sim.ground.show(Vec::new(), Arrivals::default());
        run(&mut sim, 0.1);
        assert_eq!(sim.ground.colliders(), 0);
    }

    /// What falls on ground hits the object it belongs to, on what it is made
    /// of there, and a ray finds the same.
    #[test]
    fn what_hits_ground_is_told_whose_it_is_and_what_it_is_made_of() {
        let (_, mut sim) = scene();
        let thing = Entity::from_bits(3);
        for (x, surface) in [(1.0, "wood"), (-1.0, "snow")] {
            let ball = ColliderBuilder::ball(0.25).active_events(ActiveEvents::COLLISION_EVENTS);
            let ball = body(&mut sim, [x, 1.0, 1.0], [0.0; 3], ball);
            let info = ColliderInfo {
                instance: thing,
                owner: thing,
                sensor: false,
                surface: SurfaceType::Metal,
            };
            let collider = sim.bodies[ball].colliders()[0];
            sim.collider_info.insert(collider, info);
            let contacts = (0..60).flat_map(|_| sim.run(Vec::new(), 1.0 / 60.0).contacts);
            let hits: Vec<_> = contacts
                .filter_map(|contact| match contact {
                    ContactChange::Hit { a, b, impact } => Some((a, b, impact)),
                    _ => None,
                })
                .collect();
            let (a, b, impact) = hits[0];
            let mut met = [(a, impact.surfaces[0]), (b, impact.surfaces[1])];
            met.sort_unstable();
            assert_eq!(met, [(3, "metal"), (7, surface)]);

            let filter = Filter {
                ignore: &[thing],
                ..Filter::default()
            };
            // Beside it, where the ground is a collider, and far from it.
            for away in [0.0, 1000.0_f64.copysign(f64::from(x))] {
                let from = DVec3::new(f64::from(x) + away, 2.0, 1.0);
                let ray = WorldRay::new(from, Vec3::NEG_Y, 5.0);
                let hit = sim.scene().raycast(&ray, &filter).expect("ground");
                assert_eq!(hit.surface, surface);
                assert_eq!(hit.object, Some(floors_owner().object));
                assert_eq!(hit.component, Some(floors_owner().component));
            }
        }
    }

    /// However fast it goes, a body has the ground along its way and no other:
    /// a box around a slanting way of 150 m would have thousands of blocks.
    #[test]
    fn a_fast_body_has_the_ground_along_its_way() {
        let (_floor, mut sim) = scene();
        let ball = || ColliderBuilder::ball(0.5).friction(0.0);
        body(&mut sim, [1.0, 2.0, 1.0], [212.0, 0.0, 212.0], ball());
        run(&mut sim, 1.0 / 60.0);
        // Its way crosses 75 rows of blocks, and is some blocks wide in each.
        let along = (300.0 * AHEAD_SECONDS / 2.0_f32.sqrt()) as usize / SIZE as usize;
        let made = sim.ground.colliders();
        assert!((along..along * 7).contains(&made), "{made} blocks");
    }

    /// A body never stops for ground that takes a few runs to be made, as it did
    /// where it only asked for more at the end of what it had.
    #[test]
    fn a_fast_body_does_not_wait_for_ground_that_is_made_in_time() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().slow = true;
        let ball = ColliderBuilder::ball(0.5);
        let ball = body(&mut sim, [1.0, 50.0, 1.0], [600.0, 0.0, 0.0], ball);
        sim.bodies[ball].set_gravity_scale(0.0, false);
        // It is where it starts all at once.
        run(&mut sim, 0.1);
        let from = at(&sim, ball).x;
        run(&mut sim, 2.0);
        let went = at(&sim, ball).x - from;
        assert!((went - 1200.0).abs() < 12.0, "{went} m in 2 s");
    }

    /// What it comes to first is asked for first, and only so much at once, also
    /// after the body went to another group on its way.
    #[test]
    fn a_fast_body_asks_for_what_it_comes_to_first() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().loading = true;
        let ball = ColliderBuilder::ball(0.5);
        let ball = body(&mut sim, [1.0, 1.0, 1.0], [4000.0, 0.0, 0.0], ball);
        sim.bodies[ball].set_gravity_scale(0.0, false);
        run(&mut sim, 0.05);
        let order = |sim: &Sim| {
            let blocks = sim.ground.asked.order.iter();
            blocks.map(|key| key.1 .0[0]).collect::<Vec<_>>()
        };
        let before = order(&sim);
        assert!(before.len() > 2 * ASKED_AT_ONCE, "{}", before.len());
        assert!(before.is_sorted(), "{before:?}");
        let tagged = Group::grid(3).tag(sim.bodies[ball].user_data);
        sim.bodies[ball].user_data = tagged;
        let mut ground = std::mem::take(&mut sim.ground);
        ground.regroup(&mut sim);
        sim.ground = ground;
        assert_eq!(order(&sim), before);
        floor.0.lock().unwrap().loading = false;
        floor.0.lock().unwrap().slow = true;
        let mut ground = std::mem::take(&mut sim.ground);
        ground.ask(&mut sim);
        sim.ground = ground;
        let mut made: Vec<_> = floor
            .0
            .lock()
            .unwrap()
            .made
            .iter()
            .map(|at| at[0])
            .collect();
        made.sort_unstable();
        assert_eq!(made, before[..ASKED_AT_ONCE]);
    }

    /// Who leaves a place and is back at once finds its ground as it was.
    #[test]
    fn a_body_that_turns_about_finds_its_ground() {
        let (floor, mut sim) = scene();
        let ball = ColliderBuilder::ball(0.5);
        let ball = body(&mut sim, [1.0, 0.75, 1.0], [0.0; 3], ball);
        sim.bodies[ball].set_gravity_scale(0.0, false);
        let mut answered = Vec::new();
        for turn in 0..6 {
            let speed = if turn % 2 == 0 { 100.0 } else { -100.0 };
            sim.bodies[ball].set_linvel(vector([speed, 0.0, 0.0]), true);
            run(&mut sim, 0.2);
            answered.push(floor.0.lock().unwrap().answered);
        }
        assert_eq!(answered[1], answered[5], "{answered:?}");
        // And it is gone a while after.
        sim.bodies[ball].set_translation(Vector::new(5000.0, 0.75, 1.0), true);
        sim.bodies[ball].set_linvel(Vector::ZERO, true);
        run(&mut sim, 1.5);
        assert!(sim.ground.colliders() < 20, "{}", sim.ground.colliders());
    }

    /// Time stands still for a body while the ground it is about to touch
    /// loads, and not for ground it is far from.
    #[test]
    fn a_body_waits_for_ground_that_loads() {
        let (floor, mut sim) = scene();
        floor.0.lock().unwrap().loading = true;
        let cube = body(
            &mut sim,
            [1.0, 2.0, 1.0],
            [0.0; 3],
            ColliderBuilder::ball(0.25),
        );
        run(&mut sim, 3.0);
        let held = at(&sim, cube).y;
        assert!((0.0..1.5).contains(&held), "{held}");
        floor.0.lock().unwrap().loading = false;
        run(&mut sim, 3.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
    }

    /// Ground is on the default layer: a body whose layer does not meet it
    /// falls through, also when the project's table changes.
    #[test]
    fn ground_is_on_the_default_layer() {
        let (_floor, mut sim) = scene();
        let cube = body(
            &mut sim,
            [1.0, 0.3, 1.0],
            [0.0; 3],
            ColliderBuilder::ball(0.25),
        );
        run(&mut sim, 1.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));

        sim.layers = (&crate::groups::tests::table()).into();
        let layer = |sim: &mut Sim, name: &str| {
            let groups = sim.layers.groups(name);
            let collider = sim.bodies[cube].colliders()[0];
            sim.colliders
                .get_mut(collider)
                .unwrap()
                .set_collision_groups(groups);
            sim.wake(std::iter::once(cube));
        };
        layer(&mut sim, "World");
        run(&mut sim, 1.0);
        assert!((at(&sim, cube).y - 0.25).abs() < 0.01, "{}", at(&sim, cube));
        layer(&mut sim, "Player");
        run(&mut sim, 1.0);
        assert!(at(&sim, cube).y < -1.0, "{}", at(&sim, cube));
    }

    /// A box slid over blocks is not caught by their seams. (Rapier holds a
    /// body that moves more than half its size a step at each collider it
    /// meets, for a part of that step.)
    #[test]
    fn a_box_slides_over_the_seams() {
        let (_floor, mut sim) = scene();
        let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25)
            .friction(0.0)
            .friction_combine_rule(CoefficientCombineRule::Min);
        let cube = body(&mut sim, [1.0, 0.26, 1.0], [4.0, 0.0, 0.3], shape);
        run(&mut sim, 4.0);
        let (place, speed) = (at(&sim, cube), sim.bodies[cube].linvel());
        assert!(
            (place.x - 17.0).abs() < 0.1 && (place.y - 0.25).abs() < 0.01,
            "{place}"
        );
        assert!(
            (speed.x - 4.0).abs() < 0.05 && speed.y.abs() < 0.05,
            "{speed}"
        );
    }

    /// What a run costs while the ground under many bodies jumps, by itself and
    /// with other ground that jumps as well.
    ///
    /// cargo test --release -p physics_plugin many_bodies_jump -- --ignored --nocapture
    #[test]
    #[ignore = "benchmark"]
    fn many_bodies_jump() {
        for sources in [1, 10] {
            let floors: Vec<_> = (0..sources).map(|_| Arc::new(Floor::default())).collect();
            let mut sim = Sim::default();
            let show = |sim: &mut Sim, x: f64| {
                let placed = (0u32..).zip(&floors).map(|(id, floor)| {
                    // One is under the bodies, the others are far from it.
                    let at = DVec3::new(x, f64::from(id) * -100.0, 0.0);
                    floor.0.lock().unwrap().at.position = at;
                    let source: Arc<dyn SolidSource> = floor.clone();
                    let (id, of) = (id.into(), None);
                    ("floor", PlacedSource { id, of, source })
                });
                let placed: Sources = placed.collect();
                let coming = Coming::default().of(&placed);
                sim.ground.show(placed, coming);
            };
            show(&mut sim, 0.0);
            for i in 0..3000 {
                let at = [(i % 60) as f32 * 2.0, 0.25, (i / 60) as f32 * 2.0];
                let cube = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
                body(&mut sim, at, [0.0; 3], cube);
            }
            run(&mut sim, 3.0);
            let mut median = |jump: f64, seconds: f32| {
                let mut times: Vec<f64> = (1..=60)
                    .map(|frame| {
                        show(&mut sim, f64::from(frame) * jump);
                        let start = std::time::Instant::now();
                        sim.run(Vec::new(), seconds);
                        start.elapsed().as_secs_f64() * 1e3
                    })
                    .collect();
                times.sort_by(f64::total_cmp);
                times[30]
            };
            // Without a step: what the jump alone costs.
            let (still, jumps) = (median(0.0, 1.0e-5), median(100.0, 1.0e-5));
            let stepped = median(100.0, 1.0 / 60.0);
            println!(
                "GROUND {sources} sources: still {still:.3} ms, jumping {jumps:.3} ms, \
                 with a step {stepped:.3} ms"
            );
        }
    }

    /// Ground is made as far around a body as its driver looks for it.
    #[test]
    fn a_driven_body_has_ground_within_its_drivers_reach() {
        use physics_api::drive::{BodyDriver, Member, Step, StepPush, StepScene};
        use physics_api::world::{Filter, Ray};

        struct Looks(Entity, Mutex<Vec<bool>>);
        impl BodyDriver for Looks {
            fn name(&self) -> &'static str {
                "looks"
            }
            fn members(&self, out: &mut Vec<Member>) {
                let (object, reach) = (self.0, 6.0);
                out.push(Member { object, reach });
            }
            fn step(&self, _: &Step, scene: &dyn StepScene, _: &mut Vec<StepPush>) {
                let ray = Ray::new(DVec3::new(1.0, 5.0, 1.0), Vec3::NEG_Y, 6.0);
                let filter = Filter {
                    ignore: &[self.0],
                    ..Filter::default()
                };
                let found = scene.raycast(&ray, &filter).is_some();
                self.1.lock().unwrap().push(found);
            }
        }

        let (_floor, mut sim) = scene();
        sim.pull(pulsar_gravity::Gravity::level(DVec3::ZERO));
        let ball = ColliderBuilder::ball(0.25);
        body(&mut sim, [1.0, 5.0, 1.0], [0.0; 3], ball);
        run(&mut sim, 0.1);
        assert_eq!(sim.ground.colliders(), 0, "nobody looks that far");

        let looks = Arc::new(Looks(Entity::DANGLING, Mutex::default()));
        sim.drivers = vec![looks.clone()];
        run(&mut sim, 0.1);
        assert!(sim.ground.colliders() > 0);
        let found = looks.1.lock().unwrap();
        assert!(!found.is_empty() && found.iter().all(|&found| found));
    }
}
