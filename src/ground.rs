//! The solid things of other plugins (a voxel terrain) as colliders, where
//! bodies are.
//!
//! What is solid comes from the engine's contract ([`pulsar_solids`]): a
//! source cuts its surface into blocks and answers each as triangles, so
//! physics names no kind of ground. Only blocks near a dynamic body or a
//! character are colliders, so a planet costs what stands on it.
//!
//! Each body keeps the blocks around it, asked for again once it nears the
//! end of them; a sleeping body keeps its own. A body that goes
//! more than [`LONGEST`] in a run asks in every run for those around it and those
//! where it first meets ground. A block that changes keeps its collider until the
//! new surface is known, then the bodies near it wake. A body never falls through
//! ground that is still loading: it is held where it is ([`Ground::lacking`],
//! [`crate::holds`]), as it is where a source is still being made. Everything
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
    Block, BlockId, Owner, PlacedSource, Placement, Ray, Region, SolidSource, Surface, UNNAMED,
};
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::groups::DEFAULT_LAYER;
use crate::math::{metres, single, At, StableMap, StableSet};
use crate::motion::{Aim, Motion};
use crate::sim::{ColliderInfo, Sim};
use crate::space::{Group, Space, NEAR};

/// The seconds of its motion for which a body's blocks are asked in advance,
/// and the metres around it beyond that.
const AHEAD_SECONDS: f32 = 0.25;
const AROUND: f64 = 1.0;

/// The most metres of a body's way, in the ground's frame, along which all
/// blocks are asked for: a source looks through a box around it, so what that
/// costs grows with the cube of its length. Ahead of a body that is faster, only
/// the ground it meets first is.
const LONGEST: f64 = 16.0;

/// How close together the rays go, in metres, that look for what a very fast body
/// meets first. A guess: about as wide as a pole is that anyone lands on. Further
/// apart for a body so large that it would take more than [`MOST_RAYS`]. It goes
/// through what is narrower than that and stands between two of them.
const RAY_GAP: f64 = 2.0;
const MOST_RAYS: usize = 96;

/// How close to a body, beyond what it moves in the run, ground must be known.
const TOUCH: f64 = 0.1;

/// How long a body waits, at most, for ground it needs.
const MAX_WAIT_SECONDS: f32 = 30.0;

/// The share of what an anchor is off, by rounding, that a step corrects: all
/// of it at once would shake what lies on it.
const CORRECTED: f64 = 0.1;

/// The sources of a scene, by registration name and their own id.
pub type Sources = Vec<(&'static str, PlacedSource)>;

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
    /// Where they were asked for, in the source's frame.
    region: Region,
    blocks: Vec<BlockId>,
}

/// The ground around a session's bodies.
#[derive(Default)]
pub struct Ground {
    // Walking these makes colliders and bodies, and the solver takes them in
    // the order they were made: a seeded hash would make the same level run
    // differently every time.
    sources: StableMap<u32, Source>,
    next_source: u32,
    blocks: StableMap<Key, Held>,
    anchors: StableMap<Part, Anchor>,
    near: HashMap<(RigidBodyHandle, u32), Near>,
    /// Blocks to ask for: new ones and changed ones.
    asked: StableSet<Key>,
    /// What it collides with: ground is on the default layer.
    groups: InteractionGroups,
    /// How long each body has waited for ground.
    waited: HashMap<RigidBodyHandle, f32>,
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

    fn middle(&self) -> DVec3 {
        (self.bounds.min + self.bounds.max) * 0.5
    }

    /// The way of `point` of it within `seconds`, on ground that goes by `motion`.
    fn way(&self, point: DVec3, motion: &Motion, seconds: f32) -> (DVec3, DVec3) {
        let seconds = f64::from(seconds);
        let then = motion.after(seconds);
        (
            motion.now().to_local(point),
            then.to_local(point + self.velocity * seconds),
        )
    }

    /// Adds the blocks of `source` that it may come to in a run of `seconds`,
    /// and those a little ahead. Returns the region that all blocks were asked
    /// for: [`NOWHERE`] when it is too fast for that.
    fn blocks(
        &self,
        source: &dyn SolidSource,
        motion: &Motion,
        seconds: f32,
        out: &mut Vec<(BlockId, Region)>,
    ) -> Region {
        let long = |seconds| {
            let (from, to) = self.way(self.middle(), motion, seconds);
            from.distance(to)
        };
        let mut ahead = seconds.max(AHEAD_SECONDS);
        let goes = long(ahead);
        if goes > LONGEST {
            ahead = seconds.max(ahead * (LONGEST / goes) as f32);
            // On ground that turns, the way does not grow evenly with the time.
            if long(ahead) > LONGEST * 1.01 {
                ahead = seconds;
            }
        }
        if long(ahead) <= LONGEST * 1.01 {
            let region = grown(self.reach(motion, ahead), AROUND);
            source.blocks(&region, out);
            return region;
        }
        let here = grown(motion.now().around(&self.bounds), AROUND);
        source.blocks(&here, out);
        let (from, to) = self.way(self.middle(), motion, seconds);
        let half = (here.max - here.min) * 0.5;
        let around = |part: f64| Region::around(from.lerp(to, part), half);
        let goes = motion.now().to_world(to) - self.middle();
        let front = self.front(goes).into_iter();
        let touch = DVec3::splat(TOUCH);
        let mut met: Vec<f64> = front
            .flat_map(|point| {
                let met = self.meets(point, source, motion, seconds);
                // From in the ground that it lies on, a ray tells nothing of what
                // is further on.
                let lies = met == Some(0.0);
                let inside = point + (self.middle() - point).clamp(-touch, touch);
                let next = lies.then(|| self.meets(inside, source, motion, seconds));
                [met, next.flatten()]
            })
            .flatten()
            .collect();
        met.sort_unstable_by(f64::total_cmp);
        let long = LONGEST / from.distance(to);
        let mut met = met.into_iter().peekable();
        while let Some(begins) = met.next() {
            // It goes on over the ground that it meets, and may meet more there.
            let ends = (begins + long).min(1.0);
            while met.next_if(|next| *next <= ends).is_some() {}
            source.blocks(&joined(around(begins), around(ends)), out);
        }
        let mut seen = HashSet::new();
        out.retain(|(id, _)| seen.insert(*id));
        NOWHERE
    }

    /// Points all over the sides of it that are in front when it goes by `goes`,
    /// not further apart than [`RAY_GAP`] unless it is large, and its middle. Where
    /// a side comes that goes less than [`AROUND`] ahead, all blocks are asked for.
    fn front(&self, goes: DVec3) -> Vec<DVec3> {
        let Region { min, max } = self.bounds;
        let size = max - min;
        let mut points = vec![self.middle()];
        if !size.is_finite() {
            return points;
        }
        let sides = || (0..3).filter(|axis| goes[*axis].abs() > AROUND);
        let across = |side: usize| [(side + 1) % 3, (side + 2) % 3];
        let steps = |axis: usize, gap: f64| (size[axis] / gap).ceil().max(1.0) as usize;
        let mut gap = RAY_GAP;
        let rays = |gap: f64| -> usize {
            let on = |side| across(side).map(|axis| steps(axis, gap).saturating_add(1));
            let on_side = |side| on(side).into_iter().fold(1, usize::saturating_mul);
            sides().map(on_side).fold(0, usize::saturating_add)
        };
        while rays(gap) > MOST_RAYS {
            gap *= 1.25;
        }
        let end = |side: usize| if goes[side] > 0.0 { max } else { min };
        // Exactly at its end, so that it is seen where two sides meet.
        let on = |axis: usize, at: usize, along: usize| match at == along {
            true => max[axis],
            false => min[axis] + size[axis] * at as f64 / along as f64,
        };
        for side in sides() {
            let [u, v] = across(side);
            let [along_u, along_v] = [u, v].map(|axis| steps(axis, gap));
            for (at_u, at_v) in (0..=along_u).flat_map(|a| (0..=along_v).map(move |b| (a, b))) {
                let mut point = end(side);
                point[u] = on(u, at_u, along_u);
                point[v] = on(v, at_v, along_v);
                // Where two sides meet, the first has it.
                if !sides().any(|other| other < side && point[other] == end(other)[other]) {
                    points.push(point);
                }
            }
        }
        points
    }

    /// After which part of its way within `seconds` its `point` first meets
    /// `source`.
    fn meets(
        &self,
        point: DVec3,
        source: &dyn SolidSource,
        motion: &Motion,
        seconds: f32,
    ) -> Option<f64> {
        let (from, to) = self.way(point, motion, seconds);
        let reach = from.distance(to);
        if !(reach.is_finite() && reach > 0.0) {
            return None;
        }
        let way = (to - from) / reach;
        let met = source.raycast(&Ray { from, way, reach })?;
        Some(met.distance / reach)
    }

    /// Where it may be on ground that goes by `motion` within `seconds`.
    fn reach(&self, motion: &Motion, seconds: f32) -> Region {
        let seconds = f64::from(seconds);
        let moves = self.velocity * seconds;
        let then = Region {
            min: self.bounds.min + moves,
            max: self.bounds.max + moves,
        };
        joined(
            motion.now().around(&self.bounds),
            motion.after(seconds).around(&then),
        )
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

impl Ground {
    /// The scene's sources now.
    pub fn show(&mut self, sources: Sources) {
        for (name, placed) in &sources {
            let frame = placed.source.frame();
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

    /// Sends ground that moves on its way for a run that ends `seconds` from
    /// now; `late` as [`Motion::aim`] has it.
    pub fn aim(&mut self, sim: &mut Sim, seconds: f32, late: Option<f32>) {
        let (seconds, late) = (f64::from(seconds), late.map(f64::from));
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
            let Some(body) = sim.bodies.get_mut(handle) else {
                continue;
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
            if aim.jumped {
                let turn = motion.now().rotation * aim.was.now().rotation.inverse();
                at = motion.now().then(&aim.was.now().sees(&at));
                (velocity, spin) = (turn * velocity, turn * spin);
            }
            if aim.starts {
                velocity += motion.velocity_at(at.position);
                spin += motion.spin();
            }
            match walks {
                Some(walks) => *walks = single(velocity),
                None => {
                    body.set_linvel(single(velocity), aim.starts);
                    body.set_angvel(single(spin), aim.starts);
                }
            }
            if aim.jumped {
                sim.put(handle, &at.into());
            }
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
        for (&key, source) in &mut self.sources {
            if !source.motion.moves() {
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

    /// The ground that moves and takes `handle` with it, if any does.
    fn carrier(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<&Source> {
        self.sources.get(&self.carrier_key(sim, handle)?)
    }

    /// The key of the ground that moves and takes `handle` along.
    pub fn carrier_key(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<u32> {
        if !self.sources.values().any(|s| s.motion.moves()) {
            return None;
        }
        let key = self.over(sim, &sim.gravity, handle)?;
        self.motion(key)?.moves().then_some(key)
    }

    /// How the source with `key` goes.
    pub fn motion(&self, key: u32) -> Option<&Motion> {
        Some(&self.sources.get(&key)?.motion)
    }

    /// How moving ground takes `handle` along.
    pub fn carried(&self, sim: &Sim, handle: RigidBodyHandle) -> Option<&Motion> {
        self.carrier(sim, handle).map(|source| &source.motion)
    }

    /// Where something at `at` that goes with `handle` is on moving ground.
    pub fn ride(&self, sim: &Sim, handle: RigidBodyHandle, at: At) -> Option<Ride> {
        let source = self.carrier(sim, handle)?;
        Some(Ride {
            ground: source.object()?,
            at: source.motion.now().sees(&at.into()),
        })
    }

    /// Bring the colliders up to what bodies are near, for a run that ends
    /// `seconds` from now and `long` after the last. Returns the bodies that
    /// may touch something in it that is not known yet.
    pub fn lacking(&mut self, sim: &mut Sim, seconds: f32, long: f32) -> HashSet<RigidBodyHandle> {
        profiling::profile_scope!("Physics::Ground");
        if self.sources.is_empty() && self.blocks.is_empty() {
            self.waited.clear();
            return HashSet::new();
        }
        self.dress(sim);
        self.hear_changes();
        self.follow(sim, seconds);
        self.drop_unused(sim);
        self.ask(sim);
        self.anchors.retain(|_, anchor| {
            let used = anchor.blocks > 0;
            if !used {
                sim.remove(anchor.body);
            }
            used
        });
        let mut lacking = HashSet::new();
        self.lacks(sim, seconds, &mut lacking);
        self.awaits(sim, seconds, &mut lacking);
        self.waited.retain(|body, _| lacking.contains(body));
        let waited = &mut self.waited;
        lacking.retain(|&body| {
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
                    near.region = NOWHERE;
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
        for (handle, body) in sim.bodies.iter() {
            if !needs_ground(sim, handle) {
                continue;
            }
            // Ground that moves comes to a body that sleeps.
            let looks = |near: Option<&Near>, source: &Source| {
                source.there
                    && (!body.is_sleeping()
                        || source.motion.moves()
                        || near.is_none_or(|near| near.region == NOWHERE))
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
                let now = mover.reach(&source.motion, seconds);
                if self
                    .near
                    .get(&near)
                    .is_some_and(|near| near.region.holds(&grown(now, TOUCH)))
                {
                    continue;
                }
                found.clear();
                let region = mover.blocks(&*source.source, &source.motion, seconds, &mut found);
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
                        }
                    });
                    held.bounds = bounds;
                    // Ground that changed is not as it was for a body that
                    // comes to it: it may be what broke off there.
                    if held.bodies.insert(handle) && self.asked.contains(&key) {
                        held.known = false;
                    }
                }
                let blocks: Vec<_> = found.iter().map(|&(id, _)| id).collect();
                let kept: HashSet<_> = blocks.iter().copied().collect();
                if let Some(old) = self.near.insert(near, Near { region, blocks }) {
                    for id in old.blocks.iter().filter(|id| !kept.contains(*id)) {
                        if let Some(held) = self.blocks.get_mut(&(at, *id, group)) {
                            held.bodies.remove(&handle);
                        }
                    }
                }
            }
        }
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

    fn drop_unused(&mut self, sim: &mut Sim) {
        let Self {
            sources,
            blocks,
            anchors,
            asked,
            ..
        } = self;
        blocks.retain(|key, held| {
            let source_gone = !sources.contains_key(&key.0);
            if !source_gone && !held.bodies.is_empty() {
                return true;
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
        asked.retain(|key| {
            let (Some(source), Some(held)) = (sources.get(&key.0), blocks.get_mut(key)) else {
                return false;
            };
            let surface = match source.source.block(key.1) {
                Block::Loading => return true,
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

    /// The bodies that may be, within `seconds`, where a source still being
    /// made will be.
    fn awaits(&self, sim: &Sim, seconds: f32, lacking: &mut HashSet<RigidBodyHandle>) {
        let sources = self.sources.values();
        for place in sources.filter_map(|source| source.source.coming()) {
            for (handle, _) in sim.bodies.iter() {
                if needs_ground(sim, handle)
                    && Mover::of(sim, handle).is_some_and(|m| m.sweeps(seconds).meets(&place))
                {
                    lacking.insert(handle);
                }
            }
        }
    }

    /// The bodies that may touch, within `seconds`, a block not known yet.
    fn lacks(&self, sim: &Sim, seconds: f32, lacking: &mut HashSet<RigidBodyHandle>) {
        for key in &self.asked {
            let (Some(held), Some(source)) = (self.blocks.get(key), self.sources.get(&key.0))
            else {
                continue;
            };
            if held.known {
                continue;
            }
            for &handle in &held.bodies {
                if lacking.contains(&handle) {
                    continue;
                }
                let reach = Mover::of(sim, handle).map(|m| m.reach(&source.motion, seconds));
                if reach.is_some_and(|reach| grown(reach, TOUCH).meets(&held.bounds)) {
                    lacking.insert(handle);
                }
            }
        }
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
                self.asked.insert(new);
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

/// Where no body is.
const NOWHERE: Region = Region {
    min: DVec3::INFINITY,
    max: DVec3::NEG_INFINITY,
};

/// Dynamic bodies rest on ground and characters walk on it. Other kinematic
/// bodies go where they are told.
fn needs_ground(sim: &Sim, handle: RigidBodyHandle) -> bool {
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
    // No triangle's edge catches what slides over it into the next one.
    let flags = TriMeshFlags::FIX_INTERNAL_EDGES;
    match ColliderBuilder::trimesh_with_flags(vertices, triangles, flags) {
        Ok(builder) => Some(
            builder
                .translation(at)
                .density(0.0)
                .collision_groups(groups)
                .user_data(GROUND | u128::from(source) << SOURCE)
                .build(),
        ),
        Err(error) => {
            tracing::warn!("a block of ground is no collider: {error}");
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
    use pulsar_solids::{ChangeLog, ColumnArea, Met, SolidColumns};
    use std::sync::Mutex;

    const SIZE: f64 = 2.0;

    /// A floor at y = 0 in blocks of 2 m, with blocks taken out.
    #[derive(Default)]
    pub(crate) struct Floor(Mutex<FloorState>);

    struct FloorState {
        at: Placement,
        /// Where it will be, while there is none of it.
        coming: Option<Region>,
        loading: bool,
        /// A block is made only once it was asked for.
        slow: bool,
        made: HashSet<[i32; 2]>,
        holes: HashSet<[i32; 2]>,
        changes: ChangeLog,
        answered: usize,
        /// The longest side of a region its blocks were asked for.
        widest: f64,
    }

    impl Default for FloorState {
        fn default() -> Self {
            Self {
                at: Placement::IDENTITY,
                coming: None,
                loading: false,
                slow: false,
                made: HashSet::new(),
                holes: HashSet::new(),
                changes: ChangeLog::default(),
                answered: 0,
                widest: 0.0,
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
            state.coming.is_none().then_some(state.at)
        }

        fn coming(&self) -> Option<Region> {
            self.0.lock().unwrap().coming
        }

        fn block_changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
            self.0.lock().unwrap().changes.since(cursor, out)
        }

        fn blocks(&self, region: &Region, out: &mut Vec<(BlockId, Region)>) {
            let mut state = self.0.lock().unwrap();
            state.widest = state.widest.max((region.max - region.min).max_element());
            drop(state);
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

    fn show(sim: &mut Sim, floor: &Arc<Floor>) {
        let source: Arc<dyn SolidSource> = floor.clone();
        sim.ground.show(vec![(
            "floor",
            PlacedSource {
                id: 1,
                of: Some(floors_owner()),
                source,
            },
        )]);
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

    /// What a body asks for does not grow with its speed, and it does not fall
    /// through ground that it comes to: not when it is fast, nor when it is so
    /// fast that only the ground it meets first is asked for.
    #[test]
    fn a_very_fast_body_asks_for_little_ground_and_lands_on_it() {
        for speed in [60.0, 400.0, 3_000.0, 60_000.0] {
            let (floor, mut sim) = scene();
            let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25);
            let from = [1.0, 2_000.0, 1.0];
            let handle = body(&mut sim, from, [speed * 0.5, -speed, 0.0], shape);
            sim.bodies[handle].enable_ccd(true);
            floor.0.lock().unwrap().slow = true;
            for _ in 0..(60.0 * 2_000.0 / speed) as usize + 30 {
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            let widest = floor.0.lock().unwrap().widest;
            assert!(widest < LONGEST + 4.0, "{speed} m/s: {widest} m");
            assert!(at(&sim, handle).y > -1.0, "{speed} m/s: it fell through");
        }
    }

    /// A fast body looks as far ahead as it may, whatever its speed.
    #[test]
    fn a_fast_body_looks_ahead_at_every_speed() {
        let (floor, _) = scene();
        let motion = Motion::new(Placement::IDENTITY);
        for speed in 65..900 {
            let mover = Mover {
                bounds: Region::around(DVec3::Y * 100.0, DVec3::splat(0.5)),
                velocity: DVec3::X * (f64::from(speed) + 0.37),
            };
            let region = mover.blocks(&*floor, &motion, 1.0 / 60.0, &mut Vec::new());
            let length = region.max.x - region.min.x;
            assert!((16.0..LONGEST + 4.0).contains(&length), "{speed}: {length}");
        }
    }

    /// A wide body that comes down half over an edge lands on the half that is
    /// there, after a hitch too.
    #[test]
    fn a_fast_wide_body_lands_on_an_edge() {
        for speed in [100.0, 1_000.0, 10_000.0] {
            let (floor, mut sim) = scene();
            {
                let mut state = floor.0.lock().unwrap();
                state.slow = true;
                // No ground from an x of 0 up.
                state.holes = (0..40)
                    .flat_map(|x| (-40..40).map(move |z| [x, z]))
                    .collect();
            }
            let shape = ColliderBuilder::cuboid(3.0, 0.5, 3.0);
            // Further up it would be simulated around another origin.
            let from = [0.5, speed.min(4_000.0), 1.0];
            let handle = body(&mut sim, from, [0.0, -speed, 0.0], shape);
            let body = &mut sim.bodies[handle];
            body.enable_ccd(true);
            body.lock_rotations(true, true);
            let mut lowest = f32::INFINITY;
            for _ in 0..30 {
                sim.run(Vec::new(), 0.2);
                lowest = lowest.min(at(&sim, handle).y);
            }
            assert!(lowest > -1.0, "{speed} m/s: it went down to {lowest} m");
        }
    }

    /// A tower, 6 m wide, between the corners of a wide ship and its middle.
    #[test]
    fn a_fast_ship_does_not_miss_a_narrow_tower() {
        // A thick one that is blown aside a little has more sides to look from.
        let ships = [[20.0, 2.0, 20.0], [20.0, 20.0, 20.0]];
        let aside = 1.0e-3;
        for (speed, [x, y, z]) in [1_000.0, 4_000.0]
            .into_iter()
            .flat_map(|speed| ships.map(|ship| (speed, ship)))
        {
            let (floor, mut sim) = scene();
            {
                let mut state = floor.0.lock().unwrap();
                state.slow = true;
                let all = (-40..40).flat_map(|x| (-40..40).map(move |z| [x, z]));
                state.holes = all
                    .filter(|cell| cell.iter().any(|at| !(5..8).contains(at)))
                    .collect();
            }
            let shape = ColliderBuilder::cuboid(x, y, z);
            let from = [1.0, speed, 1.0];
            let handle = body(&mut sim, from, [aside, -speed, aside], shape);
            let body = &mut sim.bodies[handle];
            body.enable_ccd(true);
            body.lock_rotations(true, true);
            let mut lowest = f32::INFINITY;
            for _ in 0..30 {
                sim.run(Vec::new(), 0.2);
                lowest = lowest.min(at(&sim, handle).y);
            }
            assert!(lowest > -1.0, "{speed} m/s: it went down to {lowest} m");
        }
    }

    /// However large a body is, it looks ahead with few rays; over a small one they
    /// are as close as they need to be.
    #[test]
    fn a_large_body_looks_ahead_with_few_rays() {
        let front = |half: DVec3, goes: DVec3| {
            let mover = Mover {
                bounds: Region::around(DVec3::ZERO, half),
                velocity: goes,
            };
            mover.front(goes)
        };
        let any_way = DVec3::new(100.0, -200.0, 300.0);
        for half in [
            DVec3::splat(0.5),
            DVec3::new(20.0, 2.0, 20.0),
            DVec3::new(400.0, 1.0, 1.0),
            DVec3::splat(1.0e9),
        ] {
            assert!(front(half, any_way).len() <= MOST_RAYS + 1, "{half}");
        }
        assert_eq!(front(DVec3::INFINITY, any_way).len(), 1);
        // Straight down only its underside looks.
        let under = front(DVec3::new(3.0, 1.0, 3.0), DVec3::new(0.5, -100.0, 0.5));
        let under = &under[1..];
        assert!(under.iter().all(|point| point.y == -1.0));
        assert_eq!(under.len(), 16);
        // No point twice.
        let cube = front(DVec3::splat(0.5), any_way);
        let same = |n: usize| cube[..n].contains(&cube[n]);
        assert!((0..cube.len()).all(|n| !same(n)));
    }

    /// Flat ground whose top is at y = 0, and a kerb across it, 0.4 m high.
    struct Kerb(f64);

    impl SolidSource for Kerb {
        fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
            false
        }

        fn changes(&self, _: u64, _: &mut Vec<Region>) -> u64 {
            0
        }

        fn blocks(&self, region: &Region, out: &mut Vec<(BlockId, Region)>) {
            let kerb = Region {
                min: DVec3::new(self.0, 0.0, -10.0),
                max: DVec3::new(self.0 + 1.0, 0.4, 10.0),
            };
            if kerb.meets(region) {
                out.push((BlockId([1, 0, 0, 0]), kerb));
            }
        }

        fn raycast(&self, ray: &Ray) -> Option<Met> {
            let normal = DVec3::Y;
            if ray.from.y < 0.0 {
                let distance = 0.0;
                return Some(Met { distance, normal });
            }
            let distance = (self.0 - ray.from.x) / ray.way.x;
            let there = (0.0..=ray.reach).contains(&distance) && ray.at(distance).y < 0.4;
            there.then_some(Met { distance, normal })
        }
    }

    /// What it lies in does not hide what is ahead of it.
    #[test]
    fn a_body_that_slides_sees_a_kerb_far_ahead() {
        let half = DVec3::splat(0.5);
        let mover = Mover {
            bounds: Region::around(DVec3::new(0.0, 0.49, 0.0), half),
            velocity: DVec3::X * 1_000.0,
        };
        let ground = Motion::new(Placement::IDENTITY);
        let mut blocks = Vec::new();
        mover.blocks(&Kerb(40.0), &ground, 0.08, &mut blocks);
        assert_eq!(blocks.len(), 1, "it runs into the kerb");
    }

    /// At a shallow angle the front of a wide body meets ground long before its
    /// middle does.
    #[test]
    fn a_fast_body_has_ground_from_where_it_first_touches() {
        let (floor, _) = scene();
        let half = DVec3::new(2.0, 2.0, 2.0);
        let mover = Mover {
            bounds: Region::around(DVec3::new(0.0, 12.0, 1.0), half),
            velocity: DVec3::new(1_000.0, -100.0, 0.0),
        };
        let motion = Motion::new(Placement::IDENTITY);
        let mut blocks = Vec::new();
        mover.blocks(&*floor, &motion, 0.2, &mut blocks);
        // Its underside is 10 m up, and falls one metre in ten.
        let touches = DVec3::new(100.0, 0.0, 1.0);
        let has = |at: DVec3| {
            blocks
                .iter()
                .any(|(_, block)| block.meets(&Region::around(at, DVec3::splat(0.01))))
        };
        assert!(has(touches) && has(touches + DVec3::X * 12.0));
        assert!(!has(DVec3::new(50.0, 0.0, 1.0)), "nothing on the way there");
    }

    /// Nothing falls where ground is still being made; elsewhere it does.
    #[test]
    fn a_body_waits_for_ground_that_is_being_made() {
        let floor = Arc::new(Floor::default());
        let place = Region::around(DVec3::ZERO, DVec3::splat(50.0));
        floor.0.lock().unwrap().coming = Some(place);
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let cube = || ColliderBuilder::cuboid(0.25, 0.25, 0.25);
        let there = body(&mut sim, [1.0, 2.0, 1.0], [0.0; 3], cube());
        run(&mut sim, 1.0);
        assert_eq!(at(&sim, there).y, 2.0);

        floor.0.lock().unwrap().coming = None;
        show(&mut sim, &floor);
        run(&mut sim, 2.0);
        assert!((at(&sim, there).y - 0.25).abs() < 0.02);

        // Far from where another one comes, bodies move.
        floor.0.lock().unwrap().coming = Some(place);
        let mut sim = Sim::default();
        show(&mut sim, &floor);
        let away = body(&mut sim, [90.0, 2.0, 1.0], [0.0; 3], cube());
        run(&mut sim, 0.5);
        assert!(at(&sim, away).y < 1.5);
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
        sim.ground.show(Vec::new());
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
                sim.ground.show(placed.collect());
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
