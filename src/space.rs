//! Where in the simulation each part of the world is.
//!
//! Rapier counts in f32: a kilometre from its origin exact to 0.1 mm, a
//! thousand kilometres from it to 6 cm. A world of planets is larger than
//! that. So things are simulated in [`Group`]s, one for each place where
//! something is, each moved near the simulation's origin. Everything that can
//! meet is in one group, so a group is a world of its own to the solver;
//! what is in two does not touch ([`Apart`]).
//!
//! [`Group::HOME`] is not moved: a level within [`HOME`] of the world's origin
//! has no other group and pays nothing. Beyond it, things less than [`NEAR`]
//! apart are together. Who is near whom is found again when something is in a
//! cell of that size where nothing of its group was.
//!
//! A body or collider says which group it is in (`user_data`). Everything
//! outside of Rapier's sets speaks of the world, in f64.
//!
//! A physics grid ([`crate::grids`]) has a group of its own whose place also
//! turns, and moves with the grid's object ([`GridPlace`]). What is in it is
//! simulated as if the grid stood still. Grid groups are not found by distance:
//! nothing here regroups them.

use std::collections::HashMap;
use std::sync::Arc;

use glam::{DVec3, IVec3, Vec3};
use pulsar_scenedb::Entity;
use pulsar_solids::{Placement, Region};
use rapier3d::prelude::*;

use crate::borne::Borne;
use crate::grids::volume::Volume;
use crate::ground::is_ground;
use crate::math::{metres, single, At};
use crate::sim::{ColliderInfo, Sim};

/// How far from the world's origin things are simulated where they are, m.
pub const HOME: f64 = 8192.0;
/// Things nearer to each other than this are in one group, m.
pub const NEAR: f64 = 1024.0;
/// A thing larger than this many [`NEAR`] is compared with every other.
const WIDE: i32 = 4;
/// The groups' places in the simulation, m apart and this many along an axis,
/// around its origin: close to it, since what goes fast is rounded in every
/// step and creeps by that over ground that goes as fast. Groups that are
/// larger, or more, share places, which [`Apart`] allows.
const SPACING: f64 = 768.0;
const ALONG: i32 = 5;
/// Seconds between two looks at who moved near whom.
const PERIOD: f32 = 0.25;
/// Nothing goes faster than this, m/s: what is not near is not there before
/// the next look.
pub const FASTEST: f32 = NEAR as f32 / PERIOD;

/// The first of the groups of physics grids, above every place's.
const GRIDS: u16 = u16::MAX - 255;

/// Things that can meet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Group(u16);

impl Group {
    /// What is around the world's origin.
    pub const HOME: Self = Self(0);

    const SHIFT: u32 = 16;

    /// How many grids can have a group at once.
    pub const MOST_GRIDS: usize = 256;

    /// The group of grid number `index`, below [`Self::MOST_GRIDS`].
    pub fn grid(index: usize) -> Self {
        Self(GRIDS + index.min(Self::MOST_GRIDS - 1) as u16)
    }

    /// Whether it is a physics grid's.
    pub fn is_grid(self) -> bool {
        self.0 >= GRIDS
    }

    /// The group in a body's or collider's `user_data`.
    pub fn of(user_data: u128) -> Self {
        Self((user_data >> Self::SHIFT) as u16)
    }

    /// `user_data` with this group in it.
    pub fn tag(self, user_data: u128) -> u128 {
        user_data & !(u128::from(u16::MAX) << Self::SHIFT) | u128::from(self.0) << Self::SHIFT
    }

    /// Where the `point` of a grid's group is in the grid's own axes, from
    /// its object: the same wherever the grid is, and on every machine.
    pub fn in_axes(self, point: Vector) -> DVec3 {
        metres(point) - self.middle()
    }

    /// The point of a grid's group that is at `point` of the grid's axes.
    pub fn from_axes(self, point: DVec3) -> Vector {
        single(point + self.middle())
    }

    /// The middle of its place in the simulation.
    fn middle(self) -> DVec3 {
        if self == Self::HOME {
            return DVec3::ZERO;
        }
        // The one in the middle of them is home's.
        let places = ALONG.pow(3);
        let place = (places / 2 + i32::from(self.0) % (places - 1) + 1) % places;
        let at = IVec3::new(
            place % ALONG,
            place / ALONG % ALONG,
            place / (ALONG * ALONG),
        );
        (at - ALONG / 2).as_dvec3() * SPACING
    }
}

/// Where one group is.
#[derive(Clone, Copy, Debug)]
struct Place {
    /// From the simulation to the world.
    shift: DVec3,
    /// What is in it, in the world.
    holds: Region,
}

/// Where a physics grid is in the world. Its things are simulated around the
/// middle of its group's place, in the grid's own axes, where they stay however
/// the grid moves.
#[derive(Clone, Debug, PartialEq)]
pub struct GridPlace {
    pub object: Entity,
    /// The grid's object in the world.
    pub at: Placement,
    /// Its volume, in its axes.
    pub volume: Arc<Volume>,
}

impl GridPlace {
    /// Whether `p` (world) is in the volume; `leaving`: by its margin, for
    /// what is in it already.
    pub fn holds(&self, p: DVec3, leaving: bool) -> bool {
        self.volume.holds(self.at.to_local(p), leaving)
    }

    /// The box in the world around the volume.
    fn around(&self) -> Region {
        let turn = self.at.rotation;
        let (min, max) = self.volume.bounds();
        let half = (max - min) * 0.5;
        let reach = (turn * DVec3::X * half.x).abs()
            + (turn * DVec3::Y * half.y).abs()
            + (turn * DVec3::Z * half.z).abs();
        Region::around(self.at.to_world(min + half), reach)
    }
}

/// A group as whoever only reads the simulation needs it.
#[derive(Clone, Debug)]
pub struct Shown {
    pub group: Group,
    pub shift: DVec3,
    /// Where its things may be, in the world.
    pub within: Region,
    /// A grid's place, which turns too.
    pub grid: Option<GridPlace>,
}

impl Shown {
    /// `point` (world) as the group has it.
    pub fn local(&self, point: DVec3) -> Vector {
        match &self.grid {
            Some(grid) => single(grid.at.to_local(point) + self.group.middle()),
            None => single(point - self.shift),
        }
    }

    /// Where in the world the group's `point` is.
    pub fn world(&self, point: Vector) -> DVec3 {
        match &self.grid {
            Some(grid) => grid.at.to_world(metres(point) - self.group.middle()),
            None => metres(point) + self.shift,
        }
    }

    /// A rotation in the world as the group has it.
    pub fn turned_in(&self, rotation: Rotation) -> Rotation {
        match &self.grid {
            Some(grid) => grid.at.rotation.as_quat().inverse() * rotation,
            None => rotation,
        }
    }

    /// A direction in the world as the group has it.
    pub fn inward(&self, direction: Vec3) -> Vec3 {
        match &self.grid {
            Some(grid) => grid.at.rotation.as_quat().inverse() * direction,
            None => direction,
        }
    }

    /// A direction of the group, in the world.
    pub fn outward(&self, direction: Vec3) -> Vec3 {
        match &self.grid {
            Some(grid) => grid.at.rotation.as_quat() * direction,
            None => direction,
        }
    }
}

/// Where in the simulation each group is.
#[derive(Default)]
pub struct Space {
    /// By group, from 1 on.
    places: Vec<Option<Place>>,
    /// The cells, [`NEAR`] long, something was in when they were last looked
    /// at, and its group. Empty while everything is around the origin.
    cells: HashMap<IVec3, Group>,
    /// Something is where its group may be wrong.
    stirred: bool,
    /// Something was given another group since they were last looked at.
    changed: bool,
    since: f32,
    /// By grid group.
    grids: Vec<Option<GridPlace>>,
    /// Counts the changes of the grids' places.
    version: u64,
}

fn cell(p: DVec3) -> IVec3 {
    (p / NEAR).floor().as_ivec3()
}

fn is_home(p: DVec3) -> bool {
    p.abs().max_element() <= HOME
}

fn grown(region: Region, by: f64) -> Region {
    Region {
        min: region.min - by,
        max: region.max + by,
    }
}

impl Space {
    fn place(&self, group: Group) -> Option<&Place> {
        self.places
            .get(usize::from(group.0).checked_sub(1)?)?
            .as_ref()
    }

    /// From the simulation to the world, for what is in `group`.
    pub fn shift(&self, group: Group) -> DVec3 {
        self.place(group).map_or(DVec3::ZERO, |place| place.shift)
    }

    /// The place of the grid whose group `group` is.
    pub fn grid(&self, group: Group) -> Option<&GridPlace> {
        if !group.is_grid() {
            return None;
        }
        self.grids.get(usize::from(group.0 - GRIDS))?.as_ref()
    }

    /// Whether any physics grid has a place.
    pub fn has_grids(&self) -> bool {
        !self.grids.is_empty()
    }

    /// Counts the changes of the grids' places.
    pub fn version(&self) -> u64 {
        self.version
    }

    /// The grid of `group` is at `place`.
    pub fn set_grid(&mut self, group: Group, place: GridPlace) {
        let index = usize::from(group.0 - GRIDS);
        if self.grids.len() <= index {
            self.grids.resize(index + 1, None);
        }
        if self.grids[index].as_ref() != Some(&place) {
            self.grids[index] = Some(place);
            self.version += 1;
        }
    }

    pub fn drop_grid(&mut self, group: Group) {
        let index = usize::from(group.0 - GRIDS);
        if let Some(grid) = self.grids.get_mut(index) {
            if grid.take().is_some() {
                self.version += 1;
            }
        }
        while self.grids.last().is_some_and(Option::is_none) {
            self.grids.pop();
        }
    }

    pub fn world(&self, group: Group, point: Vector) -> DVec3 {
        match self.grid(group) {
            Some(grid) => grid.at.to_world(metres(point) - group.middle()),
            None => metres(point) + self.shift(group),
        }
    }

    pub fn local(&self, group: Group, point: DVec3) -> Vector {
        match self.grid(group) {
            Some(grid) => single(grid.at.to_local(point) + group.middle()),
            None => single(point - self.shift(group)),
        }
    }

    /// A direction of `group`'s, in the world.
    pub fn out_axes(&self, group: Group, direction: Vector) -> Vector {
        match self.grid(group) {
            Some(grid) => grid.at.rotation.as_quat() * direction,
            None => direction,
        }
    }

    /// A direction in the world as `group` has it.
    pub fn into_axes(&self, group: Group, direction: Vector) -> Vector {
        match self.grid(group) {
            Some(grid) => grid.at.rotation.as_quat().inverse() * direction,
            None => direction,
        }
    }

    /// The turn from `group`'s axes to the world's.
    pub fn turn(&self, group: Group) -> Rotation {
        match self.grid(group) {
            Some(grid) => grid.at.rotation.as_quat(),
            None => Rotation::IDENTITY,
        }
    }

    /// `at` as `group` has it.
    pub fn pose(&self, group: Group, at: &At) -> Pose {
        let rotation = match self.grid(group) {
            Some(grid) => grid.at.rotation.as_quat().inverse() * at.rotation,
            None => at.rotation,
        };
        Pose::from_parts(self.local(group, at.position), rotation)
    }

    pub fn at(&self, group: Group, pose: &Pose) -> At {
        let rotation = match self.grid(group) {
            Some(grid) => grid.at.rotation.as_quat() * pose.rotation,
            None => pose.rotation,
        };
        At {
            position: self.world(group, pose.translation),
            rotation,
        }
    }

    /// Whether there is no group but home.
    pub fn is_simple(&self) -> bool {
        self.places.is_empty() && self.grids.is_empty()
    }

    /// The group something at `at` is in for certain: who can meet it can
    /// meet what was in its cell.
    fn known(&self, at: DVec3) -> Option<Group> {
        if self.cells.is_empty() && is_home(at) || !at.is_finite() {
            return Some(Group::HOME);
        }
        self.cells.get(&cell(at)).copied()
    }

    /// The group of something put at `at`.
    pub fn group_at(&mut self, at: DVec3) -> Group {
        if let Some(group) = self.known(at) {
            return group;
        }
        self.stirred = true;
        let around = Region::around(at, DVec3::splat(NEAR));
        let near = self.others().find(|(_, place)| place.holds.meets(&around));
        match near {
            Some((group, _)) => group,
            None if is_home(at) => Group::HOME,
            None => {
                let group = self.free();
                self.set(
                    group,
                    Place {
                        shift: at.round() - group.middle(),
                        holds: Region { min: at, max: at },
                    },
                );
                group
            }
        }
    }

    /// The group of something of `group` that is moved to `at`, which may be
    /// too far away for its own.
    pub fn moved(&mut self, group: Group, at: DVec3) -> Group {
        // What is in a grid leaves it in [`crate::grids`] alone.
        if group.is_grid() {
            return group;
        }
        let to = self.group_at(at);
        self.stirred |= to != group;
        self.changed |= to != group;
        to
    }

    /// Every group but home.
    fn others(&self) -> impl Iterator<Item = (Group, &Place)> {
        (1..)
            .map(Group)
            .zip(&self.places)
            .filter_map(|(group, place)| Some((group, place.as_ref()?)))
    }

    /// Every group, home first.
    pub fn shown(&self) -> Vec<Shown> {
        let home = Shown {
            group: Group::HOME,
            shift: DVec3::ZERO,
            within: Region::EVERYWHERE,
            grid: None,
        };
        let others = self.others().map(|(group, place)| Shown {
            group,
            shift: place.shift,
            within: grown(place.holds, NEAR),
            grid: None,
        });
        let grids = (0..self.grids.len()).filter_map(|index| {
            let grid = self.grids[index].clone()?;
            Some(Shown {
                group: Group::grid(index),
                shift: DVec3::ZERO,
                // What is in it may reach past its volume.
                within: grown(grid.around(), NEAR),
                grid: Some(grid),
            })
        });
        std::iter::once(home).chain(others).chain(grids).collect()
    }

    fn free(&self) -> Group {
        let free = self.places.iter().position(Option::is_none);
        Group(
            1 + free
                .unwrap_or(self.places.len())
                .min(usize::from(GRIDS) - 2) as u16,
        )
    }

    fn set(&mut self, group: Group, place: Place) {
        let index = usize::from(group.0) - 1;
        if self.places.len() <= index {
            self.places.resize(index + 1, None);
        }
        self.places[index] = Some(place);
    }

    /// Whether a body that is awake is where nothing of its group was.
    fn is_stirred(&self, sim: &Sim) -> bool {
        sim.islands.active_bodies().any(|handle| {
            let Some(body) = sim.bodies.get(handle) else {
                return false;
            };
            let group = Group::of(body.user_data);
            !is_ground(body.user_data)
                && !group.is_grid()
                && self.known(self.world(group, body.translation())) != Some(group)
        })
    }

    /// Brings what can meet together, and each group near the simulation's
    /// origin, for a run of `seconds`. Whether anything changed its place.
    pub fn settle(sim: &mut Sim, seconds: f32) -> bool {
        sim.space.since += seconds;
        let now = std::mem::take(&mut sim.space.stirred)
            || sim.space.since >= PERIOD && sim.space.is_stirred(sim);
        if sim.space.since >= PERIOD {
            sim.space.since = 0.0;
        }
        now && regroup(sim)
    }

    /// As [`Self::settle`], now.
    pub fn settle_moved(sim: &mut Sim) {
        if std::mem::take(&mut sim.space.stirred) {
            regroup(sim);
        }
    }
}

/// Something that has a group.
#[derive(Clone, Copy)]
enum Item {
    Body(RigidBodyHandle),
    /// A collider without a body.
    Loose(ColliderHandle),
}

struct Found {
    item: Item,
    group: Group,
    /// Where it is in the world.
    bounds: Region,
}

/// Sets that are joined two at a time.
struct Sets(Vec<u32>);

impl Sets {
    fn root(&mut self, mut of: usize) -> usize {
        while self.0[of] as usize != of {
            self.0[of] = self.0[self.0[of] as usize];
            of = self.0[of] as usize;
        }
        of
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        // The higher index stays the root: home's is the highest.
        self.0[a.min(b)] = a.max(b) as u32;
    }
}

fn find(sim: &Sim) -> Vec<Found> {
    let space = &sim.space;
    let region = |group: Group, bounds: Aabb| Region {
        min: space.world(group, bounds.mins),
        max: space.world(group, bounds.maxs),
    };
    // The ground follows the bodies on it.
    let bodies = sim
        .bodies
        .iter()
        .filter(|(_, body)| !is_ground(body.user_data) && !Group::of(body.user_data).is_grid());
    let bodies = bodies.map(|(handle, body)| {
        let group = Group::of(body.user_data);
        let colliders = body.colliders().iter();
        let bounds = colliders
            .filter_map(|&collider| sim.colliders.get(collider))
            .map(Collider::compute_aabb)
            .fold(
                Aabb::new(body.translation(), body.translation()),
                |all, one| all.merged(&one),
            );
        Found {
            item: Item::Body(handle),
            group,
            bounds: region(group, bounds),
        }
    });
    let loose = sim.colliders.iter().filter_map(|(handle, collider)| {
        if collider.parent().is_some() || Group::of(collider.user_data).is_grid() {
            return None;
        }
        let group = Group::of(collider.user_data);
        Some(Found {
            item: Item::Loose(handle),
            group,
            bounds: region(group, collider.compute_aabb()),
        })
    });
    bodies.chain(loose).collect()
}

/// Which items are together, the last index is home, and one that is in each
/// cell.
fn join(sim: &Sim, found: &[Found]) -> (Sets, HashMap<IVec3, usize>) {
    let home = found.len();
    let mut sets = Sets((0..=home as u32).collect());
    let mut first: HashMap<IVec3, usize> = HashMap::new();
    let mut wide = Vec::new();
    let mut bodies = HashMap::new();
    let around_home = Region::around(DVec3::ZERO, DVec3::splat(HOME));
    for (index, one) in found.iter().enumerate() {
        if let Item::Body(handle) = one.item {
            bodies.insert(handle, index);
        }
        // What is nowhere stays where it is.
        let finite = one.bounds.min.is_finite() && one.bounds.max.is_finite();
        if one.bounds.meets(&around_home) || !finite {
            sets.join(index, home);
        }
        if !finite {
            continue;
        }
        let (low, high) = (cell(one.bounds.min), cell(one.bounds.max));
        if (one.bounds.max - one.bounds.min).max_element() > f64::from(WIDE) * NEAR {
            wide.push(index);
            continue;
        }
        for x in low.x..=high.x {
            for y in low.y..=high.y {
                for z in low.z..=high.z {
                    let other = *first.entry(IVec3::new(x, y, z)).or_insert(index);
                    sets.join(index, other);
                }
            }
        }
    }
    for (&at, &index) in &first {
        for step in 1..27 {
            let step = IVec3::new(step % 3, step / 3 % 3, step / 9) - 1;
            if let Some(&other) = first.get(&(at + step)) {
                sets.join(index, other);
            }
        }
    }
    for index in wide {
        let bounds = grown(found[index].bounds, NEAR);
        for (other, _) in found
            .iter()
            .enumerate()
            .filter(|(_, other)| other.bounds.meets(&bounds))
        {
            sets.join(index, other);
        }
    }
    for (_, joint) in sim.impulse_joints.iter() {
        if let (Some(&a), Some(&b)) = (bodies.get(&joint.body1()), bodies.get(&joint.body2())) {
            sets.join(a, b);
        }
    }
    (sets, first)
}

fn regroup(sim: &mut Sim) -> bool {
    profiling::profile_scope!("Physics::Regroup");
    sim.bodies
        .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    let found = find(sim);
    let (mut sets, cells) = join(sim, &found);
    let home = sets.root(found.len());
    let mut together: HashMap<usize, Vec<usize>> = HashMap::new();
    for index in 0..found.len() {
        let root = sets.root(index);
        if root != home {
            together.entry(root).or_default().push(index);
        }
    }

    // Each keeps the group most of it is in.
    let mut groups = vec![Group::HOME; found.len()];
    let mut next = Space::default();
    let mut sorted: Vec<_> = together.into_values().collect();
    sorted.sort_unstable_by_key(|members| (std::cmp::Reverse(members.len()), members[0]));
    let mut unplaced = Vec::new();
    for members in sorted {
        let holds = members
            .iter()
            .map(|&index| found[index].bounds)
            .reduce(|a, b| Region {
                min: a.min.min(b.min),
                max: a.max.max(b.max),
            })
            .unwrap_or(Region::EVERYWHERE);
        let mut counts: HashMap<Group, usize> = HashMap::new();
        for &index in &members {
            *counts.entry(found[index].group).or_default() += 1;
        }
        let most = counts
            .into_iter()
            .filter(|(group, _)| *group != Group::HOME && next.place(*group).is_none())
            .max_by_key(|&(group, count)| (count, std::cmp::Reverse(group.0)));
        match most {
            Some((group, _)) => {
                let shift = centred(sim.space.shift(group), group, &holds);
                next.set(group, Place { shift, holds });
                members.iter().for_each(|&index| groups[index] = group);
            }
            None => unplaced.push((members, holds)),
        }
    }
    for (members, holds) in unplaced {
        let group = next.free();
        let shift = middle(&holds) - group.middle();
        next.set(group, Place { shift, holds });
        members.iter().for_each(|&index| groups[index] = group);
    }

    let mut changed = sim.space.changed;
    for (one, &group) in found.iter().zip(&groups) {
        let by = sim.space.shift(one.group) - next.shift(group);
        if one.group != group || by != DVec3::ZERO {
            changed = true;
            shift(sim, one.item, group, by);
        }
    }
    if cells
        .keys()
        .any(|&cell| !is_home((cell.as_dvec3() + 0.5) * NEAR))
    {
        next.cells = cells
            .into_iter()
            .map(|(cell, index)| (cell, groups[index]))
            .collect();
    }
    next.grids = std::mem::take(&mut sim.space.grids);
    next.version = sim.space.version;
    sim.space = next;
    sim.bodies
        .propagate_modified_body_positions_to_colliders(sim.colliders.raw());
    if changed {
        let mut ground = std::mem::take(&mut sim.ground);
        ground.regroup(sim);
        sim.ground = ground;
    }
    changed
}

fn middle(holds: &Region) -> DVec3 {
    ((holds.min + holds.max) * 0.5).round()
}

/// The shift of a group that has `shift` now: another one only when it is
/// much nearer to its place with it.
fn centred(shift: DVec3, group: Group, holds: &Region) -> DVec3 {
    let at = shift + group.middle();
    let far = (holds.max - at).abs().max((holds.min - at).abs());
    let least = (holds.max - holds.min) * 0.5;
    if far.max_element() > 0.5 * NEAR && far.max_element() > 2.0 * least.max_element() {
        middle(holds) - group.middle()
    } else {
        shift
    }
}

/// Move `item` into `group`, `by` metres from where it was in the simulation.
fn shift(sim: &mut Sim, item: Item, group: Group, by: DVec3) {
    let moved =
        |pose: &Pose| Pose::from_parts(single(metres(pose.translation) + by), pose.rotation);
    match item {
        Item::Body(handle) => {
            let Some(body) = sim.bodies.get_mut(handle) else {
                return;
            };
            body.user_data = group.tag(body.user_data);
            let next = moved(body.next_position());
            let now = moved(body.position());
            body.set_position(now, false);
            if body.is_kinematic() && next != now {
                body.set_next_kinematic_position(next);
            }
            sim.colliders.touch_body(body);
            for &collider in body.colliders() {
                if let Some(collider) = sim.colliders.raw().get_mut(collider) {
                    dress(collider, group);
                }
            }
        }
        Item::Loose(handle) => shift_collider(sim, handle, group, by),
    }
}

/// As [`shift`], for a collider without a body.
fn shift_collider(sim: &mut Sim, handle: ColliderHandle, group: Group, by: DVec3) {
    if let Some(collider) = sim.colliders.get_mut(handle) {
        let pose = *collider.position();
        let translation = single(metres(pose.translation) + by);
        collider.set_position(Pose::from_parts(translation, pose.rotation));
        dress(collider, group);
    }
}

/// Marks the collider of a skeletal rig's bone in its `user_data`, with the
/// rig's object in the upper half.
const BONE: u128 = 4;

/// The `user_data` of a bone's collider of `owner`'s rig.
pub fn bone_of(owner: Entity) -> u128 {
    BONE | u128::from(owner.bits()) << 64
}

pub(crate) fn is_bone(collider: &Collider) -> bool {
    collider.user_data & BONE != 0
}

/// Whether `collider` is a bone of `owner`'s rig.
pub fn is_bone_of(collider: &Collider, owner: Entity) -> bool {
    is_bone(collider) && collider.user_data >> 64 == u128::from(owner.bits())
}

/// Marks the colliders of a body that another one bears ([`crate::borne`]).
const BORNE: u128 = 16;

pub fn is_borne(collider: &Collider) -> bool {
    collider.user_data & BORNE != 0
}

/// `collider` is on a body that another one bears.
pub fn bear(collider: &mut Collider) {
    collider.user_data |= BORNE;
    dress(collider, Group::of(collider.user_data));
}

/// What a collider asks [`Hooks`] about.
pub const ASKS: ActiveHooks =
    ActiveHooks::FILTER_CONTACT_PAIRS.union(ActiveHooks::FILTER_INTERSECTION_PAIR);

/// `collider` is in `group`.
pub fn dress(collider: &mut Collider, group: Group) {
    collider.user_data = group.tag(collider.user_data);
    // Those at home ask nobody whom they may touch, but for bones and what is
    // borne.
    let ask = group != Group::HOME || is_bone(collider) || is_borne(collider);
    let mut hooks = collider.active_hooks();
    hooks.set(ASKS, ask);
    collider.set_active_hooks(hooks);
}

/// Whether `collider` is in `group`.
pub fn is_in(collider: &Collider, group: Group) -> bool {
    Group::of(collider.user_data) == group
}

/// What each character stands on, of what its weight moves.
pub type Stands = HashMap<RigidBodyHandle, RigidBodyHandle>;

/// Who touches whom: things of two groups do not, a rig's bones do not touch
/// the other colliders of their object, a body does not touch what bears it, and a character does not press on
/// what it stands on. That has its weight already, and a body that
/// moves by position presses as hard as it takes to go where it goes: a raft's
/// bow would dive under it.
pub struct Hooks<'a>(
    pub &'a Stands,
    pub &'a HashMap<ColliderHandle, ColliderInfo>,
    pub &'a Borne,
);

impl Hooks<'_> {
    fn together(&self, context: &PairFilterContext) -> bool {
        let group = |handle| {
            context
                .colliders
                .get(handle)
                .map(|collider: &Collider| Group::of(collider.user_data))
        };
        group(context.collider1) == group(context.collider2)
            && !self.own_bone(context)
            && !self.borne(context)
    }

    /// One bears the other.
    fn borne(&self, context: &PairFilterContext) -> bool {
        let (Some(one), Some(other)) = (context.rigid_body1, context.rigid_body2) else {
            return false;
        };
        self.2.goes_with(one, other) || self.2.goes_with(other, one)
    }

    /// A bone and another collider of the same object, such as a character's
    /// capsule, would push each other apart.
    fn own_bone(&self, context: &PairFilterContext) -> bool {
        let one_side = |bone: ColliderHandle, other: ColliderHandle| {
            let (Some(bone), Some(other_shape), Some(info)) = (
                context.colliders.get(bone),
                context.colliders.get(other),
                self.1.get(&other),
            ) else {
                return false;
            };
            !is_bone(other_shape) && is_bone_of(bone, info.owner)
        };
        one_side(context.collider1, context.collider2)
            || one_side(context.collider2, context.collider1)
    }
}

impl PhysicsHooks for Hooks<'_> {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        self.together(context)
            .then_some(SolverFlags::COMPUTE_IMPULSES)
    }

    fn filter_intersection_pair(&self, context: &PairFilterContext) -> bool {
        self.together(context)
    }

    /// Asked for characters only.
    fn modify_solver_contacts(&self, context: &mut ContactModificationContext) {
        let (Some(one), Some(other)) = (context.rigid_body1, context.rigid_body2) else {
            return;
        };
        if self.0.get(&one) == Some(&other) || self.0.get(&other) == Some(&one) {
            context.solver_contacts.clear();
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::sync::Arc;

    use physics_api::world::{Filter, Ray};
    use pulsar_gravity::{Gravity, Well};
    use pulsar_scenedb::{Entity, World};
    use pulsar_solids::{
        Block, BlockId, ColumnArea, Owner, PlacedSource, Placement, SolidColumns, SolidSource,
        Surface,
    };

    use super::*;
    use crate::ground::{Arrivals, Coming, GroundFrame};

    pub(crate) const FAR: DVec3 = DVec3::new(3.0e6, -2.0e6, 1.0e6);
    pub(crate) const RADIUS: f32 = 600.0;

    fn run(sim: &mut Sim, seconds: f32) {
        for _ in 0..(seconds * 60.0) as usize {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
    }

    fn put(
        sim: &mut Sim,
        at: DVec3,
        body: RigidBodyBuilder,
        shape: ColliderBuilder,
    ) -> RigidBodyHandle {
        let body = sim.insert_body(Entity::DANGLING, &At::upright(at), body.build());
        sim.colliders
            .insert_with_parent(shape.build(), body, &mut sim.bodies);
        body
    }

    fn at(sim: &Sim, body: RigidBodyHandle) -> DVec3 {
        sim.at(&sim.bodies[body]).position
    }

    fn cube() -> ColliderBuilder {
        ColliderBuilder::cuboid(0.25, 0.25, 0.25)
    }

    /// A round world's ground as a terrain gives it, blocks of triangles, and
    /// where it is.
    struct Round(Placement);

    /// Blocks along a face of the cube its surface is made from, and quads
    /// along a block.
    const BLOCKS: i32 = 32;
    const QUADS: i32 = 4;

    impl Round {
        /// The corner `a` and `b` quads into a block.
        fn point(BlockId([face, x, y, _]): BlockId, a: i32, b: i32) -> DVec3 {
            let along = |v: i32| 2.0 * f64::from(v) / f64::from(BLOCKS * QUADS) - 1.0;
            let side = f64::from(face % 2 * 2 - 1);
            let (a, b) = (along(x * QUADS + a) * side, along(y * QUADS + b));
            let at = match face / 2 {
                0 => DVec3::new(side, a, b),
                1 => DVec3::new(b, side, a),
                _ => DVec3::new(a, b, side),
            };
            at.normalize() * f64::from(RADIUS)
        }
    }

    impl SolidSource for Round {
        fn columns(&self, _: &ColumnArea, _: &mut SolidColumns) -> bool {
            true
        }

        fn changes(&self, _: u64, _: &mut Vec<Region>) -> u64 {
            1
        }

        fn frame(&self) -> Option<Placement> {
            Some(self.0)
        }

        fn block_changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
            pulsar_solids::ChangeLog::default().since(cursor, out)
        }

        fn blocks(&self, region: &Region, out: &mut Vec<(BlockId, Region)>) {
            for face in 0..6 {
                for block in 0..BLOCKS * BLOCKS {
                    let id = BlockId([face, block % BLOCKS, block / BLOCKS, 0]);
                    let middle = Self::point(id, QUADS / 2, QUADS / 2);
                    let bounds = Region::around(middle, DVec3::splat(40.0));
                    if bounds.meets(region) {
                        out.push((id, bounds));
                    }
                }
            }
        }

        fn block(&self, id: BlockId) -> Block {
            let origin = Self::point(id, 0, 0);
            let corners = (0..=QUADS).flat_map(|b| (0..=QUADS).map(move |a| (a, b)));
            let vertices = corners.map(|(a, b)| (Self::point(id, a, b) - origin).as_vec3());
            let (quads, row) = (QUADS as u32, QUADS as u32 + 1);
            let triangles = (0..quads * quads).flat_map(|i| {
                let at = i % quads + i / quads * row;
                [[at, at + 1, at + row], [at + 1, at + row + 1, at + row]]
            });
            Block::Surface(Surface {
                origin,
                vertices: vertices.collect(),
                triangles: triangles.collect(),
            })
        }
    }

    /// The round world is at `at`, in a level without gravity of its own.
    pub(crate) fn show(sim: &mut Sim, at: Placement) {
        show_all(sim, &[at]);
    }

    /// As [`show`], for several.
    fn show_all(sim: &mut Sim, worlds: &[Placement]) {
        let object = |id: u64| Entity::from_bits(id);
        let well = |(id, at): (u64, &Placement)| Well {
            object: object(id),
            centre: at.position,
            radius: f64::from(RADIUS),
            pull: 9.81,
            reach: 4000.0,
        };
        sim.pull(Gravity {
            level: DVec3::ZERO,
            wells: (1..).zip(worlds).map(well).collect(),
        });
        let source = |(id, at): (u64, &Placement)| {
            let of = Some(Owner {
                object: object(id),
                component: object(id),
            });
            let source = Arc::new(Round(*at));
            ("round", PlacedSource { id, of, source })
        };
        let sources = (1..).zip(worlds).map(source).collect();
        let frame = |id: u64| {
            let is_rigid = true;
            let id_there = crate::grids::frame_id(&id.to_string());
            (
                object(id),
                GroundFrame {
                    id: id_there,
                    is_rigid,
                },
            )
        };
        let coming = Arrivals {
            frames: (1..=worlds.len() as u64).map(frame).collect(),
            ..Coming::default().of(&sources)
        };
        sim.ground.show(sources, coming);
    }

    fn planet() -> Sim {
        let mut sim = Sim::default();
        show(&mut sim, travel(0.0));
        sim
    }

    /// Where a round world that travels and turns is after `seconds`: its
    /// ground goes at 300 m/s, and at up to 30 m/s around its middle.
    fn travel(seconds: f64) -> Placement {
        Placement {
            position: FAR + DVec3::new(200.0, 100.0, -200.0) * seconds,
            rotation: glam::DQuat::from_rotation_y(0.05 * seconds),
        }
    }

    fn sides() -> impl Iterator<Item = DVec3> {
        let sides = [DVec3::X, DVec3::Y, DVec3::Z];
        sides.into_iter().flat_map(|side| [side, -side])
    }

    /// An f32 is exact to a quarter of a metre there.
    #[test]
    fn bodies_fall_to_a_planet_from_every_side_and_come_to_rest() {
        let mut sim = planet();
        let sides: Vec<_> = sides().collect();
        let cubes: Vec<_> = sides
            .iter()
            .map(|&side| {
                let at = FAR + side * (f64::from(RADIUS) + 3.0);
                put(&mut sim, at, RigidBodyBuilder::dynamic(), cube())
            })
            .collect();
        run(&mut sim, 0.5);
        for (&body, &side) in cubes.iter().zip(&sides) {
            // As Newton has it: a half g t², a step more or less.
            let fallen = f64::from(RADIUS) + 3.0 - (at(&sim, body) - FAR).dot(side);
            assert!((1.1..1.3).contains(&fallen), "{side}: {fallen}");
        }
        run(&mut sim, 6.0);
        for (&body, side) in cubes.iter().zip(sides) {
            let above = (at(&sim, body) - FAR).length() - f64::from(RADIUS);
            // The ground is flat between its corners.
            assert!((0.23..0.26).contains(&above), "{side}: {above}");
            assert!(sim.bodies[body].is_sleeping(), "{side}");
        }
    }

    /// What lies on a world that travels and turns stays where it lies, as it
    /// lies, whatever the length of the frames.
    #[test]
    fn a_moving_planet_takes_along_what_lies_on_it() {
        let mut sim = planet();
        // Not on the axes: four blocks of the ground meet there, in a point
        // that stands out. A cube on it has no one way to lie, and rocks from
        // one slope to another, by more than the turn that is looked for. A
        // little way off it lies flat on one triangle.
        let cubes: Vec<_> = sides()
            .map(|side| {
                let along = side.abs();
                let off = DVec3::new(along.y, along.z, along.x) * 2.0
                    + DVec3::new(along.z, along.x, along.y) * 0.75;
                let at = (side * f64::from(RADIUS) + off).normalize();
                let at = FAR + at * (f64::from(RADIUS) + 0.5);
                put(&mut sim, at, RigidBodyBuilder::dynamic(), cube())
            })
            .collect();
        let mut time = 0.0;
        let mut go = |sim: &mut Sim, seconds: f64| {
            let end = time + seconds;
            for frame in 0.. {
                if time >= end {
                    break;
                }
                let long = [0.006, 0.021, 0.013][frame % 3];
                time += long;
                show(sim, travel(time));
                sim.run(Vec::new(), long as f32);
            }
        };
        let ride = |sim: &Sim, body| sim.ground.ride(sim, body, sim.at(&sim.bodies[body]));
        go(&mut sim, 3.0);
        let before: Vec<_> = cubes
            .iter()
            .map(|&body| ride(&sim, body).unwrap())
            .collect();
        go(&mut sim, 5.0);
        for ((&body, before), side) in cubes.iter().zip(before).zip(sides()) {
            let now = ride(&sim, body).unwrap().at;
            let above = now.position.length() - f64::from(RADIUS);
            assert!((0.23..0.26).contains(&above), "{side}: {above}");
            assert!(
                now.position.normalize().dot(side) > 0.999,
                "{side}: {now:?}"
            );
            let moved = now.position.distance(before.at.position);
            // The solver's steps are straight and rounded, and the way is not:
            // a few centimetres a second, on a world whose day is two minutes.
            assert!(moved < 0.2, "{side}: it slid {moved} m");
            let turned = now.rotation.angle_between(before.at.rotation);
            assert!(turned < 0.02, "{side}: it turned {turned}");
        }
    }

    /// The top cube lies where four blocks of the ground meet, so the order
    /// their colliders are made in shows in the last bits of where it ends up.
    #[test]
    fn a_run_over_the_ground_comes_out_the_same_every_time() {
        let end = || {
            let mut sim = planet();
            let cubes: Vec<_> = sides()
                .map(|side| {
                    let at = FAR + side * (f64::from(RADIUS) + 0.5);
                    put(&mut sim, at, RigidBodyBuilder::dynamic(), cube())
                })
                .collect();
            for step in 1..=180 {
                show(&mut sim, travel(f64::from(step) / 60.0));
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            let ends = cubes.iter().map(|&body| {
                let at = sim.at(&sim.bodies[body]);
                (at.position, at.rotation)
            });
            ends.collect::<Vec<_>>()
        };
        let first = end();
        for _ in 0..7 {
            assert_eq!(end(), first);
        }
    }

    /// What lies on a world that comes to a halt sleeps, until it goes on.
    #[test]
    fn what_lies_on_a_planet_sleeps_while_it_stands_still() {
        let mut sim = planet();
        let up = f64::from(RADIUS) + 0.25;
        let body = RigidBodyBuilder::dynamic();
        let body = put(&mut sim, FAR + DVec3::Y * up, body, cube());
        let slowly = |step: i32| travel(f64::from(step) / 60.0 * 0.01);
        let on =
            |sim: &Sim, step: i32| slowly(step).to_local(at(sim, body)).distance(DVec3::Y * up);
        for step in 0..60 {
            show(&mut sim, slowly(step));
            run(&mut sim, 1.0 / 59.0);
        }
        assert!(!sim.bodies[body].is_sleeping());
        assert!(on(&sim, 59) < 0.1, "{}", on(&sim, 59));
        run(&mut sim, 3.0);
        assert!(sim.bodies[body].is_sleeping());
        // Three metres a second it does not slide long.
        assert!(on(&sim, 59) < 1.2, "{}", on(&sim, 59));
        for step in 60..180 {
            show(&mut sim, slowly(step));
            run(&mut sim, 1.0 / 59.0);
        }
        assert!(!sim.bodies[body].is_sleeping());
        let speed = f64::from(sim.bodies[body].linvel().length());
        assert!((speed - 3.0).abs() < 0.05, "{speed}");
        assert!(on(&sim, 179) < 2.4, "{}", on(&sim, 179));
    }

    /// On such a world a character stands, walks and jumps as on one that is
    /// still.
    #[test]
    fn a_character_goes_with_a_moving_planet() {
        use crate::components::character_tests::Walker;
        let ways = [false, true].map(|moves| {
            let mut sim = planet();
            let side = DVec3::new(0.6, 0.0, 0.8);
            let start = FAR + side * (f64::from(RADIUS) + 1.0);
            let mut world = World::new();
            let mut walker = Walker::new(&mut sim, &mut world, start);
            let mut way = Vec::new();
            for step in 0..600 {
                let at = travel(if moves { f64::from(step) / 60.0 } else { 0.0 });
                show(&mut sim, at);
                if step == 300 {
                    walker.jump(&mut sim, 6.0);
                }
                let speed = if step < 120 { 0.0 } else { 3.0 };
                walker.go(&mut sim, -glam::Vec3::Z * speed);
                let on = walker.ride.map(|ride| ride.at.position);
                way.push(on.unwrap_or_else(|| at.to_local(walker.at)));
            }
            assert!(walker.grounded);
            // Eight seconds at 3 m/s, a foot for each 1.1 m, less the jump; two
            // for each landing. The planet's own way makes no steps.
            let landings = walker.treads.iter().filter(|tread| tread.speed > 4.0);
            let steps = walker.treads.len() - landings.count();
            assert!((17..=23).contains(&steps), "{steps}");
            way
        });
        let highest = ways[1].iter().map(|p| p.length()).fold(0.0, f64::max);
        assert!(highest > f64::from(RADIUS) + 2.5, "it jumped: {highest}");
        for (step, (still, moving)) in ways[0].iter().zip(&ways[1]).enumerate() {
            let apart = still.distance(*moving);
            assert!(apart < 0.1, "step {step}: {apart} m, {still} {moving}");
        }
    }

    /// Whoever puts it somewhere turns its body as its object is, which stands level.
    #[test]
    fn a_character_put_somewhere_on_a_planet_stands_upright_there() {
        use crate::components::character_tests::Walker;
        let mut sim = planet();
        let side = DVec3::new(0.6, 0.0, 0.8);
        let start = FAR + side * (f64::from(RADIUS) + 1.0);
        let mut world = World::new();
        let mut walker = Walker::new(&mut sim, &mut world, start);
        let mut stand = |sim: &mut Sim| {
            (0..120).for_each(|_| walker.go(sim, glam::Vec3::ZERO));
            walker.at
        };
        let before = stand(&mut sim);
        let body = *sim.owner_body.values().next().expect("the walker");
        sim.put(body, &At::upright(before));
        let after = stand(&mut sim);
        assert!(after.distance(before) < 0.002, "{before} {after}");
    }

    /// The floor of a house on such a world, a collider under the object of its
    /// ground: who stands on it, and what lies there, stays where it is on it.
    #[test]
    fn a_house_goes_with_a_moving_planet_and_what_is_in_it_too() {
        use crate::components::character_tests::Walker;
        use crate::hierarchy::Above;
        let mut sim = planet();
        let side = DVec3::Y;
        let height = f64::from(RADIUS) + 20.0;
        let ground = Entity::from_bits(1);
        let floor = Above {
            object: ground,
            seen: Placement {
                position: side * height,
                ..Placement::IDENTITY
            },
        };
        crate::carriers::show(&mut sim, vec![(ground, travel(0.0))], Vec::new());
        let house = Entity::from_bits(2);
        let (body, at) = crate::carriers::holder(&mut sim, house, &[floor]).unwrap();
        let slab = ColliderBuilder::cuboid(8.0, 0.5, 8.0).position(at);
        sim.colliders
            .insert_with_parent(slab.build(), body, &mut sim.bodies);
        let mut world = World::new();
        let mut walker = Walker::new(&mut sim, &mut world, FAR + side * (height + 2.0));
        let lies = FAR + side * (height + 0.75) + DVec3::X * 3.0;
        let lies = put(&mut sim, lies, RigidBodyBuilder::dynamic(), cube());
        let mut from = None;
        for step in 0..600 {
            let at = travel(f64::from(step) / 60.0);
            show(&mut sim, at);
            crate::carriers::show(&mut sim, vec![(ground, at)], Vec::new());
            walker.go(&mut sim, glam::Vec3::ZERO);
            if step < 120 {
                continue;
            }
            let on = |sim: &Sim| {
                let at = sim.at(&sim.bodies[lies]);
                sim.ground
                    .ride(sim, lies, at)
                    .expect("it rides")
                    .at
                    .position
            };
            let stands = walker.ride.expect("it goes along").at.position;
            let now = (stands, on(&sim));
            assert!(walker.grounded, "step {step}");
            let (stood, lay) = *from.get_or_insert(now);
            let (walked, slid) = (now.0.distance(stood), now.1.distance(lay));
            assert!(walked < 0.1 && slid < 0.1, "step {step}: {walked} {slid}");
            assert!((stood.length() - height - 1.4).abs() < 0.2, "{stood}");
        }
    }

    /// A world put elsewhere takes along what is on it.
    #[test]
    fn a_planet_that_jumps_takes_along_what_is_on_it() {
        let mut sim = planet();
        let up = f64::from(RADIUS) + 0.25;
        let body = RigidBodyBuilder::dynamic();
        let body = put(&mut sim, FAR + DVec3::Y * up, body, cube());
        run(&mut sim, 1.0);
        let there = Placement {
            position: -FAR,
            rotation: glam::DQuat::from_rotation_x(1.0),
        };
        show(&mut sim, there);
        run(&mut sim, 1.0);
        let on = there.to_local(at(&sim, body));
        assert!(on.distance(DVec3::Y * up) < 0.05, "{on}");
    }

    /// What is in the air of a world goes along too, with that world alone:
    /// here two change places.
    #[test]
    fn planets_that_jump_take_along_what_falls_to_them() {
        let place = |position: DVec3, turn: f64| Placement {
            position,
            rotation: glam::DQuat::from_rotation_x(turn),
        };
        let mut sim = Sim::default();
        let before = [place(FAR, 0.0), place(-FAR, 0.0)];
        show_all(&mut sim, &before);
        let up = DVec3::Y * (f64::from(RADIUS) + 100.0);
        let bodies = before.map(|world| {
            let body = RigidBodyBuilder::dynamic();
            put(&mut sim, world.position + up, body, cube())
        });
        run(&mut sim, 1.0);
        let after = [place(-FAR, 1.0), place(FAR, 2.0)];
        show_all(&mut sim, &after);
        run(&mut sim, 1.0);
        for (body, world) in bodies.into_iter().zip(after) {
            let on = world.to_local(at(&sim, body));
            // Two seconds of a fall that gets weaker with height.
            let fallen = (up - on).y;
            assert!((13.0..20.0).contains(&fallen), "{on}");
            assert!(on.x.hypot(on.z) < 0.1, "{on}");
        }
    }

    /// A pile ten thousand kilometres away stands as one at home does.
    #[test]
    fn a_pile_stands_as_well_far_away() {
        let heights = |origin: DVec3| {
            let mut sim = Sim::default();
            put(
                &mut sim,
                origin - DVec3::Y * 0.5,
                RigidBodyBuilder::fixed(),
                ColliderBuilder::cuboid(5.0, 0.5, 5.0),
            );
            let pile: Vec<_> = (0..5)
                .map(|i| {
                    let at = origin + DVec3::Y * (0.3 + 0.55 * f64::from(i));
                    put(&mut sim, at, RigidBodyBuilder::dynamic(), cube())
                })
                .collect();
            run(&mut sim, 3.0);
            pile.iter()
                .map(|&body| (at(&sim, body) - origin).y)
                .collect::<Vec<_>>()
        };
        for (near, far) in heights(DVec3::ZERO).iter().zip(heights(FAR * 3.0)) {
            assert!((near - far).abs() < 1.0e-3, "{near} {far}");
        }
    }

    /// What is far apart is in groups of its own, and what comes near meets.
    #[test]
    fn bodies_that_come_near_meet_and_others_do_not() {
        let mut sim = Sim::default();
        sim.pull(Gravity::level(DVec3::ZERO));
        let still = |at| (at, RigidBodyBuilder::dynamic());
        // At the same place of two groups' space.
        let mut bodies = Vec::new();
        for (at, body) in [
            still(DVec3::ZERO),
            still(FAR),
            still(-FAR),
            (
                FAR - DVec3::X * 6000.0,
                RigidBodyBuilder::dynamic()
                    .linvel(Vector::X * 1500.0)
                    .ccd_enabled(true),
            ),
        ] {
            bodies.push(put(&mut sim, at, body, ColliderBuilder::ball(0.5)));
        }
        run(&mut sim, 0.1);
        let group = |sim: &Sim, body: RigidBodyHandle| Group::of(sim.bodies[body].user_data);
        let groups: std::collections::HashSet<_> =
            bodies.iter().map(|&body| group(&sim, body)).collect();
        assert_eq!(groups.len(), 4);
        assert!(sim.bodies[bodies[1]].linvel().length() == 0.0);
        run(&mut sim, 5.0);
        assert_eq!(group(&sim, bodies[1]), group(&sim, bodies[3]));
        assert!(sim.bodies[bodies[1]].linvel().x > 500.0, "it was hit");
        let left =
            sim.bodies[bodies[0]].linvel().length() + sim.bodies[bodies[2]].linvel().length();
        assert_eq!(left, 0.0);
    }

    /// Going a long way changes nothing about how a body goes.
    #[test]
    fn a_body_goes_on_as_it_was_across_the_world() {
        let mut sim = Sim::default();
        sim.pull(Gravity::level(DVec3::ZERO));
        let velocity = Vector::new(900.0, 300.0, -600.0);
        let body = RigidBodyBuilder::dynamic()
            .linvel(velocity)
            .angvel(Vector::Y);
        let body = put(&mut sim, DVec3::ZERO, body.can_sleep(false), cube());
        let mut last = DVec3::ZERO;
        for _ in 0..3600 {
            sim.run(Vec::new(), 1.0 / 60.0 + 1.0e-6);
            let now = at(&sim, body);
            let step = (now - last).length();
            assert!((step - 1122.5 / 60.0).abs() < 0.05, "{step} at {now}");
            last = now;
        }
        assert!(last.length() > 6.0e4);
        assert!(sim.bodies[body].translation().length() < 1.5e4);
        assert!((sim.bodies[body].linvel() - velocity).length() < 0.01);
    }

    /// Everything within home's distance is simulated where it is, also a
    /// level whose things go on beyond.
    #[test]
    fn a_level_around_the_origin_is_left_as_it_is() {
        let mut sim = Sim::default();
        for x in -10..10 {
            put(
                &mut sim,
                DVec3::new(f64::from(x) * 700.0, 0.0, 0.0),
                RigidBodyBuilder::fixed(),
                cube(),
            );
        }
        run(&mut sim, 0.5);
        assert!(sim.space.is_simple() && sim.space.cells.is_empty());
        for x in 10..30 {
            let at = DVec3::new(f64::from(x) * 700.0, 0.0, 0.0);
            put(&mut sim, at, RigidBodyBuilder::fixed(), cube());
        }
        run(&mut sim, 0.5);
        assert!(sim.space.is_simple(), "it goes on, so it is one");
        assert!(!sim.space.stirred);
        let last = DVec3::new(29.0 * 700.0, 1.0, 0.0);
        put(&mut sim, last, RigidBodyBuilder::dynamic(), cube());
        assert!(!sim.space.stirred, "something was there");
    }

    #[test]
    fn a_ray_from_home_finds_what_is_far_away() {
        let mut sim = Sim::default();
        put(&mut sim, DVec3::ZERO, RigidBodyBuilder::fixed(), cube());
        let planet = ColliderBuilder::ball(RADIUS);
        put(&mut sim, FAR, RigidBodyBuilder::fixed(), planet);
        run(&mut sim, 0.1);
        let snapshot = sim.snapshot().expect("new colliders");
        let from = DVec3::new(0.0, 5.0, 0.0);
        let direction = (FAR - from).as_vec3();
        let hit = snapshot.raycast(&Ray::new(from, direction, 1.0e7), &Filter::default());
        let hit = hit.expect("the planet");
        let above = (hit.point - FAR).length() - f64::from(RADIUS);
        assert!(above.abs() < 0.01, "{above}");
        let normal = (hit.point - FAR).normalize().dot(hit.normal.as_dvec3());
        assert!(normal > 0.999, "{normal}");
        // Far away there is what is at home's own place in the simulation.
        let down = Ray::new(FAR + DVec3::Y * 1000.0, -glam::Vec3::Y, 2000.0);
        assert_eq!(snapshot.raycast_all(&down, &Filter::default()).len(), 1);
        let home = snapshot.raycast_all(&Ray::new(from, -glam::Vec3::Y, 10.0), &Filter::default());
        assert_eq!(home.len(), 1);
    }

    /// Right above a seam of two blocks of ground too.
    #[test]
    fn a_character_stands_wherever_it_lands() {
        use crate::components::character_tests::Walker;
        for (x, y) in [(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (4.7, 0.0), (2.0, 2.0)] {
            let mut sim = planet();
            let start = FAR + DVec3::new(x, y, f64::from(RADIUS) + 1.0);
            let mut world = World::new();
            let mut walker = Walker::new(&mut sim, &mut world, start);
            for step in 0..120 {
                walker.go(&mut sim, glam::Vec3::ZERO);
                assert!(walker.grounded || step < 60, "at {x} {y}, step {step}");
            }
        }
    }

    /// A character walks around a planet and comes back to where it was,
    /// facing as it did, on its feet all the way.
    #[test]
    fn a_character_walks_around_a_planet() {
        use crate::components::character_tests::Walker;
        let mut sim = planet();
        let radius = f64::from(RADIUS);
        let start = FAR + DVec3::new(0.0, 0.0, radius + 1.0);
        let mut world = World::new();
        let mut walker = Walker::new(&mut sim, &mut world, start);
        for _ in 0..60 {
            walker.go(&mut sim, glam::Vec3::ZERO);
        }
        assert!(walker.grounded);
        let (from, stance) = (walker.at, walker.stance);
        // Along its own ahead, once around.
        let speed = 20.0;
        let round = std::f64::consts::TAU * (from - FAR).length() / speed;
        for step in 0..(round * 60.0) as usize {
            walker.go(&mut sim, -glam::Vec3::Z * speed as f32);
            let up = (walker.at - FAR).normalize();
            let stands = (walker.stance * glam::Vec3::Y).as_dvec3().dot(up);
            assert!(stands > 0.9999, "step {step}: {stands}");
            let above = (walker.at - FAR).length() - radius;
            assert!((0.89..1.1).contains(&above), "step {step}: {above}");
        }
        assert!(
            walker.at.distance(from) < 10.0,
            "{} m away",
            walker.at.distance(from)
        );
        let ahead = |stance: glam::Quat| stance * -glam::Vec3::Z;
        assert!(ahead(walker.stance).dot(ahead(stance)) > 0.99);
    }
}
