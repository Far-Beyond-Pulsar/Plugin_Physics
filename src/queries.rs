//! What rays, sweeps and overlaps are answered from: every collider as the
//! last run left it, in a tree of its own.
//!
//! Ground and loose bodies of other plugins are colliders only near what
//! moves. A ray goes on past those: what it did not meet among the colliders
//! it asks the sources themselves ([`pulsar_solids::SolidSource::raycast`]),
//! as far as the nearest collider it met.
//!
//! The simulation's own sets change while it steps, on its own thread, and
//! the game asks on others. So the simulation hands out a [`Snapshot`] after
//! each run that changed something, and the game holds the last one: a query
//! waits for nothing, and all of a frame's queries see the same scene.
//!
//! A run changes few colliders, so a snapshot is not built again. The
//! [`Publisher`] keeps a few and brings the one nobody holds up to date with
//! what was touched since it was last handed out. The cost follows what
//! moved, not the level. Shapes are shared, so a copy is a pose and a few
//! words for each collider.

use std::cmp::Ordering;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use glam::{DVec3, Vec3};
use physics_api::world::{Bulk, Filter, Found, Hit, LayerMask, Placed, Ray, Shape};
use pulsar_scenedb::Entity;
use pulsar_solids::loose::PlacedLoose;
use pulsar_solids::{Met, Owner, Region};
use pulsar_world_registry::pulsar_scene_model::past::Shift;
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::partitioning::{Bvh, BvhNode, BvhWorkspace};
use rapier3d::parry::query::details::{NormalConstraints, ShapeCastOptions};
use rapier3d::parry::query::{
    DefaultQueryDispatcher, QueryDispatcher, Ray as LocalRay, RayCast, RayIntersection,
};
use rapier3d::parry::shape::{
    Ball, Capsule, CompositeShape, CompositeShapeRef, Cone, Cuboid, Cylinder, Shape as RapierShape,
    TypedCompositeShape,
};
use rapier3d::prelude::{Aabb, ColliderHandle, Pose, SharedShape};

use crate::assets::material::SurfaceType;
use crate::ground;
use crate::groups::DEFAULT_LAYER;
use crate::math::{metres, vector, At};
use crate::sim::Sim;
use crate::space::{Group, Shown};
use crate::sweep::Sweeps;

/// How far a collider moves before its place in the tree does, metres.
const MARGIN: f32 = 0.05;

/// One collider, as queries see it.
#[derive(Clone)]
struct Slot {
    handle: ColliderHandle,
    shape: SharedShape,
    pose: Pose,
    /// Which part of the world the pose is in.
    group: Group,
    object: Option<Entity>,
    component: Option<Entity>,
    layers: u32,
    surface: SurfaceType,
    /// The source it is a block of, when it is ground: that says what each
    /// place of it is made of.
    ground: Option<u32>,
    trigger: bool,
    dynamic: bool,
}

impl Slot {
    /// `handle` as it is now, with its bounds; `None` when it is gone or
    /// takes no part.
    fn of(sim: &Sim, handle: ColliderHandle) -> Option<(Self, Aabb)> {
        let collider = sim.colliders.get(handle)?;
        let body = collider.parent().and_then(|body| sim.bodies.get(body));
        // The body's pose, since a collider only follows it in a step.
        let pose = match (body, collider.position_wrt_parent()) {
            (Some(body), Some(local)) => *body.position() * *local,
            _ => *collider.position(),
        };
        let bounds = collider.shape().compute_aabb(&pose);
        if !collider.is_enabled() || !(bounds.mins.is_finite() && bounds.maxs.is_finite()) {
            return None;
        }
        let info = sim.collider_info.get(&handle);
        let slot = Self {
            handle,
            shape: collider.shared_shape().clone(),
            pose,
            group: Group::of(collider.user_data),
            object: info.map(|info| info.owner),
            component: info.map(|info| info.instance),
            layers: collider.collision_groups().memberships.bits(),
            surface: info.map_or(SurfaceType::Default, |info| info.surface),
            ground: ground::source_of(collider.user_data),
            trigger: collider.is_sensor(),
            dynamic: body.is_some_and(|body| body.is_dynamic()),
        };
        Some((slot, bounds))
    }

    fn found(&self) -> Found {
        Found {
            object: self.object,
            component: self.component,
            layers: LayerMask(self.layers),
            surface: self.surface.id(),
        }
    }

    /// Whether `filter` lets it through where it is.
    fn passes(&self, filter: &Filter) -> bool {
        self.is_let_through(filter) && self.shift(filter).is_none()
    }

    /// How `filter` finds it elsewhere. Ground is found where it is: its
    /// source, which rays ask too, is nowhere else.
    fn shift<'a>(&self, filter: &Filter<'a>) -> Option<&'a Shift> {
        let moved = filter.moved.filter(|_| self.ground.is_none())?;
        moved.get(&self.object?)
    }

    fn is_let_through(&self, filter: &Filter) -> bool {
        self.layers & filter.layers.0 != 0
            && (filter.triggers || !self.trigger)
            && (self.dynamic || !filter.only_dynamic)
            && !self
                .object
                .is_some_and(|object| filter.ignore.contains(&object))
    }
}

/// Every collider of the simulation after one run.
#[derive(Clone, Default)]
pub struct Snapshot {
    /// By the collider's index, which is also its leaf in `tree`.
    slots: Vec<Option<Slot>>,
    tree: Bvh,
    /// The leaves of each object. They change as colliders come and go, not
    /// as they move.
    objects: HashMap<Entity, Vec<u32>>,
    /// Where each group is.
    places: Vec<Shown>,
    sources: Sources,
}

/// The grids' objects whose volume a query starts in. It does not meet their
/// own colliders, which are their hulls seen from outside.
fn around(places: &[Shown], from: DVec3) -> Vec<Entity> {
    places
        .iter()
        .filter_map(|place| place.grid.as_ref())
        .filter(|grid| grid.holds(from, false))
        .map(|grid| grid.object)
        .collect()
}

/// What rays ask besides the colliders.
#[derive(Clone, Default)]
struct Sources {
    ground: Vec<ground::Shown>,
    loose: Vec<PlacedLoose>,
    /// All of them are on the default layer.
    layers: u32,
}

impl Sources {
    fn of(sim: &Sim) -> Self {
        Self {
            ground: sim.ground.shown(),
            loose: sim.loose.shown(),
            layers: sim.layers.groups(DEFAULT_LAYER).memberships.bits(),
        }
    }

    /// Whether they are the same, in the same places.
    fn same(&self, other: &Self) -> bool {
        self.ground == other.ground
            && self.layers == other.layers
            && self.loose.len() == other.loose.len()
            && self.loose.iter().zip(&other.loose).all(|(a, b)| {
                (a.component, a.object) == (b.component, b.object)
                    && Arc::ptr_eq(&a.source, &b.source)
            })
    }

    /// Where `ray`, `reach` metres of it, meets each one first.
    fn hits<'a>(
        &'a self,
        ray: &'a Ray,
        way: Vec3,
        reach: f32,
        filter: &'a Filter,
        hulls: &'a [Entity],
    ) -> impl Iterator<Item = Hit> + 'a {
        let on = self.layers & filter.layers.0 != 0;
        // A hull that is another plugin's geometry is not met from inside
        // either.
        let passes = move |object: Option<Entity>| {
            on && !object
                .is_some_and(|object| filter.ignore.contains(&object) || hulls.contains(&object))
        };
        let line = pulsar_solids::Ray {
            from: ray.origin,
            way: way.as_dvec3().normalize(),
            reach: f64::from(reach),
        };
        let hit = move |of: Option<Owner>, met: Met| Hit {
            found: Found {
                object: of.map(|of| of.object),
                component: of.map(|of| of.component),
                layers: LayerMask(self.layers),
                surface: SurfaceType::Default.id(),
            },
            point: line.at(met.distance),
            normal: facing(met.normal.as_vec3(), met.distance as f32, way),
            distance: met.distance as f32,
        };
        let ground = self
            .ground
            .iter()
            .filter(move |ground| !filter.only_dynamic && passes(ground.of.map(|of| of.object)))
            .filter_map(move |ground| {
                let mut met = ground.source.raycast(&line.seen_from(&ground.at))?;
                met.normal = ground.at.rotation * met.normal;
                let mut hit = hit(ground.of, met);
                hit.found.surface = ground.surface(hit.point, hit.normal);
                Some(hit)
            });
        let loose = self
            .loose
            .iter()
            .filter(move |loose| passes(Some(loose.object)))
            .filter_map(move |loose| {
                let (_, met) = loose.source.raycast(&line)?;
                let of = Owner {
                    object: loose.object,
                    component: loose.component,
                };
                Some(hit(Some(of), met))
            });
        ground.chain(loose)
    }
}

/// Metres between where a line meets a collider and where it meets the source
/// that the collider was made from, at most.
const SAME: f32 = 0.02;

/// How high over the ground, in metres, something is a roof over it.
const ROOFS: f32 = 200.0;
const OVER_GROUND: f32 = 0.05;

fn nearer(a: &Hit, b: &Hit) -> Ordering {
    a.distance.total_cmp(&b.distance)
}

fn index(handle: ColliderHandle) -> u32 {
    handle.into_raw_parts().0
}

impl Snapshot {
    /// Bring the `touched` colliders up to date.
    fn update(
        &mut self,
        sim: &Sim,
        touched: &HashSet<ColliderHandle>,
        workspace: &mut BvhWorkspace,
    ) {
        self.places = sim.space.shown();
        // Moving a leaf to its best place costs a walk down the tree; when a
        // good part of them moved, one pass over all of it is cheaper.
        let many = touched.len() * 4 > self.tree.leaf_count() as usize;
        // The tree's shape, and so the order queries find things in, follows
        // the order its leaves are moved in.
        let mut ordered: Vec<_> = touched.iter().copied().collect();
        ordered.sort_unstable_by_key(|handle| handle.into_raw_parts());
        for handle in ordered {
            let at = index(handle);
            match Slot::of(sim, handle) {
                Some((slot, bounds)) => {
                    if self.slots.len() <= at as usize {
                        self.slots.resize(at as usize + 1, None);
                    }
                    let object = slot.object;
                    let before = self.slots[at as usize].replace(slot);
                    let before = before.and_then(|slot| slot.object);
                    if before != object {
                        self.take_leaf(before, at);
                        if let Some(object) = object {
                            self.objects.entry(object).or_default().push(at);
                        }
                    }
                    if many {
                        self.tree.insert_or_update_partially(bounds, at, MARGIN);
                    } else {
                        self.tree
                            .reinsert_or_update_with_change_detection(bounds, at, MARGIN);
                    }
                }
                // Its index may already be another collider's.
                None => {
                    let slot = self.slots.get_mut(at as usize);
                    if let Some(slot) =
                        slot.and_then(|slot| slot.take_if(|slot| slot.handle == handle))
                    {
                        self.tree.remove(at);
                        self.take_leaf(slot.object, at);
                    }
                }
            }
        }
        if many {
            self.tree.refit(workspace);
        }
    }

    /// `leaf` is no longer one of `object`'s.
    fn take_leaf(&mut self, object: Option<Entity>, leaf: u32) {
        let Some(object) = object else { return };
        if let Some(leaves) = self.objects.get_mut(&object) {
            leaves.retain(|other| *other != leaf);
            if leaves.is_empty() {
                self.objects.remove(&object);
            }
        }
    }

    /// What `slot` is, hit at `point`, where `out` faces out of it.
    fn found_at(&self, slot: &Slot, point: DVec3, out: Vec3) -> Found {
        let mut found = slot.found();
        let ground = |key| self.sources.ground.iter().find(|shown| shown.key == key);
        if let Some(ground) = slot.ground.and_then(ground) {
            found.surface = ground.surface(point, out);
        }
        found
    }

    fn slot(&self, leaf: u32) -> Option<&Slot> {
        self.slots.get(leaf as usize)?.as_ref()
    }

    /// The groups a line through the world may meet something of, and where
    /// along it each starts.
    fn along(
        &self,
        from: DVec3,
        direction: Vec3,
        length: f32,
    ) -> impl Iterator<Item = (&Shown, DVec3, f32)> {
        let direction = direction.as_dvec3();
        self.places.iter().filter_map(move |place| {
            let start = enters(&place.within, from, direction, f64::from(length))?;
            Some((place, from + direction * start, start as f32))
        })
    }

    /// The colliders that `filter` finds elsewhere than they are, each with
    /// how, and its group's place. `from` is where the query starts: it does not
    /// meet the hull that this is in.
    ///
    /// Such a collider stays where it is, and the query is brought to it
    /// instead: that is the same, and the tree and the grids need not know.
    fn elsewhere<'a>(
        &'a self,
        from: DVec3,
        filter: &'a Filter,
    ) -> impl Iterator<Item = (&'a Slot, &'a Shift, &'a Shown)> {
        let moved = filter.moved.into_iter().flatten();
        moved.flat_map(move |(object, shift)| {
            let leaves = self.objects.get(object).into_iter().flatten();
            let slots = leaves
                .filter_map(|leaf| self.slot(*leaf))
                .filter(|slot| slot.ground.is_none() && slot.is_let_through(filter));
            let is_in = |place: &Shown| {
                let grid = place.grid.as_ref().filter(|grid| grid.object == *object);
                grid.is_some_and(|grid| grid.holds(shift.point_now(from), false))
            };
            let mut slots = slots.peekable();
            let is_hull = slots.peek().is_some() && self.places.iter().any(is_in);
            slots.filter(move |_| !is_hull).filter_map(move |slot| {
                let place = self.places.iter().find(|place| place.group == slot.group)?;
                Some((slot, shift, place))
            })
        })
    }

    /// Where `ray` meets those.
    fn hits_elsewhere<'a>(
        &'a self,
        ray: &'a Ray,
        direction: Vec3,
        filter: &'a Filter,
    ) -> impl Iterator<Item = Hit> + 'a {
        let elsewhere = self.elsewhere(ray.origin, filter);
        elsewhere.filter_map(move |(slot, shift, place)| {
            let turn = shift.turn().as_quat();
            let (from, way) = (shift.point_now(ray.origin), turn.inverse() * direction);
            let local = LocalRay::new(place.local(from), place.inward(way));
            let hit = (slot.shape).cast_ray_and_get_normal(&slot.pose, &local, ray.length, true)?;
            let hit = ray_hit(self, slot, (from, 0.0, way), place, &hit);
            Some(Hit {
                point: ray.origin + direction.as_dvec3() * f64::from(hit.distance),
                normal: turn * hit.normal,
                ..hit
            })
        })
    }

    pub fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit> {
        let direction = direction(ray)?;
        let hulls = around(&self.places, ray.origin);
        let met = self
            .along(ray.origin, direction, ray.length)
            .filter_map(|(place, from, start)| {
                let view = View {
                    of: self,
                    filter,
                    group: place.group,
                    hulls: &hulls,
                };
                let local = LocalRay::new(place.local(from), place.inward(direction));
                let (leaf, hit) = CompositeShapeRef(&view).cast_local_ray_and_get_normal(
                    &local,
                    ray.length - start,
                    true,
                )?;
                let slot = self.slot(leaf)?;
                Some(ray_hit(self, slot, (from, start, direction), place, &hit))
            })
            .chain(self.hits_elsewhere(ray, direction, filter))
            .min_by(nearer);
        let reach = met.as_ref().map_or(ray.length, |hit| hit.distance);
        let beyond = self.sources.hits(ray, direction, reach, filter, &hulls);
        met.into_iter().chain(beyond).min_by(nearer)
    }

    /// Whether nothing is over the ground at `place`, `up` of it.
    pub fn is_open(&self, place: DVec3, up: Vec3, filter: &Filter) -> bool {
        let from = place + (up * OVER_GROUND).as_dvec3();
        self.raycast(&Ray::new(from, up, ROOFS), filter).is_none()
    }

    pub fn raycast_all(&self, ray: &Ray, filter: &Filter) -> Vec<Hit> {
        let Some(direction) = direction(ray) else {
            return Vec::new();
        };
        let mut hits = Vec::new();
        let hulls = around(&self.places, ray.origin);
        for (place, from, start) in self.along(ray.origin, direction, ray.length) {
            let local = LocalRay::new(place.local(from), place.inward(direction));
            let length = ray.length - start;
            hits.extend(
                self.tree
                    .leaves(|node: &BvhNode| node.aabb().intersects_local_ray(&local, length))
                    .filter_map(|leaf| self.slot(leaf))
                    .filter(|slot| slot.group == place.group && slot.passes(filter))
                    .filter(|slot| !slot.object.is_some_and(|object| hulls.contains(&object)))
                    .filter_map(|slot| {
                        let hit = slot
                            .shape
                            .cast_ray_and_get_normal(&slot.pose, &local, length, true)?;
                        Some(ray_hit(self, slot, (from, start, direction), place, &hit))
                    }),
            );
        }
        hits.extend(self.hits_elsewhere(ray, direction, filter));
        for hit in self
            .sources
            .hits(ray, direction, ray.length, filter, &hulls)
        {
            // Near something that moves it is a collider as well.
            let known = |other: &Hit| {
                other.found.object == hit.found.object && other.distance <= hit.distance + SAME
            };
            if !hits.iter().any(known) {
                hits.push(hit);
            }
        }
        hits.sort_by(nearer);
        hits
    }

    pub fn sweep(
        &self,
        swept: &Placed,
        direction: Vec3,
        length: f32,
        filter: &Filter,
    ) -> Option<Hit> {
        let direction = direction.try_normalize()?;
        let at = placed(swept)?;
        if length.is_nan() || length < 0.0 {
            return None;
        }
        let shape = shape(&swept.shape);
        let hulls = around(&self.places, at.position);
        self.along(at.position, direction, length)
            .filter_map(|(place, from, start)| {
                let view = View {
                    of: self,
                    filter,
                    group: place.group,
                    hulls: &hulls,
                };
                let (leaf, hit) = CompositeShapeRef(&view).cast_shape(
                    &Sweeps,
                    &Pose::from_parts(place.local(from), place.turned_in(at.rotation)),
                    place.inward(direction),
                    &*shape,
                    ShapeCastOptions::with_max_time_of_impact(length - start),
                )?;
                let distance = start + hit.time_of_impact;
                let point = place.world(hit.witness1);
                let normal = facing(place.outward(hit.normal1), distance, direction);
                Some(Hit {
                    found: self.found_at(self.slot(leaf)?, point, normal),
                    point,
                    normal,
                    distance,
                })
            })
            .chain(self.sweeps_elsewhere((&*shape, at), direction, length, filter))
            .min_by(nearer)
    }

    /// Where `shape`, swept from `at`, touches what `filter` finds elsewhere.
    fn sweeps_elsewhere<'a>(
        &'a self,
        (shape, at): (&'a dyn RapierShape, At),
        direction: Vec3,
        length: f32,
        filter: &'a Filter,
    ) -> impl Iterator<Item = Hit> + 'a {
        let elsewhere = self.elsewhere(at.position, filter);
        elsewhere.filter_map(move |(slot, shift, place)| {
            let turn = shift.turn().as_quat();
            let pose = posed(shift, place, &at);
            let way = place.inward(turn.inverse() * direction);
            let hit = Sweeps.cast_shapes(
                &slot.pose.inv_mul(&pose),
                slot.pose.rotation.inverse() * way,
                &*slot.shape,
                shape,
                ShapeCastOptions::with_max_time_of_impact(length),
            );
            let hit = hit.ok().flatten()?;
            let out = place.outward(slot.pose.rotation * hit.normal1);
            let point = shift.point_then(place.world(slot.pose * hit.witness1));
            Some(Hit {
                found: slot.found(),
                point,
                normal: facing(turn * out, hit.time_of_impact, direction),
                distance: hit.time_of_impact,
            })
        })
    }

    pub fn bulk(&self, object: Entity) -> Option<Bulk> {
        let leaves = self.objects.get(&object)?.iter();
        let solid = || {
            let slots = leaves.clone().filter_map(|leaf| self.slot(*leaf));
            slots.filter(|slot| !slot.trigger)
        };
        let first = solid().next()?;
        let mut around = Aabb::new_invalid();
        let mut bottom = f64::INFINITY;
        for slot in solid() {
            around.merge(&slot.shape.compute_aabb(&first.pose.inv_mul(&slot.pose)));
            bottom = bottom.min(self.lowest(slot));
        }
        Some(Bulk {
            size: around.extents(),
            bottom,
        })
    }

    /// The height of the lowest point of `slot`.
    fn lowest(&self, slot: &Slot) -> f64 {
        let in_grid = self
            .places
            .iter()
            .filter(|place| place.group == slot.group)
            .find_map(|place| place.grid.as_ref().map(|grid| (place, grid)));
        let Some((place, grid)) = in_grid else {
            return f64::from(slot.shape.compute_aabb(&slot.pose).mins.y);
        };
        // Its pose is in the grid's axes, which may lie any way in the world.
        let turn = grid.at.rotation.as_quat() * slot.pose.rotation;
        let turned = slot.shape.compute_aabb(&Pose::from_parts(Vec3::ZERO, turn));
        place.world(slot.pose.translation).y + f64::from(turned.mins.y)
    }

    pub fn overlaps(&self, with: &Placed, filter: &Filter) -> Vec<Found> {
        let Some(at) = placed(with) else {
            return Vec::new();
        };
        let shape = shape(&with.shape);
        let mut found = Vec::new();
        let hulls = around(&self.places, at.position);
        for place in &self.places {
            let pose = Pose::from_parts(place.local(at.position), place.turned_in(at.rotation));
            let bounds = shape.compute_aabb(&pose);
            let reached = match place.grid {
                // Turned, the box around it is at most this.
                Some(_) => Region::around(
                    place.world(bounds.center()),
                    DVec3::splat(f64::from(bounds.half_extents().length())),
                ),
                None => Region {
                    min: metres(bounds.mins) + place.shift,
                    max: metres(bounds.maxs) + place.shift,
                },
            };
            if !place.within.meets(&reached) {
                continue;
            }
            let slots = self
                .tree
                .leaves(|node: &BvhNode| node.aabb().intersects(&bounds))
                .filter_map(|leaf| self.slot(leaf))
                .filter(|slot| slot.group == place.group && slot.passes(filter))
                .filter(|slot| !slot.object.is_some_and(|object| hulls.contains(&object)));
            found.extend(
                slots
                    .filter(|slot| {
                        let between = pose.inv_mul(&slot.pose);
                        DefaultQueryDispatcher
                            .intersection_test(&between, &*shape, &*slot.shape)
                            .unwrap_or(false)
                    })
                    .map(Slot::found),
            );
        }
        let elsewhere = self.elsewhere(at.position, filter);
        found.extend(
            elsewhere
                .filter(|(slot, shift, place)| {
                    let between = posed(shift, place, &at).inv_mul(&slot.pose);
                    DefaultQueryDispatcher
                        .intersection_test(&between, &*shape, &*slot.shape)
                        .unwrap_or(false)
                })
                .map(|(slot, ..)| slot.found()),
        );
        found
    }
}

/// `at` in the axes of `place`, for what was elsewhere: as it lay to that then.
fn posed(shift: &Shift, place: &Shown, at: &At) -> Pose {
    let turned = shift.turn().as_quat().inverse() * at.rotation;
    Pose::from_parts(
        place.local(shift.point_now(at.position)),
        place.turned_in(turned),
    )
}

/// How far along a line it is first in `region`; `None` when it is not.
fn enters(region: &Region, from: DVec3, direction: DVec3, length: f64) -> Option<f64> {
    let (mut enter, mut leave) = (0.0f64, length);
    for axis in 0..3 {
        let (at, step) = (from[axis], direction[axis]);
        let (low, high) = (region.min[axis], region.max[axis]);
        if step == 0.0 {
            if !(low..=high).contains(&at) {
                return None;
            }
            continue;
        }
        let (a, b) = ((low - at) / step, (high - at) / step);
        enter = enter.max(a.min(b));
        leave = leave.min(a.max(b));
    }
    (enter <= leave).then_some(enter)
}

/// Where `ray` goes; `None` when that is nowhere.
fn direction(ray: &Ray) -> Option<Vec3> {
    let direction = ray.direction.try_normalize()?;
    (ray.length >= 0.0 && ray.origin.is_finite()).then_some(direction)
}

fn placed(shape: &Placed) -> Option<At> {
    let rotation = shape.rotation;
    if !shape.position.is_finite() || !rotation.is_finite() {
        return None;
    }
    Some(At {
        position: shape.position,
        rotation: rotation.normalize(),
    })
}

/// A [`Shape`] as Rapier has it, on the stack: a question allocates nothing.
enum Asked {
    Ball(Ball),
    Cuboid(Cuboid),
    Capsule(Capsule),
    Cylinder(Cylinder),
    Cone(Cone),
}

impl std::ops::Deref for Asked {
    type Target = dyn RapierShape;

    fn deref(&self) -> &Self::Target {
        match self {
            Self::Ball(shape) => shape,
            Self::Cuboid(shape) => shape,
            Self::Capsule(shape) => shape,
            Self::Cylinder(shape) => shape,
            Self::Cone(shape) => shape,
        }
    }
}

fn shape(shape: &Shape) -> Asked {
    let size = |v: f32| v.max(1.0e-4);
    match *shape {
        Shape::Sphere { radius } => Asked::Ball(Ball::new(size(radius))),
        Shape::Box { half_extents } => {
            Asked::Cuboid(Cuboid::new(vector(half_extents.to_array().map(size))))
        }
        Shape::Capsule { radius, height } => {
            Asked::Capsule(Capsule::new_y(height.max(0.0) * 0.5, size(radius)))
        }
        Shape::Cylinder { radius, height } => {
            Asked::Cylinder(Cylinder::new(size(height * 0.5), size(radius)))
        }
        Shape::Cone { radius, height } => Asked::Cone(Cone::new(size(height * 0.5), size(radius))),
    }
}

/// The normal of a hit after `distance`: one that started inside has none of
/// its own.
fn facing(normal: Vec3, distance: f32, direction: Vec3) -> Vec3 {
    match normal.try_normalize() {
        Some(normal) if distance > 0.0 => normal,
        _ => -direction,
    }
}

/// A hit of a line that is at `from` after `start` metres.
fn ray_hit(
    of: &Snapshot,
    slot: &Slot,
    (from, start, direction): (DVec3, f32, Vec3),
    place: &Shown,
    hit: &RayIntersection,
) -> Hit {
    let distance = start + hit.time_of_impact;
    // From the f64 origin, so a point near it is as exact as it is.
    let point = from + direction.as_dvec3() * f64::from(hit.time_of_impact);
    let normal = facing(place.outward(hit.normal), distance, direction);
    Hit {
        found: of.found_at(slot, point, normal),
        point,
        normal,
        distance,
    }
}

/// The colliders `filter` lets through, as the one shape Parry's tree walks
/// take.
struct View<'a> {
    of: &'a Snapshot,
    filter: &'a Filter<'a>,
    group: Group,
    hulls: &'a [Entity],
}

impl CompositeShape for View<'_> {
    fn map_part_at(
        &self,
        leaf: u32,
        f: &mut dyn FnMut(Option<&Pose>, &dyn RapierShape, Option<&dyn NormalConstraints>),
    ) {
        self.map_untyped_part_at(leaf, f);
    }

    fn bvh(&self) -> &Bvh {
        &self.of.tree
    }
}

impl TypedCompositeShape for View<'_> {
    type PartShape = dyn RapierShape;
    type PartNormalConstraints = ();

    fn map_typed_part_at<T>(
        &self,
        leaf: u32,
        mut f: impl FnMut(Option<&Pose>, &dyn RapierShape, Option<&()>) -> T,
    ) -> Option<T> {
        let slot = self.of.slot(leaf)?;
        let hull = slot
            .object
            .is_some_and(|object| self.hulls.contains(&object));
        (slot.group == self.group && slot.passes(self.filter) && !hull)
            .then(|| f(Some(&slot.pose), &*slot.shape, None))
    }

    fn map_untyped_part_at<T>(
        &self,
        leaf: u32,
        mut f: impl FnMut(Option<&Pose>, &dyn RapierShape, Option<&dyn NormalConstraints>) -> T,
    ) -> Option<T> {
        self.map_typed_part_at(leaf, |pose, shape, _| f(pose, shape, None))
    }
}

/// Snapshots kept: the one the game asks, the one on its way to it, and the
/// one being brought up to date.
const KEPT: usize = 3;

struct Copy {
    snapshot: Arc<Snapshot>,
    /// What was touched since it was last brought up to date.
    behind: HashSet<ColliderHandle>,
}

/// Makes the snapshots, on the simulation's thread.
#[derive(Default)]
pub struct Publisher {
    copies: Vec<Copy>,
    /// As they were in the last one.
    sources: Sources,
    /// The grids' places in the last one ([`crate::space::Space::version`]).
    grids: u64,
    workspace: BvhWorkspace,
}

impl Publisher {
    /// Make `scene` the colliders after a run that changed `touched`; `false`
    /// when it changed nothing, so the last snapshot still holds.
    pub fn publish(
        &mut self,
        sim: &Sim,
        touched: &HashSet<ColliderHandle>,
        scene: &mut Arc<Snapshot>,
    ) -> bool {
        let sources = Sources::of(sim);
        let grids = sim.space.version();
        if touched.is_empty() && sources.same(&self.sources) && grids == self.grids {
            return false;
        }
        // Not held there, it is free to be changed unless someone else has it.
        *scene = Arc::default();
        self.sources = sources;
        self.grids = grids;
        for copy in &mut self.copies {
            copy.behind.extend(touched);
        }
        let free = self
            .copies
            .iter_mut()
            .position(|copy| Arc::get_mut(&mut copy.snapshot).is_some());
        let free = free.unwrap_or_else(|| {
            // All are held. More than the game's own means somebody kept one:
            // it is theirs, and another takes its place.
            if self.copies.len() == KEPT {
                self.copies.remove(0);
            }
            self.copies.push(Copy {
                snapshot: Arc::default(),
                behind: sim.colliders.iter().map(|(handle, _)| handle).collect(),
            });
            self.copies.len() - 1
        });
        let copy = &mut self.copies[free];
        let Some(snapshot) = Arc::get_mut(&mut copy.snapshot) else {
            return false;
        };
        snapshot.update(sim, &copy.behind, &mut self.workspace);
        snapshot.sources = self.sources.clone();
        copy.behind.clear();
        *scene = Arc::clone(&copy.snapshot);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::single;
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder, Rotation, Vector};

    /// Numbers that look random and are the same every time.
    struct Dice(u64);

    impl Dice {
        fn roll(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 40) as f32 / (1_u64 << 24) as f32
        }

        fn point(&mut self, size: f32) -> Vec3 {
            Vec3::new(self.roll(), self.roll(), self.roll()) * size - size * 0.5
        }
    }

    /// Every slot in turn, without the tree.
    fn slowly(snapshot: &Snapshot, ray: &Ray) -> Option<(ColliderHandle, f32)> {
        let local = LocalRay::new(single(ray.origin), direction(ray)?);
        snapshot
            .slots
            .iter()
            .flatten()
            .filter_map(|slot| {
                let distance = slot.shape.cast_ray(&slot.pose, &local, ray.length, true)?;
                Some((slot.handle, distance))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// The snapshots are changed, not built again, and three of them take
    /// turns. Whatever came, moved and went, and in whichever run, each must
    /// hold what the simulation does.
    #[test]
    fn a_snapshot_brought_up_to_date_is_as_good_as_a_new_one() {
        let mut sim = Sim::default();
        let mut dice = Dice(7);
        let mut fixed = Vec::new();
        let mut held = Vec::new();
        let mut hits = 0;
        for round in 0..60 {
            for _ in 0..5 {
                let at = vector(dice.point(30.0).to_array());
                let shape = ColliderBuilder::cuboid(dice.roll() + 0.1, 0.5, dice.roll() + 0.1);
                if dice.roll() < 0.5 {
                    fixed.push(sim.colliders.insert(shape.translation(at), Group::HOME));
                } else {
                    let body = RigidBodyBuilder::dynamic().translation(at).build();
                    let body = sim.bodies.insert(body);
                    sim.colliders
                        .insert_with_parent(shape, body, &mut sim.bodies);
                }
            }
            for _ in 0..3 {
                let any = (dice.roll() * fixed.len() as f32) as usize;
                if dice.roll() < 0.4 && any < fixed.len() {
                    let gone = fixed.swap_remove(any);
                    sim.colliders
                        .remove(gone, &mut sim.islands, &mut sim.bodies, true);
                } else if let Some(&moved) = fixed.get(any) {
                    let to = vector(dice.point(30.0).to_array());
                    if let Some(collider) = sim.colliders.get_mut(moved) {
                        collider.set_translation(to);
                        collider.set_enabled(dice.roll() < 0.9);
                    }
                }
            }
            sim.run(Vec::new(), 1.0 / 60.0);
            let snapshot = sim.snapshot().expect("something changed");

            let mut found: Vec<_> = snapshot.slots.iter().flatten().map(|s| s.handle).collect();
            let mut there: Vec<_> = sim
                .colliders
                .iter()
                .filter(|(_, collider)| collider.is_enabled())
                .map(|(handle, _)| handle)
                .collect();
            found.sort_by_key(|&handle| index(handle));
            there.sort_by_key(|&handle| index(handle));
            assert_eq!(found, there, "round {round}");
            assert_eq!(snapshot.tree.leaf_count() as usize, there.len());
            for slot in snapshot.slots.iter().flatten() {
                assert_eq!(slot.pose, Slot::of(&sim, slot.handle).unwrap().0.pose);
            }
            for _ in 0..50 {
                let from = dice.point(60.0);
                let ray = Ray::new(from.as_dvec3(), dice.point(20.0) - from, 80.0);
                let hit = snapshot.raycast(&ray, &Filter::default());
                let slow = slowly(&snapshot, &ray);
                let (a, b) = (hit.as_ref().map(|hit| hit.distance), slow.map(|(_, d)| d));
                assert!(
                    a == b || a.zip(b).is_some_and(|(a, b)| (a - b).abs() < 1.0e-3),
                    "round {round}: {a:?} {b:?}"
                );
                let all = snapshot.raycast_all(&ray, &Filter::default());
                assert_eq!(!all.is_empty(), hit.is_some());
                hits += usize::from(hit.is_some());
            }
            // As the game does, and sometimes for longer.
            held.push(snapshot);
            if held.len() > 1 + round % 3 {
                held.remove(0);
            }
        }
        assert!(hits > 500, "the rays test something: {hits}");
    }

    #[test]
    fn a_scene_at_rest_makes_no_snapshot() {
        let mut sim = Sim::default();
        sim.colliders
            .insert(ColliderBuilder::ball(1.0), Group::HOME);
        sim.run(Vec::new(), 1.0 / 60.0);
        assert!(sim.snapshot().is_some());
        sim.run(Vec::new(), 1.0 / 60.0);
        assert!(sim.snapshot().is_none());
    }

    /// A box on its corner with a trigger around it and a stick on it, which
    /// then loses the stick.
    #[test]
    fn an_object_is_as_large_as_its_solid_colliders() {
        let mut world = pulsar_scenedb::World::new();
        let (object, instance) = (world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let askew = Rotation::from_rotation_x(std::f32::consts::FRAC_PI_4);
        let pose = Pose::from_parts(Vector::new(0.0, 10.0, 0.0), askew);
        let body = RigidBodyBuilder::dynamic().pose(pose).gravity_scale(0.0);
        let body = sim.bodies.insert(body);
        let mut add = |collider: ColliderBuilder| {
            let handle = (sim.colliders).insert_with_parent(collider, body, &mut sim.bodies);
            let info = crate::sim::ColliderInfo {
                instance,
                owner: object,
                sensor: false,
                surface: SurfaceType::Wood,
            };
            sim.collider_info.insert(handle, info);
            handle
        };
        add(ColliderBuilder::cuboid(1.0, 0.5, 0.5));
        add(ColliderBuilder::ball(5.0).sensor(true));
        let up = Vector::new(0.0, 1.5, 0.0);
        let stick = add(ColliderBuilder::cuboid(0.1, 1.0, 0.1).translation(up));
        sim.run(Vec::new(), 1.0 / 60.0);
        let bulk = sim.snapshot().unwrap().bulk(object).unwrap();
        let off = bulk.size - Vec3::new(2.0, 3.0, 1.0);
        assert!(off.length() < 1.0e-3, "{bulk:?}");
        let corner = 10.0 - 0.5_f64.sqrt();
        assert!((bulk.bottom - corner).abs() < 1.0e-3, "{bulk:?}");

        sim.colliders
            .remove(stick, &mut sim.islands, &mut sim.bodies, true);
        sim.run(Vec::new(), 1.0 / 60.0);
        let bulk = sim.snapshot().unwrap().bulk(object).unwrap();
        assert_eq!(bulk.size.y, 1.0, "{bulk:?}");
        assert!(sim.scene().bulk(instance).is_none());
    }
}
