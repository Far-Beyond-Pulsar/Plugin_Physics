//! What rays, sweeps and overlaps are answered from: every collider as the
//! last run left it, in a tree of its own.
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

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use glam::{DVec3, Vec3};
use physics_api::world::{Bulk, Filter, Found, Hit, LayerMask, Placed, Ray, Shape};
use pulsar_scenedb::Entity;
use pulsar_solids::SolidSource;
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::partitioning::{Bvh, BvhNode, BvhWorkspace};
use rapier3d::parry::query::details::{NormalConstraints, ShapeCastOptions};
use rapier3d::parry::query::{DefaultQueryDispatcher, QueryDispatcher, Ray as LocalRay, RayCast};
use rapier3d::parry::shape::{
    Ball, Capsule, CompositeShape, CompositeShapeRef, Cone, Cuboid, Cylinder, Shape as RapierShape,
    TypedCompositeShape,
};
use rapier3d::prelude::{Aabb, ColliderHandle, Pose, Rotation, SharedShape, Vector};

use crate::assets::material::SurfaceType;
use crate::math::{array, simulated, vector};
use crate::sim::Sim;
use crate::sweep::Sweeps;

/// How far a collider moves before its place in the tree does, metres.
const MARGIN: f32 = 0.05;

/// One collider, as queries see it.
#[derive(Clone)]
struct Slot {
    handle: ColliderHandle,
    shape: SharedShape,
    pose: Pose,
    object: Option<Entity>,
    component: Option<Entity>,
    layers: u32,
    surface: SurfaceType,
    /// What it is a block of, when it is ground: that says what each place of
    /// it is made of.
    ground: Option<Arc<dyn SolidSource>>,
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
            object: info.map(|info| info.owner),
            component: info.map(|info| info.instance),
            layers: collider.collision_groups().memberships.bits(),
            surface: info.map_or(SurfaceType::Default, |info| info.surface),
            ground: sim.ground.source_of(collider).cloned(),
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

    /// [`Self::found`], hit at `point`, where `out` faces out of it.
    fn found_at(&self, point: DVec3, out: Vec3) -> Found {
        let mut found = self.found();
        if let Some(ground) = &self.ground {
            found.surface = surface_of(&**ground, point, out);
        }
        found
    }

    fn passes(&self, filter: &Filter) -> bool {
        self.layers & filter.layers.0 != 0
            && (filter.triggers || !self.trigger)
            && (self.dynamic || !filter.only_dynamic)
            && !self
                .object
                .is_some_and(|object| filter.ignore.contains(&object))
    }
}

/// What `ground` is made of at `point`: the default one where it does not say.
pub fn surface_of(ground: &dyn SolidSource, point: DVec3, out: Vec3) -> &'static str {
    match ground.surface_at(point, out) {
        pulsar_solids::UNNAMED => SurfaceType::Default.id(),
        surface => surface,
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
        // Moving a leaf to its best place costs a walk down the tree; when a
        // good part of them moved, one pass over all of it is cheaper.
        let many = touched.len() * 4 > self.tree.leaf_count() as usize;
        for &handle in touched {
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

    fn slot(&self, leaf: u32) -> Option<&Slot> {
        self.slots.get(leaf as usize)?.as_ref()
    }

    pub fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit> {
        let (local, direction) = line(ray)?;
        let view = View { of: self, filter };
        let (leaf, hit) =
            CompositeShapeRef(&view).cast_local_ray_and_get_normal(&local, ray.length, true)?;
        Some(ray_hit(
            self.slot(leaf)?,
            ray,
            direction,
            hit.time_of_impact,
            hit.normal,
        ))
    }

    pub fn raycast_all(&self, ray: &Ray, filter: &Filter) -> Vec<Hit> {
        let Some((local, direction)) = line(ray) else {
            return Vec::new();
        };
        let mut hits: Vec<Hit> = self
            .tree
            .leaves(|node: &BvhNode| node.aabb().intersects_local_ray(&local, ray.length))
            .filter_map(|leaf| self.slot(leaf))
            .filter(|slot| slot.passes(filter))
            .filter_map(|slot| {
                let hit = slot
                    .shape
                    .cast_ray_and_get_normal(&slot.pose, &local, ray.length, true)?;
                Some(ray_hit(
                    slot,
                    ray,
                    direction,
                    hit.time_of_impact,
                    hit.normal,
                ))
            })
            .collect();
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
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
        let pose = placed(swept)?;
        if length.is_nan() || length < 0.0 {
            return None;
        }
        let shape = shape(&swept.shape);
        let view = View { of: self, filter };
        let (leaf, hit) = CompositeShapeRef(&view).cast_shape(
            &Sweeps,
            &pose,
            vector(direction.to_array()),
            &*shape,
            ShapeCastOptions::with_max_time_of_impact(length),
        )?;
        let normal = Vec3::from_array(array(hit.normal1));
        let normal = facing(normal, hit.time_of_impact, direction);
        let point = DVec3::from_array(array(hit.witness1).map(f64::from));
        Some(Hit {
            found: self.slot(leaf)?.found_at(point, normal),
            point,
            normal,
            distance: hit.time_of_impact,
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
        let mut bottom = f32::INFINITY;
        for slot in solid() {
            around.merge(&slot.shape.compute_aabb(&first.pose.inv_mul(&slot.pose)));
            bottom = bottom.min(slot.shape.compute_aabb(&slot.pose).mins.y);
        }
        Some(Bulk {
            size: Vec3::from_array(array(around.extents())),
            bottom: f64::from(bottom),
        })
    }

    pub fn overlaps(&self, with: &Placed, filter: &Filter) -> Vec<Found> {
        let Some(pose) = placed(with) else {
            return Vec::new();
        };
        let shape = shape(&with.shape);
        let bounds = shape.compute_aabb(&pose);
        self.tree
            .leaves(|node: &BvhNode| node.aabb().intersects(&bounds))
            .filter_map(|leaf| self.slot(leaf))
            .filter(|slot| slot.passes(filter))
            .filter(|slot| {
                let between = pose.inv_mul(&slot.pose);
                DefaultQueryDispatcher
                    .intersection_test(&between, &*shape, &*slot.shape)
                    .unwrap_or(false)
            })
            .map(Slot::found)
            .collect()
    }
}

/// `ray` as the simulation's; `None` when it goes nowhere.
fn line(ray: &Ray) -> Option<(LocalRay, Vec3)> {
    let direction = ray.direction.try_normalize()?;
    let origin = simulated(ray.origin.to_array());
    (ray.length >= 0.0 && ray.origin.is_finite()).then(|| {
        (
            LocalRay::new(vector(origin), vector(direction.to_array())),
            direction,
        )
    })
}

fn placed(shape: &Placed) -> Option<Pose> {
    let rotation = shape.rotation;
    if !shape.position.is_finite() || !rotation.is_finite() {
        return None;
    }
    let [x, y, z, w] = rotation.normalize().to_array();
    Some(Pose::from_parts(
        vector(simulated(shape.position.to_array())),
        Rotation::from_xyzw(x, y, z, w),
    ))
}

fn shape(shape: &Shape) -> Box<dyn RapierShape> {
    let size = |v: f32| v.max(1.0e-4);
    match *shape {
        Shape::Sphere { radius } => Box::new(Ball::new(size(radius))),
        Shape::Box { half_extents } => {
            Box::new(Cuboid::new(vector(half_extents.to_array().map(size))))
        }
        Shape::Capsule { radius, height } => {
            Box::new(Capsule::new_y(height.max(0.0) * 0.5, size(radius)))
        }
        Shape::Cylinder { radius, height } => {
            Box::new(Cylinder::new(size(height * 0.5), size(radius)))
        }
        Shape::Cone { radius, height } => Box::new(Cone::new(size(height * 0.5), size(radius))),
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

fn ray_hit(slot: &Slot, ray: &Ray, direction: Vec3, distance: f32, normal: Vector) -> Hit {
    // From the f64 origin, so a point near it is as exact as it is.
    let point = ray.origin + direction.as_dvec3() * f64::from(distance);
    let normal = facing(Vec3::from_array(array(normal)), distance, direction);
    Hit {
        found: slot.found_at(point, normal),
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
        slot.passes(self.filter)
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
    workspace: BvhWorkspace,
}

impl Publisher {
    /// The colliders after a run that changed `touched`; `None` when it
    /// changed nothing, so the last snapshot still holds.
    pub fn publish(
        &mut self,
        sim: &Sim,
        touched: &HashSet<ColliderHandle>,
    ) -> Option<Arc<Snapshot>> {
        if touched.is_empty() {
            return None;
        }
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
        let snapshot = Arc::get_mut(&mut copy.snapshot)?;
        snapshot.update(sim, &copy.behind, &mut self.workspace);
        copy.behind.clear();
        Some(Arc::clone(&copy.snapshot))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder};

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
        let (local, _) = line(ray)?;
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
        let mut sim = Sim::with_gravity([0.0, -9.8, 0.0]);
        let mut dice = Dice(7);
        let mut fixed = Vec::new();
        let mut held = Vec::new();
        let mut hits = 0;
        for round in 0..60 {
            for _ in 0..5 {
                let at = vector(dice.point(30.0).to_array());
                let shape = ColliderBuilder::cuboid(dice.roll() + 0.1, 0.5, dice.roll() + 0.1);
                if dice.roll() < 0.5 {
                    fixed.push(sim.colliders.insert(shape.translation(at)));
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
        sim.colliders.insert(ColliderBuilder::ball(1.0));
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
