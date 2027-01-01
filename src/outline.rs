//! Colliders and joints as the editor viewport draws them: world lines for the
//! selected objects, or for every object with the project setting "Show All
//! Colliders". Rebuilt when something that is drawn changes.
//!
//! Shapes are placed as the simulation places them: by the object's own
//! `Transform` (its world pose while a physics grid is in the level), and as
//! large as it simulates them.

use std::collections::{HashMap, HashSet};
use std::f32::consts::{PI, TAU};

use engine_backend::subsystems::render::EditorLines;
use glam::{DVec3, Quat, Vec3};
use physics_api::collider::{ColliderShape as Placed, Description};
use physics_api::world::Shape;
use pulsar_scenedb::{ChangeCursor, ChangeRead, Component, ComponentChange, Entity, World};
use pulsar_world_registry::pulsar_scene_model::attachments::{enabled_components, ComponentOwner};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;
use pulsar_world_registry::pulsar_scene_model::shown::is_shown;
use pulsar_world_registry::pulsar_scene_model::{
    Name, Parent, SceneWorldExt as _, Selected, Transform, Visibility,
};
use rapier3d::parry::transformation::try_convex_hull;
use rapier3d::prelude::SharedShape;

use crate::components::collider_asset;
use crate::components::*;
use crate::debug_draw::DebugHere;
use crate::hierarchy::above;
use crate::math::{quat_from_euler_degrees, vector};

const SOLID: [f32; 4] = [0.45, 0.9, 0.45, 1.0];
const TRIGGER: [f32; 4] = [0.35, 0.75, 1.0, 1.0];
const SELECTED: [f32; 4] = [1.0, 0.72, 0.16, 1.0];
const JOINT: [f32; 4] = [0.95, 0.4, 0.95, 1.0];
const LIMIT: [f32; 4] = [1.0, 0.9, 0.3, 1.0];
/// Segments of a full circle.
const SEGMENTS: usize = 32;
/// Half the size of the cross at an anchor, in metres.
const MARK: f32 = 0.08;
/// Length of an axis arrow and radius of a limit arc, in metres.
const REACH: f32 = 0.5;
/// A mesh collider with more triangles than this is drawn as its bounds.
const MOST_TRIANGLES: usize = 20_000;

/// Where an object is, for what is drawn on it.
#[derive(Clone, Copy)]
pub(crate) struct Frame {
    pub(crate) position: DVec3,
    pub(crate) rotation: Quat,
}

impl Frame {
    pub(crate) fn of(world: &World, object: Entity) -> Option<Self> {
        let at = world_transform_of(world, object)?;
        let [x, y, z, w] = quat_from_euler_degrees(at.rotation);
        Some(Self {
            position: DVec3::from(at.position),
            rotation: Quat::from_xyzw(x, y, z, w).normalize(),
        })
    }

    pub(crate) fn point(&self, local: Vec3) -> DVec3 {
        self.position + (self.rotation * local).as_dvec3()
    }
}

#[derive(Default)]
struct Lines(
    Vec<helio::WorldVertex>,
    // The file shapes drawn.
    Vec<SharedShape>,
);

impl Lines {
    fn segment(&mut self, from: DVec3, to: DVec3, color: [f32; 4]) {
        self.0.push(helio::WorldVertex::new(from.to_array(), color));
        self.0.push(helio::WorldVertex::new(to.to_array(), color));
    }

    fn cross(&mut self, at: DVec3, color: [f32; 4]) {
        for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
            let half = axis * f64::from(MARK);
            self.segment(at - half, at + half, color);
        }
    }
}

/// The edges of `shape` around its own centre, along +Y if it runs along
/// anything.
fn edges(shape: Shape) -> Vec<[Vec3; 2]> {
    let mut edges = Vec::new();
    // An arc of the circle around `centre` in the plane of `u` and `v`.
    let mut arc = |centre: Vec3, u: Vec3, v: Vec3, radius: f32, from: f32, sweep: f32| {
        let steps = ((sweep.abs() / TAU) * SEGMENTS as f32).ceil().max(1.0) as usize;
        let point = |i: usize| {
            let angle = from + sweep * i as f32 / steps as f32;
            centre + (u * angle.cos() + v * angle.sin()) * radius
        };
        for i in 0..steps {
            edges.push([point(i), point(i + 1)]);
        }
    };
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    let sides = [x, -x, z, -z];
    match shape {
        Shape::Box { half_extents: h } => {
            let corner = |i: usize| {
                let sign = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                Vec3::new(sign(1), sign(2), sign(4)) * h
            };
            for i in 0..8 {
                for bit in [1, 2, 4] {
                    if i & bit == 0 {
                        edges.push([corner(i), corner(i | bit)]);
                    }
                }
            }
        }
        Shape::Sphere { radius } => {
            for (u, v) in [(x, y), (y, z), (z, x)] {
                arc(Vec3::ZERO, u, v, radius, 0.0, TAU);
            }
        }
        Shape::Capsule { radius, height } => {
            let top = y * (height * 0.5);
            arc(top, x, z, radius, 0.0, TAU);
            arc(-top, x, z, radius, 0.0, TAU);
            for u in [x, z] {
                arc(top, u, y, radius, 0.0, PI);
                arc(-top, u, y, radius, PI, PI);
            }
            edges.extend(sides.map(|side| [top + side * radius, -top + side * radius]));
        }
        Shape::Cylinder { radius, height } => {
            let top = y * (height * 0.5);
            arc(top, x, z, radius, 0.0, TAU);
            arc(-top, x, z, radius, 0.0, TAU);
            edges.extend(sides.map(|side| [top + side * radius, -top + side * radius]));
        }
        Shape::Cone { radius, height } => {
            let top = y * (height * 0.5);
            arc(-top, x, z, radius, 0.0, TAU);
            edges.extend(sides.map(|side| [top, -top + side * radius]));
        }
    }
    edges
}

/// Each edge of `triangles` once.
fn triangle_edges(vertices: &[Vec3], triangles: &[[u32; 3]]) -> Vec<[Vec3; 2]> {
    let mut seen = HashSet::new();
    let mut edges = Vec::new();
    for &[a, b, c] in triangles {
        for (from, to) in [(a, b), (b, c), (c, a)] {
            if seen.insert((from.min(to), from.max(to))) {
                edges.push([vertices[from as usize], vertices[to as usize]]);
            }
        }
    }
    edges
}

/// The edges of a mesh collider's `geometry`, or of its convex hull.
fn geometry_edges(geometry: &collider_geometry::Geometry, hull: bool) -> Vec<[Vec3; 2]> {
    let points: Vec<Vec3> = geometry.vertices.iter().map(|&v| v.into()).collect();
    if hull {
        let corners: Vec<_> = geometry.vertices.iter().map(|&v| vector(v)).collect();
        if let Ok((corners, triangles)) = try_convex_hull(&corners) {
            let corners: Vec<Vec3> = corners.iter().map(|c| Vec3::new(c.x, c.y, c.z)).collect();
            return triangle_edges(&corners, &triangles);
        }
        return Vec::new();
    }
    surface_edges(&points, &geometry.triangles)
}

/// The edges of `triangles`, or of the bounds of `points` when there are too
/// many to draw.
fn surface_edges(points: &[Vec3], triangles: &[[u32; 3]]) -> Vec<[Vec3; 2]> {
    if triangles.len() <= MOST_TRIANGLES {
        return triangle_edges(points, triangles);
    }
    let (low, high) = points.iter().fold(
        (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
        |(low, high), &p| (low.min(p), high.max(p)),
    );
    let middle = (low + high) * 0.5;
    let half_extents = (high - low) * 0.5;
    let mut bounds = edges(Shape::Box { half_extents });
    for edge in &mut bounds {
        *edge = edge.map(|p| p + middle);
    }
    bounds
}

/// The edges of the shape read from the file at `path`; the edges of its
/// bounds when there are too many.
fn file_edges(
    path: &str,
    hull: bool,
    scale: [f32; 3],
    held: &mut Vec<SharedShape>,
) -> Vec<[Vec3; 2]> {
    let Some(shape) = collider_asset::shape(path, hull, scale) else {
        return Vec::new();
    };
    let (vertices, triangles) = collider_asset::surface(&shape);
    held.push(shape);
    surface_edges(&vertices, &triangles)
}

/// The instances of `C` to draw: enabled, shown and, unless `all`, on a
/// selected object.
fn drawn<C: Component>(world: &World, all: bool) -> impl Iterator<Item = (Entity, &C)> {
    enabled_components::<C>(world)
        .filter(move |&(_, owner, _)| {
            (all || world.get::<Selected>(owner).is_some()) && is_shown(world, owner)
        })
        .map(|(_, owner, component)| (owner, component))
}

fn color_of(world: &World, owner: Entity, plain: [f32; 4]) -> [f32; 4] {
    if world.get::<Selected>(owner).is_some() {
        SELECTED
    } else {
        plain
    }
}

fn colliders(world: &World, all: bool, lines: &mut Lines) {
    let shown: Vec<(Entity, &ColliderComponent)> = drawn::<ColliderComponent>(world, all)
        .filter(|(_, collider)| collider.enabled)
        .collect();
    // The geometry of those made from their object's, in one pass.
    let owners: HashMap<Entity, glam::DMat4> = shown
        .iter()
        .filter(|(_, collider)| {
            matches!(
                collider.shape,
                ColliderShape::ConvexHull | ColliderShape::TriangleMesh
            ) && collider.mesh.is_empty()
        })
        .filter_map(|&(owner, _)| {
            let frame = Frame::of(world, owner)?;
            let placed =
                glam::DMat4::from_rotation_translation(frame.rotation.as_dquat(), frame.position);
            Some((owner, placed.inverse()))
        })
        .collect();
    let geometry = if owners.is_empty() {
        HashMap::new()
    } else {
        let is_owner = |object| owners.contains_key(&object);
        let gathered = collider_geometry::gather(world, &owners, is_owner);
        let gathered = gathered.into_iter();
        gathered
            .map(|(owner, shown)| (owner, shown.geometry()))
            .collect()
    };
    for (owner, collider) in shown {
        let Some(frame) = Frame::of(world, owner) else {
            continue;
        };
        let description: Description = collider.description();
        let scale = world_transform_of(world, owner).map_or([1.0; 3], |at| at.scale);
        let Some(placed) = description.placed(scale) else {
            continue;
        };
        let plain = if collider.is_trigger { TRIGGER } else { SOLID };
        let color = color_of(world, owner, plain);
        let shape: Vec<[Vec3; 2]> = match placed.shape {
            Placed::Is(shape) => edges(shape)
                .into_iter()
                .map(|edge| edge.map(|p| placed.position + placed.rotation * p))
                .collect(),
            // Gathered in the object's frame already.
            Placed::Shown { hull } => geometry
                .get(&owner)
                .map_or_else(Vec::new, |geometry| geometry_edges(geometry, hull)),
            Placed::File { hull } => file_edges(&description.mesh, hull, scale, &mut lines.1)
                .into_iter()
                .map(|edge| edge.map(|p| placed.position + placed.rotation * p))
                .collect(),
        };
        for [from, to] in shape {
            lines.segment(frame.point(from), frame.point(to), color);
        }
    }
}

fn characters(world: &World, all: bool, lines: &mut Lines) {
    for (owner, walker) in drawn::<CharacterControllerComponent>(world, all) {
        let Some(frame) = Frame::of(world, owner) else {
            continue;
        };
        let radius = walker.radius.max(0.0);
        let height = (walker.height - 2.0 * radius).max(0.0);
        let color = color_of(world, owner, SOLID);
        // It stands on the level whatever way its object faces.
        let up = if walker.feet_at_origin {
            Vec3::Y * (height * 0.5 + radius)
        } else {
            Vec3::ZERO
        };
        for [from, to] in edges(Shape::Capsule { radius, height }) {
            let at = |p: Vec3| frame.position + (p + up).as_dvec3();
            lines.segment(at(from), at(to), color);
        }
    }
}

/// A joint's anchors, its axis and the travel its limits leave this object.
fn joint(own: Frame, other: Option<Frame>, joint: &JointComponent, lines: &mut Lines) {
    let anchor = own.point(Vec3::from_array(joint.anchor));
    lines.cross(anchor, JOINT);
    // With no object named, the other anchor is a place in the world.
    let connected = if joint.connected_object.is_empty() {
        Some(DVec3::from(joint.connected_anchor.map(f64::from)))
    } else {
        other.map(|other| other.point(Vec3::from_array(joint.connected_anchor)))
    };
    if let Some(connected) = connected {
        lines.cross(connected, JOINT);
        lines.segment(anchor, connected, JOINT);
    }
    let middle = connected.unwrap_or(anchor);
    if !matches!(joint.kind, JointKind::Hinge | JointKind::Slider) {
        return;
    }
    let axis = own.rotation * Vec3::from_array(joint.unit_axis());
    let tip = anchor + (axis * REACH).as_dvec3();
    lines.segment(anchor, tip, JOINT);
    let side = axis.any_orthonormal_vector();
    for barb in [side, -side] {
        let back = (barb * 0.3 - axis) * (REACH * 0.2);
        lines.segment(tip, tip + back.as_dvec3(), JOINT);
    }
    let Some((low, high)) = joint.limits() else {
        return;
    };
    // The limits are of the connected end against this one, so this object
    // travels the other way.
    if joint.kind == JointKind::Slider {
        let end = |travel: f32| middle - (axis * travel).as_dvec3();
        lines.segment(end(low), end(high), LIMIT);
        lines.cross(end(low), LIMIT);
        lines.cross(end(high), LIMIT);
        return;
    }
    // The arc starts where the object is from its hinge.
    let toward = (own.position - anchor).as_vec3();
    let zero = (toward - axis * toward.dot(axis))
        .try_normalize()
        .unwrap_or(side);
    let (from, sweep) = (-high.to_radians(), (high - low).to_radians().min(TAU));
    let steps = ((sweep / TAU) * SEGMENTS as f32).ceil().max(1.0) as usize;
    let point = |i: usize| {
        let angle = from + sweep * i as f32 / steps as f32;
        middle + (Quat::from_axis_angle(axis, angle) * zero * REACH).as_dvec3()
    };
    for i in 0..steps {
        lines.segment(point(i), point(i + 1), LIMIT);
    }
    lines.segment(middle, point(0), LIMIT);
    lines.segment(middle, point(steps), LIMIT);
}

fn joints(world: &World, all: bool, lines: &mut Lines) -> HashSet<Entity> {
    let shown: Vec<(Entity, &JointComponent)> = drawn(world, all).collect();
    // The objects they name.
    let names: HashMap<&str, Entity> = if shown.iter().any(|(_, j)| !j.connected_object.is_empty())
    {
        world
            .query::<&Name>()
            .map(|(entity, name)| (name.0.as_str(), entity))
            .collect()
    } else {
        HashMap::new()
    };
    let mut connected = HashSet::new();
    for (owner, component) in shown {
        let Some(own) = Frame::of(world, owner) else {
            continue;
        };
        let to = component.connected_object.as_str();
        let other = world.entity_for(to).or_else(|| names.get(to).copied());
        connected.extend(other);
        let other = other.and_then(|other| Frame::of(world, other));
        joint(own, other, component, lines);
    }
    connected
}

/// The line segments to draw (two vertices each), the objects whose moving
/// changes them and the file shapes drawn.
fn outlines(
    world: &World,
    all: bool,
) -> (Vec<helio::WorldVertex>, HashSet<Entity>, Vec<SharedShape>) {
    let mut lines = Lines::default();
    colliders(world, all, &mut lines);
    characters(world, all, &mut lines);
    let mut watched = joints(world, all, &mut lines);
    watched.extend(drawn::<ColliderComponent>(world, all).map(|(owner, _)| owner));
    watched.extend(drawn::<CharacterControllerComponent>(world, all).map(|(owner, _)| owner));
    watched.extend(drawn::<JointComponent>(world, all).map(|(owner, _)| owner));
    // What they are under takes them along.
    let above: Vec<Entity> = (watched.iter())
        .flat_map(|&object| above(world, object))
        .collect();
    watched.extend(above);
    (lines.0, watched, lines.1)
}

/// The editor line set.
struct PhysicsLines {
    /// Components, then flags and names, then what moves.
    cursors: Vec<ChangeCursor>,
    scratch: Vec<ComponentChange>,
    /// The world revision at the last poll; a smaller one means the world was
    /// replaced, and the cursors with it.
    revision: u64,
    watched: HashSet<Entity>,
    all: bool,
    drawn: Option<Vec<helio::WorldVertex>>,
    /// Kept so that the shape cache does not drop what is drawn: with more
    /// files than it keeps unused, each rebuild would read them all again.
    held: Vec<SharedShape>,
}

impl PhysicsLines {
    fn new(world: &World) -> Self {
        Self {
            cursors: vec![
                world.open_change_cursor::<ColliderComponent>(),
                world.open_change_cursor::<JointComponent>(),
                world.open_change_cursor::<CharacterControllerComponent>(),
                world.open_change_cursor::<ComponentOwner>(),
                world.open_change_cursor::<Selected>(),
                world.open_change_cursor::<Visibility>(),
                world.open_change_cursor::<Parent>(),
                world.open_change_cursor::<Name>(),
                world.open_change_cursor_coalesced::<Transform>(),
            ],
            scratch: Vec::new(),
            revision: world.revision(),
            watched: HashSet::new(),
            all: false,
            drawn: None,
            held: Vec::new(),
        }
    }

    fn update(&mut self, world: &World, all: bool) -> Option<Vec<helio::WorldVertex>> {
        if world.revision() < self.revision {
            *self = Self::new(world);
        }
        self.revision = world.revision();
        let mut changed = self.drawn.is_none() || self.all != all;
        self.all = all;
        let moves = self.cursors.len() - 1;
        for (index, cursor) in self.cursors.iter_mut().enumerate() {
            self.scratch.clear();
            changed |= world.read_changes(cursor, &mut self.scratch) == ChangeRead::Overflowed;
            changed |= if index == moves {
                // A game moves thousands of objects a frame.
                self.scratch
                    .iter()
                    .any(|change| self.watched.contains(&change.entity))
            } else {
                !self.scratch.is_empty()
            };
        }
        if !changed {
            return None;
        }
        // The old shapes are let go only after the new ones are taken.
        let (lines, watched, held) = outlines(world, all);
        self.watched = watched;
        self.held = held;
        if self.drawn.as_ref() == Some(&lines) {
            return None;
        }
        self.drawn = Some(lines.clone());
        Some(lines)
    }
}

impl EditorLines for PhysicsLines {
    fn poll(&mut self, world: &World) -> Option<Vec<helio::WorldVertex>> {
        let config = engine_state::settings::global_config();
        self.update(world, crate::settings::show_all_colliders(config))
    }
}

/// The running simulation's lines ("Show Physics Debug"), drawn over a game.
struct DebugLineSet {
    drawn: u64,
}

impl EditorLines for DebugLineSet {
    fn poll(&mut self, world: &World) -> Option<Vec<helio::WorldVertex>> {
        let (revision, segments) = world
            .query::<&DebugHere>()
            .next()
            .map_or_else(Default::default, |(_, here)| here.0.get());
        if revision == self.drawn {
            return None;
        }
        self.drawn = revision;
        Some(
            segments
                .iter()
                .flat_map(|s| {
                    [
                        helio::WorldVertex::new(s.from.to_array(), s.color),
                        helio::WorldVertex::new(s.to.to_array(), s.color),
                    ]
                })
                .collect(),
        )
    }

    fn in_game(&self) -> bool {
        true
    }
}

pub(crate) fn new_debug_lines(_world: &World) -> Box<dyn EditorLines> {
    Box::new(DebugLineSet { drawn: 0 })
}

/// The plugin's editor line set over `world`.
pub(crate) fn new_lines(world: &World) -> Box<dyn EditorLines> {
    Box::new(PhysicsLines::new(world))
}

#[cfg(test)]
mod tests {
    use super::*;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
    use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, TransformValue};

    fn object(world: &mut World, position: [f64; 3], selected: bool) -> Entity {
        let object = world.spawn();
        world.insert(
            object,
            Transform::new(TransformValue {
                position,
                ..TransformValue::default()
            }),
        );
        if selected {
            world.insert(object, Selected::default());
        }
        object
    }

    fn attach<T: Component>(world: &mut World, object: Entity, value: T) {
        let instance =
            attachments::spawn_instance(world, object, NewInstance::new("test")).unwrap();
        world.insert(instance, value);
    }

    /// The lowest and highest corner of the vertices of one colour.
    fn bounds(lines: &[helio::WorldVertex], color: [f32; 4]) -> (Vec3, Vec3) {
        lines
            .iter()
            .filter(|v| v.color == color)
            .map(|v| {
                Vec3::new(
                    v.position.x as f32,
                    v.position.y as f32,
                    v.position.z as f32,
                )
            })
            .fold(
                (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)),
                |(low, high), p| (low.min(p), high.max(p)),
            )
    }

    #[test]
    fn every_shape_fills_its_size() {
        let extent = |shape| {
            edges(shape)
                .into_iter()
                .flatten()
                .fold(Vec3::ZERO, |most: Vec3, p| most.max(p.abs()))
        };
        let radius = 0.5;
        let height = 2.0;
        let h = Vec3::new(1.0, 2.0, 3.0);
        for (shape, most) in [
            (Shape::Box { half_extents: h }, h),
            (Shape::Sphere { radius }, Vec3::splat(0.5)),
            (Shape::Capsule { radius, height }, Vec3::new(0.5, 1.5, 0.5)),
            (Shape::Cylinder { radius, height }, Vec3::new(0.5, 1.0, 0.5)),
            (Shape::Cone { radius, height }, Vec3::new(0.5, 1.0, 0.5)),
        ] {
            assert!((extent(shape) - most).length() < 1e-4, "{shape:?}");
        }
    }

    #[test]
    fn the_selection_is_drawn_and_everything_on_request() {
        let mut world = World::new();
        let chosen = object(&mut world, [10.0, 0.0, 0.0], true);
        attach(&mut world, chosen, ColliderComponent::default());
        let other = object(&mut world, [20.0, 0.0, 0.0], false);
        attach(&mut world, other, ColliderComponent::default());
        let mut lines = PhysicsLines::new(&world);
        let drawn = lines.update(&world, false).expect("first poll draws");
        assert_eq!(drawn.len(), 24, "one box");
        assert!(drawn.iter().all(|v| v.color == SELECTED));
        assert!(lines.update(&world, false).is_none(), "nothing changed");
        world
            .get_mut::<Transform>(other)
            .unwrap()
            .get_mut()
            .position[0] = 30.0;
        assert!(lines.update(&world, false).is_none(), "not drawn");
        let drawn = lines.update(&world, true).expect("the setting changed");
        assert_eq!(drawn.len(), 48);
        let (low, high) = bounds(&drawn, SOLID);
        assert!((low.x - 29.5).abs() < 1e-4 && (high.x - 30.5).abs() < 1e-4);
        world.remove::<Selected>(chosen);
        let drawn = lines.update(&world, false).expect("deselected");
        assert!(drawn.is_empty());
    }

    /// A collider is drawn as large as it is simulated, and again when its
    /// object is scaled.
    #[test]
    fn what_is_under_an_object_is_drawn_where_that_takes_it() {
        let mut world = World::new();
        let folder = object(&mut world, [10.0, 0.0, 0.0], false);
        let hero = object(&mut world, [0.0, 0.0, 5.0], true);
        world.reparent(hero, Some(folder)).unwrap();
        attach(&mut world, hero, CharacterControllerComponent::default());
        let mut lines = PhysicsLines::new(&world);
        let (low, high) = bounds(&lines.update(&world, false).unwrap(), SELECTED);
        let middle = (low + high) * 0.5;
        assert!(
            middle.distance(Vec3::new(10.0, 0.0, 5.0)) < 0.01,
            "{middle}"
        );
        assert!(lines.update(&world, false).is_none());
        let mut transform = world.get_mut::<Transform>(folder).unwrap();
        transform.get_mut().position[0] = 20.0;
        drop(transform);
        let (low, high) = bounds(&lines.update(&world, false).unwrap(), SELECTED);
        assert!(((low + high) * 0.5).x > 19.9);
    }

    #[test]
    fn a_collider_that_scales_with_its_object_is_drawn_so() {
        let mut world = World::new();
        let chosen = object(&mut world, [0.0; 3], true);
        let mut collider = ColliderComponent::default();
        collider.scale_with_object = true;
        attach(&mut world, chosen, collider);
        let mut lines = PhysicsLines::new(&world);
        let drawn = lines.update(&world, false).expect("first poll draws");
        assert!((bounds(&drawn, SELECTED).1 - Vec3::splat(0.5)).length() < 1e-4);
        world.get_mut::<Transform>(chosen).unwrap().get_mut().scale = [2.0, 4.0, 6.0];
        let drawn = lines.update(&world, false).expect("its object was scaled");
        let high = bounds(&drawn, SELECTED).1;
        assert!((high - Vec3::new(1.0, 2.0, 3.0)).length() < 1e-4, "{high}");
    }

    #[test]
    fn a_sliders_travel_is_on_the_side_its_object_can_go() {
        let mut world = World::new();
        let owner = object(&mut world, [0.0, 5.0, 0.0], true);
        attach(
            &mut world,
            owner,
            JointComponent {
                kind: JointKind::Slider,
                connected_anchor: [0.0, 5.0, 0.0],
                axis: [0.0, 1.0, 0.0],
                limits_enabled: true,
                limit_min: 0.0,
                limit_max: 2.0,
                ..Default::default()
            },
        );
        let (lines, ..) = outlines(&world, false);
        let (low, high) = bounds(&lines, LIMIT);
        // The crosses at its ends reach past them.
        assert!((low.y - (3.0 - MARK)).abs() < 1e-4, "{low}");
        assert!((high.y - (5.0 + MARK)).abs() < 1e-4, "{high}");
    }
}
