//! What blocks movement, for plugins that simulate on solid ground or need to
//! know what is in between ([`pulsar_solids`]): the fixed colliders, and apart
//! from them the ones that move, each made of what its material names.
//! Triggers are left out.
//!
//! The simulation's thread notes what changed after a run that was told of a
//! change or took in a collider made beside it ([`ColliderSolids::note`]), and
//! any thread reads it. Shapes are shared with the simulation, not copied. What
//! moves it notes after a run that somebody asked for it before
//! ([`ColliderSolids::note_movers`]), so nobody pays for it otherwise.

use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use glam::{DVec3, Vec3};
use pulsar_scenedb::World;
use pulsar_solids::round::{OnFace, RoundArea, FACES};
use pulsar_solids::{
    ChangeLog, ColumnArea, Mover, Panel, PlacedSource, Placement, Region, SolidColumns, SolidSource,
};
use rapier3d::parry::bounding_volume::{Aabb, BoundingVolume};
use rapier3d::parry::query::Ray;
use rapier3d::parry::shape::TriMesh;
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::math::{single, StableMap};
use crate::sim::Sim;
use crate::space::Group;

/// Metres between two faces of a mesh under which it is a sheet with two
/// sides, not a solid.
const THIN: f64 = 1.0e-3;

/// Metres of the thickest thing that is a panel to anybody.
const WIDEST: f32 = 0.5;

/// Metres of the thinnest: a wall modelled as a plane is a pane.
const PANE: f32 = 0.003;

/// Metres that something has to be across to be a panel and not a pole.
const POLE: f32 = 0.25;

#[derive(Clone)]
struct Solid {
    shape: SharedShape,
    pose: Pose,
    bounds: Aabb,
    /// From the simulation, which the two above are in, to the world.
    shift: DVec3,
    surface: &'static str,
    /// What of it is thin and upright, found when somebody first asks.
    panels: Arc<OnceLock<Vec<Panel>>>,
}

impl Solid {
    fn region(&self) -> Region {
        let corner = |v: Vector| DVec3::new(f64::from(v.x), f64::from(v.y), f64::from(v.z));
        Region {
            min: corner(self.bounds.mins),
            max: corner(self.bounds.maxs),
        }
    }
}

#[derive(Default)]
struct State {
    /// The simulation has taken in the level's colliders.
    known: bool,
    solids: StableMap<ColliderHandle, Solid>,
    changes: ChangeLog,
}

/// A session's solid colliders.
#[derive(Default)]
pub struct ColliderSolids {
    fixed: Mutex<State>,
    /// What moves, as of the last run after someone asked.
    movers: Mutex<Vec<Mover>>,
    asked: AtomicBool,
}

impl ColliderSolids {
    fn state(&self) -> MutexGuard<'_, State> {
        self.fixed
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn movers(&self) -> MutexGuard<'_, Vec<Mover>> {
        self.movers
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// Takes over what moves in `sim`, or has a body that may, if anybody
    /// asked for it since the last time.
    pub fn note_movers(&self, sim: &Sim) {
        if !self.asked.swap(false, Ordering::Relaxed) {
            return;
        }
        profiling::profile_scope!("Physics::Movers");
        let mut movers = self.movers();
        movers.clear();
        let moving = |(_, collider): &(ColliderHandle, &Collider)| {
            is_solid(collider) && body_of(sim, collider).is_some_and(|body| !body.is_fixed())
        };
        movers.extend(
            sim.colliders
                .iter()
                .filter(moving)
                .map(|(handle, collider)| {
                    let bounds = collider.shape().compute_local_aabb();
                    let (half, pose) = (bounds.half_extents(), collider.position());
                    let centre = pose * bounds.center();
                    let local_axis = |v: Vector| {
                        let v = pose.rotation * v;
                        Vec3::new(v.x, v.y, v.z)
                    };
                    let group = Group::of(collider.user_data);
                    let axis = |v: Vec3| {
                        let v = sim.space.out_axes(group, Vector::new(v.x, v.y, v.z));
                        Vec3::new(v.x, v.y, v.z)
                    };
                    let half = [
                        axis(local_axis(Vector::new(half.x, 0.0, 0.0))),
                        axis(local_axis(Vector::new(0.0, half.y, 0.0))),
                        axis(local_axis(Vector::new(0.0, 0.0, half.z))),
                    ];
                    Mover {
                        centre: sim.space.world(group, centre),
                        half,
                        surface: surface_of(sim, handle),
                    }
                }),
        );
    }

    /// Takes over what is fixed in `sim` now.
    pub fn note(&self, sim: &Sim) {
        let fixed = |collider: &Collider| {
            is_solid(collider)
                && body_of(sim, collider).is_none_or(RigidBody::is_fixed)
                // What stands in a physics grid turns with it, which others
                // are not told: they do not see it.
                && !Group::of(collider.user_data).is_grid()
        };
        let state = &mut *self.state();
        let State {
            known,
            solids,
            changes,
        } = state;
        *known = true;
        solids.retain(|handle, solid| {
            let stays = sim.colliders.get(*handle).is_some_and(fixed);
            if !stays {
                changes.push(solid.region());
            }
            stays
        });
        for (handle, collider) in sim.colliders.iter().filter(|(_, collider)| fixed(collider)) {
            let (shape, pose) = (collider.shared_shape(), collider.position());
            let shift = sim.space.shift(Group::of(collider.user_data));
            let surface = surface_of(sim, handle);
            let stays = |old: &Solid| {
                let at = pose.translation + single(shift - old.shift);
                // Another shift rounds it elsewhere, which is no move.
                let near = if shift == old.shift { 0.0 } else { 1.0e-2 };
                old.surface == surface
                    && Arc::ptr_eq(&old.shape.0, &shape.0)
                    && old.pose.rotation == pose.rotation
                    && old.pose.translation.distance(at) <= near
            };
            if solids.get(&handle).is_some_and(stays) {
                continue;
            }
            let solid = Solid {
                shape: shape.clone(),
                pose: *pose,
                bounds: collider.compute_aabb(),
                shift,
                surface,
                panels: Arc::default(),
            };
            changes.push(solid.region());
            if let Some(old) = solids.insert(handle, solid) {
                changes.push(old.region());
            }
        }
    }
}

/// Whether it is in anything's way, and this plugin's to tell of: the ground
/// of others (`crate::ground`) is theirs.
fn is_solid(collider: &Collider) -> bool {
    !crate::ground::is_ground(collider.user_data) && collider.is_enabled() && !collider.is_sensor()
}

/// The surface type a collider's material names. The default one says
/// nothing.
fn surface_of(sim: &Sim, handle: ColliderHandle) -> &'static str {
    let info = sim.collider_info.get(&handle);
    let named = info.filter(|info| info.surface != SurfaceType::Default);
    named.map_or(pulsar_solids::UNNAMED, |info| info.surface.id())
}

fn body_of<'a>(sim: &'a Sim, collider: &Collider) -> Option<&'a RigidBody> {
    collider.parent().and_then(|body| sim.bodies.get(body))
}

impl ColliderSolids {
    /// The fixed colliders whose boxes pass, if they are known yet.
    fn near(&self, passes: impl Fn(&Solid) -> bool) -> Option<Vec<Solid>> {
        let state = self.state();
        let solids = state.solids.values().filter(|solid| passes(solid));
        state.known.then(|| solids.cloned().collect())
    }
}

impl SolidSource for ColliderSolids {
    fn columns(&self, area: &ColumnArea, out: &mut SolidColumns) -> bool {
        let far = [0, 1].map(|axis| area.min[axis] + f64::from(area.size[axis]) * area.cell);
        let over = Region {
            min: DVec3::new(area.min[0], f64::NEG_INFINITY, area.min[1]),
            max: DVec3::new(far[0], f64::INFINITY, far[1]),
        };
        let Some(near) = self.near(|solid| over.meets(&solid.region())) else {
            return false;
        };
        for solid in near {
            let area = &ColumnArea {
                min: [area.min[0] - solid.shift.x, area.min[1] - solid.shift.z],
                ..*area
            };
            match solid.shape.as_trimesh() {
                Some(mesh) => mesh_columns(mesh, &solid, area, out),
                None => convex_columns(&solid, area, out),
            }
        }
        true
    }

    fn columns_around(&self, ball: &Placement, area: &RoundArea, out: &mut SolidColumns) -> bool {
        let cone = Cone::of(area);
        let Some(near) = self.near(|solid| cone.may_meet(&ball.around(&solid.region()))) else {
            return false;
        };
        for solid in near {
            match solid.shape.as_trimesh() {
                Some(mesh) => mesh_columns_around(mesh, &solid, ball, area, &cone, out),
                None => convex_columns_around(&solid, ball, area, out),
            }
        }
        true
    }

    fn changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
        self.state().changes.since(cursor, out)
    }

    fn movers(&self, region: &Region, out: &mut Vec<Mover>) {
        self.asked.store(true, Ordering::Relaxed);
        let movers = self.movers();
        out.extend(movers.iter().filter(|m| m.bounds().meets(region)));
    }

    fn panels(&self, region: &Region, width: f32, out: &mut Vec<Panel>) {
        let near = self.near(|solid| solid.region().meets(region));
        for solid in near.into_iter().flatten() {
            let panels = solid.panels.get_or_init(|| match solid.shape.as_trimesh() {
                Some(mesh) => mesh_panels(mesh, &solid),
                None => convex_panel(&solid).into_iter().collect(),
            });
            let is_asked = |panel: &&Panel| panel.thick < width && panel.bounds().meets(region);
            out.extend(panels.iter().filter(is_asked));
        }
    }
}

/// Both take the area as the simulation has it. A convex shape is one
/// interval of a column: where a ray from above and one
/// from below meet it.
fn convex_columns(solid: &Solid, area: &ColumnArea, out: &mut SolidColumns) {
    let (low, high) = (solid.bounds.mins.y - 1.0, solid.bounds.maxs.y + 1.0);
    let bounds = &solid.bounds;
    for (column, [x, z]) in area.centres() {
        let (x, z) = (x as f32, z as f32);
        if !(bounds.mins.x..=bounds.maxs.x).contains(&x)
            || !(bounds.mins.z..=bounds.maxs.z).contains(&z)
        {
            continue;
        }
        let cast = |from: f32, down: f32| {
            let ray = Ray::new(Vector::new(x, from, z), Vector::new(0.0, down, 0.0));
            solid.shape.cast_ray(&solid.pose, &ray, high - low, true)
        };
        if let (Some(above), Some(below)) = (cast(high, -1.0), cast(low, 1.0)) {
            let world = |height: f32| f64::from(height) + solid.shift.y;
            out.add_of(
                column,
                world(low + below),
                world(high - above),
                solid.surface,
            );
        }
    }
}

/// The three sizes of a box, the least first, and the direction of each.
fn sizes(bounds: &Aabb) -> [(f32, Vector); 3] {
    let half = bounds.half_extents();
    let mut sizes = [
        (2.0 * half.x, Vector::new(half.x, 0.0, 0.0)),
        (2.0 * half.y, Vector::new(0.0, half.y, 0.0)),
        (2.0 * half.z, Vector::new(0.0, 0.0, half.z)),
    ];
    sizes.sort_by(|a, b| a.0.total_cmp(&b.0));
    sizes
}

/// The panel with `corners` in the shape's own space, if it stands upright.
fn panel(solid: &Solid, corners: [Vector; 4], thick: f32) -> Option<Panel> {
    let corners = corners.map(|corner| {
        let corner = solid.pose * corner;
        DVec3::new(corner.x.into(), corner.y.into(), corner.z.into()) + solid.shift
    });
    let [a, b, c, d] = corners;
    let normal = (c - a).cross(d - b);
    let is_upright = normal.y.abs() <= normal.length() * f64::from(Panel::LEAN);
    (is_upright && normal != DVec3::ZERO).then_some(Panel {
        corners,
        thick: thick.max(PANE),
        surface: solid.surface,
    })
}

/// A convex shape is a panel when the box around it is thin.
fn convex_panel(solid: &Solid) -> Option<Panel> {
    let bounds = solid.shape.compute_local_aabb();
    let [(thick, _), (across, u), (_, v)] = sizes(&bounds);
    if thick > WIDEST || across < POLE {
        return None;
    }
    let middle = bounds.center();
    panel(
        solid,
        [
            middle - u - v,
            middle + u - v,
            middle + u + v,
            middle - u + v,
        ],
        thick,
    )
}

/// The triangles of a mesh that have another side close behind them: a wall,
/// with its doorways and windows left open. A mesh that is a flat thing with
/// no other side is one as well.
fn mesh_panels(mesh: &TriMesh, solid: &Solid) -> Vec<Panel> {
    /// Metres behind a triangle where the other side is looked for.
    const BEHIND: f32 = 1.0e-4;
    profiling::profile_scope!("Physics::Panels");
    let [(flat, _), (across, _), _] = sizes(&mesh.local_aabb());
    let is_flat = flat <= WIDEST && across >= POLE;
    let mut panels = Vec::new();
    let mut known = HashSet::new();
    for triangle in mesh.triangles() {
        let (a, b, c) = (triangle.a, triangle.b, triangle.c);
        let Some(normal) = triangle.normal() else {
            continue;
        };
        if (solid.pose.rotation * normal).y.abs() > Panel::LEAN {
            continue;
        }
        let middle = (a + b + c) / 3.0;
        let ray = Ray::new(middle - normal * BEHIND, -normal);
        let other = mesh.cast_local_ray(&ray, WIDEST, false);
        // One of the two sides tells of both.
        let is_first = normal.x > 1e-3
            || (normal.x.abs() <= 1e-3 && normal.z > 0.0)
            || (normal.x.abs() <= 1e-3 && normal.z.abs() <= 1e-3 && normal.y > 0.0);
        let (thick, shift) = match other {
            Some(_) if !is_first => continue,
            Some(behind) => (behind + BEHIND, normal * (behind + BEHIND) * 0.5),
            None if is_flat => {
                // A plane with two sides is one.
                let mut corners = [a, b, c].map(|v| [v.x, v.y, v.z].map(f32::to_bits));
                corners.sort_unstable();
                if !known.insert(corners) {
                    continue;
                }
                (flat, Vector::ZERO)
            }
            None => continue,
        };
        let corners = [a - shift, b - shift, c - shift, c - shift];
        panels.extend(panel(solid, corners, thick));
    }
    panels
}

/// Which side of the line from `a` to `b` a point is on, never neither, and
/// the opposite for the line from `b` to `a`: a column on the edge of two
/// triangles meets exactly one of them.
fn side(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> bool {
    let (from, to, turned) = if a <= b { (a, b, false) } else { (b, a, true) };
    let cross = (to[0] - from[0]) * (p[1] - from[1]) - (to[1] - from[1]) * (p[0] - from[0]);
    (cross >= 0.0) != turned
}

/// A mesh is solid under a face that looks up, down to the face that looks
/// down below it.
fn mesh_columns(mesh: &TriMesh, solid: &Solid, area: &ColumnArea, out: &mut SolidColumns) {
    let far = [0, 1].map(|axis| area.min[axis] + f64::from(area.size[axis]) * area.cell);
    let within = Aabb::new(
        Vector::new(area.min[0] as f32, solid.bounds.mins.y, area.min[1] as f32),
        Vector::new(far[0] as f32, solid.bounds.maxs.y, far[1] as f32),
    )
    .loosened(0.01)
    .transform_by(&solid.pose.inverse());
    // Column, height, whether the face looks up.
    let mut faces: Vec<(usize, f64, bool)> = Vec::new();
    for index in mesh.bvh().intersect_aabb(&within) {
        let triangle = mesh.triangle(index);
        let [a, b, c] = [triangle.a, triangle.b, triangle.c].map(|corner| {
            let corner = solid.pose * corner;
            DVec3::new(
                f64::from(corner.x),
                f64::from(corner.y),
                f64::from(corner.z),
            )
        });
        let normal = (b - a).cross(c - a);
        if normal.y == 0.0 {
            continue;
        }
        let flat = [a, b, c].map(|v| [v.x, v.z]);
        let cells = [0, 1].map(|axis| {
            let index = |metres: f64| (metres - area.min[axis]) / area.cell - 0.5;
            let [low, high] = [f64::min, f64::max]
                .map(|pick| pick(pick(flat[0][axis], flat[1][axis]), flat[2][axis]));
            let last = f64::from(area.size[axis]);
            index(low).ceil().clamp(0.0, last) as u32
                ..(index(high).floor() + 1.0).clamp(0.0, last) as u32
        });
        for j in cells[1].clone() {
            for i in cells[0].clone() {
                let p = [
                    area.min[0] + (f64::from(i) + 0.5) * area.cell,
                    area.min[1] + (f64::from(j) + 0.5) * area.cell,
                ];
                let first = side(flat[0], flat[1], p);
                if side(flat[1], flat[2], p) != first || side(flat[2], flat[0], p) != first {
                    continue;
                }
                let height = a.y - (normal.x * (p[0] - a.x) + normal.z * (p[1] - a.z)) / normal.y;
                let column = j as usize * area.size[0] as usize + i as usize;
                faces.push((column, height + solid.shift.y, normal.y > 0.0));
            }
        }
    }
    between(faces, solid, out);
}

/// Adds what lies between the faces of a mesh: `faces` are the column, the
/// height, and whether the face looks up.
fn between(mut faces: Vec<(usize, f64, bool)>, solid: &Solid, out: &mut SolidColumns) {
    // Down each column; at one height the face that looks up comes first.
    faces.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(b.1.total_cmp(&a.1)).then(b.2.cmp(&a.2)));
    for column in faces.chunk_by(|a, b| a.0 == b.0) {
        let mut tops = Vec::new();
        for &(column, height, up) in column {
            match (up, tops.pop()) {
                (true, top) => {
                    tops.extend(top);
                    tops.push(height);
                }
                (false, Some(top)) if top - height > THIN => {
                    out.add_of(column, height, top, solid.surface);
                }
                // A sheet with two sides, and a ceiling with one.
                (false, top) => {
                    out.add_sheet_of(column, top.unwrap_or(height), solid.surface);
                }
            }
        }
        for top in tops {
            out.add_sheet_of(column[0].0, top, solid.surface);
        }
    }
}

/// The columns of a [`RoundArea`]: around the one in its middle.
struct Cone {
    middle: DVec3,
    /// The most any of them leans from it, in radians.
    lean: f64,
}

/// A region in a ball's frame: how far its middle is out and how far it goes
/// around that. None for one without an end.
fn sphere(region: &Region) -> Option<(DVec3, f64)> {
    let half = (region.max - region.min) * 0.5;
    half.is_finite().then(|| (region.min + half, half.length()))
}

impl Cone {
    fn of(area: &RoundArea) -> Self {
        let far = [0, 1].map(|axis| area.min[axis] + f64::from(area.size[axis]) * area.cell);
        let up = |angles| {
            let face = area.face;
            OnFace { face, angles }.up()
        };
        let middle = up([0, 1].map(|axis| (area.min[axis] + far[axis]) * 0.5));
        let corners = [area.min, [far[0], area.min[1]], [area.min[0], far[1]], far];
        let lean = corners.map(|corner| up(corner).angle_between(middle));
        Self {
            middle,
            lean: lean.into_iter().fold(0.0, f64::max),
        }
    }

    fn may_meet(&self, region: &Region) -> bool {
        sphere(region).is_none_or(|(centre, reach)| {
            let far = centre.length();
            far <= reach || self.middle.angle_between(centre) <= self.lean + (reach / far).asin()
        })
    }
}

/// [`convex_columns`] out of a ball's middle.
fn convex_columns_around(
    solid: &Solid,
    ball: &Placement,
    area: &RoundArea,
    out: &mut SolidColumns,
) {
    let Some((centre, reach)) = sphere(&ball.around(&solid.region())) else {
        return;
    };
    for (column, there) in area.centres() {
        let up = there.up();
        let along = centre.dot(up);
        if along + reach <= 0.0 || (centre - up * along).length() > reach {
            continue;
        }
        let (low, high) = (along - reach - 1.0, along + reach + 1.0);
        let cast = |from: f64, way: DVec3| {
            let start = ball.to_world(up * from) - solid.shift;
            let ray = Ray::new(single(start), single(ball.rotation * way));
            solid
                .shape
                .cast_ray(&solid.pose, &ray, (high - low) as f32, true)
        };
        if let (Some(above), Some(below)) = (cast(high, -up), cast(low, up)) {
            let (bottom, top) = (low + f64::from(below), high - f64::from(above));
            out.add_of(column, bottom, top, solid.surface);
        }
    }
}

/// Which side of the plane through the ball's middle and the line from `a` to
/// `b` a way out is on: [`side`] for columns that are not parallel.
fn side_around(a: DVec3, b: DVec3, way: DVec3) -> bool {
    let turned = a.to_array() > b.to_array();
    let (from, to) = if turned { (b, a) } else { (a, b) };
    (way.dot(from.cross(to)) >= 0.0) != turned
}

/// [`mesh_columns`] out of a ball's middle.
fn mesh_columns_around(
    mesh: &TriMesh,
    solid: &Solid,
    ball: &Placement,
    area: &RoundArea,
    cone: &Cone,
    out: &mut SolidColumns,
) {
    let Some((centre, reach)) = sphere(&ball.around(&solid.region())) else {
        return;
    };
    // The part of the cone the mesh reaches: around the line in its middle.
    let (low, high) = ((centre.length() - reach).max(0.0), centre.length() + reach);
    let mut within = Aabb::new_invalid();
    for height in [low, high] {
        let wide = Vector::splat((height * cone.lean.sin()) as f32 + 0.01);
        let point = single(ball.to_world(cone.middle * height) - solid.shift);
        within.merge(&Aabb::new(point - wide, point + wide));
        let point = single(ball.to_world(cone.middle * height * cone.lean.cos()) - solid.shift);
        within.merge(&Aabb::new(point - wide, point + wide));
    }
    let within = within.transform_by(&solid.pose.inverse());

    let [forward, a, b] = FACES[usize::from(area.face)];
    let ways: Vec<DVec3> = area.centres().map(|(_, there)| there.up()).collect();
    let mut faces: Vec<(usize, f64, bool)> = Vec::new();
    for index in mesh.bvh().intersect_aabb(&within) {
        let triangle = mesh.triangle(index);
        let corners = [triangle.a, triangle.b, triangle.c].map(|corner| {
            let corner = solid.pose * corner;
            let corner = DVec3::new(corner.x.into(), corner.y.into(), corner.z.into());
            ball.to_local(corner + solid.shift)
        });
        let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        // The columns it may be in, by the angles of its corners. Of one that
        // goes behind the middle, all.
        let ahead = corners.iter().all(|corner| corner.dot(forward) > 0.0);
        let cells = [(0, a), (1, b)].map(|(axis, side)| {
            let last = f64::from(area.size[axis]);
            if !ahead {
                return 0..area.size[axis];
            }
            let index = corners.map(|corner| {
                let angle = corner.dot(side).atan2(corner.dot(forward));
                (angle - area.min[axis]) / area.cell - 0.5
            });
            let low = index.into_iter().fold(f64::INFINITY, f64::min);
            let high = index.into_iter().fold(f64::NEG_INFINITY, f64::max);
            low.floor().clamp(0.0, last) as u32..(high.ceil() + 1.0).clamp(0.0, last) as u32
        });
        for j in cells[1].clone() {
            for i in cells[0].clone() {
                let column = j as usize * area.size[0] as usize + i as usize;
                let way = ways[column];
                let [p, q, r] = corners;
                let first = side_around(p, q, way);
                if side_around(q, r, way) != first || side_around(r, p, way) != first {
                    continue;
                }
                let lean = normal.dot(way);
                let height = normal.dot(p) / lean;
                if height.is_finite() && height > 0.0 {
                    faces.push((column, height, lean > 0.0));
                }
            }
        }
    }
    between(faces, solid, out);
}

/// The session's fixed colliders, on one of its components: how other plugins
/// find them. Never saved.
pub(crate) struct SolidsHere(pub Arc<ColliderSolids>);

/// The scene's fixed colliders, if a session simulates it.
pub fn sources(world: &World, out: &mut Vec<PlacedSource>) {
    out.extend(
        world
            .query::<&SolidsHere>()
            .next()
            .map(|(_, here)| PlacedSource {
                id: 0,
                of: None,
                source: here.0.clone(),
            }),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    const SKY: f64 = f64::INFINITY;

    /// Columns 1 m wide from (-2, -2) to (2, 2).
    const AREA: ColumnArea = ColumnArea {
        min: [-2.0; 2],
        cell: 1.0,
        size: [4; 2],
    };

    /// The open space of the column whose centre is at `x`, `z`.
    fn open(solids: &ColliderSolids, x: f64, z: f64) -> Vec<[f64; 2]> {
        let mut out = SolidColumns::default();
        assert!(solids.columns(&AREA, &mut out));
        let mut columns = Vec::new();
        out.open(AREA.len(), |spans| columns.push(spans.to_vec()));
        let (index, _) = AREA
            .centres()
            .find(|(_, centre)| *centre == [x, z])
            .unwrap();
        columns.swap_remove(index)
    }

    fn noted(colliders: Vec<Collider>) -> ColliderSolids {
        let mut sim = Sim::default();
        for collider in colliders {
            sim.colliders.insert(collider, Group::HOME);
        }
        let solids = ColliderSolids::default();
        solids.note(&sim);
        solids
    }

    fn close(spans: &[[f64; 2]], expected: &[[f64; 2]]) {
        let near = |a: f64, b: f64| a == b || (a - b).abs() < 1.0e-4;
        assert!(
            spans.len() == expected.len()
                && spans
                    .iter()
                    .zip(expected)
                    .all(|(a, b)| near(a[0], b[0]) && near(a[1], b[1])),
            "{spans:?}, expected {expected:?}"
        );
    }

    /// A door hangs on a body that moves. It is no ground, and is told of
    /// where it is once someone asked.
    #[test]
    fn what_moves_is_told_of_apart_from_what_is_fixed() {
        let mut sim = Sim::default();
        let turn = Vector::new(0.0, std::f32::consts::FRAC_PI_2, 0.0);
        let hinge = RigidBodyBuilder::kinematic_position_based()
            .translation(Vector::new(10.0, 1.0, 0.0))
            .rotation(turn);
        let body = sim.bodies.insert(hinge);
        let leaf = ColliderBuilder::cuboid(0.5, 1.0, 0.02).translation(Vector::new(0.5, 0.0, 0.0));
        sim.colliders
            .insert_with_parent(leaf, body, &mut sim.bodies);
        let floor = ColliderBuilder::cuboid(9.0, 0.5, 9.0);
        sim.colliders.insert(floor, Group::HOME);
        let solids = ColliderSolids::default();
        solids.note(&sim);
        assert_eq!(solids.state().solids.len(), 1);
        assert_eq!(panels(&solids, 1.0), [], "a door is no wall");

        let ask = |x: f64| {
            let region = Region::around(DVec3::new(x, 0.0, 0.0), DVec3::ONE);
            let mut out = Vec::new();
            SolidSource::movers(&solids, &region, &mut out);
            out
        };
        solids.note_movers(&sim);
        assert!(ask(10.0).is_empty(), "nobody asked before that run");
        solids.note_movers(&sim);
        let [door] = ask(10.0)[..] else {
            panic!("the door alone")
        };
        let bounds = door.bounds();
        let near = |a: DVec3, b: [f64; 3]| assert!((a - DVec3::from(b)).length() < 1e-4, "{a}");
        near(bounds.min, [9.98, 0.0, -1.0]);
        near(bounds.max, [10.02, 2.0, 0.0]);
        assert!(ask(20.0).is_empty(), "it is somewhere else");
    }

    /// Runs are shorter than steps, and nobody asks again until the next
    /// change.
    #[test]
    fn what_was_put_elsewhere_is_told_of_there_before_a_step() {
        let mut sim = Sim::default();
        let at = |x: f64| crate::math::At::upright([x, 0.0, 0.0]);
        let body = sim.insert_at(&at(0.0), RigidBodyBuilder::fixed().build());
        let wall = ColliderBuilder::cuboid(1.0, 1.0, 1.0);
        sim.colliders
            .insert_with_parent(wall, body, &mut sim.bodies);
        sim.run(Vec::new(), 1.0 / 60.0);
        let solids = ColliderSolids::default();
        solids.note(&sim);
        sim.put(body, &at(50.0));
        sim.run(Vec::new(), 1.0e-3);
        solids.note(&sim);
        let told = solids.state().solids.values().next().unwrap().region();
        assert!((told.min.x - 49.0).abs() < 1.0e-3, "{told:?}");
    }

    fn panels(solids: &ColliderSolids, width: f32) -> Vec<Panel> {
        let mut out = Vec::new();
        SolidSource::panels(solids, &Region::EVERYWHERE, width, &mut out);
        out
    }

    /// A pane between two columns is told of, a wall wide enough to be seen
    /// is not, and neither is a floor or a pole.
    #[test]
    fn what_is_thin_and_upright_is_a_panel() {
        let at = |builder: ColliderBuilder, x: f32| {
            let builder = builder.translation(Vector::new(x, 1.5, 0.0));
            builder.rotation(Vector::new(0.0, 0.3, 0.0)).build()
        };
        let solids = noted(vec![
            at(ColliderBuilder::cuboid(2.0, 1.5, 0.01), 0.0),
            at(ColliderBuilder::cuboid(2.0, 1.5, 0.15), 10.0),
            at(ColliderBuilder::cuboid(2.0, 0.01, 2.0), 20.0),
            at(ColliderBuilder::cylinder(1.5, 0.05), 30.0),
        ]);
        let [pane] = panels(&solids, 0.125)[..] else {
            panic!("the pane alone")
        };
        assert!((pane.thick - 0.02).abs() < 1e-6);
        let (bounds, half) = (pane.bounds(), 2.0 * 0.3f64.cos());
        assert!((bounds.max.x - half).abs() < 1e-4 && (bounds.min.x + half).abs() < 1e-4);
        assert!(bounds.min.y.abs() < 1e-4 && (bounds.max.y - 3.0).abs() < 1e-4);
        assert_eq!(panels(&solids, 0.4).len(), 2);
    }

    /// A box from `min` to `max` as triangles.
    fn block(min: [f32; 3], max: [f32; 3]) -> (Vec<Vector>, Vec<[u32; 3]>) {
        SharedShape::cuboid(
            (max[0] - min[0]) * 0.5,
            (max[1] - min[1]) * 0.5,
            (max[2] - min[2]) * 0.5,
        )
        .as_cuboid()
        .map(|cuboid| {
            let (vertices, triangles) = cuboid.to_trimesh();
            let middle = Vector::new(min[0] + max[0], min[1] + max[1], min[2] + max[2]) * 0.5;
            (
                vertices.into_iter().map(|v| v + middle).collect(),
                triangles,
            )
        })
        .unwrap()
    }

    /// One mesh: a wall 10 cm thick with a doorway in it.
    #[test]
    fn a_mesh_wall_is_panels_around_its_doorway() {
        let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
        for (min, max) in [
            ([-3.0, 0.0, 0.0], [0.0, 3.0, 0.1]),
            ([1.0, 0.0, 0.0], [3.0, 3.0, 0.1]),
            ([0.0, 2.1, 0.0], [1.0, 3.0, 0.1]),
        ] {
            let (corners, faces) = block(min, max);
            let first = vertices.len() as u32;
            vertices.extend(corners);
            triangles.extend(faces.into_iter().map(|f| f.map(|corner| corner + first)));
        }
        let wall = ColliderBuilder::trimesh(vertices, triangles).unwrap();
        let found = panels(&noted(vec![wall.build()]), 0.125);
        let across = |panel: &&Panel| panel.bounds().min.z == panel.bounds().max.z;
        let across: Vec<&Panel> = found.iter().filter(across).collect();
        assert_eq!(across.len(), 6, "two for each part: {found:?}");
        for panel in across {
            assert!((panel.thick - 0.1).abs() < 1e-3, "{panel:?}");
            assert!((panel.bounds().min.z - 0.05).abs() < 1e-3, "{panel:?}");
        }
    }

    /// A pane modelled as a plane, seen from one side or from both.
    #[test]
    fn a_plane_is_a_pane() {
        let corners = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        let corners = corners.map(|[x, y]| Vector::new(x, y, 0.0)).to_vec();
        let front = [[0, 1, 2], [0, 2, 3]];
        let back = [[2, 1, 0], [3, 2, 0]];
        for faces in [front.to_vec(), [front, back].concat()] {
            let plane = ColliderBuilder::trimesh(corners.clone(), faces).unwrap();
            let found = panels(&noted(vec![plane.build()]), 0.125);
            assert_eq!(found.len(), 2);
            assert!(found.iter().all(|panel| panel.thick == PANE));
        }
    }

    /// Ground that another plugin tells of is not told of twice.
    #[test]
    fn other_plugins_ground_is_not_a_collider_of_this_one() {
        let ground = ColliderBuilder::cuboid(2.0, 0.5, 2.0).user_data(crate::ground::GROUND);
        close(&open(&noted(vec![ground.build()]), 0.5, 0.5), &[]);
    }

    /// Two triangles over the square from -2 to 2 at `height`, looking `up`.
    fn square(height: f32, up: bool) -> (Vec<Vector>, Vec<[u32; 3]>) {
        let corners = [[-2.0, -2.0], [-2.0, 2.0], [2.0, 2.0], [2.0, -2.0]];
        let vertices = corners.map(|[x, z]| Vector::new(x, height, z)).to_vec();
        let triangles = if up {
            [[0, 1, 2], [0, 2, 3]]
        } else {
            [[2, 1, 0], [3, 2, 0]]
        };
        (vertices, triangles.to_vec())
    }

    fn mesh(squares: &[(f32, bool)]) -> Collider {
        let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
        for &(height, up) in squares {
            let (corners, faces) = square(height, up);
            let first = vertices.len() as u32;
            vertices.extend(corners);
            triangles.extend(
                faces
                    .into_iter()
                    .map(|face| face.map(|corner| corner + first)),
            );
        }
        ColliderBuilder::trimesh(vertices, triangles)
            .unwrap()
            .build()
    }

    #[test]
    fn convex_shapes_are_one_interval() {
        let slab = ColliderBuilder::cuboid(2.0, 0.5, 2.0).build();
        let ball = ColliderBuilder::ball(1.0)
            .translation(Vector::new(0.5, 5.0, 0.5))
            .build();
        let solids = noted(vec![slab, ball]);
        close(&open(&solids, 0.5, 0.5), &[[0.5, 4.0], [6.0, SKY]]);
        close(&open(&solids, -1.5, -1.5), &[[0.5, SKY]]);
    }

    /// A wall on a planet far away that is turned, as a box and as triangles,
    /// in the middle of a face and over an edge.
    #[test]
    fn what_stands_on_a_ball_is_solid_out_of_its_middle() {
        const RADIUS: f64 = 300.0;
        let ball = Placement {
            position: DVec3::new(-250.0, 40.0, 90.0),
            rotation: glam::DQuat::from_euler(glam::EulerRot::XYZ, 0.4, -1.1, 2.0),
        };
        for angles in [[0.1, -0.3], [RoundArea::EDGE - 0.002, 0.2]] {
            let up = OnFace { face: 2, angles }.up();
            let turn = glam::DQuat::from_rotation_arc(DVec3::Y, ball.rotation * up);
            let place = ball.to_world(up * (RADIUS + 1.0));
            let turned = |builder: ColliderBuilder| {
                let rotation = turn.as_quat().to_scaled_axis();
                let builder = builder.translation(single(place));
                builder.rotation(single(rotation.as_dvec3())).build()
            };
            // 8 m long, 5 m high and 1 m thick, 1.5 m of it in the ground.
            let (vertices, triangles) = block([-4.0, -2.5, -0.5], [4.0, 2.5, 0.5]);
            let shapes = [
                ColliderBuilder::cuboid(4.0, 2.5, 0.5),
                ColliderBuilder::trimesh(vertices, triangles).unwrap(),
            ];
            let cell = 0.5 / RADIUS;
            let area = RoundArea {
                face: 2,
                min: angles.map(|angle| angle - 16.0 * cell),
                cell,
                size: [32; 2],
            };
            let found = shapes.map(|shape| {
                let (mut out, mut columns) = (SolidColumns::default(), Vec::new());
                assert!(noted(vec![turned(shape)]).columns_around(&ball, &area, &mut out));
                out.solid(area.len(), |solids| columns.push(solids.to_vec()));
                columns
            });
            let mut covered = 0;
            for (index, there) in area.centres() {
                let local = turn.inverse() * (ball.rotation * there.up());
                // Where the line out of the middle is at the wall's middle.
                let at = local * ((RADIUS + 1.0) / local.y);
                let [boxed, meshed] = [&found[0][index], &found[1][index]];
                let off = (at.x.abs() - 4.0).max(at.z.abs() - 0.5);
                if off > 0.05 {
                    assert!(
                        boxed.is_empty() && meshed.is_empty(),
                        "{at}: {boxed:?} {meshed:?}"
                    );
                } else if off < -0.05 {
                    covered += 1;
                    for solids in [boxed, meshed] {
                        let [solid] = solids[..] else {
                            panic!("{at}: {solids:?}")
                        };
                        let [bottom, top] = [-1.5, 3.5].map(|y| (RADIUS + y) / local.y);
                        assert!(
                            (solid.bottom - bottom).abs() < 1.0e-3,
                            "{solid:?}, {bottom}"
                        );
                        assert!((solid.top - top).abs() < 1.0e-3, "{solid:?}, {top}");
                    }
                }
            }
            assert!(covered >= 24, "{covered}");
            // On the other side there is nothing.
            let behind = RoundArea { face: 3, ..area };
            let mut out = SolidColumns::default();
            let wall = noted(vec![turned(ColliderBuilder::cuboid(4.0, 2.5, 0.5))]);
            assert!(wall.columns_around(&ball, &behind, &mut out) && out.is_empty());
        }
        let unknown = ColliderSolids::default();
        let area = RoundArea {
            face: 0,
            min: [0.0; 2],
            cell: 0.01,
            size: [2; 2],
        };
        assert!(!unknown.columns_around(&ball, &area, &mut SolidColumns::default()));
    }

    #[test]
    fn a_turned_box_is_solid_where_it_is() {
        let turned = ColliderBuilder::cuboid(2.0, 0.5, 2.0)
            .rotation(Vector::new(0.0, 0.0, 45f32.to_radians()))
            .build();
        // Its middle plane is y = x, and it is 1 / cos 45 thick upright.
        let half = 0.5 * 2f64.sqrt();
        close(&open(&noted(vec![turned]), 0.5, 0.5), &[[0.5 + half, SKY]]);
    }

    /// The middle columns lie on no edge, and those with x = z on the edge
    /// the two triangles share: each meets one of them.
    #[test]
    fn a_closed_mesh_is_solid_inside_and_an_open_one_is_ground() {
        let platform = noted(vec![
            mesh(&[(1.0, true)]),
            mesh(&[(4.0, true), (3.0, false)]),
        ]);
        for (x, z) in [(0.5, 0.5), (-1.5, -1.5), (0.5, -1.5)] {
            close(&open(&platform, x, z), &[[1.0, 3.0], [4.0, SKY]]);
        }
    }

    #[test]
    fn a_sheet_with_two_sides_is_a_sheet() {
        let bridge = noted(vec![
            mesh(&[(1.0, true)]),
            mesh(&[(4.0, true), (4.0, false)]),
        ]);
        close(
            &open(&bridge, 0.5, 0.5),
            &[[1.0, 4.0 - pulsar_solids::SHEET], [4.0, SKY]],
        );
        // One mesh with an awning over its own ground.
        let awning = noted(vec![mesh(&[(1.0, true), (4.0, true)])]);
        close(
            &open(&awning, 0.5, 0.5),
            &[[1.0, 4.0 - pulsar_solids::SHEET], [4.0, SKY]],
        );
    }

    #[test]
    fn only_what_is_fixed_and_blocks_is_solid_and_changes_are_told() {
        let mut sim = Sim::default();
        let solids = ColliderSolids::default();
        assert!(
            !solids.columns(&AREA, &mut SolidColumns::default()),
            "not known yet"
        );
        let falling = sim.bodies.insert(RigidBodyBuilder::dynamic().build());
        let slab = || ColliderBuilder::cuboid(2.0, 0.5, 2.0);
        sim.colliders
            .insert_with_parent(slab().build(), falling, &mut sim.bodies);
        sim.colliders
            .insert(slab().sensor(true).build(), Group::HOME);
        solids.note(&sim);
        close(&open(&solids, 0.5, 0.5), &[]);

        let mut changed = Vec::new();
        let cursor = solids.changes(0, &mut changed);
        changed.clear();
        let handle = sim.colliders.insert(slab().build(), Group::HOME);
        solids.note(&sim);
        solids.note(&sim);
        let cursor = solids.changes(cursor, &mut changed);
        assert_eq!(changed.len(), 1, "told once: {changed:?}");
        close(&open(&solids, 0.5, 0.5), &[[0.5, SKY]]);

        changed.clear();
        let collider = sim.colliders.get_mut(handle).expect("it is in");
        collider.set_translation(Vector::new(0.0, 3.0, 0.0));
        solids.note(&sim);
        let cursor = solids.changes(cursor, &mut changed);
        assert_eq!(
            changed.len(),
            2,
            "where it was and where it is: {changed:?}"
        );
        close(&open(&solids, 0.5, 0.5), &[[3.5, SKY]]);

        changed.clear();
        sim.colliders
            .remove(handle, &mut sim.islands, &mut sim.bodies, true);
        solids.note(&sim);
        solids.changes(cursor, &mut changed);
        assert_eq!(changed.len(), 1);
        close(&open(&solids, 0.5, 0.5), &[]);
    }
}
