//! What blocks movement, for plugins that simulate on solid ground or need to
//! know what is in between ([`pulsar_solids`]): the fixed colliders, and apart
//! from them the ones that move. Triggers are left out.
//!
//! The simulation's thread notes what changed after a run that was told of a
//! change ([`ColliderSolids::note`]), and any thread reads it. Shapes are
//! shared with the simulation, not copied. What moves it notes after a run
//! that somebody asked for it before ([`ColliderSolids::note_movers`]), so
//! nobody pays for it otherwise.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use glam::{DVec3, Vec3};
use pulsar_scenedb::World;
use pulsar_solids::{
    ChangeLog, ColumnArea, Mover, PlacedSource, Region, SolidColumns, SolidSource,
};
use rapier3d::parry::bounding_volume::{Aabb, BoundingVolume};
use rapier3d::parry::query::Ray;
use rapier3d::parry::shape::TriMesh;
use rapier3d::prelude::*;

use crate::math::single;
use crate::sim::Sim;
use crate::space::Group;

/// Metres between two faces of a mesh under which it is a sheet with two
/// sides, not a solid.
const THIN: f64 = 1.0e-3;

#[derive(Clone)]
struct Solid {
    shape: SharedShape,
    pose: Pose,
    bounds: Aabb,
    /// From the simulation, which the two above are in, to the world.
    shift: DVec3,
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
    solids: HashMap<ColliderHandle, Solid>,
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
        movers.extend(sim.colliders.iter().filter(moving).map(|(_, collider)| {
            let bounds = collider.shape().compute_local_aabb();
            let (half, pose) = (bounds.half_extents(), collider.position());
            let centre = pose * bounds.center();
            let axis = |v: Vector| {
                let v = pose.rotation * v;
                Vec3::new(v.x, v.y, v.z)
            };
            Mover {
                centre: DVec3::new(centre.x.into(), centre.y.into(), centre.z.into())
                    + sim.space.shift(Group::of(collider.user_data)),
                half: [
                    axis(Vector::new(half.x, 0.0, 0.0)),
                    axis(Vector::new(0.0, half.y, 0.0)),
                    axis(Vector::new(0.0, 0.0, half.z)),
                ],
            }
        }));
    }

    /// Takes over what is fixed in `sim` now.
    pub fn note(&self, sim: &Sim) {
        let fixed = |collider: &Collider| {
            is_solid(collider) && body_of(sim, collider).is_none_or(RigidBody::is_fixed)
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
            let stays = |old: &Solid| {
                let at = pose.translation + single(shift - old.shift);
                // Another shift rounds it elsewhere, which is no move.
                let near = if shift == old.shift { 0.0 } else { 1.0e-2 };
                Arc::ptr_eq(&old.shape.0, &shape.0)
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

fn body_of<'a>(sim: &'a Sim, collider: &Collider) -> Option<&'a RigidBody> {
    collider.parent().and_then(|body| sim.bodies.get(body))
}

impl SolidSource for ColliderSolids {
    fn columns(&self, area: &ColumnArea, out: &mut SolidColumns) -> bool {
        let far = [0, 1].map(|axis| area.min[axis] + f64::from(area.size[axis]) * area.cell);
        let near = Region {
            min: DVec3::new(area.min[0], f64::NEG_INFINITY, area.min[1]),
            max: DVec3::new(far[0], f64::INFINITY, far[1]),
        };
        let near: Vec<Solid> = {
            let state = self.state();
            if !state.known {
                return false;
            }
            state
                .solids
                .values()
                .filter(|solid| near.meets(&solid.region()))
                .cloned()
                .collect()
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

    fn changes(&self, cursor: u64, out: &mut Vec<Region>) -> u64 {
        self.state().changes.since(cursor, out)
    }

    fn movers(&self, region: &Region, out: &mut Vec<Mover>) {
        self.asked.store(true, Ordering::Relaxed);
        let movers = self.movers();
        out.extend(movers.iter().filter(|m| m.bounds().meets(region)));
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
            out.add(column, world(low + below), world(high - above));
        }
    }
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
                (false, Some(top)) if top - height > THIN => out.add(column, height, top),
                // A sheet with two sides, and a ceiling with one.
                (false, top) => out.add_sheet(column, top.unwrap_or(height)),
            }
        }
        for top in tops {
            out.add_sheet(column[0].0, top);
        }
    }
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
