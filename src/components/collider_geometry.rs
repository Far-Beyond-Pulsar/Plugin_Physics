//! The triangles a mesh collider is made from: the geometry an object shows,
//! its own and that of every object under it in the hierarchy. A level's
//! whole street becomes walkable with one `TriangleMesh` collider on the
//! folder that holds it.
//!
//! The triangles come from the engine's content geometry
//! (`engine_backend`'s `shared_content`, which every kind that draws
//! triangles registers with), so physics names no kind.

use std::collections::{HashMap, HashSet};

use engine_backend::scene::pick::{shared_content, SharedTriangles};
use glam::{DMat4, DVec4, Vec3};
use pulsar_scenedb::{Entity, World};
use pulsar_solids::Region;
use pulsar_world_registry::pulsar_scene_model::components::Parent;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_matrix_of;

/// How deep a hierarchy is followed (as the renderer resolves it).
const MAX_DEPTH: usize = 64;

/// An indexed triangle mesh in one collider owner's simulated frame.
#[derive(Debug, Default)]
pub struct Geometry {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
}

/// What is shown under one collider owner: which triangles it is made from. They
/// are gone through in [`Self::weld`], which may wait for the disk.
#[derive(Default)]
pub struct Soup {
    parts: Vec<Part>,
    /// Around them, in the world, where the kinds that show them say it.
    pub bounds: Option<Region>,
    /// The objects that show any.
    pub shown: HashSet<Entity>,
}

/// The triangles of one object, and where they are in the owner's simulated frame.
struct Part {
    triangles: SharedTriangles,
    placed: DMat4,
}

impl Soup {
    #[cfg(test)]
    pub fn of(triangles: Vec<[[f32; 3]; 3]>) -> Self {
        let triangles: SharedTriangles = std::sync::Arc::new(move |visit| {
            for corners in &triangles {
                visit(corners.map(Vec3::from_array));
            }
        });
        let placed = DMat4::IDENTITY;
        Self {
            parts: vec![Part { triangles, placed }],
            ..Self::default()
        }
    }

    /// With each vertex once. `None` when nothing of it has a surface, or when it
    /// is not wanted any more.
    pub fn weld(&self, is_wanted: &dyn Fn() -> bool) -> Option<Geometry> {
        profiling::profile_scope!("Physics::WeldCollider");
        let mut builder = Builder::default();
        for Part { triangles, placed } in &self.parts {
            if !is_wanted() {
                return None;
            }
            triangles(&mut |corners| {
                let place = |corner: Vec3| placed.transform_point3(corner.as_dvec3());
                builder.push(corners.map(|corner| place(corner).as_vec3().to_array()));
                true
            });
        }
        let geometry = builder.geometry;
        (!geometry.triangles.is_empty()).then_some(geometry)
    }
}

#[derive(Default)]
struct Builder {
    geometry: Geometry,
    /// Vertex index by the vertex's bits: meshes repeat their vertices.
    welded: HashMap<[u32; 3], u32>,
}

impl Builder {
    fn push(&mut self, corners: [[f32; 3]; 3]) {
        let triangle = corners.map(|corner| {
            *self
                .welded
                .entry(corner.map(f32::to_bits))
                .or_insert_with(|| {
                    self.geometry.vertices.push(corner);
                    (self.geometry.vertices.len() - 1) as u32
                })
        });
        // A triangle whose corners meet has no surface to collide with.
        if triangle[0] != triangle[1] && triangle[1] != triangle[2] && triangle[0] != triangle[2] {
            self.geometry.triangles.push(triangle);
        }
    }
}

/// The nearest of `entity` and its ancestors that is in `owners`.
pub fn claimed_by(world: &World, owners: &HashSet<Entity>, entity: Entity) -> Option<Entity> {
    let mut at = entity;
    for _ in 0..MAX_DEPTH {
        if owners.contains(&at) {
            return Some(at);
        }
        at = world.get::<Parent>(at)?.0;
    }
    None
}

/// The geometry of each of `asked`'s subtrees, in one pass over the world's
/// content, which reads none of it. `asked` maps an object to the matrix taking
/// the world into the frame its collider is placed in. `owners` are all objects
/// with such a collider, asked for or not: a triangle belongs to the nearest one
/// above it.
/// An object whose subtree shows nothing is absent from the result.
pub fn gather(
    world: &World,
    owners: &HashSet<Entity>,
    asked: &HashMap<Entity, DMat4>,
) -> HashMap<Entity, Soup> {
    let mut soups: HashMap<Entity, Soup> = HashMap::new();
    let claimed = |object| {
        let owner = claimed_by(world, owners, object)?;
        asked.contains_key(&owner).then_some(owner)
    };
    for content in shared_content(world, &|object| claimed(object).is_some()) {
        let placed = claimed(content.object).zip(world_matrix_of(world, content.object));
        let Some((owner, matrix)) = placed else {
            continue;
        };
        let around = content.bounds.map(|(min, max)| around(&matrix, min, max));
        let is_first = !soups.contains_key(&owner);
        let soup = soups.entry(owner).or_default();
        soup.bounds = match (soup.bounds, around) {
            (Some(all), Some(new)) => Some(Region {
                min: all.min.min(new.min),
                max: all.max.max(new.max),
            }),
            (None, new) if is_first => new,
            _ => None,
        };
        soup.shown.insert(content.object);
        soup.parts.push(Part {
            triangles: content.triangles,
            placed: asked[&owner] * matrix,
        });
    }
    soups
}

/// The box in the world around the one from `min` to `max` in the space of `matrix`.
fn around(matrix: &DMat4, min: Vec3, max: Vec3) -> Region {
    let (min, max) = (min.as_dvec3(), max.as_dvec3());
    let middle = matrix.transform_point3((min + max) * 0.5);
    let half = (max - min) * 0.5;
    let along = |axis: DVec4, half: f64| axis.truncate().abs() * half;
    let half =
        along(matrix.x_axis, half.x) + along(matrix.y_axis, half.y) + along(matrix.z_axis, half.z);
    Region::around(middle, half)
}
