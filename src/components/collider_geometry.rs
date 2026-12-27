//! The triangles a mesh collider is made from: the geometry an object shows,
//! its own and that of every object under it in the hierarchy. A level's
//! whole street becomes walkable with one `TriangleMesh` collider on the
//! folder that holds it.
//!
//! The triangles come from the engine's content geometry
//! (`engine_backend`'s `content_triangles`, which every kind that draws
//! triangles registers with), so physics names no kind.

use std::collections::{HashMap, HashSet};

use engine_backend::scene::pick::content_triangles;
use glam::{DMat4, DVec3};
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

/// The triangles under one collider owner as they come, in its simulated
/// frame: all that has to be done on the game thread.
#[derive(Debug)]
pub struct Soup {
    triangles: Vec<[[f32; 3]; 3]>,
    /// Around them, in the world.
    pub bounds: Region,
    /// The objects that show any.
    pub shown: HashSet<Entity>,
}

impl Default for Soup {
    fn default() -> Self {
        Self {
            triangles: Vec::new(),
            bounds: Region {
                min: DVec3::INFINITY,
                max: DVec3::NEG_INFINITY,
            },
            shown: HashSet::new(),
        }
    }
}

impl Soup {
    #[cfg(test)]
    pub fn of(triangles: Vec<[[f32; 3]; 3]>) -> Self {
        Self {
            triangles,
            ..Self::default()
        }
    }

    /// With each vertex once. `None` when nothing of it has a surface.
    pub fn weld(&self) -> Option<Geometry> {
        let mut builder = Builder::default();
        for corners in &self.triangles {
            builder.push(*corners);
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
/// content. `asked` maps an object to the matrix taking the world into the
/// frame its collider is placed in. `owners` are all objects with such a
/// collider, asked for or not: a triangle belongs to the nearest one above it.
/// An object whose subtree shows nothing is absent from the result.
pub fn gather(
    world: &World,
    owners: &HashSet<Entity>,
    asked: &HashMap<Entity, DMat4>,
) -> HashMap<Entity, Soup> {
    let mut soups: HashMap<Entity, Soup> = HashMap::new();
    // The owner and the vertex transform of the object whose triangles are
    // being visited: a mesh's triangles arrive together.
    let mut current: Option<(Entity, Option<(Entity, DMat4)>)> = None;
    let claimed = |object| {
        let owner = claimed_by(world, owners, object)?;
        asked.contains_key(&owner).then_some(owner)
    };
    let wanted = |object| claimed(object).is_some();
    content_triangles(world, &wanted, &mut |object, corners| {
        if current.map_or(true, |(last, _)| last != object) {
            let placed =
                claimed(object).and_then(|owner| Some((owner, world_matrix_of(world, object)?)));
            current = Some((object, placed));
        }
        if let Some((_, Some((owner, matrix)))) = current {
            let soup = soups.entry(owner).or_default();
            soup.shown.insert(object);
            let corners = corners.map(|corner| matrix.transform_point3(corner.as_dvec3()));
            for corner in corners {
                soup.bounds.min = soup.bounds.min.min(corner);
                soup.bounds.max = soup.bounds.max.max(corner);
            }
            let placed = &asked[&owner];
            let corners = corners.map(|corner| placed.transform_point3(corner));
            soup.triangles
                .push(corners.map(|corner| corner.as_vec3().to_array()));
        }
        true
    });
    soups
}
