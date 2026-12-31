//! The triangles a mesh collider is made from: the geometry an object shows,
//! its own and that of every object under it in the hierarchy. A level's
//! whole street becomes walkable with one `TriangleMesh` collider on the
//! folder that holds it (another engine's "use complex collision as simple", gathered
//! per subtree).
//!
//! The triangles come from the engine's content geometry
//! (`engine_backend`'s `scene::content`, which every kind that draws
//! triangles registers with), so physics names no kind. The simulation goes
//! through them, not the frame that gathers them.

use std::collections::{HashMap, HashSet};

use engine_backend::scene::content::{triangles_of, Triangles};
use engine_backend::scene::SceneWorldExt;
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_matrix_of;

/// An indexed triangle mesh in one collider owner's simulated frame.
#[derive(Debug, Default)]
pub struct Geometry {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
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

/// `triangles` of `vertices` with each vertex once, as a shape wants them.
/// `flipped` turns every triangle over. An index past the vertices is left out.
pub(crate) fn weld(vertices: &[[f32; 3]], triangles: &[[u32; 3]], flipped: bool) -> Geometry {
    let mut builder = Builder::default();
    for &[a, b, c] in triangles {
        let [b, c] = if flipped { [c, b] } else { [b, c] };
        let corner = |index: u32| vertices.get(index as usize).copied();
        if let (Some(a), Some(b), Some(c)) = (corner(a), corner(b), corner(c)) {
            builder.push([a, b, c]);
        }
    }
    builder.geometry
}

/// What the objects of one collider show, read where the shape is made.
pub struct Shown(Vec<(glam::DMat4, Triangles)>);

impl Shown {
    /// All of it, in the frame of the collider. It may read files.
    pub fn geometry(&self) -> Geometry {
        let mut builder = Builder::default();
        for (matrix, triangles) in &self.0 {
            triangles(&mut |corners| {
                builder.push(corners.map(|corner| {
                    let point = matrix.transform_point3(corner.as_dvec3());
                    point.as_vec3().to_array()
                }));
            });
        }
        builder.geometry
    }
}

/// What is shown under each of `owners`, which maps an object with a collider to
/// the matrix taking the world into the frame that is placed in. An object
/// belongs to the nearest one above it whose collider is made of what it shows
/// (`is_owner`), and to nobody else.
pub fn gather(
    world: &World,
    owners: &HashMap<Entity, glam::DMat4>,
    is_owner: impl Fn(Entity) -> bool,
) -> HashMap<Entity, Shown> {
    let mut owner_of: HashMap<Entity, Entity> = HashMap::new();
    for &owner in owners.keys() {
        let mut next = vec![owner];
        while let Some(object) = next.pop() {
            owner_of.insert(object, owner);
            let below = world.children_of(Some(object)).into_iter();
            next.extend(below.filter(|&object| !is_owner(object)));
        }
    }
    let mut gathered: HashMap<Entity, Shown> = HashMap::new();
    let objects: HashSet<Entity> = owner_of.keys().copied().collect();
    for (object, triangles) in triangles_of(world, &objects) {
        let (owner, Some(matrix)) = (owner_of[&object], world_matrix_of(world, object)) else {
            continue;
        };
        let shown = gathered.entry(owner).or_insert_with(|| Shown(Vec::new()));
        shown.0.push((owners[&owner] * matrix, triangles));
    }
    gathered
}
