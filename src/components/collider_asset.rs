//! The shape of a convex hull or triangle mesh collider that names a file.
//!
//! Every collider of the same file, kind and scale holds the same Rapier shape,
//! so a level with a thousand of one rock has one set of triangles and one tree
//! over them.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, PoisonError};

use engine_backend::scene::asset_geometry::{asset_geometry, asset_geometry_version};
use glam::Vec3;
use rapier3d::prelude::*;

use crate::components::collider_geometry;

/// Shapes nothing uses that are kept, so that what is drawn again, or placed
/// again, does not read its file again.
const KEPT_UNUSED: usize = 32;

#[derive(Clone, PartialEq, Eq)]
struct Key {
    path: String,
    /// The file's content, so a re-imported file is a new shape; `None` while
    /// it cannot be read.
    version: Option<u128>,
    hull: bool,
    scale: [u32; 3],
}

/// Least recently used first. A file that gives no shape is kept as `None`, so
/// that it is read and warned of once.
static SHAPES: Mutex<Vec<(Key, Option<SharedShape>)>> = Mutex::new(Vec::new());

/// The shape of the file at `path`, as large as `scale` makes it: its convex
/// hull when `hull`, else its triangles. The first use of a file reads it here.
/// `None`, with a warning, when there is nothing to simulate.
pub fn shape(path: &str, hull: bool, scale: [f32; 3]) -> Option<SharedShape> {
    let key = Key {
        path: path.to_owned(),
        version: asset_geometry_version(path),
        hull,
        scale: scale.map(f32::to_bits),
    };
    {
        let mut shapes = SHAPES.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(at) = shapes.iter().position(|(held, _)| *held == key) {
            let entry = shapes.remove(at);
            let shape = entry.1.clone();
            shapes.push(entry);
            return shape;
        }
    }
    // Built without the lock: another thread's shape must not wait for it.
    let shape = build(path, hull, scale);
    let mut shapes = SHAPES.lock().unwrap_or_else(PoisonError::into_inner);
    shapes.push((key, shape.clone()));
    let unused = |shape: &Option<SharedShape>| {
        shape
            .as_ref()
            .is_none_or(|shape| Arc::strong_count(&shape.0) == 1)
    };
    let mut excess = shapes
        .iter()
        .filter(|(_, shape)| unused(shape))
        .count()
        .saturating_sub(KEPT_UNUSED);
    shapes.retain(|(_, shape)| {
        let evicted = excess > 0 && unused(shape);
        excess -= usize::from(evicted);
        !evicted
    });
    shape
}

/// How far the file at `path` goes from its origin, in its own units. `None`
/// when it cannot be read. For a thread that may wait: the first use of a file
/// reads it.
pub fn reach(path: &str) -> Option<f32> {
    /// By path, as of which content.
    static REACHES: Mutex<BTreeMap<String, (u128, f32)>> = Mutex::new(BTreeMap::new());
    let reaches = || REACHES.lock().unwrap_or_else(PoisonError::into_inner);
    let version = asset_geometry_version(path)?;
    if let Some((_, reach)) = reaches().get(path).filter(|(of, _)| *of == version) {
        return Some(*reach);
    }
    let vertices = asset_geometry(path)?.vertices.into_iter();
    let reach = vertices.map(|v| Vec3::from_array(v).length());
    let reach = reach.fold(0.0, f32::max);
    reaches().insert(path.to_owned(), (version, reach));
    Some(reach)
}

fn build(path: &str, hull: bool, scale: [f32; 3]) -> Option<SharedShape> {
    profiling::profile_scope!("Physics::ColliderAsset");
    let started = std::time::Instant::now();
    let Some(asset) = asset_geometry(path) else {
        tracing::warn!("collider mesh `{path}` cannot be read");
        return None;
    };
    let scale = Vec3::from_array(scale);
    let vertices: Vec<[f32; 3]> = asset
        .vertices
        .iter()
        .map(|&v| (Vec3::from_array(v) * scale).to_array())
        .collect();
    let shape = if hull {
        let points: Vec<_> = vertices.iter().map(|&v| crate::math::vector(v)).collect();
        let shape = SharedShape::convex_hull(&points);
        if shape.is_none() {
            tracing::warn!("collider mesh `{path}`: its geometry encloses no volume");
        }
        shape?
    } else {
        // A mirrored mesh keeps its triangles facing outwards.
        let mirrored = scale.x * scale.y * scale.z < 0.0;
        let geometry = collider_geometry::weld(&vertices, &asset.triangles, mirrored);
        let corners = geometry
            .vertices
            .iter()
            .map(|&v| crate::math::vector(v))
            .collect();
        SharedShape::trimesh_with_flags(
            corners,
            geometry.triangles,
            TriMeshFlags::FIX_INTERNAL_EDGES,
        )
        .inspect_err(|error| tracing::warn!("collider mesh `{path}`: {error}"))
        .ok()?
    };
    tracing::info!(
        target: "physics_plugin::collider",
        path,
        hull,
        triangles = asset.triangles.len(),
        milliseconds = started.elapsed().as_millis() as u64,
        "collider shape read from its file"
    );
    Some(shape)
}

/// The triangles of `shape`, for drawing it.
pub fn surface(shape: &SharedShape) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let plain = |points: &[Vector]| -> Vec<Vec3> {
        points.iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect()
    };
    if let Some(mesh) = shape.as_trimesh() {
        return (plain(mesh.vertices()), mesh.indices().to_vec());
    }
    if let Some(hull) = shape.as_convex_polyhedron() {
        let (points, triangles) = hull.to_trimesh();
        return (plain(&points), triangles);
    }
    (Vec::new(), Vec::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: [[f32; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
    ];

    /// Vertices that a mesh repeats are one, and a mirrored mesh turns its
    /// triangles over so that they face as they did.
    #[test]
    fn a_files_triangles_are_welded_and_keep_facing_out() {
        let mut vertices = SQUARE.to_vec();
        vertices.extend([SQUARE[0], SQUARE[2]]);
        let triangles = [[0, 2, 1], [4, 3, 5], [0, 1, 99]];
        let plain = collider_geometry::weld(&vertices, &triangles, false);
        assert_eq!(plain.vertices.len(), 4);
        assert_eq!(plain.triangles.len(), 2);
        let flipped = collider_geometry::weld(&vertices, &triangles, true);
        let corners = |geometry: &collider_geometry::Geometry| {
            geometry.triangles[0].map(|i| geometry.vertices[i as usize])
        };
        let [a, b, c] = corners(&plain);
        assert_eq!(corners(&flipped), [a, c, b]);
    }
}
