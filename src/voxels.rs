//! Contacts between a body made of voxels and a mesh.
//!
//! The collision library has none: its dispatcher takes "a mesh and anything
//! else" before "voxels and anything else", and a voxel body is no convex
//! shape, so the pair makes no contact and the body falls through the ground.
//! [`dispatcher`] answers for that pair and leaves every other to the library.
//!
//! Each triangle near the body is asked against its voxels with the library's
//! own voxels-against-a-convex-shape routine. That one keeps voxels in a row
//! from catching on each other's edges; the mesh's own normals, where it has
//! them, keep the body from catching on the edges between triangles.

use std::collections::HashMap;
use std::ops::Range;

use rapier3d::parry::query::details::{
    contact_manifolds_voxels_shape, NormalConstraints, ShapeCastOptions,
};
use rapier3d::parry::query::{
    ClosestPoints, Contact, ContactManifold, ContactManifoldsWorkspace, DefaultQueryDispatcher,
    NonlinearRigidMotion, PersistentQueryDispatcher, QueryDispatcher, ShapeCastHit,
    TypedWorkspaceData, Unsupported, WorkspaceData,
};
use rapier3d::parry::shape::{CompositeShape, Shape, TriMesh, TrianglePseudoNormals, Voxels};
use rapier3d::prelude::*;

type Pose12 = rapier3d::math::Pose;

/// The library's dispatcher with voxels against a mesh.
pub fn dispatcher() -> impl PersistentQueryDispatcher<ContactManifoldData, ContactData> {
    VoxelsOnMesh.chain(DefaultQueryDispatcher)
}

/// The contacts of voxels with a mesh, and nothing else.
struct VoxelsOnMesh;

/// The queries without contacts that last, which the library answers.
macro_rules! no_queries {
    ($for:ty) => {
        impl QueryDispatcher for $for {
            fn intersection_test(
                &self,
                _: &Pose12,
                _: &dyn Shape,
                _: &dyn Shape,
            ) -> Result<bool, Unsupported> {
                Err(Unsupported)
            }

            fn distance(
                &self,
                _: &Pose12,
                _: &dyn Shape,
                _: &dyn Shape,
            ) -> Result<Real, Unsupported> {
                Err(Unsupported)
            }

            fn contact(
                &self,
                _: &Pose12,
                _: &dyn Shape,
                _: &dyn Shape,
                _: Real,
            ) -> Result<Option<Contact>, Unsupported> {
                Err(Unsupported)
            }

            fn closest_points(
                &self,
                _: &Pose12,
                _: &dyn Shape,
                _: &dyn Shape,
                _: Real,
            ) -> Result<ClosestPoints, Unsupported> {
                Err(Unsupported)
            }

            fn cast_shapes(
                &self,
                _: &Pose12,
                _: Vector,
                _: &dyn Shape,
                _: &dyn Shape,
                _: ShapeCastOptions,
            ) -> Result<Option<ShapeCastHit>, Unsupported> {
                Err(Unsupported)
            }

            fn cast_shapes_nonlinear(
                &self,
                _: &NonlinearRigidMotion,
                _: &dyn Shape,
                _: &NonlinearRigidMotion,
                _: &dyn Shape,
                _: Real,
                _: Real,
                _: bool,
            ) -> Result<Option<ShapeCastHit>, Unsupported> {
                Err(Unsupported)
            }
        }
    };
}

no_queries!(VoxelsOnMesh);
no_queries!(OnTriangle);

impl<M: Default + Clone, C: Default + Copy> PersistentQueryDispatcher<M, C> for VoxelsOnMesh {
    fn contact_manifolds(
        &self,
        pos12: &Pose12,
        shape1: &dyn Shape,
        shape2: &dyn Shape,
        prediction: Real,
        manifolds: &mut Vec<ContactManifold<M, C>>,
        workspace: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        let (voxels, mesh, at, mesh_first) = match (
            shape1.as_voxels(),
            shape2.as_trimesh(),
            shape1.as_trimesh(),
            shape2.as_voxels(),
        ) {
            (Some(voxels), Some(mesh), ..) => (voxels, mesh, *pos12, false),
            (.., Some(mesh), Some(voxels)) => (voxels, mesh, pos12.inverse(), true),
            _ => return Err(Unsupported),
        };
        contacts(
            voxels, mesh, &at, mesh_first, prediction, manifolds, workspace,
        );
        Ok(())
    }

    fn contact_manifold_convex_convex(
        &self,
        _: &Pose12,
        _: &dyn Shape,
        _: &dyn Shape,
        _: Option<&dyn NormalConstraints>,
        _: Option<&dyn NormalConstraints>,
        _: Real,
        _: &mut ContactManifold<M, C>,
    ) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

/// What a pair keeps from step to step: for each triangle that is touched,
/// where its manifolds are and what the library keeps for them.
#[derive(Clone, Default)]
struct Touched(HashMap<u32, (Range<usize>, Option<ContactManifoldsWorkspace>)>);

impl WorkspaceData for Touched {
    fn as_typed_workspace_data(&self) -> TypedWorkspaceData<'_> {
        TypedWorkspaceData::Custom
    }

    fn clone_dyn(&self) -> Box<dyn WorkspaceData> {
        Box::new(self.clone())
    }
}

/// `at` is the mesh seen from the voxels.
fn contacts<M: Default + Clone, C: Default + Copy>(
    voxels: &Voxels,
    mesh: &TriMesh,
    at: &Pose12,
    mesh_first: bool,
    prediction: Real,
    manifolds: &mut Vec<ContactManifold<M, C>>,
    workspace: &mut Option<ContactManifoldsWorkspace>,
) {
    if !matches!(workspace, Some(kept) if kept.0.is::<Touched>()) {
        *workspace = Some(ContactManifoldsWorkspace(Box::new(Touched::default())));
        manifolds.clear();
    }
    let kept = workspace.as_mut().and_then(|kept| kept.0.downcast_mut());
    let Some(Touched(touched)) = kept else {
        return;
    };
    let mut before = std::mem::take(touched);
    let mut last = std::mem::take(manifolds);
    let near = voxels.local_aabb().transform_by(&at.inverse());
    for id in mesh.bvh().intersect_aabb(&near.loosened(prediction)) {
        if id as usize >= mesh.num_triangles() {
            continue;
        }
        let triangle = mesh.triangle(id);
        let (range, mut kept) = before.remove(&id).unwrap_or_default();
        let mut found: Vec<_> = last[range].iter_mut().map(ContactManifold::take).collect();
        contact_manifolds_voxels_shape(
            &OnTriangle(mesh.triangle_normal_constraints(id)),
            at,
            voxels,
            &triangle,
            prediction,
            &mut found,
            &mut kept,
            mesh_first,
        );
        if found.is_empty() {
            continue;
        }
        for manifold in &mut found {
            if mesh_first {
                manifold.subshape1 = id;
            } else {
                manifold.subshape2 = id;
            }
        }
        let start = manifolds.len();
        manifolds.append(&mut found);
        touched.insert(id, (start..manifolds.len(), kept));
    }
}

/// The library's contacts of a box with a triangle, held to the directions in
/// which the triangle's mesh is solid.
struct OnTriangle(Option<TrianglePseudoNormals>);

impl<M: Default + Clone, C: Default + Copy> PersistentQueryDispatcher<M, C> for OnTriangle {
    fn contact_manifolds(
        &self,
        _: &Pose12,
        _: &dyn Shape,
        _: &dyn Shape,
        _: Real,
        _: &mut Vec<ContactManifold<M, C>>,
        _: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        Err(Unsupported)
    }

    fn contact_manifold_convex_convex(
        &self,
        pos12: &Pose12,
        shape1: &dyn Shape,
        shape2: &dyn Shape,
        _: Option<&dyn NormalConstraints>,
        _: Option<&dyn NormalConstraints>,
        prediction: Real,
        manifold: &mut ContactManifold<M, C>,
    ) -> Result<(), Unsupported> {
        let solid = self
            .0
            .as_ref()
            .map(|normals| normals as &dyn NormalConstraints);
        let (solid1, solid2) = match shape1.as_triangle() {
            Some(_) => (solid, None),
            None => (None, solid),
        };
        DefaultQueryDispatcher.contact_manifold_convex_convex(
            pos12, shape1, shape2, solid1, solid2, prediction, manifold,
        )
    }
}
