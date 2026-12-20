//! A collider's interaction with simulated fog (neural fog).
//!
//! The physics world is SceneDB: a hitbox is its `ColliderComponent` and its
//! owner object, and nothing is synced to or from a separate physics world.
//! A collider flagged `fog_obstacle` acts as a hard wall the medium flows
//! around. SceneDB derives a [`NeuralFogObstacleSourceRow`] from the component
//! on every insert, write, removal and replay, keyed by the component
//! instance, as neural fog's api describes it (`helio_neural_fog_api`: the
//! buffer and the row layout); the neural fog plugin's row join places each
//! at its owner's transform, so a moving collider displaces fog only where it
//! is. Mesh and convex-hull colliders have no compact SDF: they derive an
//! inert row until a kind grows one.

use pulsar_scenedb::gpu::GpuMirrorHandle;
use pulsar_scenedb_derive::SceneStore;

use super::{ColliderAxis, ColliderComponent, ColliderShape};

/// The buffer obstacle source rows live in (neural fog's api names it).
pub use helio_neural_fog_api::NEURAL_FOG_OBSTACLE_SOURCES_BUFFER;

/// How far, in metres, a collider's push fades out past its bounds. A hard
/// wall: thin enough that the medium keeps its shape right up to it.
pub const FOG_OBSTACLE_EDGE_SOFTNESS: f32 = 0.1;
/// How strongly a collider pushes the fog it moves through.
pub const FOG_OBSTACLE_STRENGTH: f32 = 1.0;

/// A collider's fog interaction, the layout neural fog's api describes
/// (`helio_neural_fog_api`: the word layout its join and simulation read).
/// Zero for a collider that does not interact, which the join skips.
#[derive(SceneStore, bytemuck::Pod, bytemuck::Zeroable, Clone, Copy, Debug, PartialEq)]
#[repr(C)]
#[gpu(layout = packed, buffer = "neural_fog_obstacle_sources")]
pub struct NeuralFogObstacleSourceRow {
    /// How far past the shape's bounds the push fades out, in metres.
    #[gpu]
    pub softness: f32,
    /// How strongly the collider pushes the fog it moves through.
    #[gpu]
    pub strength: f32,
    /// The interaction flag (the join's gate word).
    #[gpu]
    pub interacts: u32,
    /// The [`helio_neural_fog_api::shape`] kind.
    #[gpu]
    pub kind: u32,
    /// The shape's centre offset from the owner's origin (`w` unused).
    #[gpu]
    pub center: [f32; 4],
    /// A box's half extents; otherwise radius and full length along the axis.
    #[gpu]
    pub dims: [f32; 3],
    /// The axis a capsule, cylinder or cone runs along (0 X, 1 Y, 2 Z).
    #[gpu]
    pub axis: f32,
}

impl NeuralFogObstacleSourceRow {
    /// The row of `collider`, or an inert zeroed row when it displaces no fog.
    pub fn of(collider: &ColliderComponent) -> Self {
        if !collider.interacts_with_fog() {
            return bytemuck::Zeroable::zeroed();
        }
        let (kind, dims, axis) = match collider.shape {
            ColliderShape::Box => (
                helio_neural_fog_api::shape::BOX,
                [collider.half_extents[0], collider.half_extents[1], collider.half_extents[2]],
                0.0,
            ),
            ColliderShape::Sphere => (
                helio_neural_fog_api::shape::SPHERE,
                [collider.radius.max(0.0), 0.0, 0.0],
                0.0,
            ),
            ColliderShape::Capsule => (
                helio_neural_fog_api::shape::CAPSULE,
                [collider.radius.max(0.0), collider.height.max(0.0), 0.0],
                axis_word(collider.axis),
            ),
            ColliderShape::Cylinder => (
                helio_neural_fog_api::shape::CYLINDER,
                [collider.radius.max(0.0), collider.height.max(0.0), 0.0],
                axis_word(collider.axis),
            ),
            ColliderShape::Cone => (
                helio_neural_fog_api::shape::CONE,
                [collider.radius.max(0.0), collider.height.max(0.0), 0.0],
                axis_word(collider.axis),
            ),
            // No compact SDF: an inert row until a kind grows one.
            ColliderShape::ConvexHull | ColliderShape::TriangleMesh => {
                return bytemuck::Zeroable::zeroed();
            }
        };
        Self {
            softness: FOG_OBSTACLE_EDGE_SOFTNESS,
            strength: FOG_OBSTACLE_STRENGTH,
            interacts: 1,
            kind,
            center: [collider.center[0], collider.center[1], collider.center[2], 0.0],
            dims,
            axis,
        }
    }
}

fn axis_word(axis: ColliderAxis) -> f32 {
    match axis {
        ColliderAxis::X => 0.0,
        ColliderAxis::Y => 1.0,
        ColliderAxis::Z => 2.0,
    }
}

impl ColliderComponent {
    /// Whether this collider displaces simulated fog: enabled, flagged, and
    /// not a trigger (a trigger reports overlaps instead of blocking).
    pub fn interacts_with_fog(&self) -> bool {
        self.enabled && self.fog_obstacle && !self.is_trigger
    }
}

fn fog_obstacle_dispatch(mirror: &GpuMirrorHandle, row: u32, data: *const (), is_new_insert: bool) {
    // SAFETY: SceneDB reaches this only through `ColliderComponent`'s own
    // `ComponentId`, with a pointer to a live value.
    let collider = unsafe { &*(data as *const ColliderComponent) };
    pulsar_scenedb::gpu::write_derived_row(
        mirror,
        row,
        &NeuralFogObstacleSourceRow::of(collider),
        is_new_insert,
    );
}

fn fog_obstacle_clear(mirror: &GpuMirrorHandle, row: u32) {
    pulsar_scenedb::gpu::clear_derived_row::<NeuralFogObstacleSourceRow>(mirror, row);
}

pulsar_scenedb::pulsar_reflection::inventory::submit! {
    pulsar_scenedb::gpu::GpuMirrorRegistration {
        component_id: pulsar_scenedb::component_id::<ColliderComponent>,
        dispatch: fog_obstacle_dispatch,
    }
}

pulsar_scenedb::pulsar_reflection::inventory::submit! {
    pulsar_scenedb::gpu::GpuClearRegistration {
        component_id: pulsar_scenedb::component_id::<ColliderComponent>,
        clear: fog_obstacle_clear,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_flagged_non_trigger_colliders_interact() {
        let mut collider = ColliderComponent::default();
        assert_eq!(
            NeuralFogObstacleSourceRow::of(&collider),
            bytemuck::Zeroable::zeroed()
        );
        collider.fog_obstacle = true;
        assert_ne!(NeuralFogObstacleSourceRow::of(&collider).interacts, 0);
        collider.is_trigger = true;
        assert_eq!(
            NeuralFogObstacleSourceRow::of(&collider),
            bytemuck::Zeroable::zeroed()
        );
    }

    /// The row and its buffer are neural fog's api's.
    #[test]
    fn the_row_is_neural_fogs_obstacle_source_row() {
        assert_eq!(
            std::mem::size_of::<NeuralFogObstacleSourceRow>() as u64,
            helio_neural_fog_api::NEURAL_FOG_OBSTACLE_SOURCE_ROW_BYTES
        );
        assert_eq!(
            NEURAL_FOG_OBSTACLE_SOURCES_BUFFER,
            "neural_fog_obstacle_sources"
        );
    }

    #[test]
    fn each_primitive_shape_encodes_its_kind_and_dimensions() {
        let mut collider = ColliderComponent::default();
        collider.fog_obstacle = true;
        collider.shape = ColliderShape::Box;
        collider.half_extents = [1.0, 2.0, 3.0];
        assert_eq!(NeuralFogObstacleSourceRow::of(&collider).dims, [1.0, 2.0, 3.0]);
        collider.shape = ColliderShape::Sphere;
        collider.radius = 1.5;
        let row = NeuralFogObstacleSourceRow::of(&collider);
        assert_eq!(row.kind, helio_neural_fog_api::shape::SPHERE);
        assert_eq!(row.dims, [1.5, 0.0, 0.0]);
        collider.shape = ColliderShape::Capsule;
        collider.axis = ColliderAxis::Z;
        let row = NeuralFogObstacleSourceRow::of(&collider);
        assert_eq!(row.kind, helio_neural_fog_api::shape::CAPSULE);
        assert_eq!(row.axis, 2.0);
        collider.shape = ColliderShape::TriangleMesh;
        assert_eq!(
            NeuralFogObstacleSourceRow::of(&collider),
            bytemuck::Zeroable::zeroed()
        );
    }
}