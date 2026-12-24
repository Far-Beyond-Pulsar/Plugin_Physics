//! The colliders as every effect reads them: the frame's collision source
//! contract (`helio_frame_api::collision`).
//!
//! The physics world is SceneDB: a hitbox is its `ColliderComponent` and its
//! owner object. SceneDB derives one [`CollisionSourceRow`] from the component
//! on every insert, write, removal and replay, keyed by the component
//! instance: the shape, its centre, which effects may use it (the
//! collider's effect flags) and its layers. Whatever effect reads colliders
//! (fluids today) places the rows meant for it at their owners with the
//! frame's placement, so physics names no consumer and a consumer names no
//! producer.
//!
//! The velocity words are the body's: while a body is awake, the collider
//! behavior's `after_steps` takes the velocity of each of its colliders'
//! centres from the simulation, and `write_back` writes those rows again on
//! the game thread ([`write_velocities`]); once the body sleeps or stops, its
//! rows are written once more with zero velocity. Static colliders and
//! sleeping bodies cost nothing. A component write between two runs derives
//! the row with zero velocity until the next run writes it again (at most one
//! frame).
//!
//! Mesh and convex-hull colliders have no compact shape in the contract yet:
//! they derive an inert row.

use pulsar_scenedb::gpu::GpuMirrorHandle;
use pulsar_scenedb::{Entity, World};
use pulsar_scenedb_derive::SceneStore;

use helio_frame_api::collision::{axis, shape};
pub use helio_frame_api::collision::{effects, CollisionSourceRow, COLLISION_SOURCES};

use super::{ColliderAxis, ColliderComponent, ColliderShape};

/// The contract's row as SceneDB mirrors it: the same words as
/// [`CollisionSourceRow`] (the derive needs its own type), written under
/// [`COLLISION_SOURCES`].
#[derive(SceneStore, bytemuck::Pod, bytemuck::Zeroable, Clone, Copy, Debug, PartialEq)]
#[repr(C)]
#[gpu(layout = packed, buffer = "collision_sources")]
pub struct ColliderSourceRow {
    #[gpu]
    pub effects: u32,
    #[gpu]
    pub layers: u32,
    #[gpu]
    pub kind: u32,
    #[gpu]
    pub axis: u32,
    #[gpu]
    pub center: [f32; 4],
    #[gpu]
    pub dims: [f32; 4],
    #[gpu]
    pub linear_velocity: [f32; 4],
    #[gpu]
    pub angular_velocity: [f32; 4],
}

// The mirrored row is the contract's: its key and its size.
const _: () = COLLISION_SOURCES.assert_producer::<ColliderSourceRow>("collision_sources");

impl From<CollisionSourceRow> for ColliderSourceRow {
    fn from(row: CollisionSourceRow) -> Self {
        bytemuck::cast(row)
    }
}

impl ColliderComponent {
    /// The effects that may use this collider ([`effects`]): none unless it
    /// is enabled and not a trigger (a trigger reports overlaps instead of
    /// blocking).
    pub fn effect_mask(&self) -> u32 {
        if !self.enabled || self.is_trigger {
            return 0;
        }
        let of = |affects: bool, bit: u32| if affects { bit } else { 0 };
        of(self.affects_fluids, effects::FLUIDS)
            | of(self.affects_particles, effects::POINT_SIMULATIONS)
    }

    /// The collider's source row with zero velocity, or an inert zeroed row
    /// when no effect may use it or its shape has no compact form.
    pub fn collision_source(&self) -> CollisionSourceRow {
        let effects = self.effect_mask();
        if effects == 0 {
            return CollisionSourceRow::default();
        }
        let size = |v: f32| v.max(0.0);
        let (kind, dims) = match self.shape {
            ColliderShape::Box => (shape::BOX, self.half_extents.map(size)),
            ColliderShape::Sphere => (shape::SPHERE, [size(self.radius), 0.0, 0.0]),
            ColliderShape::Capsule => (shape::CAPSULE, [size(self.radius), size(self.height), 0.0]),
            ColliderShape::Cylinder => {
                (shape::CYLINDER, [size(self.radius), size(self.height), 0.0])
            }
            ColliderShape::Cone => (shape::CONE, [size(self.radius), size(self.height), 0.0]),
            // No compact form in the contract yet.
            ColliderShape::ConvexHull | ColliderShape::TriangleMesh => {
                return CollisionSourceRow::default();
            }
        };
        CollisionSourceRow {
            effects,
            // No effect filters by layer, and the project's table is the
            // simulation's (`crate::groups`): no layer is claimed.
            layers: 0,
            kind,
            axis: match self.axis {
                ColliderAxis::X => axis::X,
                ColliderAxis::Y => axis::Y,
                ColliderAxis::Z => axis::Z,
            },
            center: [self.center[0], self.center[1], self.center[2], 0.0],
            dims: [dims[0], dims[1], dims[2], 0.0],
            linear_velocity: [0.0; 4],
            angular_velocity: [0.0; 4],
        }
    }
}

/// Writes the rows of the colliders in `moved` (instance, the velocity of
/// its shape's centre and its angular velocity) again with those
/// velocities. A collider that is gone, inert or has no GPU mirror is
/// skipped.
pub fn write_velocities(world: &World, moved: &[(Entity, [f32; 3], [f32; 3])]) {
    let Some(mirror) = world.gpu_mirror() else {
        return;
    };
    for &(instance, linear, angular) in moved {
        let Some(collider) = world.get::<ColliderComponent>(instance) else {
            continue;
        };
        let mut row = collider.collision_source();
        if row.effects == 0 {
            continue;
        }
        row.linear_velocity = [linear[0], linear[1], linear[2], 0.0];
        row.angular_velocity = [angular[0], angular[1], angular[2], 0.0];
        pulsar_scenedb::gpu::write_derived_row(
            mirror,
            instance.index(),
            &ColliderSourceRow::from(row),
            false,
        );
    }
}

fn dispatch(mirror: &GpuMirrorHandle, row: u32, data: *const (), is_new_insert: bool) {
    // SAFETY: SceneDB reaches this only through `ColliderComponent`'s own
    // `ComponentId`, with a pointer to a live value.
    let collider = unsafe { &*(data as *const ColliderComponent) };
    pulsar_scenedb::gpu::write_derived_row(
        mirror,
        row,
        &ColliderSourceRow::from(collider.collision_source()),
        is_new_insert,
    );
}

fn clear(mirror: &GpuMirrorHandle, row: u32) {
    pulsar_scenedb::gpu::clear_derived_row::<ColliderSourceRow>(mirror, row);
}

pulsar_scenedb::pulsar_reflection::inventory::submit! {
    pulsar_scenedb::gpu::GpuMirrorRegistration {
        component_id: pulsar_scenedb::component_id::<ColliderComponent>,
        dispatch,
    }
}

pulsar_scenedb::pulsar_reflection::inventory::submit! {
    pulsar_scenedb::gpu::GpuClearRegistration {
        component_id: pulsar_scenedb::component_id::<ColliderComponent>,
        clear,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fluid_collider() -> ColliderComponent {
        ColliderComponent {
            affects_fluids: true,
            affects_particles: false,
            ..ColliderComponent::default()
        }
    }

    #[test]
    fn only_enabled_flagged_non_trigger_colliders_are_sources() {
        let mut collider = ColliderComponent::default();
        // Particles choose to collide themselves, so every collider is there
        // for them; fluids are the collider's choice.
        assert_eq!(
            collider.collision_source().effects,
            effects::POINT_SIMULATIONS
        );
        collider.affects_fluids = true;
        assert_eq!(
            collider.collision_source().effects,
            effects::FLUIDS | effects::POINT_SIMULATIONS
        );
        collider.affects_particles = false;
        assert_eq!(collider.collision_source().effects, effects::FLUIDS);
        collider.is_trigger = true;
        assert_eq!(collider.collision_source(), CollisionSourceRow::default());
        collider.is_trigger = false;
        collider.enabled = false;
        assert_eq!(collider.collision_source(), CollisionSourceRow::default());
    }

    /// The mirrored row is the contract's, word for word.
    #[test]
    fn the_mirrored_row_is_the_contracts() {
        assert_eq!(
            std::mem::size_of::<ColliderSourceRow>() as u64,
            helio_frame_api::collision::SOURCE_ROW_BYTES
        );
        let row = CollisionSourceRow {
            effects: 1,
            layers: 2,
            kind: 3,
            axis: 4,
            center: [5.0, 6.0, 7.0, 0.0],
            dims: [8.0, 9.0, 10.0, 0.0],
            linear_velocity: [11.0, 12.0, 13.0, 0.0],
            angular_velocity: [14.0, 15.0, 16.0, 0.0],
        };
        let mirrored = ColliderSourceRow::from(row);
        assert_eq!(bytemuck::bytes_of(&mirrored), bytemuck::bytes_of(&row));
        assert_eq!(mirrored.kind, 3);
        assert_eq!(mirrored.linear_velocity, [11.0, 12.0, 13.0, 0.0]);
    }

    #[test]
    fn each_shape_derives_its_kind_dimensions_and_axis() {
        let mut collider = fluid_collider();
        collider.shape = ColliderShape::Box;
        collider.half_extents = [1.0, 2.0, 3.0];
        collider.center = [0.0, 1.0, 0.0];
        let row = collider.collision_source();
        assert_eq!((row.kind, row.dims), (shape::BOX, [1.0, 2.0, 3.0, 0.0]));
        assert_eq!(row.center, [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(row.linear_velocity, [0.0; 4]);

        collider.shape = ColliderShape::Sphere;
        collider.radius = 1.5;
        let row = collider.collision_source();
        assert_eq!((row.kind, row.dims), (shape::SPHERE, [1.5, 0.0, 0.0, 0.0]));

        collider.radius = 0.25;
        collider.height = 2.0;
        for (shape_kind, kind) in [
            (ColliderShape::Capsule, shape::CAPSULE),
            (ColliderShape::Cylinder, shape::CYLINDER),
            (ColliderShape::Cone, shape::CONE),
        ] {
            for (collider_axis, word) in [
                (ColliderAxis::X, axis::X),
                (ColliderAxis::Y, axis::Y),
                (ColliderAxis::Z, axis::Z),
            ] {
                collider.shape = shape_kind;
                collider.axis = collider_axis;
                let row = collider.collision_source();
                assert_eq!(row.kind, kind);
                assert_eq!(row.axis, word);
                assert_eq!(row.dims, [0.25, 2.0, 0.0, 0.0]);
            }
        }

        // Negative sizes clamp, as the simulation clamps them.
        collider.shape = ColliderShape::Box;
        collider.half_extents = [-1.0, 2.0, 3.0];
        assert_eq!(collider.collision_source().dims, [0.0, 2.0, 3.0, 0.0]);

        // No compact form: inert.
        for mesh in [ColliderShape::ConvexHull, ColliderShape::TriangleMesh] {
            collider.shape = mesh;
            assert_eq!(collider.collision_source(), CollisionSourceRow::default());
        }
    }

    /// Levels saved before the contract carry `fog_obstacle`; it reads as
    /// the fluids effect, the one effect it drove.
    #[test]
    fn a_saved_legacy_flag_reads_as_the_fluids_effect() {
        let saved = serde_json::json!({ "fog_obstacle": true, "shape": "Sphere", "radius": 2.0 });
        let collider: ColliderComponent = serde_json::from_value(saved).unwrap();
        assert!(collider.affects_fluids);
        assert_ne!(collider.collision_source().effects & effects::FLUIDS, 0);
        let unflagged: ColliderComponent =
            serde_json::from_value(serde_json::json!({ "fog_obstacle": false })).unwrap();
        assert!(!unflagged.affects_fluids);
        // It is saved under the new name only.
        let written = serde_json::to_value(&collider).unwrap();
        assert_eq!(written["affects_fluids"], true);
        assert!(written.get("fog_obstacle").is_none());
    }
}
