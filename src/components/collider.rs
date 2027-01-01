//! A collision shape on an object.
//!
//! The inspector edits a flat set of fields (a shape kind plus the dimensions
//! that kind uses); [`ColliderComponent::shape`] folds them into a
//! [`ColliderShapeData`], and [`physics_api::collider`] says where and how large
//! that is on its object.

use std::collections::{HashMap, HashSet};
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, PoisonError};

use engine_backend::scene::content::is_arriving;
use engine_class_derive::{engine_class, world_component};
use physics_api::collider::{Axis, ColliderShape as Placed, Description, Kind};
use physics_api::world::Shape;
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_solids::Placement;
use pulsar_world_registry::pulsar_scene_model::attachments::{enabled_components_of, owner_of};
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

use crate::assets::material::SurfaceType;
use crate::behavior::{
    read_rows_with, say_rejected, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched,
    WriteCtx,
};
use crate::carriers::{self, holder};
use crate::components::collider_asset;
use crate::components::collider_geometry::{self, Shown};
use crate::declare_events;
use crate::hierarchy::{place_of, Above, Hierarchy};
use crate::math::{array, quat_from_euler_degrees, vector, At, StableMap, StableSet};
use crate::sim::{ColliderInfo, Sim, SimContact};
use crate::space::Group;
use crate::surfaces::Surface;
use pulsar_events::contacts::ContactChange;

pulsar_world_registry::asset_path_type! {
    /// The mesh a convex hull or triangle mesh collider is made from.
    pub CollisionMeshPath, empty = "No mesh", extensions = ["mesh"]
}

pulsar_world_registry::asset_path_type! {
    /// A `.physmat` physics material.
    pub PhysicsMaterialPath, empty = "Engine defaults", extensions = ["physmat"]
}

/// The class name scripts and level files use.
pub const COLLIDER_CLASS_NAME: &str = "ColliderComponent";

/// Which shape a collider has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum ColliderShape {
    /// Axis-aligned in the owner's space; uses `half_extents`.
    #[default]
    Box,
    /// Uses `radius`.
    Sphere,
    /// Uses `radius`, `height` and `axis`.
    Capsule,
    /// Uses `radius`, `height` and `axis`.
    Cylinder,
    /// Uses `radius`, `height` and `axis`.
    Cone,
    /// Convex hull of the mesh at `mesh`; dynamic bodies can use it.
    ConvexHull,
    /// Exact triangles of the mesh at `mesh`; static and kinematic bodies only.
    TriangleMesh,
}

/// The axis a capsule, cylinder or cone runs along, in the owner's space.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum ColliderAxis {
    X,
    #[default]
    Y,
    Z,
}

/// A collider's shape with the dimensions that shape uses.
#[derive(Clone, Debug, PartialEq)]
pub enum ColliderShapeData {
    Box {
        half_extents: [f32; 3],
    },
    Sphere {
        radius: f32,
    },
    Capsule {
        radius: f32,
        height: f32,
        axis: ColliderAxis,
    },
    Cylinder {
        radius: f32,
        height: f32,
        axis: ColliderAxis,
    },
    Cone {
        radius: f32,
        height: f32,
        axis: ColliderAxis,
    },
    ConvexHull {
        mesh: String,
    },
    TriangleMesh {
        mesh: String,
    },
}

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
#[category("Shape", category_color = "#FF6B6B")]
#[category("Filtering", category_color = "#4ECDC4")]
#[category("Effects", category_color = "#A78BFA")]
#[serde(default)]
pub struct ColliderComponent {
    #[property(category = "Shape")]
    pub enabled: bool,
    #[property(category = "Shape")]
    pub shape: ColliderShape,
    /// Offset of the shape from the owner's origin, in the owner's space.
    #[property(category = "Shape")]
    pub center: [f32; 3],
    /// How the shape is turned about its own centre in the owner's space, in
    /// degrees about X, Y and Z, applied as a `Transform`'s rotation is: Z
    /// first, then X, then Y. `center` is not turned by it. Fluids and particles
    /// see a shape that is turned by other than right angles as the box around
    /// it.
    #[property(step = 0.1, category = "Shape")]
    pub rotation: [f32; 3],
    /// Box: half the size along each axis.
    #[property(min = 0.0, max = 100000.0, step = 0.01, category = "Shape")]
    pub half_extents: [f32; 3],
    /// Sphere, capsule, cylinder, cone.
    #[property(min = 0.0, max = 100000.0, step = 0.01, category = "Shape")]
    pub radius: f32,
    /// Capsule (cylindrical part), cylinder and cone: full length along `axis`.
    #[property(min = 0.0, max = 100000.0, step = 0.01, category = "Shape")]
    pub height: f32,
    #[property(category = "Shape")]
    pub axis: ColliderAxis,
    /// Convex hull and triangle mesh: leave empty to use the geometry the
    /// object shows, with everything under it in the hierarchy. A mesh named
    /// here is simulated instead, as large as the object's scale makes it.
    #[property(category = "Shape")]
    pub mesh: CollisionMeshPath,
    /// Box, sphere, capsule, cylinder and cone: the sizes and `center` are in
    /// the object's own units, so they grow and shrink with its scale, as the
    /// mesh it shows does. While off they are metres, whatever the scale. A
    /// round shape stays round on an uneven scale: it takes the larger one
    /// (`physics_api::collider::Placed::scaled`). Levels saved before the
    /// setting have it off.
    #[property(category = "Shape")]
    pub scale_with_object: bool,
    /// Reports overlaps instead of blocking.
    #[property(category = "Filtering")]
    pub is_trigger: bool,
    /// Fluids and participating media (smoke, mist, gases, liquids) flow
    /// around this collider and are pushed by it: it is published as a
    /// collision source for that effect (`helio_frame_api::collision`).
    /// Primitive shapes only; mesh and convex hull colliders publish none.
    /// Levels saved before it carry it as `fog_obstacle`.
    #[property(category = "Effects")]
    #[serde(alias = "fog_obstacle")]
    pub affects_fluids: bool,
    /// Particles that collide (an emitter's own choice) bounce off this
    /// collider: it is published as a collision source for simulations of
    /// points. Primitive shapes only, as above.
    #[property(category = "Effects")]
    pub affects_particles: bool,
    /// The `.physmat` it is made of: its friction, bounce and density, and
    /// the surface a ray reports. Empty: engine defaults.
    #[property(category = "Filtering")]
    pub physics_material: PhysicsMaterialPath,
    /// A layer of the project's collision layers (Project Settings, Physics),
    /// which decides what it collides with.
    #[property(category = "Filtering")]
    pub layer: String,
}

impl Default for ColliderComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            shape: ColliderShape::Box,
            center: [0.0; 3],
            rotation: [0.0; 3],
            half_extents: [0.5; 3],
            radius: 0.5,
            height: 1.0,
            axis: ColliderAxis::Y,
            mesh: CollisionMeshPath::default(),
            scale_with_object: false,
            is_trigger: false,
            affects_fluids: false,
            affects_particles: true,
            physics_material: PhysicsMaterialPath::default(),
            layer: "Default".into(),
        }
    }
}

impl ColliderComponent {
    /// The shape with its dimensions, negative sizes clamped to zero.
    pub fn shape(&self) -> ColliderShapeData {
        let size = |v: f32| v.max(0.0);
        let (radius, height, axis) = (size(self.radius), size(self.height), self.axis);
        match self.shape {
            ColliderShape::Box => ColliderShapeData::Box {
                half_extents: self.half_extents.map(size),
            },
            ColliderShape::Sphere => ColliderShapeData::Sphere { radius },
            ColliderShape::Capsule => ColliderShapeData::Capsule {
                radius,
                height,
                axis,
            },
            ColliderShape::Cylinder => ColliderShapeData::Cylinder {
                radius,
                height,
                axis,
            },
            ColliderShape::Cone => ColliderShapeData::Cone {
                radius,
                height,
                axis,
            },
            ColliderShape::ConvexHull => ColliderShapeData::ConvexHull {
                mesh: self.mesh.0.clone(),
            },
            ColliderShape::TriangleMesh => ColliderShapeData::TriangleMesh {
                mesh: self.mesh.0.clone(),
            },
        }
    }
}

#[world_component]
impl ColliderComponent {}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// This collider started touching `other`.
    pub const COLLISION_ENTER = (COLLIDER_CLASS_NAME, "collision_enter");
    /// This collider stopped touching `other`.
    pub const COLLISION_EXIT = (COLLIDER_CLASS_NAME, "collision_exit");
    /// `other` entered this trigger.
    pub const TRIGGER_ENTER = (COLLIDER_CLASS_NAME, "trigger_enter");
    /// `other` left this trigger.
    pub const TRIGGER_EXIT = (COLLIDER_CLASS_NAME, "trigger_exit");
}

impl ColliderComponent {
    /// Hash of everything that decides the Rapier shape; a change rebuilds it.
    /// Its layer and material are set on the collider it has. `scale` is the
    /// object's, for a shape that takes it.
    fn signature(&self, scale: [f32; 3]) -> u64 {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        match self.shape() {
            ColliderShapeData::Box { half_extents } => {
                0u8.hash(&mut h);
                half_extents.map(f32::to_bits).hash(&mut h);
            }
            ColliderShapeData::Sphere { radius } => {
                1u8.hash(&mut h);
                radius.to_bits().hash(&mut h);
            }
            ColliderShapeData::Capsule {
                radius,
                height,
                axis,
            } => {
                2u8.hash(&mut h);
                (radius.to_bits(), height.to_bits(), axis as u8).hash(&mut h);
            }
            ColliderShapeData::Cylinder {
                radius,
                height,
                axis,
            } => {
                3u8.hash(&mut h);
                (radius.to_bits(), height.to_bits(), axis as u8).hash(&mut h);
            }
            ColliderShapeData::Cone {
                radius,
                height,
                axis,
            } => {
                4u8.hash(&mut h);
                (radius.to_bits(), height.to_bits(), axis as u8).hash(&mut h);
            }
            ColliderShapeData::ConvexHull { mesh } | ColliderShapeData::TriangleMesh { mesh } => {
                5u8.hash(&mut h);
                (self.shape == ColliderShape::ConvexHull).hash(&mut h);
                mesh.hash(&mut h);
            }
        }
        if self.takes_scale() {
            scale.map(f32::to_bits).hash(&mut h);
        }
        self.center.map(f32::to_bits).hash(&mut h);
        self.rotation.map(f32::to_bits).hash(&mut h);
        self.is_trigger.hash(&mut h);
        h.finish()
    }

    /// What others read of it (`physics_api::collider`).
    pub fn description(&self) -> Description {
        Description {
            enabled: self.enabled,
            shape: match self.shape {
                ColliderShape::Box => Kind::Box,
                ColliderShape::Sphere => Kind::Sphere,
                ColliderShape::Capsule => Kind::Capsule,
                ColliderShape::Cylinder => Kind::Cylinder,
                ColliderShape::Cone => Kind::Cone,
                ColliderShape::ConvexHull => Kind::ConvexHull,
                ColliderShape::TriangleMesh => Kind::TriangleMesh,
            },
            center: self.center,
            rotation: self.rotation,
            half_extents: self.half_extents,
            radius: self.radius,
            height: self.height,
            axis: match self.axis {
                ColliderAxis::X => Axis::X,
                ColliderAxis::Y => Axis::Y,
                ColliderAxis::Z => Axis::Z,
            },
            mesh: self.mesh.0.clone(),
            is_trigger: self.is_trigger,
            scale_with_object: self.scale_with_object,
        }
    }

    /// Whether its shape has sizes of its own, and is not made from a mesh.
    fn is_simple(&self) -> bool {
        !matches!(
            self.shape,
            ColliderShape::ConvexHull | ColliderShape::TriangleMesh
        )
    }

    /// Whether another scale of its object is another shape. One made from the
    /// geometry its object shows is only read again when the collider changes.
    fn takes_scale(&self) -> bool {
        if self.is_simple() {
            self.scale_with_object
        } else {
            !self.mesh.is_empty()
        }
    }

    /// Whether the shape is made from the geometry of the object itself.
    pub(crate) fn uses_own_geometry(&self) -> bool {
        !self.is_simple() && self.mesh.is_empty()
    }

    /// The collider and its pose in its owner's space. `geometry` is the
    /// object's own, for a shape that [uses it](Self::uses_own_geometry), and
    /// `scale` the object's, for one that [takes it](Self::takes_scale).
    /// `None` when there is nothing to simulate.
    fn builder(
        &self,
        geometry: Option<&Shown>,
        scale: [f32; 3],
    ) -> Option<(ColliderBuilder, Pose)> {
        let placed = self.description().placed(scale)?;
        let turn = placed.rotation;
        let local = Pose::from_parts(
            vector(placed.position.to_array()),
            Rotation::from_xyzw(turn.x, turn.y, turn.z, turn.w),
        );
        let builder = match placed.shape {
            Placed::Is(Shape::Box { half_extents: half }) => {
                ColliderBuilder::cuboid(half.x, half.y, half.z)
            }
            Placed::Is(Shape::Sphere { radius }) => ColliderBuilder::ball(radius),
            Placed::Is(Shape::Capsule { radius, height }) => {
                ColliderBuilder::capsule_y(height * 0.5, radius)
            }
            Placed::Is(Shape::Cylinder { radius, height }) => {
                ColliderBuilder::cylinder(height * 0.5, radius)
            }
            Placed::Is(Shape::Cone { radius, height }) => {
                ColliderBuilder::cone(height * 0.5, radius)
            }
            Placed::File { hull } => {
                ColliderBuilder::new(collider_asset::shape(&self.mesh.0, hull, scale)?)
            }
            Placed::Shown { hull: true } => {
                let points: Vec<_> = geometry?
                    .geometry()
                    .vertices
                    .iter()
                    .map(|&v| vector(v))
                    .collect();
                let Some(hull) = ColliderBuilder::convex_hull(&points) else {
                    tracing::warn!("convex hull collider: the geometry encloses no volume");
                    return None;
                };
                hull
            }
            Placed::Shown { hull: false } => {
                let started = std::time::Instant::now();
                let geometry = geometry?.geometry();
                if geometry.triangles.is_empty() {
                    tracing::warn!("triangle mesh collider: what the object shows has no surface");
                    return None;
                }
                let vertices = geometry.vertices.iter().map(|&v| vector(v)).collect();
                // Neighbouring triangles are told apart from real edges, so a
                // character does not catch on the seam between two of them.
                match ColliderBuilder::trimesh_with_flags(
                    vertices,
                    geometry.triangles.clone(),
                    TriMeshFlags::FIX_INTERNAL_EDGES,
                ) {
                    Ok(mesh) => {
                        tracing::info!(
                            target: "physics_plugin::collider",
                            triangles = geometry.triangles.len(),
                            milliseconds = started.elapsed().as_millis() as u64,
                            "triangle mesh collider built"
                        );
                        mesh
                    }
                    Err(error) => {
                        tracing::warn!("triangle mesh collider: {error}");
                        return None;
                    }
                }
            }
        };
        // A trigger also hears kinematic things (a character's capsule)
        // when it is itself fixed or kinematic: Rapier skips those pairs by
        // default, as there is no contact to solve, but entering is an event.
        let collision_types = if self.is_trigger {
            ActiveCollisionTypes::default()
                | ActiveCollisionTypes::KINEMATIC_FIXED
                | ActiveCollisionTypes::KINEMATIC_KINEMATIC
        } else {
            ActiveCollisionTypes::default()
        };
        let builder = builder
            .sensor(self.is_trigger)
            .active_collision_types(collision_types)
            .active_events(ActiveEvents::COLLISION_EVENTS);
        Some((builder, local))
    }
}

/// What the simulation thread remembers about one collider component.
struct Tracked {
    handle: ColliderHandle,
    owner: Entity,
    signature: u64,
    /// The body it is attached to, if any.
    parent: Option<RigidBodyHandle>,
    /// The collider's pose in its owner's space.
    local: Pose,
    /// Where its owner is on `parent`: elsewhere when that is the body of
    /// something above it.
    seat: Pose,
    /// What its owner is under, the nearest first.
    above: Vec<Above>,
    /// Its object while the collider is not attached to a body.
    at: At,
    /// The layer and the material it names.
    layer: String,
    material: String,
    /// Whether an effect may use it: its velocity is published while its
    /// body moves (`super::collision_source`).
    publishes: bool,
}

#[derive(Default)]
struct State {
    colliders: StableMap<Entity, Tracked>,
    /// Publishing colliders whose last published velocity was not zero,
    /// with that velocity (a row is written again only when it changes).
    moving: StableMap<ColliderHandle, ([f32; 3], [f32; 3])>,
}

/// Whether any enabled collider is made from its object's own geometry.
pub fn any_uses_own_geometry(world: &World) -> bool {
    world
        .query::<&ColliderComponent>()
        .any(|(_, collider)| collider.enabled && collider.uses_own_geometry())
}

/// Whether `object` has an enabled collider made from its own geometry.
pub fn is_made_of_shown(world: &World, object: Entity) -> bool {
    enabled_components_of::<ColliderComponent>(world, object)
        .iter()
        .any(|(_, collider)| collider.enabled && collider.uses_own_geometry())
}

/// What the simulation is told about one collider.
#[derive(Clone)]
struct Input {
    cfg: ColliderComponent,
    /// The object's own geometry, when the shape uses it, the row was read
    /// because the collider itself changed and all of it is loaded.
    geometry: Option<Arc<Shown>>,
    /// What its object is under, the nearest first.
    above: Vec<Above>,
}

/// What the simulation is told of the colliders in a frame.
struct News {
    rows: Option<Rows<Input>>,
    /// The objects above colliders that something moves, and those that carry
    /// none any more ([`crate::carriers::show`]).
    carriers: Vec<(Entity, Placement)>,
    dropped: Vec<Entity>,
}

/// The colliders that are to be made of what their objects show, while that is
/// still loading.
#[derive(Default)]
struct Arriving(Mutex<StableSet<Entity>>);

/// Those of a world that can be made by now.
fn arrived(world: &World) -> Vec<Entity> {
    let arriving = world.extension::<Arriving>();
    let mut arriving = arriving.0.lock().unwrap_or_else(PoisonError::into_inner);
    let mut arrived = Vec::new();
    arriving.retain(|&instance| {
        let Some(owner) = owner_of(world, instance) else {
            return false;
        };
        let waits = is_arriving(world, owner);
        if !waits {
            arrived.push(instance);
        }
        waits
    });
    arrived
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let hierarchy = world.extension::<Mutex<Hierarchy>>();
    let mut hierarchy = hierarchy.lock().unwrap_or_else(PoisonError::into_inner);
    let mut moves = hierarchy.follow(world, touched);
    moves.reread.extend(touched.moved);
    let touched = Touched {
        changed: [touched.changed.as_slice(), &arrived(world)].concat(),
        removed: touched.removed.clone(),
        moved: &moves.reread,
        ..*touched
    };
    let rows = read_rows(world, &touched, &mut hierarchy);
    let (carriers, dropped) = (moves.carriers, moves.dropped);
    if rows.is_none() && carriers.is_empty() && dropped.is_empty() {
        return None;
    }
    Some(Box::new(News {
        rows,
        carriers,
        dropped,
    }))
}

fn read_rows(
    world: &mut World,
    touched: &Touched,
    hierarchy: &mut Hierarchy,
) -> Option<Rows<Input>> {
    let mut rows = read_rows_with(
        world,
        touched,
        component_id::<ColliderComponent>(),
        |world, instance| {
            let cfg = world.get::<ColliderComponent>(instance)?;
            cfg.enabled.then(|| Input {
                cfg: cfg.clone(),
                geometry: None,
                above: Vec::new(),
            })
        },
    )?;
    for &instance in &rows.remove {
        hierarchy.forget(instance);
    }
    for row in &mut rows.upsert {
        if let Some((place, above)) = place_of(world, row.owner) {
            row.transform = place;
            row.cfg.above = above;
        }
        hierarchy.note(row.instance, row.owner, &row.cfg.above);
    }
    // After it is noted, so that moving what it is under reads it again.
    rows.reject_unplaceable(world);
    rows.upsert.retain(|row| {
        let finite = row.cfg.cfg.description().is_finite();
        if !finite {
            say_rejected(
                world,
                row.owner,
                "a collider size, center or rotation is not finite",
            );
        }
        finite
    });
    // Only for a collider that is new or edited: a moved one keeps the shape it
    // has.
    let changed: HashSet<Entity> = touched.changed.iter().copied().collect();
    let arriving = world.extension::<Arriving>();
    let mut arriving = arriving.0.lock().unwrap_or_else(PoisonError::into_inner);
    let owners: HashMap<Entity, glam::DMat4> = rows
        .upsert
        .iter()
        .filter(|row| row.cfg.cfg.uses_own_geometry())
        .filter(|row| rows.replace || changed.contains(&row.instance))
        .filter(|row| {
            let waits = is_arriving(world, row.owner);
            if waits {
                arriving.insert(row.instance);
            }
            !waits
        })
        .map(|row| {
            // The inverse of the pose the simulation places the collider with.
            let [x, y, z, w] = quat_from_euler_degrees(row.transform.rotation).map(f64::from);
            let placed = glam::DMat4::from_rotation_translation(
                glam::DQuat::from_xyzw(x, y, z, w).normalize(),
                glam::DVec3::from_array(row.transform.position),
            );
            (row.owner, placed.inverse())
        })
        .collect();
    if !owners.is_empty() {
        profiling::profile_scope!("Physics::ColliderGeometry");
        let gathered: HashMap<Entity, Arc<Shown>> =
            collider_geometry::gather(world, &owners, |object| is_made_of_shown(world, object))
                .into_iter()
                .map(|(owner, shown)| (owner, Arc::new(shown)))
                .collect();
        for row in &mut rows.upsert {
            if owners.contains_key(&row.owner) && row.cfg.cfg.uses_own_geometry() {
                row.cfg.geometry = gathered.get(&row.owner).cloned();
                if row.cfg.geometry.is_none() {
                    tracing::warn!(
                        "mesh collider: the object and the objects under it show no geometry"
                    );
                }
            }
        }
    }
    Some(rows)
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(t) = state.colliders.remove(&instance) {
        sim.forget_info(t.handle);
        sim.colliders
            .remove(t.handle, &mut sim.islands, &mut sim.bodies, true);
    }
}

fn place(sim: &mut Sim, t: &Tracked) {
    if let Some(collider) = sim.colliders.get_mut(t.handle) {
        if let Some(parent) = t.parent {
            collider.set_position_wrt_parent(t.seat * t.local);
            // At once: ground is asked for where it is before the next step.
            if let Some(body) = sim.bodies.get(parent) {
                collider.set_position(*body.position() * t.seat * t.local);
            }
        } else {
            let (group, at) = match sim.grids.seat(t.owner) {
                Some((group, base)) => (group, base.then(&t.local)),
                None => {
                    let at = t.at.then(&t.local);
                    let now = Group::of(collider.user_data);
                    let group = if now.is_grid() {
                        sim.space.group_at(at.position)
                    } else {
                        sim.space.moved(now, at.position)
                    };
                    (group, at)
                }
            };
            collider.set_position(sim.space.pose(group, &at));
            crate::space::dress(collider, group);
        }
    }
}

/// Put the colliders that are on no body into the grid their object is under,
/// and those that are under none any more out of it.
pub(crate) fn rehome(sim: &mut Sim) {
    sim.with_state::<State, _>(|state, sim| {
        for t in state.colliders.values_mut() {
            hang(sim, t, false);
            if t.parent.is_some() {
                continue;
            }
            let Some(collider) = sim.colliders.get(t.handle) else {
                continue;
            };
            let (group, pose) = (Group::of(collider.user_data), *collider.position());
            if sim.grids.seat(t.owner).is_some() {
                place(sim, t);
            } else if group.is_grid() {
                t.at = sim.space.at(group, &pose).then(&t.local.inverse());
                place(sim, t);
            }
        }
    });
}

/// Give the collider to the body that takes it along now, if that is another
/// one than before. It stays where it is in the world; `told`: it goes where
/// its object was said to be.
fn hang(sim: &mut Sim, t: &mut Tracked, told: bool) {
    let holder = holder(sim, t.owner, &t.above);
    let (parent, seat) = holder.map_or((None, Pose::IDENTITY), |(body, seat)| (Some(body), seat));
    if parent == t.parent {
        t.seat = seat;
        return;
    }
    if parent.is_none() && !told {
        if let Some(c) = sim.colliders.get(t.handle) {
            let at = sim.space.at(Group::of(c.user_data), c.position());
            t.at = at.then(&t.local.inverse());
        }
    }
    sim.colliders.set_parent(t.handle, parent, &mut sim.bodies);
    (t.parent, t.seat) = (parent, seat);
    place(sim, t);
}

/// Put the collider on its layer and make it of its material.
fn dress(sim: &mut Sim, t: &Tracked) {
    let surface = sim.surfaces.get(&t.material).unwrap_or_else(|error| {
        sim.problems.material(&t.material, &error);
        Surface::default()
    });
    if !sim.layers.knows(&t.layer) {
        sim.problems.layer(&t.layer, sim.layers.on());
    }
    let groups = sim.layers.groups(&t.layer);
    if let Some(collider) = sim.colliders.get_mut(t.handle) {
        collider.set_collision_groups(groups);
        surface.apply(collider);
    }
    if let Some(info) = sim.collider_info.get_mut(&t.handle) {
        info.surface = surface.kind;
    }
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(news) = part.downcast::<News>() else {
        return;
    };
    carriers::show(sim, news.carriers, news.dropped);
    let Some(rows) = news.rows else {
        return;
    };
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: HashSet<Entity> = rows.upsert.iter().map(|r| r.instance).collect();
            let stale: Vec<Entity> = state
                .colliders
                .keys()
                .filter(|i| !live.contains(i))
                .copied()
                .collect();
            for instance in stale {
                forget(state, sim, instance);
            }
        }
        for instance in rows.remove {
            forget(state, sim, instance);
        }
        for row in rows.upsert {
            upsert(state, sim, row);
        }
    });
}

fn upsert(state: &mut State, sim: &mut Sim, row: Row<Input>) {
    let Input {
        cfg,
        geometry,
        above,
    } = &row.cfg;
    let signature = cfg.signature(row.transform.scale);
    let at = At::of(&row.transform);
    if let Some(t) = state.colliders.get_mut(&row.instance) {
        t.publishes = publishes(cfg);
        if t.signature == signature {
            if row.moved {
                t.at = at;
                t.above.clone_from(above);
                hang(sim, t, true);
                place(sim, t);
            }
            if t.layer != cfg.layer || t.material != cfg.physics_material.0 {
                t.layer.clone_from(&cfg.layer);
                t.material.clone_from(&cfg.physics_material.0);
                dress(sim, t);
            }
            return;
        }
        forget(state, sim, row.instance);
    }
    let scale = row.transform.scale;
    let Some((builder, local)) = cfg.builder(geometry.as_deref(), scale) else {
        return;
    };
    let holder = holder(sim, row.owner, above);
    let (parent, seat) = holder.map_or((None, Pose::IDENTITY), |(body, seat)| (Some(body), seat));
    let handle = match parent {
        Some(body) => sim.colliders.insert_with_parent(
            builder.position(seat * local).build(),
            body,
            &mut sim.bodies,
        ),
        None => {
            let (group, at) = match sim.grids.seat(row.owner) {
                Some((group, base)) => (group, base.then(&local)),
                None => {
                    let at = at.then(&local);
                    (sim.space.group_at(at.position), at)
                }
            };
            let builder = builder.position(sim.space.pose(group, &at));
            sim.colliders.insert(builder.build(), group)
        }
    };
    sim.collider_info.insert(
        handle,
        ColliderInfo {
            instance: row.instance,
            owner: row.owner,
            sensor: cfg.is_trigger,
            surface: SurfaceType::Default,
        },
    );
    let tracked = Tracked {
        handle,
        owner: row.owner,
        signature,
        parent,
        local,
        seat,
        above: above.clone(),
        at,
        layer: cfg.layer.clone(),
        material: cfg.physics_material.0.clone(),
        publishes: publishes(cfg),
    };
    dress(sim, &tracked);
    state.colliders.insert(row.instance, tracked);
}

/// Colliders follow their object's body, or that of what it is under: when one
/// appears or goes away, attach to it or stand free where it left them. When the project's layers
/// or materials were read again, they all take them again.
fn settle(sim: &mut Sim) {
    if sim.refresh {
        sim.with_state::<State, _>(|state, sim| {
            state.colliders.values().for_each(|t| dress(sim, t));
        });
    }
    if sim.dirty.is_empty() {
        return;
    }
    sim.with_state::<State, _>(|state, sim| {
        for t in state.colliders.values_mut() {
            let above = t.above.iter().map(|one| one.object);
            if std::iter::once(t.owner)
                .chain(above)
                .any(|object| sim.dirty.contains(&object))
            {
                hang(sim, t, false);
            }
        }
    });
}

/// Turn Rapier's contact and sensor events into physics events, and into the
/// contacts behind the engine's `BeginOverlap`, `EndOverlap` and `Hit`.
fn after_steps(sim: &mut Sim, _seconds: f32, out: &mut Output) {
    for contact in sim.take_contacts() {
        let (first, second) = match &contact {
            SimContact::Event(event) => (event.collider1(), event.collider2()),
            SimContact::Hit { a, b, .. } => (*a, *b),
        };
        let info = |handle: ColliderHandle| {
            sim.collider_info
                .get(&handle)
                .or_else(|| sim.gone.get(&handle))
                .copied()
        };
        let (Some(a), Some(b)) = (info(first), info(second)) else {
            continue;
        };
        if a.owner == b.owner {
            continue;
        }
        let (owner_a, owner_b) = (a.owner.bits(), b.owner.bits());
        let event = match contact {
            SimContact::Hit { impact, .. } => {
                out.contacts.push(ContactChange::Hit {
                    a: owner_a,
                    b: owner_b,
                    impact,
                });
                continue;
            }
            SimContact::Event(event) => event,
        };
        let started = event.started();
        if a.sensor || b.sensor {
            out.contacts.push(if started {
                ContactChange::OverlapBegan {
                    a: owner_a,
                    b: owner_b,
                }
            } else {
                ContactChange::OverlapEnded {
                    a: owner_a,
                    b: owner_b,
                    removed: event.removed(),
                }
            });
        } else if !started {
            out.contacts.push(ContactChange::TouchEnded {
                a: owner_a,
                b: owner_b,
            });
        }
        if a.sensor || b.sensor {
            // The trigger's owner hears about whoever entered it.
            for (trigger, visitor) in [(a, b), (b, a)] {
                if trigger.sensor {
                    out.events.push(PhysEvent {
                        spec: if started { TRIGGER_ENTER } else { TRIGGER_EXIT },
                        owner: trigger.owner,
                        component: trigger.instance,
                        other: Some(visitor.owner),
                    });
                }
            }
        } else {
            for (this, other) in [(a, b), (b, a)] {
                out.events.push(PhysEvent {
                    spec: if started {
                        COLLISION_ENTER
                    } else {
                        COLLISION_EXIT
                    },
                    owner: this.owner,
                    component: this.instance,
                    other: Some(other.owner),
                });
            }
        }
    }
    sim.gone.clear();
    if let Some(moved) = collect_velocities(sim) {
        out.batches.push((NAME, Box::new(moved)));
    }
}

/// Whether an effect may use the collider, so its velocity is published. No
/// effect runs where nothing draws.
fn publishes(cfg: &ColliderComponent) -> bool {
    #[cfg(feature = "gpu")]
    return cfg.effect_mask() != 0;
    #[cfg(not(feature = "gpu"))]
    {
        let _ = cfg;
        false
    }
}

/// One publishing collider's velocities: its instance, the velocity of its
/// shape's centre and its body's angular velocity (world axes).
type Moved = Vec<(Entity, [f32; 3], [f32; 3])>;

/// The velocities of the publishing colliders on awake bodies that changed
/// since the last run, and a zero for each that moved last run and no longer
/// does; `None` when nothing changed. Walks only the awake bodies: static
/// colliders and sleeping bodies cost nothing.
fn collect_velocities(sim: &mut Sim) -> Option<Moved> {
    sim.with_state::<State, _>(|state, sim| {
        let mut moved = Moved::new();
        let mut moving = StableMap::default();
        for handle in sim.islands.active_bodies() {
            let Some(body) = sim.bodies.get(handle) else {
                continue;
            };
            let group = Group::of(body.user_data);
            let angular = array(sim.space.out_axes(group, body.angvel()));
            for &collider in body.colliders() {
                let Some(info) = sim.collider_info.get(&collider) else {
                    continue;
                };
                if !state
                    .colliders
                    .get(&info.instance)
                    .is_some_and(|t| t.publishes && t.handle == collider)
                {
                    continue;
                }
                let Some(placed) = sim.colliders.get(collider) else {
                    continue;
                };
                let at = body.velocity_at_point(placed.position().translation);
                let linear = array(sim.space.out_axes(group, at));
                if linear == [0.0; 3] && angular == [0.0; 3] {
                    continue;
                }
                moving.insert(collider, (linear, angular));
                if state.moving.get(&collider) != Some(&(linear, angular)) {
                    moved.push((info.instance, linear, angular));
                }
            }
        }
        // Rows that stopped (their body slept or came to rest) are written
        // once more, still.
        for stopped in state.moving.keys().filter(|c| !moving.contains_key(*c)) {
            if let Some(info) = sim.collider_info.get(stopped) {
                moved.push((info.instance, [0.0; 3], [0.0; 3]));
            }
        }
        state.moving = moving;
        (!moved.is_empty()).then_some(moved)
    })
}

/// Game thread: write the moved colliders' source rows with their
/// velocities.
#[cfg(feature = "gpu")]
fn write_back(world: &mut World, batch: Part, _ctx: &mut WriteCtx) {
    let Ok(moved) = batch.downcast::<Moved>() else {
        return;
    };
    super::collision_source::write_velocities(world, &moved);
}

/// No renderer, no rows: no collider publishes ([`publishes`]).
#[cfg(not(feature = "gpu"))]
fn write_back(_world: &mut World, _batch: Part, _ctx: &mut WriteCtx) {}

const NAME: &str = "collider";

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        order: 10,
        component: component_id::<ColliderComponent>,
        read,
        apply,
        settle: Some(settle),
        before_step: None,
        after_steps: Some(after_steps),
        every_run: None,
        write_back: Some(write_back),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::pose;

    /// A ball collider on a fresh body moving at `linvel` without gravity,
    /// tracked as the behavior tracks it; its instance entity.
    fn moving_ball(
        sim: &mut Sim,
        world: &mut World,
        at: [f32; 3],
        linvel: [f32; 3],
        publishes: bool,
    ) -> (Entity, RigidBodyHandle) {
        let (owner, instance) = (world.spawn(), world.spawn());
        let body = sim.insert_body(
            owner,
            &At::upright(at.map(f64::from)),
            RigidBodyBuilder::dynamic()
                .gravity_scale(0.0)
                .linvel(vector(linvel))
                .angvel(vector([0.0, 1.0, 0.0]))
                .build(),
        );
        let local = pose([0.0, 1.0, 0.0], [0.0; 3]);
        let handle = sim.colliders.insert_with_parent(
            ColliderBuilder::ball(0.5).position(local).build(),
            body,
            &mut sim.bodies,
        );
        sim.collider_info.insert(
            handle,
            ColliderInfo {
                instance,
                owner,
                sensor: false,
                surface: SurfaceType::Default,
            },
        );
        sim.with_state::<State, _>(|state, _| {
            state.colliders.insert(
                instance,
                Tracked {
                    handle,
                    owner,
                    signature: 0,
                    parent: Some(body),
                    seat: Pose::IDENTITY,
                    above: Vec::new(),
                    local,
                    at: At::of(&Default::default()),
                    layer: String::new(),
                    material: String::new(),
                    publishes,
                },
            );
        });
        (instance, body)
    }

    /// A collider edited on its body is there at once: ground is asked for
    /// around it before the next step.
    #[test]
    fn an_edited_collider_is_in_its_new_place_before_a_step() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let (instance, body) = moving_ball(&mut sim, &mut world, [5.0; 3], [0.0; 3], false);
        sim.run(Vec::new(), 1.0 / 60.0);
        sim.with_state::<State, _>(|state, sim| {
            let t = state.colliders.get_mut(&instance).unwrap();
            t.local = pose([0.0, -20.0, 0.0], [0.0; 3]);
            place(sim, t);
        });
        let mover = crate::ground::Mover::of(&sim, body).unwrap();
        assert!(
            (mover.bounds.min.y + 15.5).abs() < 0.01,
            "{:?}",
            mover.bounds
        );
    }

    fn moved(out: &Output) -> Option<&Moved> {
        out.batches
            .iter()
            .find(|(name, _)| *name == NAME)
            .and_then(|(_, part)| part.downcast_ref::<Moved>())
    }

    /// While a body is awake its publishing colliders report their centres'
    /// velocity; once it sleeps they report zero once, then nothing. A
    /// collider no effect uses reports nothing.
    #[test]
    fn a_moving_bodys_collider_publishes_its_velocity_until_it_sleeps() {
        let mut sim = Sim::default();
        let mut world = World::new();
        let (ball, body) = moving_ball(&mut sim, &mut world, [0.0; 3], [2.0, 0.0, 0.0], true);
        let (quiet, _) = moving_ball(
            &mut sim,
            &mut world,
            [20.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            false,
        );

        let out = sim.run(Vec::new(), 1.0 / 30.0);
        let rows = moved(&out).expect("the awake body's collider moved");
        assert_eq!(rows.len(), 1, "{rows:?}");
        let (instance, linear, angular) = rows[0];
        assert_eq!(instance, ball);
        assert!(
            (linear[0] - 2.0).abs() < 1e-3 && linear[1].abs() < 1e-3,
            "{linear:?}"
        );
        assert!((angular[1] - 1.0).abs() < 1e-3, "{angular:?}");
        assert!(rows.iter().all(|(i, ..)| *i != quiet));

        sim.bodies.get_mut(body).unwrap().sleep();
        let out = sim.run(Vec::new(), 1.0 / 30.0);
        assert_eq!(
            moved(&out).map(|rows| rows.as_slice()),
            Some(&[(ball, [0.0; 3], [0.0; 3])][..]),
            "the sleeping body's collider is written still, once"
        );
        let out = sim.run(Vec::new(), 1.0 / 30.0);
        assert!(moved(&out).is_none(), "nothing more while it sleeps");
    }

    /// Names that mean nothing are reported, once, and the collider is as if
    /// they were not there.
    #[test]
    fn a_missing_layer_and_material_are_problems() {
        let mut sim = Sim::default();
        let mut world = World::new();
        let (ball, _) = moving_ball(&mut sim, &mut world, [0.0; 3], [0.0; 3], false);
        let named = |sim: &mut Sim, layer: &str, material: &str| {
            sim.with_state::<State, _>(|state, sim| {
                let t = state.colliders.get_mut(&ball).unwrap();
                (t.layer, t.material) = (layer.into(), material.into());
                dress(sim, t);
                let collider = sim.colliders.get(t.handle).unwrap();
                (collider.collision_groups(), collider.friction())
            })
        };
        let plain = named(&mut sim, "", "");
        assert!(sim.problems.keys().is_empty());
        // No table: nothing is filtered, and naming a layer has no effect.
        assert_eq!(named(&mut sim, "Player", "no.physmat"), plain);
        assert_eq!(sim.problems.keys(), ["layer/Player", "material/no.physmat"]);

        sim.problems.clear();
        sim.layers = (&crate::groups::tests::table()).into();
        let default = named(&mut sim, "Default", "");
        assert_eq!(named(&mut sim, "Plyaer", ""), default);
        assert_ne!(named(&mut sim, "Player", ""), default);
        assert_eq!(sim.problems.keys(), ["layer/Plyaer"]);
    }

    #[test]
    fn shape_uses_only_the_fields_of_its_kind() {
        let mut c = ColliderComponent::default();
        assert_eq!(
            c.shape(),
            ColliderShapeData::Box {
                half_extents: [0.5; 3]
            }
        );
        c.shape = ColliderShape::Capsule;
        c.axis = ColliderAxis::Z;
        assert_eq!(
            c.shape(),
            ColliderShapeData::Capsule {
                radius: 0.5,
                height: 1.0,
                axis: ColliderAxis::Z
            }
        );
        c.shape = ColliderShape::ConvexHull;
        c.mesh = "meshes/rock.mesh".into();
        assert_eq!(
            c.shape(),
            ColliderShapeData::ConvexHull {
                mesh: "meshes/rock.mesh".into()
            }
        );
    }

    /// Every kind is turned about its own centre, which stays where it is; and
    /// others read of the saved class what the simulation makes of it.
    #[test]
    fn every_shape_is_turned_and_read_as_it_is_simulated() {
        use physics_api::collider;
        use ColliderShape::*;
        for shape in [
            Box,
            Sphere,
            Capsule,
            Cylinder,
            Cone,
            ConvexHull,
            TriangleMesh,
        ] {
            for axis in [ColliderAxis::X, ColliderAxis::Y, ColliderAxis::Z] {
                let mut c = ColliderComponent::default();
                (c.shape, c.axis) = (shape, axis);
                (c.center, c.half_extents) = ([1.0, -2.0, 3.0], [0.1, 0.2, 0.3]);
                (c.radius, c.height, c.is_trigger) = (0.4, 5.0, true);
                let turn = |c: &ColliderComponent| {
                    let turn = c.description().placed([1.0; 3]).unwrap().rotation;
                    Rotation::from_xyzw(turn.x, turn.y, turn.z, turn.w)
                };
                let straight = turn(&c);
                let before = c.signature([1.0; 3]);
                c.rotation = [20.0, -70.0, 35.0];
                assert_ne!(
                    c.signature([1.0; 3]),
                    before,
                    "{shape:?}: a turn makes it again"
                );
                let upright = Pose::from_parts(Vector::ZERO, straight);
                let expected = pose([0.0; 3], c.rotation) * upright;
                let off = turn(&c).angle_between(expected.rotation);
                assert!(off < 1.0e-3, "{shape:?} {axis:?}: {off}");

                let class = serde_json::to_value(&c).unwrap();
                let read = collider::placed(&class, [1.0; 3]).unwrap();
                assert_eq!(read.position.to_array(), c.center);
                assert!(read.trigger);
                // A mesh collider here has nothing to be made of.
                if c.is_simple() {
                    let (_, local) = c.builder(None, [1.0; 3]).unwrap();
                    assert_eq!(array(local.translation), c.center, "{shape:?}");
                    assert_eq!(local.rotation, turn(&c), "{shape:?}");
                }
                // The scale of its object is in both, or in neither.
                let scale = [2.0, -3.0, 0.5];
                for follows in [false, true] {
                    c.scale_with_object = follows;
                    let class = serde_json::to_value(&c).unwrap();
                    let read = collider::placed(&class, scale);
                    assert_eq!(read, c.description().placed(scale), "{shape:?}");
                    let again = c.signature(scale) != c.signature([1.0; 3]);
                    assert_eq!(again, follows && c.is_simple(), "{shape:?}");
                }
            }
        }
        let class = serde_json::to_value(ColliderComponent::default()).unwrap();
        let empty = serde_json::json!({});
        let of = |class| collider::placed(class, [2.0; 3]);
        assert_eq!(of(&class), of(&empty));
    }

    #[test]
    fn negative_sizes_clamp_to_zero() {
        let mut c = ColliderComponent::default();
        c.half_extents = [-1.0, 2.0, 0.0];
        assert_eq!(
            c.shape(),
            ColliderShapeData::Box {
                half_extents: [0.0, 2.0, 0.0]
            }
        );
    }
}
