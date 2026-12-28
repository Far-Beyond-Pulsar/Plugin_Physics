//! A collision shape on an object.
//!
//! The inspector edits a flat set of fields (a shape kind plus the dimensions
//! that kind uses); [`ColliderComponent::shape`] folds them into a
//! [`ColliderShapeData`] for the simulation.

use std::collections::HashSet;
use std::hash::{Hash, Hasher};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::sync::{Arc, PoisonError, Weak};

use engine_class_derive::{engine_class, world_component};
use physics_api::collider::{Axis, Description, Kind};
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_solids::Region;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_transform_of;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

use crate::assets::material::SurfaceType;
use crate::behavior::{
    read_rows_with, Output, Part, PhysEvent, PhysicsBehavior, Row, Rows, Touched, WriteCtx,
};
use crate::components::collider_geometry::{Geometry, Soup};
use crate::components::PhysicsGridComponent;
use crate::declare_events;
use crate::math::{array, carried, vector, At, StableMap};
use crate::sim::{Awaited, ColliderInfo, Sim, SimContact};
use crate::space::Group;
use crate::surfaces::Surface;
use pulsar_events::contacts::ContactChange;

mod waiting;

use waiting::{due, read_geometry, Waiting};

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
    /// object shows, with everything under it in the hierarchy. (A mesh named
    /// by path is not simulated yet.)
    #[property(category = "Shape")]
    pub mesh: CollisionMeshPath,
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
    /// Its layer and material are set on the collider it has.
    fn signature(&self) -> u64 {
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
                mesh.hash(&mut h);
            }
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
        }
    }

    /// The collider's pose in its owner's space.
    fn local_pose(&self) -> Pose {
        let turn = self.description().turn();
        let rotation = Rotation::from_xyzw(turn.x, turn.y, turn.z, turn.w);
        Pose::from_parts(vector(self.center), rotation)
    }

    /// Whether the shape is made from the geometry of the object itself.
    pub(crate) fn uses_own_geometry(&self) -> bool {
        matches!(
            self.shape,
            ColliderShape::ConvexHull | ColliderShape::TriangleMesh
        ) && self.mesh.is_empty()
    }

    /// Whether a shape made from geometry is where that is.
    pub(crate) fn is_in_place(&self) -> bool {
        self.center == [0.0; 3] && self.rotation == [0.0; 3]
    }

    /// `geometry` is the object's own, for a shape that
    /// [uses it](Self::uses_own_geometry). `None` when there is nothing to
    /// simulate.
    fn builder(&self, geometry: Option<&Geometry>) -> Option<ColliderBuilder> {
        let builder = match self.shape() {
            ColliderShapeData::Box {
                half_extents: [x, y, z],
            } => ColliderBuilder::cuboid(x, y, z),
            ColliderShapeData::Sphere { radius } => ColliderBuilder::ball(radius),
            ColliderShapeData::Capsule { radius, height, .. } => {
                ColliderBuilder::capsule_y(height * 0.5, radius)
            }
            ColliderShapeData::Cylinder { radius, height, .. } => {
                ColliderBuilder::cylinder(height * 0.5, radius)
            }
            ColliderShapeData::Cone { radius, height, .. } => {
                ColliderBuilder::cone(height * 0.5, radius)
            }
            ColliderShapeData::ConvexHull { mesh } | ColliderShapeData::TriangleMesh { mesh }
                if !mesh.is_empty() =>
            {
                tracing::warn!(
                    "collider mesh `{mesh}`: a mesh named by path is not simulated yet; \
                     clear it to use the object's own geometry"
                );
                return None;
            }
            ColliderShapeData::ConvexHull { .. } => {
                let points: Vec<_> = geometry?.vertices.iter().map(|&v| vector(v)).collect();
                let Some(hull) = ColliderBuilder::convex_hull(&points) else {
                    tracing::warn!("convex hull collider: the geometry encloses no volume");
                    return None;
                };
                hull
            }
            ColliderShapeData::TriangleMesh { .. } => {
                let geometry = geometry?;
                let vertices = geometry.vertices.iter().map(|&v| vector(v)).collect();
                let started = std::time::Instant::now();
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
        Some(
            builder
                .sensor(self.is_trigger)
                .active_collision_types(collision_types)
                .active_events(ActiveEvents::COLLISION_EVENTS),
        )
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
    /// Colliders whose shapes are being made, by instance.
    making: StableMap<Entity, Making>,
}

/// A collider whose shape is made beside the simulation.
struct Making {
    row: Row<Input>,
    /// Where it was to be when the shape was begun, and its object then.
    began: Option<(Region, At)>,
    /// `None` when there is nothing to simulate.
    made: Receiver<Option<ColliderBuilder>>,
    /// Who makes it stops when this is gone.
    _wanted: Arc<()>,
}

/// Whether any enabled collider is made from its object's own geometry.
pub fn any_uses_own_geometry(world: &World) -> bool {
    world
        .query::<&ColliderComponent>()
        .any(|(_, collider)| collider.enabled && collider.uses_own_geometry())
}

/// What the simulation is told about one collider.
#[derive(Clone)]
struct Input {
    cfg: ColliderComponent,
    /// The object's own geometry, when the shape uses it and the row was
    /// read because the collider itself changed.
    geometry: Option<Arc<Soup>>,
    /// The geometry is still loading, and comes in a later row.
    waits: bool,
    /// The collider was made while some of its geometry was loading, and `geometry`
    /// is all of it: its settings are the same.
    is_remade: bool,
    /// With `geometry` or `waits`, where the collider will be, for the bodies that
    /// wait for it. `None` when none is to.
    place: Option<Region>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    let waiting = world.extension::<Waiting>();
    let mut waiting = waiting.0.lock().unwrap_or_else(PoisonError::into_inner);
    let mut changed = touched.changed.clone();
    changed.extend(due(world, &mut waiting));
    let touched = Touched {
        changed,
        removed: touched.removed.clone(),
        ..*touched
    };
    let mut rows = read_rows_with(
        world,
        &touched,
        component_id::<ColliderComponent>(),
        |world, instance| {
            let cfg = world.get::<ColliderComponent>(instance)?;
            cfg.enabled.then(|| Input {
                cfg: cfg.clone(),
                geometry: None,
                waits: false,
                is_remade: false,
                place: None,
            })
        },
    )?;
    // Under a grid's object a collider's object has a parent, and its geometry
    // is gathered in the world as its pose there is.
    if world.query::<&PhysicsGridComponent>().next().is_some() {
        for row in &mut rows.upsert {
            if let Some(at) = world_transform_of(world, row.owner) {
                if row.cfg.cfg.uses_own_geometry() {
                    row.transform = at;
                }
            }
        }
    }
    if rows.replace {
        let live: HashSet<Entity> = rows.upsert.iter().map(|row| row.instance).collect();
        waiting.retain(|instance, _| live.contains(instance));
    }
    for instance in &rows.remove {
        waiting.remove(instance);
    }
    read_geometry(world, &touched, &mut rows, &mut waiting);
    Some(Box::new(rows) as Part)
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    state.making.remove(&instance);
    sim.awaited.remove(&instance);
    if let Some(t) = state.colliders.remove(&instance) {
        sim.forget_info(t.handle);
        sim.colliders
            .remove(t.handle, &mut sim.islands, &mut sim.bodies, true);
    }
}

fn place(sim: &mut Sim, t: &Tracked) {
    if let Some(collider) = sim.colliders.get_mut(t.handle) {
        if let Some(parent) = t.parent {
            collider.set_position_wrt_parent(t.local);
            // At once: ground is asked for where it is before the next step.
            if let Some(body) = sim.bodies.get(parent) {
                collider.set_position(*body.position() * t.local);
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
    let Ok(rows) = part.downcast::<Rows<Input>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: HashSet<Entity> = rows.upsert.iter().map(|r| r.instance).collect();
            let stale: Vec<Entity> = state
                .colliders
                .keys()
                .chain(state.making.keys())
                .chain(sim.awaited.keys())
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
            // All of it is read again while the simulation runs, too.
            upsert(state, sim, row, rows.replace && sim.steps() == 0);
        }
    });
}

/// `at_once`: a shape is made here and now, whatever that takes.
fn upsert(state: &mut State, sim: &mut Sim, mut row: Row<Input>, at_once: bool) {
    let cfg = &row.cfg.cfg;
    let signature = cfg.signature();
    if let Some(t) = state.colliders.get_mut(&row.instance) {
        t.publishes = publishes(cfg);
        if t.signature == signature && !row.cfg.is_remade {
            if row.moved {
                t.at = At::of(&row.transform);
                place(sim, t);
            }
            if let Some(making) = state.making.get_mut(&row.instance) {
                // It is being made again.
                if row.moved {
                    making.row.transform = row.transform;
                }
                making.row.cfg.cfg.clone_from(cfg);
            }
            if t.layer != cfg.layer || t.material != cfg.physics_material.0 {
                t.layer.clone_from(&cfg.layer);
                t.material.clone_from(&cfg.physics_material.0);
                dress(sim, t);
            }
            return;
        }
    }
    let asked = row.cfg.waits || row.cfg.geometry.is_some();
    if let Some(making) = state.making.get_mut(&row.instance) {
        if !asked && making.row.cfg.cfg.signature() == signature {
            // The shape on its way is for where the object is now.
            if let Some(awaited) = sim.awaited.get_mut(&row.instance) {
                let now = At::of(&row.transform);
                let began = making.began.as_ref();
                awaited.place = began.map(|(place, from)| carried(place, from, &now));
                awaited.at = now;
            }
            making.row = row;
            return;
        }
    }
    let geometry = row.cfg.geometry.take();
    let body = sim.owner_body.get(&row.owner);
    let is_held = body.is_some_and(|body| sim.waits_for_its_shape(*body));
    // Such a body is held until it has its own, and nobody waits for a trigger. For
    // any other, those near it wait, who are not known without a place. Nobody waits
    // in a physics grid.
    let in_grid = sim.grids.seat(row.owner).is_some();
    let can_wait = is_held || row.cfg.cfg.is_trigger || row.cfg.place.is_some();
    let beside = geometry.is_some() && can_wait && !at_once && !in_grid;
    // What is made again stays as it is until then, and nobody waits for it.
    let stays = beside && row.cfg.is_remade && state.colliders.contains_key(&row.instance);
    if stays {
        state.making.remove(&row.instance);
    } else {
        forget(state, sim, row.instance);
        if !row.cfg.cfg.is_trigger && (row.cfg.waits || beside) {
            let awaited = Awaited {
                owner: row.owner,
                place: row.cfg.place,
                at: At::of(&row.transform),
            };
            sim.awaited.insert(row.instance, awaited);
        }
    }
    if let (Some(soup), true) = (&geometry, beside) {
        let wanted = Arc::new(());
        let made = make(row.cfg.cfg.clone(), soup.clone(), Arc::downgrade(&wanted));
        let at = At::of(&row.transform);
        let began = row.cfg.place.map(|place| (place, at));
        let making = Making {
            began,
            made,
            _wanted: wanted,
            row,
        };
        state.making.insert(making.row.instance, making);
        return;
    }
    if row.cfg.waits {
        return;
    }
    let geometry = geometry.and_then(|soup| soup.weld(&|| true));
    if let Some(builder) = row.cfg.cfg.builder(geometry.as_ref()) {
        add(state, sim, &row, builder);
    }
}

/// Make the shape of `cfg` from `soup` beside the simulation: it can take many
/// steps' time. It stops when what `wanted` names is gone.
fn make(
    cfg: ColliderComponent,
    soup: Arc<Soup>,
    wanted: Weak<()>,
) -> Receiver<Option<ColliderBuilder>> {
    let (done, made) = channel();
    editor_task_queue::pools::spawn_background(move || {
        // One that panics ends its collider and not the pool's process.
        let make = std::panic::AssertUnwindSafe(|| {
            let geometry = soup.weld(&|| wanted.strong_count() > 0);
            cfg.builder(geometry.as_ref())
        });
        if let Ok(builder) = std::panic::catch_unwind(make) {
            // Nobody listens any more when the collider went away meanwhile.
            let _ = done.send(builder);
        }
    });
    made
}

/// Put the colliders whose shapes are made in, and let go who waited for them.
fn take_made(state: &mut State, sim: &mut Sim) {
    let mut done = Vec::new();
    for (instance, making) in &state.making {
        match making.made.try_recv() {
            Ok(builder) => done.push((*instance, builder)),
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => done.push((*instance, None)),
        }
    }
    for (instance, builder) in done {
        let making = state.making.remove(&instance);
        sim.awaited.remove(&instance);
        if let (Some(making), Some(builder)) = (making, builder) {
            // With the one it takes the place of.
            forget(state, sim, instance);
            add(state, sim, &making.row, builder);
            sim.made = true;
        }
    }
}

/// Put in the collider `builder` makes for `row`.
fn add(state: &mut State, sim: &mut Sim, row: &Row<Input>, builder: ColliderBuilder) {
    let cfg = &row.cfg.cfg;
    let parent = sim.owner_body.get(&row.owner).copied();
    let at = At::of(&row.transform);
    let local = cfg.local_pose();
    let handle = match parent {
        Some(body) => {
            sim.colliders
                .insert_with_parent(builder.position(local).build(), body, &mut sim.bodies)
        }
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
        signature: cfg.signature(),
        parent,
        local,
        at,
        layer: cfg.layer.clone(),
        material: cfg.physics_material.0.clone(),
        publishes: publishes(cfg),
    };
    dress(sim, &tracked);
    state.colliders.insert(row.instance, tracked);
}

/// Colliders follow their object's body: when it appears or goes away,
/// attach to it or stand free where it left them. When the project's layers
/// or materials were read again, they all take them again.
fn settle(sim: &mut Sim) {
    sim.with_state::<State, _>(take_made);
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
            if !sim.dirty.contains(&t.owner) {
                continue;
            }
            let parent = sim.owner_body.get(&t.owner).copied();
            if parent == t.parent {
                continue;
            }
            // Keep the world pose across the switch.
            if parent.is_none() {
                if let Some(c) = sim.colliders.get(t.handle) {
                    let at = sim.space.at(Group::of(c.user_data), c.position());
                    t.at = at.then(&t.local.inverse());
                }
            }
            sim.colliders.set_parent(t.handle, parent, &mut sim.bodies);
            t.parent = parent;
            place(sim, t);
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
    use glam::DVec3;
    use std::time::{Duration, Instant};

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

    /// A floor on a mesh collider under a ball, in three messages: it loads, it
    /// is there, it goes. The ball waits above it until it is solid.
    #[test]
    fn nobody_falls_through_a_mesh_collider_on_its_way() {
        let index = crate::behavior::behaviors()
            .iter()
            .position(|behavior| behavior.name == NAME)
            .unwrap();
        let (mut sim, mut world) = (Sim::default(), World::new());
        // Its ball is 1 m above the body.
        let (_, ball) = moving_ball(
            &mut sim,
            &mut world,
            [0.0, 4.0, 0.0],
            [0.0, -2.0, 0.0],
            false,
        );
        let (owner, instance) = (world.spawn(), world.spawn());
        let floor = |geometry: Option<Arc<Soup>>| Row {
            instance,
            owner,
            transform: Default::default(),
            moved: true,
            cfg: Input {
                cfg: ColliderComponent {
                    shape: ColliderShape::TriangleMesh,
                    ..ColliderComponent::default()
                },
                waits: geometry.is_none(),
                geometry,
                is_remade: false,
                place: Some(Region::around(DVec3::ZERO, DVec3::new(10.0, 1.0, 10.0))),
            },
        };
        let told = |upsert: Vec<Row<Input>>, remove: Vec<Entity>| {
            let rows = Rows {
                replace: false,
                upsert,
                remove,
            };
            vec![(index, Box::new(rows) as Part)]
        };
        let height = |sim: &Sim| sim.bodies[ball].translation().y;

        sim.run(told(vec![floor(None)], Vec::new()), 1.0 / 60.0);
        for _ in 0..300 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        // Without the floor it is 6 m below it by now.
        let waited_at = height(&sim);
        assert!(
            (0.4..1.0).contains(&waited_at),
            "it came as far: {waited_at}"
        );

        let corner = |x: f32, z: f32| [x, 0.0, z];
        let soup = Soup::of(vec![
            [
                corner(-10.0, -10.0),
                corner(-10.0, 10.0),
                corner(10.0, 10.0),
            ],
            [
                corner(-10.0, -10.0),
                corner(10.0, 10.0),
                corner(10.0, -10.0),
            ],
        ]);
        let mut parts = told(vec![floor(Some(Arc::new(soup)))], Vec::new());
        let started = Instant::now();
        while !parts.is_empty() || !sim.awaited.is_empty() {
            sim.run(std::mem::take(&mut parts), 1.0 / 60.0);
            assert!(
                started.elapsed() < Duration::from_secs(20),
                "it is not made"
            );
            std::thread::sleep(Duration::from_millis(1));
        }
        for _ in 0..300 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        let lies_at = height(&sim);
        assert!((-0.6..0.4).contains(&lies_at), "on the floor: {lies_at}");

        // One that goes away while it loads is waited for no more.
        sim.run(told(Vec::new(), vec![instance]), 1.0 / 60.0);
        sim.run(told(vec![floor(None)], Vec::new()), 1.0 / 60.0);
        assert!(!sim.awaited.is_empty());
        sim.run(told(Vec::new(), vec![instance]), 1.0 / 60.0);
        assert!(sim.awaited.is_empty());
    }

    /// A house whose door loads late is made without it, and again when it is
    /// there, though nobody edited its collider. Until then it stays as it is.
    #[test]
    fn a_collider_that_is_made_again_takes_the_place_of_the_first() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let (owner, instance) = (world.spawn(), world.spawn());
        let ground = |to: f32, is_remade: bool| {
            let soup = Soup::of(vec![[[0.0, 0.0, 0.0], [0.0, 0.0, to], [to, 0.0, 0.0]]]);
            let row = Row {
                instance,
                owner,
                transform: Default::default(),
                moved: false,
                cfg: Input {
                    cfg: ColliderComponent {
                        shape: ColliderShape::TriangleMesh,
                        ..ColliderComponent::default()
                    },
                    geometry: Some(Arc::new(soup)),
                    waits: false,
                    is_remade,
                    place: Some(Region::around(DVec3::ZERO, DVec3::splat(20.0))),
                },
            };
            Box::new(Rows {
                replace: false,
                upsert: vec![row],
                remove: Vec::new(),
            })
        };
        let reaches = |sim: &Sim| {
            let mut colliders = sim.colliders.iter();
            let (_, collider) = colliders.next().expect("it is made");
            assert!(colliders.next().is_none(), "one of them");
            collider.compute_aabb().maxs.x
        };

        let until_made = |sim: &mut Sim| {
            let started = Instant::now();
            while sim.with_state::<State, _>(|state, sim| {
                take_made(state, sim);
                !state.making.is_empty()
            }) {
                assert!(
                    started.elapsed() < Duration::from_secs(20),
                    "it is not made"
                );
                std::thread::yield_now();
            }
        };

        apply(&mut sim, ground(5.0, false));
        assert!(!sim.awaited.is_empty(), "there is none yet");
        until_made(&mut sim);
        assert!((reaches(&sim) - 5.0).abs() < 0.01);
        apply(&mut sim, ground(10.0, false));
        assert!((reaches(&sim) - 5.0).abs() < 0.01, "nothing was edited");
        apply(&mut sim, ground(10.0, true));
        assert!((reaches(&sim) - 5.0).abs() < 0.01, "it is there meanwhile");
        assert!(sim.awaited.is_empty(), "nobody waits for it");
        until_made(&mut sim);
        assert!((reaches(&sim) - 10.0).abs() < 0.01);
    }

    /// A lift that goes on by its velocity takes the place where bodies wait along.
    #[test]
    fn a_body_waits_where_a_lift_has_gone() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let falling = [0.0, -2.0, 0.0];
        let (_, over) = moving_ball(&mut sim, &mut world, [20.0, 8.0, 0.0], falling, false);
        let (_, left) = moving_ball(&mut sim, &mut world, [0.0, 8.0, 0.0], falling, false);
        let (owner, instance) = (world.spawn(), world.spawn());
        let lift = RigidBodyBuilder::kinematic_velocity_based();
        let lift = lift.linvel(vector([10.0, 0.0, 0.0])).build();
        let lift = sim.insert_body(owner, &At::upright([0.0; 3]), lift);
        let awaited = Awaited {
            owner,
            place: Some(Region::around(DVec3::ZERO, DVec3::new(5.0, 1.0, 5.0))),
            at: At::upright([0.0; 3]),
        };
        sim.awaited.insert(instance, awaited);
        for step in 0..420 {
            if step == 120 {
                sim.bodies[lift].set_linvel(vector([0.0; 3]), true);
            }
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        let height = |body: RigidBodyHandle| sim.bodies[body].translation().y;
        assert!(height(over) > 0.4, "it fell to {}", height(over));
        assert!(height(left) < -4.0, "nothing is there");
    }

    /// A lift goes on without its collider, so what is over it waits.
    #[test]
    fn a_body_waits_for_the_shape_of_a_lift() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let falling = [0.0, -2.0, 0.0];
        let (_, cargo) = moving_ball(&mut sim, &mut world, [0.0, 4.0, 0.0], falling, false);
        let (_, away) = moving_ball(&mut sim, &mut world, [50.0, 4.0, 0.0], falling, false);
        let (owner, instance) = (world.spawn(), world.spawn());
        let lift = RigidBodyBuilder::kinematic_position_based().build();
        sim.insert_body(owner, &At::upright([0.0; 3]), lift);
        let awaited = Awaited {
            owner,
            place: Some(Region::around(DVec3::ZERO, DVec3::splat(3.0))),
            at: At::upright([0.0; 3]),
        };
        sim.awaited.insert(instance, awaited);
        for _ in 0..120 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        let height = |body: RigidBodyHandle| sim.bodies[body].translation().y;
        assert!(height(cargo) > 2.5, "it waits over the lift");
        assert!(height(away) < 0.5, "another does not");
    }

    /// The door of a ship is inside the ship: this flies on while it loads.
    #[test]
    fn a_ship_does_not_wait_for_what_is_aboard() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let (ship, grid) = (world.spawn(), world.spawn());
        let (owner, instance) = (world.spawn(), world.spawn());
        let at = At::upright([0.0; 3]);
        let hull = RigidBodyBuilder::dynamic().gravity_scale(0.0);
        let hull = hull.linvel(vector([1.0, 0.0, 0.0])).build();
        let hull = sim.insert_body(ship, &at, hull);
        let shape = ColliderBuilder::ball(2.0).build();
        sim.colliders
            .insert_with_parent(shape, hull, &mut sim.bodies);
        let door = RigidBodyBuilder::kinematic_position_based().build();
        sim.insert_body(owner, &at, door);
        crate::grids::upsert(&mut sim, grid, ship, Default::default(), at, 1);
        let row = Row {
            instance,
            owner,
            transform: Default::default(),
            moved: true,
            cfg: Input {
                cfg: ColliderComponent {
                    shape: ColliderShape::ConvexHull,
                    ..ColliderComponent::default()
                },
                waits: true,
                geometry: None,
                is_remade: false,
                place: Some(Region::around(DVec3::ZERO, DVec3::splat(10.0))),
            },
        };
        let rows = Rows {
            replace: false,
            upsert: vec![row],
            remove: Vec::new(),
        };
        apply(&mut sim, Box::new(rows));
        assert!(sim.awaited.contains_key(&instance));
        let goes = |sim: &mut Sim| {
            let before = sim.bodies[hull].translation().x;
            for _ in 0..60 {
                sim.run(Vec::new(), 1.0 / 60.0);
            }
            sim.bodies[hull].translation().x - before
        };
        assert!(goes(&mut sim) < 0.1, "the door is in its way");
        // It comes aboard while it loads.
        let aboard = vec![(owner, ship, pose([0.0; 3], [0.0; 3]))];
        crate::grids::set_interior(&mut sim, aboard);
        assert!(goes(&mut sim) > 0.9, "it flies on");
        crate::grids::detach(&mut sim, &[owner]);
        assert!(goes(&mut sim) < 0.1, "the door is in its way again");
    }

    /// A crate whose mesh is still loading has no shape to land on: it stays where
    /// it is, and holds nobody else.
    #[test]
    fn a_body_waits_for_its_own_shape() {
        let (mut sim, mut world) = (Sim::default(), World::new());
        let falling = [0.0, -2.0, 0.0];
        let (_, other) = moving_ball(&mut sim, &mut world, [0.0, 4.0, 0.0], falling, false);
        let (owner, instance) = (world.spawn(), world.spawn());
        let body = RigidBodyBuilder::dynamic().gravity_scale(0.0);
        let body = body.linvel(vector(falling)).build();
        let body = sim.insert_body(owner, &At::upright([0.0; 3]), body);
        let row = |geometry: Option<Arc<Soup>>| Row {
            instance,
            owner,
            transform: Default::default(),
            moved: true,
            cfg: Input {
                cfg: ColliderComponent {
                    shape: ColliderShape::ConvexHull,
                    ..ColliderComponent::default()
                },
                waits: geometry.is_none(),
                geometry,
                is_remade: false,
                place: Some(Region::around(DVec3::ZERO, DVec3::splat(10.0))),
            },
        };
        let told = |row: Row<Input>| {
            Box::new(Rows {
                replace: false,
                upsert: vec![row],
                remove: Vec::new(),
            })
        };
        let height = |sim: &Sim, body: RigidBodyHandle| sim.bodies[body].translation().y;

        apply(&mut sim, told(row(None)));
        for _ in 0..60 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        assert!(height(&sim, body).abs() < 0.01, "it is held");
        assert!(height(&sim, other) < 2.5, "the other is not");

        let [a, b, c, d] = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let soup = Soup::of(vec![[a, b, c], [a, b, d], [a, c, d], [b, c, d]]);
        apply(&mut sim, told(row(Some(Arc::new(soup)))));
        // It is made beside the simulation, and holds the body until then.
        assert!(!sim.awaited.is_empty(), "no step waits for its shape");
        let started = Instant::now();
        while !sim.awaited.is_empty() {
            assert!(height(&sim, body).abs() < 0.01, "it is held");
            assert!(
                started.elapsed() < Duration::from_secs(20),
                "it is not made"
            );
            sim.run(Vec::new(), 1.0 / 60.0);
            std::thread::yield_now();
        }
        for _ in 0..60 {
            sim.run(Vec::new(), 1.0 / 60.0);
        }
        assert!(height(&sim, body) < -1.5, "it goes on");
    }

    /// Who waits for a long wall that is turned while it is made waits where it
    /// is then.
    #[test]
    fn an_awaited_place_turns_with_its_object() {
        let place = Region::around(DVec3::new(15.0, 0.0, 0.0), DVec3::new(5.0, 1.0, 1.0));
        let from = At::upright([10.0, 0.0, 0.0]);
        let to = At {
            position: DVec3::new(100.0, 0.0, 0.0),
            rotation: pose([0.0; 3], [0.0, 90.0, 0.0]).rotation,
        };
        let now = carried(&place, &from, &to);
        let near = |a: DVec3, b: DVec3| (a - b).length() < 1.0e-3;
        assert!(near(now.min, DVec3::new(99.0, -1.0, -10.0)), "{now:?}");
        assert!(near(now.max, DVec3::new(101.0, 1.0, 0.0)), "{now:?}");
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
                let straight = c.local_pose();
                let before = c.signature();
                c.rotation = [20.0, -70.0, 35.0];
                assert_ne!(c.signature(), before, "{shape:?}: a turn makes it again");
                let turned = c.local_pose();
                assert_eq!(array(turned.translation), c.center, "{shape:?}");
                let upright = Pose::from_parts(Vector::ZERO, straight.rotation);
                let expected = pose([0.0; 3], c.rotation) * upright;
                let off = turned.rotation.angle_between(expected.rotation);
                assert!(off < 1.0e-3, "{shape:?} {axis:?}: {off}");

                let class = serde_json::to_value(&c).unwrap();
                let read = collider::placed(&class).unwrap();
                assert_eq!(Some(read), c.description().placed(), "{shape:?}");
                assert_eq!(read.position.to_array(), c.center);
                let rotation = Rotation::from_xyzw(
                    read.rotation.x,
                    read.rotation.y,
                    read.rotation.z,
                    read.rotation.w,
                );
                assert_eq!(rotation, turned.rotation, "{shape:?}");
                assert!(read.trigger);
            }
        }
        let class = serde_json::to_value(ColliderComponent::default()).unwrap();
        let empty = serde_json::json!({});
        assert_eq!(collider::placed(&class), collider::placed(&empty));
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
