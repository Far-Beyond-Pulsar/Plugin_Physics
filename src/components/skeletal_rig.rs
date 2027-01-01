//! Articulated Rapier instances driven by a mesh's matching `.physasset`.
//!
//! The pose comes from whoever holds it (`helio_component::skinning`): the
//! animator, or the skinned mesh itself where no animator drives it. The
//! physics behavior creates one Rapier body/collider per authored bone, joins
//! them with the authored constraints, and writes dynamic body poses back so
//! the mesh's skin palette follows the simulation. An animator added or
//! removed during play changes which of the two has a pose, and so which rig
//! exists.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock, Mutex};
use std::time::{Duration, Instant};

use editor_task_queue::{TaskDescription, TaskDuration};
use helio_component::skinning::{
    mesh_pose_access, skeletal_pose_access, SkeletalPose, SkeletalPoseAccess,
};
use physics_api::{SkeletalJointKind, SkeletalMotion, SkeletalPhysicsAsset, SkeletalShape};
use pulsar_scenedb::{component_id, Entity, World};
use pulsar_world_registry::pulsar_scene_model::TransformValue;
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::behavior::{read_rows_with, Output, Part, PhysicsBehavior, Touched, WriteCtx};
use crate::components::ragdoll::{self, RagdollComponent, SavedBone};
use crate::groups::DEFAULT_LAYER;
use crate::math::{pose, vector, At, StableMap};
use crate::sim::Sim;
use crate::space::{bone_of, Group, ASKS};

const NAME: &str = "skeletal_rig";
/// The same rigs over skinned meshes that hold their own pose.
const MESH_NAME: &str = "skeletal_rig.mesh";
const ORDER: i32 = 15;

#[derive(Clone)]
struct RigRow {
    instance: Entity,
    owner: Entity,
    moved: bool,
    transform: TransformValue,
    root_scale: [f32; 3],
    asset: Option<SkeletalPhysicsAsset>,
    bone_ids: Vec<String>,
    bone_pose: Vec<[[f32; 4]; 4]>,
}

struct RigRows {
    /// The rows are skinned meshes, not animators: `replace` covers only those.
    of_mesh: bool,
    replace: bool,
    upsert: Vec<RigRow>,
    remove: Vec<Entity>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    // Animated skeletons are the animation plugin's: read through the contract.
    read_from(skeletal_pose_access()?, world, touched)
}

fn read_meshes(world: &mut World, touched: &Touched) -> Option<Part> {
    read_from(mesh_pose_access()?, world, touched)
}

fn read_from(access: &SkeletalPoseAccess, world: &mut World, touched: &Touched) -> Option<Part> {
    let mut rows = read_rows_with(world, touched, (access.component)(), access.pose)?;
    rows.reject_unplaceable(world);
    let upsert = rows
        .upsert
        .into_iter()
        .map(|row| {
            let SkeletalPose {
                mesh,
                bone_ids,
                bone_world_pose,
            } = row.cfg;
            let (asset, bone_ids) = mesh
                .as_deref()
                .and_then(load_asset)
                .map(|asset| (Some(asset), bone_ids))
                .unwrap_or((None, Vec::new()));
            RigRow {
                instance: row.instance,
                owner: row.owner,
                moved: row.moved,
                transform: row.transform,
                root_scale: safe_root_scale(row.transform.scale),
                asset,
                bone_ids,
                bone_pose: bone_world_pose,
            }
        })
        .collect();
    Some(Box::new(RigRows {
        of_mesh: access.of_mesh,
        replace: rows.replace,
        upsert,
        remove: rows.remove,
    }))
}

/// The project's physics assets, by the mesh each names.
type Assets = HashMap<String, SkeletalPhysicsAsset>;

/// How long a scan is answered from before the files are read again.
const RESCAN_AFTER: Duration = Duration::from_secs(1);

struct Scanned {
    root: PathBuf,
    at: Instant,
    assets: Arc<Assets>,
}

#[derive(Default)]
struct AssetCache {
    scanned: Option<Scanned>,
    rescanning: bool,
    warned_ambiguous: HashSet<(PathBuf, String)>,
}

static ASSETS: LazyLock<Mutex<AssetCache>> = LazyLock::new(|| Mutex::new(AssetCache::default()));

/// Read every `.physasset` of the project at `root`. A mesh more than one
/// file names gets no rig.
fn scan(root: &Path) -> Assets {
    let Some(index) = engine_fs::open_project_file_index(root).ok().flatten() else {
        return Assets::new();
    };
    let Ok(files) = index.query(&engine_fs::FileIndexQuery {
        extension: Some("physasset".to_owned()),
        sort: engine_fs::FileIndexSort::Path,
        ..Default::default()
    }) else {
        return Assets::new();
    };
    let mut found: HashMap<String, Vec<(PathBuf, SkeletalPhysicsAsset)>> = HashMap::new();
    for file in files {
        let path = index
            .project_root()
            .join(file.path.replace('/', std::path::MAIN_SEPARATOR_STR));
        let Ok(bytes) = engine_fs::virtual_fs::read_file(&path) else {
            continue;
        };
        let Ok(asset) = serde_json::from_slice::<SkeletalPhysicsAsset>(&bytes) else {
            continue;
        };
        found
            .entry(asset.skeletal_mesh.as_str().to_owned())
            .or_default()
            .push((path, asset));
    }
    let mut assets = Assets::new();
    let Ok(mut cache) = ASSETS.lock() else {
        return assets;
    };
    for (mesh_id, mut files) in found {
        let key = (root.to_path_buf(), mesh_id.clone());
        if files.len() > 1 {
            if cache.warned_ambiguous.insert(key) {
                let paths: Vec<_> = files.iter().map(|(path, _)| path).collect();
                tracing::warn!(
                    mesh_id,
                    ?paths,
                    "multiple .physasset files reference this skeletal mesh; skipping physics rig"
                );
            }
            continue;
        }
        cache.warned_ambiguous.remove(&key);
        if let Some((_, asset)) = files.pop() {
            assets.insert(mesh_id, asset);
        }
    }
    assets
}

/// Scan `root` and answer [`load_asset`] from it. Reads the disk.
fn scan_into_cache(root: PathBuf) -> Arc<Assets> {
    let assets = Arc::new(scan(&root));
    if let Ok(mut cache) = ASSETS.lock() {
        cache.scanned = Some(Scanned {
            root,
            at: Instant::now(),
            assets: assets.clone(),
        });
    }
    assets
}

/// Read the physics assets before a Play session starts, off the thread that
/// ticks it (`GameSessionPrepare`).
pub(crate) fn scan_ahead(project_root: &Path) {
    scan_into_cache(project_root.to_path_buf());
}

/// The physics asset of a mesh. Asked for on every tick the mesh moves, so it
/// never waits for the disk once the project was read: a scan older than
/// [`RESCAN_AFTER`] still answers while a task reads the files again.
fn load_asset(mesh_id: &str) -> Option<SkeletalPhysicsAsset> {
    let root = PathBuf::from(engine_state::get_project_path()?);
    let mut cache = ASSETS.lock().ok()?;
    let scanned = cache
        .scanned
        .as_ref()
        .filter(|scanned| scanned.root == root)
        .map(|scanned| (scanned.assets.clone(), scanned.at.elapsed()));
    let assets = match scanned {
        Some((assets, age)) if age < RESCAN_AFTER => assets,
        Some((assets, _)) => {
            if !cache.rescanning {
                cache.rescanning = true;
                drop(cache);
                let scanning = editor_task_queue::OnDrop::new(|| {
                    if let Ok(mut cache) = ASSETS.lock() {
                        cache.rescanning = false;
                    }
                });
                editor_task_queue::global().submit(
                    TaskDescription::new("Read physics assets", "physics", TaskDuration::Short),
                    move |_| {
                        scan_into_cache(root);
                        drop(scanning);
                        Ok::<(), String>(())
                    },
                );
            }
            assets
        }
        // Nothing read for this project yet.
        None => {
            drop(cache);
            scan_into_cache(root)
        }
    };
    assets.get(mesh_id).cloned()
}

struct TrackedRig {
    /// Its pose is the skinned mesh's own, not an animator's.
    of_mesh: bool,
    owner: Entity,
    root: At,
    root_scale: [f32; 3],
    asset: Option<SkeletalPhysicsAsset>,
    bone_ids: Vec<String>,
    bone_pose: Vec<[[f32; 4]; 4]>,
    bodies: StableMap<String, RigidBodyHandle>,
    colliders: Vec<ColliderHandle>,
    joints: Vec<ImpulseJointHandle>,
    /// Where it was in its grid when it was last moved there, with its object
    /// under a physics grid's.
    seat: Option<Pose>,
    /// What its object's `RagdollComponent` asks, if it has one.
    ragdoll: Option<ragdoll::Settings>,
    phase: Phase,
    /// The clock when `bone_pose` was read, while there are no bodies.
    seen: f64,
    /// The pose before that one, which says how fast each bone was moving.
    previous: Option<(f64, At, Vec<[[f32; 4]; 4]>)>,
    /// Where the ragdoll was last said to be.
    reported: Option<glam::DVec3>,
    /// A loaded pose its bodies are still to be given.
    saved: Option<Vec<SavedBone>>,
    /// Whether how it lies has been said since its bodies were made.
    told: bool,
}

impl TrackedRig {
    fn full_body(&self) -> bool {
        self.ragdoll.is_some_and(|settings| settings.full_body)
    }

    /// How much of the drawn pose the bodies replace.
    fn weight(&self) -> f32 {
        self.ragdoll.map_or(1.0, |settings| settings.weight)
    }
}

enum Phase {
    /// It has bodies.
    Simulated,
    /// The ragdoll was turned off and the mesh is blending back from where
    /// its bones lay.
    GettingUp {
        from: Vec<(usize, Lying)>,
        weight: f32,
        elapsed: f32,
    },
    /// No bodies: the pose source draws everything.
    Off,
}

/// Where a bone lay when the ragdoll was turned off.
#[derive(Clone, Copy)]
enum Lying {
    World(At),
    /// In its object's axes, inside a physics grid that carries both.
    Seated(Pose),
}

/// The longest a get-up blend's last pose may be old, for its speed to count.
const FRESH_SECONDS: f64 = 0.1;
/// Faster than this is a teleport, not a movement.
const MOST_SPEED: f32 = 30.0;

#[derive(Default)]
struct State {
    rigs: StableMap<Entity, TrackedRig>,
    /// Instances whose rig went, and whether each was a mesh's own.
    released: Vec<(Entity, bool)>,
    /// The seconds simulated so far.
    clock: f64,
    /// Loaded poses that no rig has taken yet, by object.
    loaded: StableMap<Entity, Vec<SavedBone>>,
}

/// Have `owner`'s ragdoll lie and move as a saved game left it, once it has
/// bodies ([`follow_ragdolls`] or the rig's first rows).
pub(crate) fn lay_as_saved(sim: &mut Sim, owner: Entity, pose: Vec<SavedBone>) {
    sim.with_state::<State, _>(|state, _| {
        state.loaded.insert(owner, pose);
    });
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<RigRows>() else {
        return;
    };
    sim.with_state::<ragdoll::State, _>(|ragdolls, sim| {
        apply_rows(sim, *rows, &ragdolls.by_owner);
    });
}

fn apply_rows(sim: &mut Sim, rows: RigRows, ragdolls: &StableMap<Entity, ragdoll::Settings>) {
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: HashSet<_> = rows.upsert.iter().map(|row| row.instance).collect();
            let stale: Vec<_> = state
                .rigs
                .iter()
                .filter(|(instance, rig)| rig.of_mesh == rows.of_mesh && !live.contains(instance))
                .map(|(instance, _)| *instance)
                .collect();
            for instance in stale {
                forget(state, sim, instance, true);
            }
        }
        for instance in rows.remove {
            forget(state, sim, instance, true);
        }
        for row in rows.upsert {
            let Some(asset) = row.asset else {
                forget(state, sim, row.instance, true);
                continue;
            };
            if row.bone_ids.is_empty() || row.bone_pose.len() != row.bone_ids.len() {
                forget(state, sim, row.instance, true);
                continue;
            }
            let root = At::of(&row.transform);
            let rebuild = state.rigs.get(&row.instance).is_none_or(|rig| {
                rig.owner != row.owner
                    || rig.asset.as_ref() != Some(&asset)
                    || rig.bone_ids != row.bone_ids
                    || rig.root_scale != row.root_scale
            });
            if rebuild {
                forget(state, sim, row.instance, false);
                let mut rig = TrackedRig {
                    of_mesh: rows.of_mesh,
                    owner: row.owner,
                    root,
                    root_scale: row.root_scale,
                    asset: Some(asset.clone()),
                    bone_ids: row.bone_ids.clone(),
                    bone_pose: row.bone_pose.clone(),
                    bodies: Default::default(),
                    colliders: Vec::new(),
                    joints: Vec::new(),
                    seat: None,
                    ragdoll: ragdolls.get(&row.owner).copied(),
                    phase: Phase::Simulated,
                    seen: state.clock,
                    previous: None,
                    reported: None,
                    saved: state.loaded.remove(&row.owner),
                    told: false,
                };
                if rig.ragdoll.is_some_and(|settings| !settings.ragdoll) {
                    rig.phase = Phase::Off;
                    state.released.push((row.instance, rows.of_mesh));
                } else {
                    create_rig(sim, &mut rig, &row.bone_pose);
                }
                state.rigs.insert(row.instance, rig);
            } else if let Some(rig) = state.rigs.get_mut(&row.instance) {
                if !matches!(rig.phase, Phase::Simulated) {
                    // No bodies: remember the last two poses, for the speed
                    // the ragdoll starts at.
                    let was = std::mem::replace(&mut rig.bone_pose, row.bone_pose.clone());
                    if state.clock > rig.seen {
                        rig.previous = Some((rig.seen, rig.root, was));
                        rig.seen = state.clock;
                    }
                    rig.root = root;
                    continue;
                }
                rig.bone_pose = row.bone_pose.clone();
                // Under a physics grid's object the grid carries it, and it
                // moves only as far as it moves in the grid.
                let seat = rig.bodies.values().find_map(|&handle| {
                    let body = sim.bodies.get(handle)?;
                    sim.grids.seat_pose(rig.owner, Group::of(body.user_data))
                });
                if let Some(seat) = seat {
                    if let Some(was) = rig.seat.filter(|&was| was != seat) {
                        for &handle in rig.bodies.values() {
                            if let Some(body) = sim.bodies.get_mut(handle) {
                                let there = seat * was.inv_mul(body.position());
                                body.set_position(there, true);
                                sim.colliders.touch_body(body);
                            }
                        }
                    }
                    rig.seat = Some(seat);
                    rig.root = root;
                } else if row.moved {
                    rig.seat = None;
                    for &handle in rig.bodies.values() {
                        if let Some(body) = sim.bodies.get(handle) {
                            let there = root.then(&rig.root.sees(&sim.at(body)));
                            sim.put(handle, &there);
                        }
                    }
                    rig.root = root;
                } else if rig.ragdoll.is_some() {
                    // A ragdoll is drawn against where its object is now: a
                    // character that walks on leaves its bodies where they are.
                    rig.root = root;
                }
                // Dynamic bodies own their pose after creation. Kinematic
                // bodies continue following the animated source pose.
                let full_body = rig.full_body();
                if let Some(asset) = &rig.asset {
                    let poses: HashMap<_, _> = row
                        .bone_ids
                        .iter()
                        .zip(&row.bone_pose)
                        .map(|(id, matrix)| (id.as_str(), matrix))
                        .collect();
                    for body_cfg in &asset.bodies {
                        if motion_of(body_cfg.motion, full_body) != SkeletalMotion::Kinematic {
                            continue;
                        }
                        let (Some(handle), Some(matrix)) = (
                            rig.bodies.get(&body_cfg.bone_id),
                            poses.get(body_cfg.bone_id.as_str()),
                        ) else {
                            continue;
                        };
                        if let Some(body) = sim.bodies.get_mut(*handle) {
                            let bone = scale_local_pose(pose_from_matrix(matrix), row.root_scale);
                            let group = Group::of(body.user_data);
                            let there = match sim.grids.seat_pose(rig.owner, group) {
                                Some(seat) => seat * bone,
                                None => sim.space.pose(group, &root.then(&bone)),
                            };
                            body.set_next_kinematic_position(there);
                        }
                    }
                }
            }
        }
    });
}

/// The bodies of every rig, and the object each is of.
pub(crate) fn bones(sim: &mut Sim) -> Vec<(RigidBodyHandle, Entity)> {
    sim.with_state::<State, _>(|state, _| {
        let rigs = state.rigs.values();
        rigs.flat_map(|rig| rig.bodies.values().map(|&body| (body, rig.owner)))
            .collect()
    })
}

/// The bodies of a rig are on the default layer.
fn settle(sim: &mut Sim) {
    if !sim.refresh {
        return;
    }
    let groups = sim.layers.groups(DEFAULT_LAYER);
    sim.with_state::<State, _>(|state, sim| {
        for &collider in state.rigs.values().flat_map(|rig| &rig.colliders) {
            if let Some(collider) = sim.colliders.get_mut(collider) {
                collider.set_collision_groups(groups);
            }
        }
    });
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity, release_pose: bool) {
    let Some(mut rig) = state.rigs.remove(&instance) else {
        return;
    };
    remove_bodies(sim, &mut rig);
    if release_pose {
        state.released.push((instance, rig.of_mesh));
    }
}

fn remove_bodies(sim: &mut Sim, rig: &mut TrackedRig) {
    if !rig.colliders.is_empty() {
        if let Some(count) = sim.bone_owners.get_mut(&rig.owner) {
            *count -= 1;
            if *count == 0 {
                sim.bone_owners.remove(&rig.owner);
            }
        }
    }
    for joint in rig.joints.drain(..) {
        sim.impulse_joints.remove(joint, true);
    }
    for collider in rig.colliders.drain(..) {
        sim.forget_info(collider);
        sim.colliders
            .remove(collider, &mut sim.islands, &mut sim.bodies, true);
    }
    for &handle in rig.bodies.values() {
        sim.remove(handle);
    }
    rig.bodies.clear();
    rig.seat = None;
}

/// What a body does, when a full ragdoll also frees the kinematic ones.
fn motion_of(authored: SkeletalMotion, full_body: bool) -> SkeletalMotion {
    match authored {
        SkeletalMotion::Kinematic if full_body => SkeletalMotion::Dynamic,
        other => other,
    }
}

/// Give `rig`'s dynamic bodies the places and speeds of a saved pose.
fn lay(sim: &mut Sim, rig: &TrackedRig, saved: &[SavedBone]) {
    let Some(asset) = &rig.asset else {
        return;
    };
    for bone in saved {
        let dynamic = asset.bodies.iter().any(|body| {
            body.bone_id == bone.bone
                && motion_of(body.motion, rig.full_body()) == SkeletalMotion::Dynamic
        });
        let Some(&handle) = rig.bodies.get(&bone.bone).filter(|_| dynamic) else {
            continue;
        };
        let numbers = bone
            .position
            .iter()
            .chain(&bone.rotation)
            .chain(&bone.linear_velocity)
            .chain(&bone.angular_velocity);
        let [x, y, z, w] = bone.rotation;
        let rotation = Rotation::from_xyzw(x, y, z, w);
        if !numbers.into_iter().all(|value| value.is_finite()) || rotation.length_squared() < 0.5 {
            continue;
        }
        let local = Pose::from_parts(vector(bone.position), rotation.normalize());
        sim.put(handle, &rig.root.then(&local));
        if let Some(body) = sim.bodies.get_mut(handle) {
            let group = Group::of(body.user_data);
            let turn = rig.root.rotation;
            let linear = turn * vector(bone.linear_velocity);
            let angular = turn * vector(bone.angular_velocity);
            body.set_linvel(sim.space.into_axes(group, linear), true);
            body.set_angvel(sim.space.into_axes(group, angular), true);
        }
    }
}

/// How `rig`'s dynamic bodies lie and move, in its object's axes.
fn as_saved(sim: &Sim, rig: &TrackedRig) -> Vec<SavedBone> {
    let turn = rig.root.rotation.inverse();
    lying(sim, rig)
        .into_iter()
        .filter_map(|(slot, at)| {
            let bone = rig.bone_ids.get(slot)?;
            let body = sim.bodies.get(*rig.bodies.get(bone)?)?;
            let group = Group::of(body.user_data);
            let local = match at {
                Lying::World(at) => rig.root.sees(&at),
                Lying::Seated(local) => local,
            };
            let linear = turn * sim.space.out_axes(group, body.linvel());
            let angular = turn * sim.space.out_axes(group, body.angvel());
            let (p, q) = (local.translation, local.rotation);
            Some(SavedBone {
                bone: bone.clone(),
                position: [p.x, p.y, p.z],
                rotation: [q.x, q.y, q.z, q.w],
                linear_velocity: [linear.x, linear.y, linear.z],
                angular_velocity: [angular.x, angular.y, angular.z],
            })
        })
        .collect()
}

/// The bodies and joints of `rig`, at `bone_pose`.
fn create_rig(sim: &mut Sim, rig: &mut TrackedRig, bone_pose: &[[[f32; 4]; 4]]) {
    let Some(asset) = rig.asset.clone() else {
        return;
    };
    let (root, root_scale, full_body) = (rig.root, rig.root_scale, rig.full_body());
    let bone_ids = rig.bone_ids.clone();
    let indices: HashMap<_, _> = bone_ids
        .iter()
        .enumerate()
        .map(|(index, id)| (id.as_str(), index))
        .collect();
    for cfg in &asset.bodies {
        let Some(&index) = indices.get(cfg.bone_id.as_str()) else {
            continue;
        };
        let local = scale_local_pose(pose_from_matrix(&bone_pose[index]), root_scale);
        let body_type = match motion_of(cfg.motion, full_body) {
            SkeletalMotion::Dynamic => RigidBodyType::Dynamic,
            SkeletalMotion::Kinematic => RigidBodyType::KinematicPositionBased,
            SkeletalMotion::Fixed => RigidBodyType::Fixed,
        };
        let mut builder = RigidBodyBuilder::new(body_type);
        if cfg.mass.is_finite() && cfg.mass > 0.0 {
            builder = builder.additional_mass(cfg.mass);
        }
        let handle = sim.insert_at(&root.then(&local), builder.build());
        rig.bodies.insert(cfg.bone_id.clone(), handle);

        let dims = cfg.dimensions.map(|value| {
            if value.is_finite() {
                value.abs().clamp(0.005, 1.0e4)
            } else {
                0.05
            }
        });
        // Rapier's primitive colliders do not support general non-uniform
        // scaling. Scale boxes per axis; for round primitives, use the larger
        // radial factor so the collider conservatively contains the scaled
        // shape instead of silently under-covering it.
        let shape_scale = root_scale.map(|value| value.abs().max(1.0e-6));
        let radial_scale = shape_scale[0].max(shape_scale[2]);
        let scaled_dim = |dimension: f32, scale: f32| (dimension * scale).clamp(0.005, 1.0e8);
        let shape = match cfg.shape {
            SkeletalShape::Box => SharedShape::cuboid(
                scaled_dim(dims[0], shape_scale[0]),
                scaled_dim(dims[1], shape_scale[1]),
                scaled_dim(dims[2], shape_scale[2]),
            ),
            SkeletalShape::Sphere => SharedShape::ball(scaled_dim(
                dims[0],
                shape_scale.into_iter().fold(0.0, f32::max),
            )),
            SkeletalShape::Capsule => SharedShape::capsule_y(
                scaled_dim(dims[1], shape_scale[1]),
                scaled_dim(dims[0], radial_scale.max(shape_scale[1])),
            ),
            SkeletalShape::Cylinder => SharedShape::cylinder(
                scaled_dim(dims[1], shape_scale[1]),
                scaled_dim(dims[0], radial_scale),
            ),
        };
        let center = scale_vector(cfg.center, root_scale);
        let collider = ColliderBuilder::new(shape)
            .position(pose(center, [0.0; 3]))
            .active_events(ActiveEvents::COLLISION_EVENTS)
            // Not against its own object's capsule or body (`space::Hooks`).
            .user_data(bone_of(rig.owner))
            .active_hooks(ASKS)
            .collision_groups(sim.layers.groups(DEFAULT_LAYER))
            .build();
        let collider = sim
            .colliders
            .insert_with_parent(collider, handle, &mut sim.bodies);
        rig.colliders.push(collider);
        sim.collider_info.insert(
            collider,
            crate::sim::ColliderInfo {
                instance: rig.owner,
                owner: rig.owner,
                sensor: false,
                surface: SurfaceType::Default,
            },
        );
    }

    if !rig.colliders.is_empty() {
        *sim.bone_owners.entry(rig.owner).or_insert(0) += 1;
    }
    rig.told = false;
    if let Some(saved) = rig.saved.take() {
        lay(sim, rig, &saved);
    }

    for cfg in &asset.constraints {
        let (Some(&a), Some(&b)) = (
            rig.bodies.get(&cfg.bone_id),
            rig.bodies.get(&cfg.connected_bone_id),
        ) else {
            continue;
        };
        let axis = vector(cfg.axis);
        let a1 = vector(scale_vector(cfg.anchor, root_scale));
        let a2 = vector(scale_vector(cfg.connected_anchor, root_scale));
        let mut joint: GenericJoint = match cfg.kind {
            SkeletalJointKind::Fixed => FixedJointBuilder::new()
                .local_anchor1(a1)
                .local_anchor2(a2)
                .build()
                .into(),
            SkeletalJointKind::Hinge => {
                let mut builder = RevoluteJointBuilder::new(axis)
                    .local_anchor1(a1)
                    .local_anchor2(a2);
                if cfg.limits_enabled {
                    builder = builder.limits([
                        cfg.limits_degrees[0]
                            .min(cfg.limits_degrees[1])
                            .to_radians(),
                        cfg.limits_degrees[0]
                            .max(cfg.limits_degrees[1])
                            .to_radians(),
                    ]);
                }
                builder.build().into()
            }
            SkeletalJointKind::BallSocket => {
                let mut builder = SphericalJointBuilder::new()
                    .local_anchor1(a1)
                    .local_anchor2(a2);
                if cfg.limits_enabled {
                    let limits = [
                        cfg.limits_degrees[0]
                            .min(cfg.limits_degrees[1])
                            .to_radians(),
                        cfg.limits_degrees[0]
                            .max(cfg.limits_degrees[1])
                            .to_radians(),
                    ];
                    builder = builder
                        .limits(JointAxis::AngX, limits)
                        .limits(JointAxis::AngY, limits)
                        .limits(JointAxis::AngZ, limits);
                }
                builder.build().into()
            }
        };
        // Two bones meet inside each other's shapes at their joint: colliding,
        // they push each other away from it.
        joint.set_contacts_enabled(false);
        rig.joints
            .push(sim.impulse_joints.insert(a, b, joint, true));
    }
}

fn pose_from_matrix(matrix: &[[f32; 4]; 4]) -> Pose {
    let transform = glam::Mat4::from_cols_array_2d(matrix);
    let (_, rotation, translation) = transform.to_scale_rotation_translation();
    let rotation = Rotation::from_xyzw(rotation.x, rotation.y, rotation.z, rotation.w);
    Pose::from_parts(vector(translation.to_array()), rotation)
}

fn safe_root_scale(scale: [f32; 3]) -> [f32; 3] {
    scale.map(|value| {
        if value.is_finite() {
            value.clamp(-1.0e4, 1.0e4)
        } else {
            1.0
        }
    })
}

fn scale_vector(value: [f32; 3], scale: [f32; 3]) -> [f32; 3] {
    [
        value[0] * scale[0],
        value[1] * scale[1],
        value[2] * scale[2],
    ]
}

fn scale_local_pose(mut local: Pose, scale: [f32; 3]) -> Pose {
    let p = local.translation;
    local.translation = vector(scale_vector([p.x, p.y, p.z], scale));
    local
}

fn unscale_vector(value: [f32; 3], scale: [f32; 3]) -> [f32; 3] {
    [
        if scale[0].abs() > 1.0e-6 {
            value[0] / scale[0]
        } else {
            0.0
        },
        if scale[1].abs() > 1.0e-6 {
            value[1] / scale[1]
        } else {
            0.0
        },
        if scale[2].abs() > 1.0e-6 {
            value[2] / scale[2]
        } else {
            0.0
        },
    ]
}

/// The bones the rig's dynamic bodies own this step, as skeleton bone indices with
/// mesh-space matrices. The pose source owns every other bone.
struct RigPoseOut {
    of_mesh: bool,
    instance: Entity,
    bones: Vec<(usize, [[f32; 4]; 4])>,
}

struct RigOutput {
    poses: Vec<RigPoseOut>,
    released: Vec<(Entity, bool)>,
    /// Where each `RagdollComponent`'s ragdoll is now.
    lying: Vec<(Entity, [f64; 3])>,
    /// How each ragdoll that moved lies, for a save.
    poses_to_keep: Vec<(Entity, Vec<SavedBone>)>,
}

/// The bones `rig`'s dynamic bodies are at, as skeleton bone indices.
fn lying(sim: &Sim, rig: &TrackedRig) -> Vec<(usize, Lying)> {
    let Some(asset) = &rig.asset else {
        return Vec::new();
    };
    let index: HashMap<_, _> = rig
        .bone_ids
        .iter()
        .enumerate()
        .map(|(index, id)| (id.as_str(), index))
        .collect();
    let mut bones = Vec::new();
    for body in &asset.bodies {
        if motion_of(body.motion, rig.full_body()) != SkeletalMotion::Dynamic {
            continue;
        }
        let (Some(&slot), Some(handle)) = (
            index.get(body.bone_id.as_str()),
            rig.bodies.get(&body.bone_id),
        ) else {
            continue;
        };
        let Some(rigid_body) = sim.bodies.get(*handle) else {
            continue;
        };
        // In the axes of its object, which in a grid stands still in it,
        // wherever the scene last had the two.
        let group = Group::of(rigid_body.user_data);
        let at = match sim.grids.seat_pose(rig.owner, group) {
            Some(seat) => Lying::Seated(seat.inv_mul(rigid_body.position())),
            None => Lying::World(sim.at(rigid_body)),
        };
        bones.push((slot, at));
    }
    bones
}

/// The mesh-space matrices of `bones`, `weight` of the way from the animation
/// to where each lies.
fn blended(rig: &TrackedRig, bones: &[(usize, Lying)], weight: f32) -> Vec<(usize, [[f32; 4]; 4])> {
    bones
        .iter()
        .map(|&(slot, at)| {
            let local = match at {
                Lying::World(at) => rig.root.sees(&at),
                Lying::Seated(local) => local,
            };
            let mut rotation = local.rotation;
            let translation = local.translation;
            let mut translation = glam::Vec3::from_array(unscale_vector(
                [translation.x, translation.y, translation.z],
                rig.root_scale,
            ));
            if weight < 1.0 {
                if let Some(animated) = rig.bone_pose.get(slot) {
                    let (_, from_rotation, from_translation) =
                        glam::Mat4::from_cols_array_2d(animated).to_scale_rotation_translation();
                    rotation = from_rotation.slerp(rotation, weight);
                    translation = from_translation.lerp(translation, weight);
                }
            }
            (
                slot,
                glam::Mat4::from_rotation_translation(rotation, translation).to_cols_array_2d(),
            )
        })
        .collect()
}

/// How much of the lying pose is left, `elapsed` seconds into a get-up.
fn left_of(weight: f32, elapsed: f32, duration: f32) -> f32 {
    let t = if duration > 0.0 {
        (elapsed / duration).clamp(0.0, 1.0)
    } else {
        1.0
    };
    weight * (1.0 - t * t * (3.0 - 2.0 * t))
}

/// The pose shown now: the animation's, with what the ragdoll replaces.
fn shown_pose(sim: &Sim, rig: &TrackedRig, get_up: f32) -> Vec<[[f32; 4]; 4]> {
    let mut pose = rig.bone_pose.clone();
    let bones = match &rig.phase {
        Phase::Simulated => blended(rig, &lying(sim, rig), rig.weight()),
        Phase::GettingUp {
            from,
            weight,
            elapsed,
        } => blended(rig, from, left_of(*weight, *elapsed, get_up)),
        Phase::Off => Vec::new(),
    };
    for (slot, matrix) in bones {
        if let Some(bone) = pose.get_mut(slot) {
            *bone = matrix;
        }
    }
    pose
}

/// Give each new body the speed the animation was moving its bone at.
fn carry_speed(sim: &mut Sim, rig: &TrackedRig, clock: f64) {
    let Some((then, root_then, pose_then)) = &rig.previous else {
        return;
    };
    let seconds = rig.seen - then;
    if clock - rig.seen > FRESH_SECONDS || !(1.0e-3..=0.25).contains(&seconds) {
        return;
    }
    let seconds = seconds as f32;
    let place = |root: &At, matrix: &[[f32; 4]; 4]| {
        root.then(&scale_local_pose(pose_from_matrix(matrix), rig.root_scale))
    };
    for (slot, id) in rig.bone_ids.iter().enumerate() {
        let (Some(&handle), Some(now), Some(was)) = (
            rig.bodies.get(id),
            rig.bone_pose.get(slot),
            pose_then.get(slot),
        ) else {
            continue;
        };
        let (now, was) = (place(&rig.root, now), place(root_then, was));
        let linear =
            ((now.position - was.position).as_vec3() / seconds).clamp_length_max(MOST_SPEED);
        let mut turned = now.rotation * was.rotation.inverse();
        if turned.w < 0.0 {
            turned = -turned;
        }
        let angular = (turned.to_scaled_axis() / seconds).clamp_length_max(MOST_SPEED);
        if let Some(body) = sim.bodies.get_mut(handle) {
            if body.body_type() != RigidBodyType::Dynamic {
                continue;
            }
            let group = Group::of(body.user_data);
            body.set_linvel(sim.space.into_axes(group, linear), true);
            body.set_angvel(sim.space.into_axes(group, angular), true);
        }
    }
}

/// Make every rig what its object's `RagdollComponent` asks.
pub(crate) fn follow_ragdolls(sim: &mut Sim, ragdolls: &StableMap<Entity, ragdoll::Settings>) {
    sim.with_state::<State, _>(|state, sim| {
        let clock = state.clock;
        for (&instance, rig) in &mut state.rigs {
            let asked = ragdolls.get(&rig.owner).copied();
            if let Some(saved) = state.loaded.remove(&rig.owner) {
                rig.saved = Some(saved);
            }
            if rig.ragdoll == asked {
                // It has bodies already; else they take it when made.
                if matches!(rig.phase, Phase::Simulated) {
                    if let Some(saved) = rig.saved.take() {
                        lay(sim, rig, &saved);
                    }
                }
                continue;
            }
            let get_up = asked.map_or(0.0, |settings| settings.get_up);
            let simulated = matches!(rig.phase, Phase::Simulated);
            if asked.is_none_or(|settings| settings.ragdoll) {
                let full_body = asked.is_some_and(|settings| settings.full_body);
                if simulated && rig.full_body() == full_body {
                    rig.ragdoll = asked;
                    if let Some(saved) = rig.saved.take() {
                        lay(sim, rig, &saved);
                    }
                    continue;
                }
                let start = shown_pose(sim, rig, get_up);
                let was_off = matches!(rig.phase, Phase::Off);
                remove_bodies(sim, rig);
                rig.ragdoll = asked;
                rig.phase = Phase::Simulated;
                let loaded = rig.saved.is_some();
                create_rig(sim, rig, &start);
                if was_off && !loaded {
                    carry_speed(sim, rig, clock);
                }
                rig.previous = None;
                // Bones that are no longer the bodies' go back.
                state.released.push((instance, rig.of_mesh));
            } else if simulated {
                let from = lying(sim, rig);
                let weight = rig.weight();
                remove_bodies(sim, rig);
                rig.ragdoll = asked;
                rig.seen = clock;
                rig.previous = None;
                if get_up > 0.0 && weight > 0.0 && !from.is_empty() {
                    rig.phase = Phase::GettingUp {
                        from,
                        weight,
                        elapsed: 0.0,
                    };
                } else {
                    rig.phase = Phase::Off;
                    state.released.push((instance, rig.of_mesh));
                }
            } else {
                rig.ragdoll = asked;
            }
        }
    });
}

fn after_steps(sim: &mut Sim, seconds: f32, out: &mut Output) {
    let mut batch = RigOutput {
        poses: Vec::new(),
        released: Vec::new(),
        lying: Vec::new(),
        poses_to_keep: Vec::new(),
    };
    sim.with_state::<State, _>(|state, sim| {
        state.clock += f64::from(seconds);
        for (&instance, rig) in &mut state.rigs {
            if rig.asset.is_none() {
                continue;
            }
            let get_up = rig.ragdoll.map_or(0.0, |settings| settings.get_up);
            let bones = match rig.phase {
                Phase::Off => continue,
                Phase::Simulated => {
                    let bones = lying(sim, rig);
                    if let Some(settings) = rig.ragdoll {
                        let first = bones.iter().min_by_key(|(slot, _)| *slot);
                        let at = first
                            .and_then(|&(slot, _)| rig.bodies.get(&rig.bone_ids[slot]))
                            .and_then(|&handle| sim.bodies.get(handle))
                            .map(|body| sim.at(body).position);
                        if let Some(at) = at {
                            if rig.reported.is_none_or(|was| was.distance(at) > 0.001) {
                                rig.reported = Some(at);
                                batch.lying.push((settings.instance, at.to_array()));
                            }
                        }
                    }
                    if let Some(settings) = rig.ragdoll.filter(|settings| settings.ragdoll) {
                        let awake = rig.bodies.values().any(|&handle| {
                            sim.bodies
                                .get(handle)
                                .is_some_and(|body| !body.is_sleeping())
                        });
                        if awake || !rig.told {
                            rig.told = true;
                            batch
                                .poses_to_keep
                                .push((settings.instance, as_saved(sim, rig)));
                        }
                    }
                    blended(rig, &bones, rig.weight())
                }
                Phase::GettingUp {
                    ref mut from,
                    weight,
                    ref mut elapsed,
                } => {
                    *elapsed += seconds;
                    let (from, elapsed) = (std::mem::take(from), *elapsed);
                    if elapsed >= get_up {
                        rig.phase = Phase::Off;
                        state.released.push((instance, rig.of_mesh));
                        continue;
                    }
                    let bones = blended(rig, &from, left_of(weight, elapsed, get_up));
                    rig.phase = Phase::GettingUp {
                        from,
                        weight,
                        elapsed,
                    };
                    bones
                }
            };
            batch.poses.push(RigPoseOut {
                of_mesh: rig.of_mesh,
                instance,
                bones,
            });
        }
        batch.released = std::mem::take(&mut state.released);
    });
    if !batch.poses.is_empty() || !batch.released.is_empty() {
        out.batches.push((NAME, Box::new(batch)));
    }
}

fn write_back(world: &mut World, part: Part, ctx: &mut WriteCtx) {
    let Ok(batch) = part.downcast::<RigOutput>() else {
        return;
    };
    let (animators, meshes) = (skeletal_pose_access(), mesh_pose_access());
    let access = |of_mesh: bool| if of_mesh { meshes } else { animators };
    // Releases first: a rig rebuilt in the same run then drives its bones.
    for (instance, of_mesh) in batch.released {
        if let Some(access) = access(of_mesh) {
            (access.release_bones)(world, instance);
        }
    }
    for output in batch.poses {
        // the rig owns its dynamic bones only; the pose source keeps the rest
        if let Some(access) = access(output.of_mesh) {
            (access.drive_bones)(world, output.instance, output.bones);
        }
    }
    for (instance, at) in batch.lying {
        let Some(mut held) = world.get_mut::<RagdollComponent>(instance) else {
            continue;
        };
        held.lying_at = Some(at);
        ctx.wrote_component(ragdoll::BEHAVIOR, instance);
    }
    for (instance, pose) in batch.poses_to_keep {
        let Some(mut held) = world.get_mut::<RagdollComponent>(instance) else {
            continue;
        };
        held.live = Some(pose);
        ctx.wrote_component(ragdoll::BEHAVIOR, instance);
    }
}

/// The animator component's id, or (without the animation plugin) a
/// component no instance has, so the rig reads nothing.
fn animator_component() -> pulsar_scenedb::ComponentId {
    struct NoAnimators;
    skeletal_pose_access().map_or_else(component_id::<NoAnimators>, |access| (access.component)())
}

/// The skinned mesh component's id, or (without the meshes plugin) one no
/// instance has.
fn mesh_component() -> pulsar_scenedb::ComponentId {
    struct NoMeshes;
    mesh_pose_access().map_or_else(component_id::<NoMeshes>, |access| (access.component)())
}

// The rows of bare meshes. The rigs and their steps are shared with the above.
inventory::submit! {
    PhysicsBehavior {
        name: MESH_NAME,
        order: ORDER,
        component: mesh_component,
        read: read_meshes,
        apply,
        settle: None,
        before_step: None,
        after_steps: None,
        every_run: None,
        write_back: None,
    }
}

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        order: ORDER,
        component: animator_component,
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
mod asset_tests {
    use super::*;

    #[test]
    fn a_tick_on_the_ui_thread_answers_from_what_was_read_ahead() {
        engine_state::EngineContext::new().set_global();
        let dir = std::env::temp_dir().join(format!("physasset_cache_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let root = dir.canonicalize().unwrap();
        let asset = SkeletalPhysicsAsset::default();
        let mesh_id = asset.skeletal_mesh.as_str().to_owned();
        std::fs::write(
            root.join("body.physasset"),
            serde_json::to_vec(&asset).unwrap(),
        )
        .unwrap();
        engine_state::set_project_path(root.to_string_lossy().into_owned());
        scan_ahead(&root);

        std::thread::spawn(move || {
            let _ui = editor_task_queue::register_current_thread(
                editor_task_queue::ThreadSpec::new("test-ui", editor_task_queue::ThreadRole::Main),
            );
            let blocked = || {
                editor_task_queue::blocking_snapshots()
                    .iter()
                    .filter(|site| site.location.file().ends_with("skeletal_rig.rs"))
                    .map(|site| site.count)
                    .sum::<u64>()
            };
            assert_eq!(load_asset(&mesh_id), Some(asset.clone()));
            // Long enough for the scan to be stale: it still answers, and the
            // files are read elsewhere.
            std::thread::sleep(RESCAN_AFTER + Duration::from_millis(100));
            assert_eq!(load_asset(&mesh_id), Some(asset.clone()));
            assert_eq!(blocked(), 0);
        })
        .join()
        .unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[cfg(test)]
mod planet_tests {
    use super::*;
    use glam::{DVec3, Mat4, Vec3};
    use physics_api::{SkeletalBody, SkeletalConstraint};
    use pulsar_gravity::{Gravity, Well};
    use rapier3d::prelude::ColliderBuilder;

    const RADIUS: f64 = 100.0;
    /// The radius of a bone's ball.
    const BONE: f64 = 0.2;
    const FRAME: f32 = 1.0 / 60.0;

    /// What the runs drew, and how long they ran.
    fn run(sim: &mut Sim, seconds: f32) -> Vec<Vec<(usize, [[f32; 4]; 4])>> {
        let mut drawn = Vec::new();
        for _ in 0..(seconds / FRAME).round() as usize {
            for (_, batch) in sim.run(Vec::new(), FRAME).batches {
                if let Ok(batch) = batch.downcast::<RigOutput>() {
                    drawn.extend(batch.poses.into_iter().map(|pose| pose.bones));
                }
            }
        }
        drawn
    }

    fn settings(instance: Entity, ragdoll: bool) -> ragdoll::Settings {
        ragdoll::Settings {
            instance,
            ragdoll,
            weight: 1.0,
            full_body: true,
            get_up: 0.4,
        }
    }

    /// Where the rig's bodies are, from the planet's middle.
    fn bodies(sim: &mut Sim, instance: Entity) -> Vec<DVec3> {
        let handles = sim.with_state::<State, _>(|state, _| {
            let rig = &state.rigs[&instance];
            rig.bodies.values().copied().collect::<Vec<_>>()
        });
        handles
            .into_iter()
            .map(|handle| sim.at(&sim.bodies[handle]).position)
            .collect()
    }

    fn translation(matrix: &[[f32; 4]; 4]) -> Vec3 {
        Mat4::from_cols_array_2d(matrix).w_axis.truncate()
    }

    /// A ragdoll saved in the air lies and moves as it did in a new simulation.
    #[test]
    fn a_loaded_ragdoll_goes_on_from_the_saved_pose() {
        let mut world = World::new();
        let (owner, instance, component) = (world.spawn(), world.spawn(), world.spawn());
        let ids = ["pelvis".to_owned(), "chest".to_owned()];
        let asset = SkeletalPhysicsAsset {
            bodies: ids
                .iter()
                .map(|id| SkeletalBody {
                    bone_id: id.clone(),
                    shape: SkeletalShape::Sphere,
                    dimensions: [BONE as f32, 0.0, 0.0],
                    mass: 5.0,
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        };
        let animated =
            [0.0, 0.5].map(|x| Mat4::from_translation(Vec3::new(x, 0.0, 0.0)).to_cols_array_2d());
        let rows = || RigRows {
            of_mesh: true,
            replace: false,
            upsert: vec![RigRow {
                instance,
                owner,
                moved: true,
                transform: TransformValue::default(),
                root_scale: [1.0; 3],
                asset: Some(asset.clone()),
                bone_ids: ids.to_vec(),
                bone_pose: animated.to_vec(),
            }],
            remove: Vec::new(),
        };
        let mut ragdolls = StableMap::default();
        ragdolls.insert(owner, settings(component, true));

        let mut first = Sim::with_gravity([0.0, -9.81, 0.0]);
        apply_rows(&mut first, rows(), &ragdolls);
        run(&mut first, 0.5);
        let saved =
            first.with_state::<State, _>(|state, sim| as_saved(sim, &state.rigs[&instance]));
        assert_eq!(saved.len(), 2);
        assert!(
            saved.iter().all(|bone| bone.position[1] < -0.5),
            "{saved:?}"
        );
        assert!(saved.iter().all(|bone| bone.linear_velocity[1] < -2.0));

        let mut second = Sim::with_gravity([0.0, -9.81, 0.0]);
        lay_as_saved(&mut second, owner, saved.clone());
        apply_rows(&mut second, rows(), &ragdolls);
        let loaded =
            second.with_state::<State, _>(|state, sim| as_saved(sim, &state.rigs[&instance]));
        for (was, is) in saved.iter().zip(&loaded) {
            assert_eq!(was.bone, is.bone);
            let apart = Vec3::from(was.position).distance(Vec3::from(is.position));
            assert!(apart < 1.0e-3, "{apart}");
            let speed = Vec3::from(was.linear_velocity).distance(Vec3::from(is.linear_velocity));
            assert!(speed < 1.0e-3, "{speed}");
        }
    }

    /// On the side of a planet, where down is toward -x.
    #[test]
    fn a_ragdoll_falls_and_gets_up_under_a_planets_gravity() {
        let mut world = World::new();
        let (planet, owner, instance, component) =
            (world.spawn(), world.spawn(), world.spawn(), world.spawn());
        let mut sim = Sim::default();
        let mut gravity = Gravity::default();
        gravity.wells.push(Well {
            object: planet,
            centre: DVec3::ZERO,
            radius: RADIUS,
            pull: 9.81,
            reach: 1000.0,
        });
        sim.pull(gravity);
        sim.colliders
            .insert(ColliderBuilder::ball(RADIUS as f32), Group::HOME);

        let ids = ["pelvis".to_owned(), "chest".to_owned()];
        let bone = |id: &String| SkeletalBody {
            bone_id: id.clone(),
            shape: SkeletalShape::Sphere,
            dimensions: [BONE as f32, 0.0, 0.0],
            mass: 5.0,
            ..Default::default()
        };
        let asset = SkeletalPhysicsAsset {
            bodies: ids.iter().map(bone).collect(),
            constraints: vec![SkeletalConstraint {
                bone_id: ids[0].clone(),
                connected_bone_id: ids[1].clone(),
                anchor: [0.25, 0.0, 0.0],
                connected_anchor: [-0.25, 0.0, 0.0],
                limits_enabled: false,
                ..Default::default()
            }],
            ..Default::default()
        };
        // Standing a metre over the ground.
        let animated =
            [0.0, 0.5].map(|x| Mat4::from_translation(Vec3::new(x, 0.0, 0.0)).to_cols_array_2d());
        let root = DVec3::new(RADIUS + 1.0, 0.0, 0.0);
        let row = RigRow {
            instance,
            owner,
            moved: true,
            transform: TransformValue {
                position: root.to_array(),
                ..TransformValue::default()
            },
            root_scale: [1.0; 3],
            asset: Some(asset),
            bone_ids: ids.to_vec(),
            bone_pose: animated.to_vec(),
        };
        let mut ragdolls = StableMap::default();
        ragdolls.insert(owner, settings(component, true));
        let rows = RigRows {
            of_mesh: true,
            replace: false,
            upsert: vec![row],
            remove: Vec::new(),
        };
        apply_rows(&mut sim, rows, &ragdolls);

        run(&mut sim, 3.0);
        let lay = bodies(&mut sim, instance);
        assert_eq!(lay.len(), 2);
        for at in &lay {
            let from_middle = at.length();
            // On the ground, or one bone on the other: not fallen along -y.
            assert!(
                (RADIUS + BONE - 0.05..RADIUS + 1.0).contains(&from_middle),
                "{at} is {from_middle} m out"
            );
            assert!(at.x > RADIUS - 1.0, "{at} left its side of the planet");
        }

        ragdolls.insert(owner, settings(component, false));
        follow_ragdolls(&mut sim, &ragdolls);
        let drawn = run(&mut sim, 1.0);
        assert!(bodies(&mut sim, instance).is_empty());
        let off = sim
            .with_state::<State, _>(|state, _| matches!(state.rigs[&instance].phase, Phase::Off));
        assert!(off, "it got up");
        // The blend goes from where the bones lay to the animation.
        let (first, last) = (&drawn[0], &drawn[drawn.len() - 1]);
        for &(slot, matrix) in first {
            let lying = translation(&matrix).as_dvec3() + root;
            let near = lay.iter().any(|at| at.distance(lying) < 0.3);
            assert!(
                near,
                "bone {slot} starts at {lying}, the bodies lay at {lay:?}"
            );
        }
        for &(slot, matrix) in last {
            let off = translation(&matrix).distance(translation(&animated[slot]));
            assert!(off < 0.1, "bone {slot} ends {off} m from the animation");
        }
    }
}
