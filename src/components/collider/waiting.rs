//! Mesh colliders made of what their objects show, until all of that is there:
//! an object of a level that streams is in the world before its parts have their
//! components, and those before their meshes are loaded.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use engine_backend::scene::content::{content_assets, content_reach};
use glam::{DMat4, DVec3};
use pulsar_scenedb::{Entity, World};
use pulsar_solids::Region;
use pulsar_world_registry::pulsar_scene_model::attachments::{enabled_components, owner_of};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::world_matrix_of;

use super::{ColliderComponent, Input};
use crate::behavior::{Row, Rows, Touched};
use crate::components::collider_geometry::{self, claimed_by, Soup};
use crate::math::{quat_from_euler_degrees, StableMap};

/// How long a collider waits, at most, for the geometry it is made from.
const MAX_WAIT: Duration = Duration::from_secs(30);

/// When to look again at an object whose meshes are loaded and do not all show.
const LOOK_AGAIN: Duration = Duration::from_millis(100);

/// The colliders whose geometry is read in one frame, of those that are new to
/// a simulation that runs.
const READ_AT_ONCE: usize = 4;

/// How far around a collider that is on its way bodies wait for it, in metres.
const AROUND: f64 = 1.0;

/// The colliders of a world whose geometry is still loading.
#[derive(Default)]
pub(super) struct Waiting(pub(super) Mutex<StableMap<Entity, Wait>>);

pub(super) struct Wait {
    /// When it began, or when all it is made from had its components.
    since: Instant,
    /// Not to be looked at before.
    next: Instant,
    /// Some of what it is made from has no components yet
    /// (`ContentAssets::is_arriving`), so its place is not known either.
    is_arriving: bool,
}

impl Wait {
    fn is_over(&self) -> bool {
        !self.is_arriving && self.since.elapsed() >= MAX_WAIT
    }
}

/// Those of `waiting` whose geometry is there by now, or will not come, and
/// those whose place is known by now.
pub(super) fn due(world: &World, waiting: &StableMap<Entity, Wait>) -> Vec<Entity> {
    let now = Instant::now();
    let assets =
        |instance: Entity| owner_of(world, instance).map(|owner| content_assets(world, owner));
    // All of them at once: until its place is known, nobody waits for one.
    let arrived = waiting.iter().filter(|(instance, wait)| {
        wait.is_arriving && assets(**instance).is_none_or(|assets| !assets.is_arriving)
    });
    let loaded = waiting.iter().filter(|(instance, wait)| {
        let is_loaded = || assets(**instance).is_none_or(|assets| !assets.is_loading);
        !wait.is_arriving && (wait.is_over() || now >= wait.next && is_loaded())
    });
    arrived
        .chain(loaded.take(READ_AT_ONCE))
        .map(|(instance, _)| *instance)
        .collect()
}

/// Every object with a collider that is made of what it shows. A triangle is
/// part of the nearest one's above it, whichever of them are read now.
fn geometry_owners(world: &World) -> HashSet<Entity> {
    enabled_components::<ColliderComponent>(world)
        .filter(|(_, _, collider)| collider.enabled && collider.uses_own_geometry())
        .map(|(_, owner, _)| owner)
        .collect()
}

/// Give the colliders made from their object's geometry that geometry, or note
/// that they wait for it. Gathering reads every triangle under the object, so
/// only for a collider that is new or edited: a moved one keeps the shape it has.
pub(super) fn read_geometry(
    world: &World,
    touched: &Touched,
    rows: &mut Rows<Input>,
    waiting: &mut StableMap<Entity, Wait>,
) {
    let changed: HashSet<Entity> = touched.changed.iter().copied().collect();
    // The objects to gather it of.
    let mut wanted: HashMap<Entity, DMat4> = HashMap::new();
    // The rows to be given it, with their objects that are to show something.
    let mut asked: Vec<(usize, Vec<Entity>)> = Vec::new();
    for (index, row) in rows.upsert.iter_mut().enumerate() {
        if !row.cfg.cfg.uses_own_geometry() {
            waiting.remove(&row.instance);
            continue;
        }
        let wait = waiting.get(&row.instance);
        if !rows.replace && wait.is_none() && !changed.contains(&row.instance) {
            continue;
        }
        let assets = content_assets(world, row.owner);
        let is_late = wait.is_some_and(Wait::is_over);
        // A level's first ones are there when the simulation starts.
        let is_full = !rows.replace && asked.len() >= READ_AT_ONCE;
        if is_full || assets.is_loading && !is_late {
            row.waits(world, waiting, Duration::ZERO, assets.is_arriving);
            continue;
        }
        // The inverse of the pose the simulation places the collider with.
        let [x, y, z, w] = quat_from_euler_degrees(row.transform.rotation).map(f64::from);
        let placed = DMat4::from_rotation_translation(
            glam::DQuat::from_xyzw(x, y, z, w).normalize(),
            DVec3::from_array(row.transform.position),
        );
        wanted.insert(row.owner, placed.inverse());
        asked.push((index, assets.loaded));
    }
    if wanted.is_empty() {
        return;
    }
    profiling::profile_scope!("Physics::ColliderGeometry");
    let owners = geometry_owners(world);
    let gathered: HashMap<Entity, Arc<Soup>> = collider_geometry::gather(world, &owners, &wanted)
        .into_iter()
        .map(|(owner, soup)| (owner, Arc::new(soup)))
        .collect();
    for (index, loaded) in asked {
        let row = &mut rows.upsert[index];
        let soup = gathered.get(&row.owner);
        let owner = row.owner;
        let is_its = |object: &&Entity| claimed_by(world, &owners, **object) == Some(owner);
        // A component takes a loaded mesh in some frames later.
        let shows = |object: &Entity| soup.is_some_and(|soup| soup.shown.contains(object));
        let is_late = waiting.get(&row.instance).is_some_and(Wait::is_over);
        if !is_late && world.asset_work_pending() && !loaded.iter().filter(is_its).all(shows) {
            row.waits(world, waiting, LOOK_AGAIN, false);
            continue;
        }
        waiting.remove(&row.instance);
        if is_late {
            tracing::warn!(
                "mesh collider: made after {} s with its geometry still loading: some of it may \
                 be missing",
                MAX_WAIT.as_secs()
            );
        }
        let Some(soup) = soup else {
            tracing::warn!("mesh collider: the object and the objects under it show no geometry");
            continue;
        };
        let cfg = &row.cfg.cfg;
        row.cfg.place = (!cfg.is_trigger && cfg.is_in_place()).then(|| Region {
            min: soup.bounds.min - AROUND,
            max: soup.bounds.max + AROUND,
        });
        row.cfg.geometry = Some(soup.clone());
    }
}

impl Row<Input> {
    /// Its geometry is not there yet. Look at it again `after` that long, or,
    /// while it `is_arriving`, when all under its object has its components.
    fn waits(
        &mut self,
        world: &World,
        waiting: &mut StableMap<Entity, Wait>,
        after: Duration,
        is_arriving: bool,
    ) {
        let now = Instant::now();
        let wait = waiting.entry(self.instance).or_insert(Wait {
            since: now,
            next: now,
            is_arriving,
        });
        if wait.is_arriving {
            wait.since = now;
        }
        wait.is_arriving = is_arriving;
        wait.next = now + after;
        self.cfg.waits = true;
        let cfg = &self.cfg.cfg;
        if cfg.is_trigger || !cfg.is_in_place() {
            return;
        }
        let at = world_matrix_of(world, self.owner).map(|matrix| matrix.w_axis.truncate());
        self.cfg.place = at
            .zip(content_reach(world, self.owner))
            .map(|(at, reach)| Region::around(at, DVec3::splat(reach + AROUND)));
    }
}

#[cfg(test)]
mod tests;
