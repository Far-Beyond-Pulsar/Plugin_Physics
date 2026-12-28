//! Mesh colliders made of what their objects show, until all of that is there:
//! an object of a level that streams is in the world before its parts have their
//! components, and those before their meshes are loaded.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use engine_backend::scene::content::{
    content_assets, content_reach, known_reach, ContentAssets, ContentReach,
};
use glam::{DMat4, DVec3};
use pulsar_scenedb::{Entity, World};
use pulsar_solids::Region;
use pulsar_world_registry::pulsar_scene_model::attachments::{enabled_components, owner_of};

use super::{ColliderComponent, Input};
use crate::behavior::{Row, Rows, Touched};
use crate::components::collider_geometry::{self, claimed_by, Soup};
use crate::math::{carried, quat_from_euler_degrees, At, StableMap};

/// How long a collider waits, at most, for the meshes it is made from. A guess.
/// The bodies near it wait as long, so it must end.
const MAX_WAIT: Duration = Duration::from_secs(20);

/// How long it waits, once they are loaded, for all of them to show. A guess: a
/// component takes a loaded mesh in some frames later, and some show no triangles
/// at all.
const TAKES_IN: Duration = Duration::from_secs(3);

/// When to look again at an object that is still loading or does not show all its
/// meshes. A guess: gathering goes through every object under it again.
const LOOK_AGAIN: Duration = Duration::from_millis(100);

/// The colliders whose content is gathered in one frame, of those that are new to
/// a simulation that runs. A guess: their triangles are gone through elsewhere, so
/// it costs what the objects under them do.
const READ_AT_ONCE: usize = 4;

/// How far around a collider that is on its way bodies wait for it, in metres. As
/// for the ground of others ([`crate::ground`]).
const AROUND: f64 = 1.0;

/// How far around the object of a collider bodies wait while a worker finds out how
/// far its content goes, in metres. A guess: a large house. It takes a moment, and
/// only for what play brings into the world; a level knows it of its objects.
const UNTIL_KNOWN: f64 = 50.0;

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
    /// Since when its meshes are loaded, while not all of them show.
    loaded_since: Option<Instant>,
    /// It was made of what was loaded after [`MAX_WAIT`], and is made again when
    /// the rest is. The signature it was made with.
    made: Option<u64>,
    /// How far its content goes, once somebody asked, and how large its object was
    /// then. What else changes under the object while it waits is not looked at.
    reach: Option<(ContentReach, [f32; 3])>,
    /// The simulation was told so.
    is_placed: bool,
}

/// What a collider waits for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum On {
    /// Its object, or one under it, has no components yet.
    Parts,
    /// Meshes that are loading.
    Meshes,
    /// The others that are read in this frame.
    Turn,
    /// Components that have not taken their loaded meshes in.
    TakingIn,
}

impl Wait {
    fn new(now: Instant) -> Self {
        Self {
            since: now,
            next: now,
            is_arriving: false,
            loaded_since: None,
            made: None,
            reach: None,
            is_placed: false,
        }
    }

    /// The simulation is to be told where it will be: that was found out.
    fn is_found(&self) -> bool {
        !self.is_placed
            && self
                .reach
                .as_ref()
                .is_some_and(|(reach, _)| reach.get().is_some())
    }

    /// It is made of what is there, though some of it is still loading.
    fn is_over(&self) -> bool {
        let is_on_meshes = !self.is_arriving && self.loaded_since.is_none();
        is_on_meshes && self.made.is_none() && self.since.elapsed() >= MAX_WAIT
    }

    /// What does not show by now shows nothing.
    fn has_taken_in(&self) -> bool {
        self.loaded_since
            .is_some_and(|since| since.elapsed() >= TAKES_IN)
    }

    fn goes_on(&mut self, on: On) {
        let now = Instant::now();
        if self.is_arriving || on == On::Parts {
            self.since = now;
            // It was that of a part.
            self.reach = None;
        }
        self.is_arriving = on == On::Parts;
        self.next = now;
        match on {
            On::Parts => self.loaded_since = None,
            On::Meshes => {
                self.loaded_since = None;
                self.next += LOOK_AGAIN;
            }
            On::Turn => {}
            On::TakingIn => {
                // Most take it in within a few frames.
                let since = *self.loaded_since.get_or_insert(now);
                if now - since >= LOOK_AGAIN {
                    self.next += LOOK_AGAIN;
                }
            }
        }
    }
}

/// Those of `waiting` whose geometry is there by now, or will not come, and
/// those whose place is known by now.
pub(super) fn due(world: &World, waiting: &mut StableMap<Entity, Wait>) -> Vec<Entity> {
    let now = Instant::now();
    let mut due = Vec::new();
    let mut to_read = 0;
    for (instance, wait) in waiting.iter_mut() {
        let assets = || owner_of(world, *instance).map(|owner| content_assets(world, owner));
        if wait.is_arriving {
            // All of them at once: until its place is known, nobody waits for one.
            if assets().is_none_or(|assets| !assets.is_arriving) {
                due.push(*instance);
            }
        } else if wait.is_found() && wait.made.is_none() {
            due.push(*instance);
        } else if now >= wait.next {
            if to_read >= READ_AT_ONCE {
                continue;
            }
            if wait.is_over() || assets().is_none_or(|assets| !assets.is_loading) {
                due.push(*instance);
                to_read += 1;
            } else {
                // Everything under its object was walked for that.
                wait.next = now + LOOK_AGAIN;
            }
        }
    }
    due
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
/// that they wait for it. Gathering goes through every object under it, so only
/// for a collider that is new or edited: a moved one keeps the shape it has.
pub(super) fn read_geometry(
    world: &World,
    touched: &Touched,
    rows: &mut Rows<Input>,
    waiting: &mut StableMap<Entity, Wait>,
) {
    let changed: HashSet<Entity> = touched.changed.iter().copied().collect();
    // The objects to gather it of.
    let mut wanted: HashMap<Entity, DMat4> = HashMap::new();
    // The rows to be given it, with what they wait for.
    let mut asked: Vec<(usize, ContentAssets)> = Vec::new();
    let mut to_read = 0;
    for (index, row) in rows.upsert.iter_mut().enumerate() {
        if !row.cfg.cfg.uses_own_geometry() {
            waiting.remove(&row.instance);
            continue;
        }
        let signature = row.cfg.cfg.signature();
        let made = waiting.get(&row.instance).and_then(|wait| wait.made);
        if made.is_some_and(|made| made != signature) {
            // It was edited: the simulation drops the one it has.
            waiting.remove(&row.instance);
        }
        let wait = waiting.get_mut(&row.instance);
        if !rows.replace && !changed.contains(&row.instance) {
            // It only moved. One that has not been made is waited for elsewhere.
            if let Some(wait) = wait.filter(|wait| wait.made.is_none()) {
                row.say_where(world, wait);
            }
            continue;
        }
        let assets = content_assets(world, row.owner);
        // Another simulation may be told, which does not have what was made.
        let is_late =
            wait.is_some_and(|wait| wait.is_over() || rows.replace && wait.made.is_some());
        // A level's first ones are there when the simulation starts.
        let takes_turns = !rows.replace;
        let is_full = takes_turns && to_read >= READ_AT_ONCE;
        let on = if assets.is_loading && !is_late {
            Some(if assets.is_arriving {
                On::Parts
            } else {
                On::Meshes
            })
        } else {
            is_full.then_some(On::Turn)
        };
        if let Some(on) = on {
            row.waits(world, waiting, on);
            continue;
        }
        // The inverse of the pose the simulation places the collider with.
        let [x, y, z, w] = quat_from_euler_degrees(row.transform.rotation).map(f64::from);
        let placed = DMat4::from_rotation_translation(
            glam::DQuat::from_xyzw(x, y, z, w).normalize(),
            DVec3::from_array(row.transform.position),
        );
        wanted.insert(row.owner, placed.inverse());
        asked.push((index, assets));
        to_read += usize::from(takes_turns);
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
    for (index, assets) in asked {
        let row = &mut rows.upsert[index];
        let soup = gathered.get(&row.owner);
        row.takes(world, waiting, &owners, &assets, soup);
    }
}

impl Row<Input> {
    /// Give it `soup`, what its object shows (`None`: nothing), or wait on while
    /// some of its loaded meshes do not show. `owners`: [`geometry_owners`].
    fn takes(
        &mut self,
        world: &World,
        waiting: &mut StableMap<Entity, Wait>,
        owners: &HashSet<Entity>,
        assets: &ContentAssets,
        soup: Option<&Arc<Soup>>,
    ) {
        let (owner, instance) = (self.owner, self.instance);
        let is_its = |object: &&Entity| claimed_by(world, owners, **object) == Some(owner);
        let shows = |object: &Entity| soup.is_some_and(|soup| soup.shown.contains(object));
        let has_taken_in = waiting.get(&instance).is_some_and(Wait::has_taken_in);
        // A component takes a loaded mesh in some frames later. None is listed
        // here while others load.
        let is_taking_in = !has_taken_in && world.asset_work_pending();
        if is_taking_in && !assets.loaded.iter().filter(is_its).all(shows) {
            self.waits(world, waiting, On::TakingIn);
            return;
        }
        let was_made = waiting
            .get(&instance)
            .is_some_and(|wait| wait.made.is_some());
        if let (true, Some(wait)) = (assets.is_loading, waiting.get_mut(&instance)) {
            wait.made = Some(self.cfg.cfg.signature());
            wait.next = Instant::now() + LOOK_AGAIN;
        } else {
            waiting.remove(&instance);
        }
        if assets.is_loading && !was_made {
            tracing::warn!(
                "mesh collider: made after {} s with some of its meshes still loading: it is made \
                 again when they are there",
                MAX_WAIT.as_secs()
            );
        }
        let Some(soup) = soup else {
            tracing::warn!("mesh collider: the object and the objects under it show no geometry");
            return;
        };
        let (cfg, at) = (&self.cfg.cfg, At::of(&self.transform));
        self.cfg.place = soup
            .bounds
            .filter(|_| !cfg.is_trigger)
            .map(|bounds| Region {
                min: bounds.min - AROUND,
                max: bounds.max + AROUND,
            })
            .map(|shown| carried(&shown, &at, &at.then(&cfg.local_pose())));
        self.cfg.geometry = Some(soup.clone());
        self.cfg.is_remade = was_made && !assets.is_loading;
    }

    /// Its geometry is not there yet. One that was made of some of it stays as it
    /// is meanwhile, and nobody waits for it.
    fn waits(&mut self, world: &World, waiting: &mut StableMap<Entity, Wait>, on: On) {
        let wait = waiting
            .entry(self.instance)
            .or_insert_with(|| Wait::new(Instant::now()));
        wait.goes_on(on);
        if wait.made.is_none() {
            self.say_where(world, wait);
        }
    }

    /// There is none yet: say where it will be.
    fn say_where(&mut self, world: &World, wait: &mut Wait) {
        self.cfg.waits = true;
        let cfg = &self.cfg.cfg;
        if cfg.is_trigger {
            return;
        }
        let scale = self.transform.scale;
        let reach = if wait.is_arriving {
            // Asked now, it would only be that of the parts that are there.
            known_reach(world, self.owner).map(Some)
        } else {
            if wait.reach.as_ref().is_none_or(|(_, asked)| *asked != scale) {
                wait.reach = Some((content_reach(world, self.owner), scale));
            }
            wait.reach.as_ref().and_then(|(reach, _)| reach.get())
        };
        wait.is_placed = reach.is_some();
        let at = At::of(&self.transform).then(&cfg.local_pose()).position;
        self.cfg.place = reach
            .unwrap_or(Some(UNTIL_KNOWN))
            .map(|reach| Region::around(at, DVec3::splat(reach + AROUND)));
    }
}

#[cfg(test)]
mod tests;
