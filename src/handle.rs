//! The simulated scene as others reach it ([`physics_api::world::Physics`]):
//! the last snapshot to ask, and a queue of pushes for the next run.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, RwLock};

use glam::Vec3;
use physics_api::world::{Blast, Bulk, Filter, Found, Hit, LayerMask, Physics, Placed, Push, Ray};
use pulsar_scenedb::Entity;

use crate::behavior::PhysEvent;
use crate::components::{TRIGGER_ENTER, TRIGGER_EXIT};
use crate::groups::Layers;
use crate::pushes::{Asked, Pushed};
use crate::queries::Snapshot;

/// Pushes kept for the next run: a script that pushes in a loop is cut off
/// here.
const MAX_PUSHES: usize = 100_000;

#[derive(Default)]
pub struct Handle {
    /// Replaced once a frame, before anything asks.
    snapshot: RwLock<Arc<Snapshot>>,
    /// `None` until the simulation read the project's table.
    layers: RwLock<Option<Layers>>,
    pushes: Mutex<Vec<Asked>>,
    /// Layer names that were warned about.
    unknown: Mutex<HashSet<String>>,
    /// Who is in the triggers, as the events said.
    inside: Mutex<Inside>,
}

macro_rules! held {
    ($lock:expr) => {
        $lock.unwrap_or_else(|poisoned| poisoned.into_inner())
    };
}

impl Handle {
    pub fn show(&self, snapshot: Arc<Snapshot>) {
        *held!(self.snapshot.write()) = snapshot;
    }

    /// Keep count of who entered and left a trigger.
    pub fn note(&self, events: &[PhysEvent]) {
        held!(self.inside.lock()).note(events);
    }

    pub fn set_layers(&self, layers: Layers) {
        *held!(self.layers.write()) = Some(layers);
        held!(self.unknown.lock()).clear();
    }

    /// What was asked for since the last call, in a frame of `seconds`.
    pub fn take_pushes(&self, seconds: f32) -> Vec<Pushed> {
        std::mem::take(&mut *held!(self.pushes.lock()))
            .into_iter()
            .map(|asked| Pushed { asked, seconds })
            .collect()
    }

    fn ask(&self, asked: Asked) {
        let mut pushes = held!(self.pushes.lock());
        if pushes.len() < MAX_PUSHES {
            pushes.push(asked);
        }
    }
}

/// Who is in each object's triggers, and by how many pairs of colliders.
#[derive(Default)]
struct Inside(HashMap<Entity, HashMap<Entity, u32>>);

impl Inside {
    fn note(&mut self, events: &[PhysEvent]) {
        for event in events {
            let Some(other) = event.other else {
                continue;
            };
            if event.spec == TRIGGER_ENTER {
                *self
                    .0
                    .entry(event.owner)
                    .or_default()
                    .entry(other)
                    .or_default() += 1;
            } else if event.spec == TRIGGER_EXIT {
                let Some(visitors) = self.0.get_mut(&event.owner) else {
                    continue;
                };
                if let Some(pairs) = visitors.get_mut(&other) {
                    *pairs -= 1;
                    if *pairs == 0 {
                        visitors.remove(&other);
                    }
                }
                if visitors.is_empty() {
                    self.0.remove(&event.owner);
                }
            }
        }
    }

    fn of(&self, object: Entity) -> Vec<Entity> {
        let visitors = self.0.get(&object).into_iter().flat_map(HashMap::keys);
        let mut visitors: Vec<Entity> = visitors.copied().collect();
        visitors.sort_unstable_by_key(|visitor| visitor.bits());
        visitors
    }
}

impl Physics for Handle {
    fn layers(&self, names: &str) -> LayerMask {
        let layers = held!(self.layers.read());
        let Some(layers) = &*layers else {
            return LayerMask::ALL;
        };
        layers.mask(names, |name| {
            if held!(self.unknown.lock()).insert(name.to_owned()) {
                let meaning = if layers.on() {
                    "the project's collision layers have no such layer"
                } else {
                    "the project has no collision layers, so everything is found"
                };
                tracing::warn!("a physics query names the layer `{name}`: {meaning}");
            }
        })
    }

    fn raycast(&self, ray: &Ray, filter: &Filter) -> Option<Hit> {
        held!(self.snapshot.read()).raycast(ray, filter)
    }

    fn raycast_all(&self, ray: &Ray, filter: &Filter) -> Vec<Hit> {
        held!(self.snapshot.read()).raycast_all(ray, filter)
    }

    fn sweep(&self, shape: &Placed, direction: Vec3, length: f32, filter: &Filter) -> Option<Hit> {
        held!(self.snapshot.read()).sweep(shape, direction, length, filter)
    }

    fn overlaps(&self, shape: &Placed, filter: &Filter) -> Vec<Found> {
        held!(self.snapshot.read()).overlaps(shape, filter)
    }

    fn bulk(&self, object: Entity) -> Option<Bulk> {
        held!(self.snapshot.read()).bulk(object)
    }

    fn inside(&self, object: Entity) -> Vec<Entity> {
        held!(self.inside.lock()).of(object)
    }

    fn push(&self, push: Push) {
        self.ask(Asked::Push(push));
    }

    fn blast(&self, blast: Blast) {
        self.ask(Asked::Blast(blast));
    }
}
