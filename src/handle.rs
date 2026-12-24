//! The simulated scene as others reach it ([`physics_api::world::Physics`]):
//! the last snapshot to ask, and a queue of pushes for the next run.

use std::collections::HashSet;
use std::sync::{Arc, Mutex, RwLock};

use glam::Vec3;
use physics_api::world::{Blast, Bulk, Filter, Found, Hit, LayerMask, Physics, Placed, Push, Ray};
use pulsar_scenedb::Entity;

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

    fn push(&self, push: Push) {
        self.ask(Asked::Push(push));
    }

    fn blast(&self, blast: Blast) {
        self.ask(Asked::Blast(blast));
    }
}
