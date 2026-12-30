//! Bodies that go where another body's object takes them.
//!
//! A kinematic or static body on an object under a dynamic body or a character
//! follows that. Were the two to touch, it would push away what it follows, and
//! follow it there again. So they pass through each other
//! ([`crate::space::Hooks`]), as the colliders of one body do.

use std::collections::HashMap;

use pulsar_scenedb::Entity;
use rapier3d::prelude::*;

use crate::math::StableMap;
use crate::sim::Sim;
use crate::space;

#[derive(Default)]
pub struct Borne {
    /// The objects each body's object is under.
    above: StableMap<RigidBodyHandle, Vec<Entity>>,
    /// The bodies of those.
    by: StableMap<RigidBodyHandle, Vec<RigidBodyHandle>>,
    changed: bool,
}

impl Borne {
    /// `body` goes with the objects `above` it.
    pub fn set(&mut self, body: RigidBodyHandle, above: &[Entity]) {
        if above.is_empty() {
            self.forget(body);
        } else if self.above.get(&body).map(Vec::as_slice) != Some(above) {
            self.above.insert(body, above.to_vec());
            self.changed = true;
        }
    }

    /// `body` is gone or goes its own way.
    pub fn forget(&mut self, body: RigidBodyHandle) {
        self.above.remove(&body);
        self.by.remove(&body);
    }

    pub fn is_empty(&self) -> bool {
        self.by.is_empty()
    }

    /// The bodies that go where `other` takes them.
    pub fn with(&self, other: RigidBodyHandle) -> Vec<RigidBodyHandle> {
        let bodies = self.by.iter().filter(|(_, by)| by.contains(&other));
        bodies.map(|(&body, _)| body).collect()
    }

    /// Whether `body` goes where `other` takes it.
    pub fn goes_with(&self, body: RigidBodyHandle, other: RigidBodyHandle) -> bool {
        self.by.get(&body).is_some_and(|by| by.contains(&other))
    }
}

/// Find the bodies again when some came or went, and have the colliders of what
/// is borne ask whom they may touch.
pub fn settle(sim: &mut Sim) {
    if sim.borne.above.is_empty() {
        return;
    }
    if std::mem::take(&mut sim.borne.changed) || !sim.dirty.is_empty() {
        let bodies: &HashMap<Entity, RigidBodyHandle> = &sim.owner_body;
        let borne = sim.borne.above.iter().filter_map(|(&body, above)| {
            let by: Vec<_> = above
                .iter()
                .filter_map(|object| bodies.get(object).copied())
                .collect();
            (!by.is_empty()).then_some((body, by))
        });
        sim.borne.by = borne.collect();
    }
    for &body in sim.borne.by.keys() {
        let colliders = sim.bodies.get(body).map_or(&[][..], RigidBody::colliders);
        for &collider in colliders {
            let asks = sim.colliders.get(collider).is_none_or(space::is_borne);
            if asks {
                continue;
            }
            if let Some(collider) = sim.colliders.raw().get_mut(collider) {
                space::bear(collider);
            }
        }
    }
}
