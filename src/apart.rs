//! Dynamic bodies and characters whose objects are under other objects.
//!
//! What is above an object takes it along in the hierarchy, but a dynamic body
//! goes where physics takes it, and a character where it walks. So its place in the world is kept here, and its
//! `Transform` is written for what it is under now: when a result says where it
//! is, and when something above it moved, also while it sleeps. One that rests
//! under what rests costs nothing.

use std::collections::HashMap;

use glam::Quat;
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::{
    local_for_entity, world_transform_of,
};
use pulsar_world_registry::pulsar_scene_model::{Transform, TransformValue};

use crate::components::{body_moves, character_moves};
use crate::hierarchy::{above, Under};
use crate::math::{quat_from_euler_degrees, StableMap, StableSet};

/// Below this many places it is not looked for bodies that are gone.
const FEW: usize = 1024;

/// Where a body is, whatever its object is under.
pub struct Apart {
    /// The component whose body moves it.
    pub component: Entity,
    /// Where it is in the world.
    pub position: [f64; 3],
    pub rotation: [f32; 3],
}

/// Whether the component `instance` still says where `object` is.
fn moves(world: &World, instance: Entity, object: Entity) -> bool {
    body_moves(world, instance, object) || character_moves(world, instance, object)
}

/// Whether two rotations are the same but for rounding.
fn same_turn(a: [f32; 3], b: [f32; 3]) -> bool {
    let [a, b] = [a, b].map(|turn| Quat::from_array(quat_from_euler_degrees(turn)));
    a.dot(b).abs() > 0.0 && (a * a.dot(b).signum() - b).length() < 1.0e-5
}

/// The places of those bodies, by object.
#[derive(Default)]
pub struct Places {
    places: StableMap<Entity, Apart>,
    /// The objects by what they are under.
    under: Under,
    /// Those whose `Transform` may not say it yet.
    due: StableSet<Entity>,
    /// Look for bodies that are gone at this many places.
    prune_at: usize,
}

impl Places {
    pub fn is_empty(&self) -> bool {
        self.places.is_empty()
    }

    pub fn insert(&mut self, object: Entity, place: Apart) {
        self.places.insert(object, place);
        self.due.insert(object);
    }

    pub fn remove(&mut self, object: Entity) {
        if self.places.remove(&object).is_some() {
            self.under.forget(object);
            self.due.remove(&object);
        }
    }

    /// How `object` is turned in the world, when its place is one of these.
    pub fn rotation(&self, object: Entity) -> Option<[f32; 3]> {
        self.places.get(&object).map(|place| place.rotation)
    }

    /// Someone turned `object`, and it stays that way in the world.
    pub fn turned(&mut self, world: &World, object: Entity) {
        if let Some(place) = self.places.get_mut(&object) {
            if let Some(now) = world_transform_of(world, object) {
                place.rotation = now.rotation;
            }
        }
    }

    /// Ground took `object` there. Returns whether its place is one of these.
    pub fn take_along(
        &mut self,
        object: Entity,
        position: [f64; 3],
        rotation: Option<[f32; 3]>,
    ) -> bool {
        let Some(place) = self.places.get_mut(&object) else {
            return false;
        };
        let rotation = rotation.unwrap_or(place.rotation);
        if (place.position, place.rotation) != (position, rotation) {
            (place.position, place.rotation) = (position, rotation);
            self.due.insert(object);
        }
        true
    }

    /// Put each where it is in the world, now that the objects `changed` moved
    /// or were given another parent. What is written goes into `written`;
    /// returns whose.
    pub fn show(
        &mut self,
        world: &mut World,
        changed: &[Entity],
        written: &mut HashMap<Entity, TransformValue>,
    ) -> Vec<Entity> {
        let mut shown = Vec::new();
        if self.places.is_empty() {
            return shown;
        }
        self.prune(world);
        for &object in changed {
            self.due.extend(self.under.of(object));
        }
        let due = std::mem::take(&mut self.due);
        for &object in &due {
            // It is under these from now on.
            self.under
                .note(object, object, above(world, object).collect());
        }
        let below = due.iter().flat_map(|&object| self.under.of(object));
        let all: StableSet<Entity> = due.iter().copied().chain(below).collect();
        // One that is under another goes after it.
        let mut order: Vec<Entity> = all.into_iter().collect();
        order.sort_by_cached_key(|&object| (above(world, object).count(), object.bits()));
        for object in order {
            let Some(place) = self.places.get(&object) else {
                continue;
            };
            if !moves(world, place.component, object) {
                self.remove(object);
                continue;
            }
            let at = TransformValue {
                position: place.position,
                rotation: place.rotation,
                ..TransformValue::default()
            };
            let local = local_for_entity(world, object, at);
            let Some(mut transform) = world.get_mut::<Transform>(object) else {
                continue;
            };
            let mut value = transform.load();
            value.position = local.position;
            // The same turn has more than one set of angles: those that someone
            // wrote stay.
            if !same_turn(value.rotation, local.rotation) {
                value.rotation = local.rotation;
            }
            // Nothing is anywhere under an object without a size.
            let somewhere = value.position.iter().all(|v| v.is_finite())
                && value.rotation.iter().all(|v| v.is_finite());
            if somewhere && value != transform.load() {
                *transform.get_mut() = value;
                written.insert(object, value);
                shown.push(object);
            }
        }
        shown
    }

    fn prune(&mut self, world: &World) {
        if self.places.len() < self.prune_at.max(FEW) {
            return;
        }
        let gone: Vec<Entity> = self
            .places
            .iter()
            .filter(|(&object, place)| !moves(world, place.component, object))
            .map(|(&object, _)| object)
            .collect();
        for object in gone {
            self.remove(object);
        }
        self.prune_at = self.places.len() * 2;
    }
}
