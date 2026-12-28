//! The simulation's collider set, which remembers what was touched.
//!
//! What scene queries read ([`crate::queries`]) and what a body weighs
//! (`Sim::settle_masses`) follow the colliders. Going over all
//! of them every run would cost as much as the level is large, so every
//! change is noted here as it is made. A `ColliderSet` is only reached for
//! reading; the methods that change it are these.

use std::collections::{HashMap, HashSet};
use std::ops::Deref;

use rapier3d::prelude::*;

use crate::space::{dress, Group};

fn group_of(bodies: &RigidBodySet, body: RigidBodyHandle) -> Group {
    bodies
        .get(body)
        .map_or(Group::HOME, |body| Group::of(body.user_data))
}

#[derive(Default)]
pub struct Colliders {
    set: ColliderSet,
    /// Colliders added, changed, moved or removed since
    /// [`Self::take_touched`].
    touched: HashSet<ColliderHandle>,
    /// Bodies that gained, lost or had a collider changed since
    /// [`Self::take_reshaped`].
    reshaped: HashSet<RigidBodyHandle>,
    /// The density of colliders that weigh nothing for now ([`Self::lift`]).
    lifted: HashMap<ColliderHandle, f32>,
}

impl Deref for Colliders {
    type Target = ColliderSet;

    fn deref(&self) -> &ColliderSet {
        &self.set
    }
}

impl Colliders {
    /// Adds a collider without a body, posed as `group` has it.
    pub fn insert(&mut self, collider: impl Into<Collider>, group: Group) -> ColliderHandle {
        let mut collider = collider.into();
        dress(&mut collider, group);
        let handle = self.set.insert(collider);
        self.touched.insert(handle);
        handle
    }

    pub fn insert_with_parent(
        &mut self,
        collider: impl Into<Collider>,
        body: RigidBodyHandle,
        bodies: &mut RigidBodySet,
    ) -> ColliderHandle {
        let mut collider = collider.into();
        dress(&mut collider, group_of(bodies, body));
        let handle = self.set.insert_with_parent(collider, body, bodies);
        self.touched.insert(handle);
        self.reshaped.insert(body);
        handle
    }

    pub fn get_mut(&mut self, handle: ColliderHandle) -> Option<&mut Collider> {
        self.put_back(handle);
        let collider = self.set.get_mut(handle)?;
        self.touched.insert(handle);
        self.reshaped.extend(collider.parent());
        Some(collider)
    }

    pub fn set_parent(
        &mut self,
        handle: ColliderHandle,
        body: Option<RigidBodyHandle>,
        bodies: &mut RigidBodySet,
    ) {
        self.note(handle);
        self.put_back(handle);
        self.set.set_parent(handle, body, bodies);
        if let (Some(body), Some(collider)) = (body, self.set.get_mut(handle)) {
            dress(collider, group_of(bodies, body));
        }
        self.reshaped.extend(body);
    }

    pub fn remove(
        &mut self,
        handle: ColliderHandle,
        islands: &mut IslandManager,
        bodies: &mut RigidBodySet,
        wake: bool,
    ) -> Option<Collider> {
        self.note(handle);
        self.lifted.remove(&handle);
        self.set.remove(handle, islands, bodies, wake)
    }

    /// Make `colliders`, all on one body, weigh nothing on it until one of
    /// them is changed. What the enabled ones weighed together, in the body's
    /// axes.
    pub fn lift(&mut self, colliders: &[ColliderHandle]) -> MassProperties {
        self.lower(colliders);
        let mut total = MassProperties::default();
        for &handle in colliders {
            let Some(collider) = self.set.get_mut(handle) else {
                continue;
            };
            if collider.is_enabled() {
                let on_body = collider.position_wrt_parent().copied().unwrap_or_default();
                total += collider.mass_properties().transform_by(&on_body);
            }
            self.lifted.insert(handle, collider.density());
            collider.set_density(0.0);
        }
        total
    }

    /// `colliders` weigh what they are made of.
    pub fn lower(&mut self, colliders: &[ColliderHandle]) {
        for &handle in colliders {
            self.put_back(handle);
        }
    }

    /// `handle` has its own density again.
    fn put_back(&mut self, handle: ColliderHandle) {
        if let Some(density) = self.lifted.remove(&handle) {
            if let Some(collider) = self.set.get_mut(handle) {
                collider.set_density(density);
            }
        }
    }

    fn note(&mut self, handle: ColliderHandle) {
        self.touched.insert(handle);
        self.reshaped
            .extend(self.set.get(handle).and_then(Collider::parent));
    }

    /// `body` moved or changed its kind, and its colliders with it.
    pub fn touch_body(&mut self, body: &RigidBody) {
        self.touched.extend(body.colliders());
    }

    /// `body` was put elsewhere, and its colliders are there with it. Rapier
    /// takes them along in the next step only, and before it ground is asked
    /// for where they are.
    pub fn bring(&mut self, body: &RigidBody) {
        self.touch_body(body);
        for &handle in body.colliders() {
            if let Some(collider) = self.set.get_mut(handle) {
                let local = collider.position_wrt_parent().copied();
                collider.set_position(*body.position() * local.unwrap_or_default());
            }
        }
    }

    /// `body` is to be weighed again.
    pub fn reshape(&mut self, body: RigidBodyHandle) {
        self.reshaped.insert(body);
    }

    /// The set itself, for Rapier's own calls. Whoever changes a collider
    /// through it says so with [`Self::touch_body`].
    pub fn raw(&mut self) -> &mut ColliderSet {
        &mut self.set
    }

    pub fn take_touched(&mut self) -> HashSet<ColliderHandle> {
        std::mem::take(&mut self.touched)
    }

    pub fn take_reshaped(&mut self) -> HashSet<RigidBodyHandle> {
        std::mem::take(&mut self.reshaped)
    }
}
