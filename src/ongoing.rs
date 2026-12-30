//! What a simulation has said began and not yet ended: one that panicked says
//! no more, and a script that counts who is in a trigger must not count twice
//! when the next simulation finds them there again.

use std::collections::HashMap;

use crate::behavior::PhysEvent;
use crate::components::{
    BODY_ENTERED, BODY_EXITED, COLLISION_ENTER, COLLISION_EXIT, GRID_ENTERED, GRID_LEFT,
    TRIGGER_ENTER, TRIGGER_EXIT,
};
use crate::physics_events::EventSpec;

/// Each event that something begins with, and the one that it ends with.
const PAIRS: [(EventSpec, EventSpec); 4] = [
    (COLLISION_ENTER, COLLISION_EXIT),
    (TRIGGER_ENTER, TRIGGER_EXIT),
    (BODY_ENTERED, BODY_EXITED),
    (GRID_ENTERED, GRID_LEFT),
];

/// By the event it ends with, how often it began.
#[derive(Default)]
pub struct Ongoing(HashMap<PhysEvent, u32>);

impl Ongoing {
    pub fn note(&mut self, events: &[PhysEvent]) {
        for event in events {
            if let Some((_, end)) = PAIRS.iter().find(|(begin, _)| *begin == event.spec) {
                let end = PhysEvent {
                    spec: *end,
                    ..*event
                };
                *self.0.entry(end).or_default() += 1;
            } else if let Some(times) = self.0.get_mut(event) {
                *times -= 1;
                if *times == 0 {
                    self.0.remove(event);
                }
            }
        }
    }

    /// The events that end all of it, in the same order in every run.
    pub fn end(&mut self) -> Vec<PhysEvent> {
        let mut ends: Vec<_> = self
            .0
            .drain()
            .flat_map(|(end, times)| std::iter::repeat_n(end, times as usize))
            .collect();
        ends.sort_unstable_by_key(|end| {
            let other = end.other.map_or(0, |other| other.bits());
            let PhysEvent {
                spec,
                owner,
                component,
                ..
            } = end;
            (owner.bits(), component.bits(), other, spec.class, spec.name)
        });
        ends
    }
}
