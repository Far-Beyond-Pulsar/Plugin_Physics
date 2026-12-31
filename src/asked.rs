//! A value that the game sets and the simulation keeps current: a character's
//! vertical speed, a body's velocities.
//!
//! The game writes it when it likes, and the simulation's results are a frame or
//! more old when they come. So the component keeps, beside the value, what the two
//! last agreed on ([`Asked`]). What differs from that was set by the game: it gets a
//! number, goes to the simulation once, and until a result comes from a run that
//! had heard that number, no result is written over it.

use std::sync::atomic::{AtomicU64, Ordering};

/// The newest number given. One count for all, so that a component put in the
/// place of another never has a number that the simulation heard from that one.
static NEWEST: AtomicU64 = AtomicU64::new(0);

/// What the game and the simulation last agreed a value to be.
#[derive(Clone, Copy, Debug, Default)]
pub struct Asked<T> {
    /// The value the component had when it was last sent or shown; `None` before.
    known: Option<T>,
    number: u64,
}

impl<T: Copy + PartialEq> Asked<T> {
    /// Which ask the value the component was sent with is.
    pub fn number(&self) -> u64 {
        self.number
    }

    /// What was last sent or shown, which takes the place of a value that
    /// cannot be sent.
    pub fn known(&self) -> Option<T> {
        self.known
    }

    /// Before the component is sent, holding `held`: whether the game set that
    /// since, which makes it a new ask.
    pub fn note(&mut self, held: T) -> bool {
        if self.known == Some(held) {
            return false;
        }
        self.known = Some(held);
        self.number = NEWEST.fetch_add(1, Ordering::Relaxed) + 1;
        true
    }

    /// Show the simulation's `result` in the component's `held`, unless the game
    /// asked for something that the run had not heard: `heard` is the last it had.
    /// Returns whether `held` changed.
    pub fn show(&mut self, held: &mut T, result: T, heard: u64) -> bool {
        if self.number != heard || self.known != Some(*held) || *held == result {
            return false;
        }
        *held = result;
        self.known = Some(result);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_the_game_sets_is_asked_once_and_not_written_over() {
        let (mut held, mut asked) = (0.0, Asked::default());
        assert!(asked.note(held), "the first value is the game's");
        let first = asked.number();
        assert!(!asked.note(held));
        assert!(asked.show(&mut held, -1.0, first));
        assert!(!asked.note(held), "a result is not the game's");

        // Set, and a result comes before it was sent, and one after.
        held = 5.0;
        assert!(!asked.show(&mut held, -2.0, first));
        assert!(asked.note(held));
        assert!(!asked.show(&mut held, -3.0, first));
        assert_eq!(held, 5.0);
        assert!(asked.show(&mut held, 4.8, asked.number()));
        assert_eq!(held, 4.8);
    }

    #[test]
    fn a_component_in_the_place_of_another_is_heard() {
        let mut old = Asked::default();
        old.note(0.0);
        let mut new = Asked::default();
        assert!(new.note(0.0) && new.number() != old.number());
    }
}
