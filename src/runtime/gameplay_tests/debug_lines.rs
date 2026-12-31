//! What "Show Physics Debug" draws of a running level.

use super::*;
use crate::debug_draw::{DebugHere, Segment, ASLEEP, AWAKE, CONTACT, FIXED};

fn segments(level: &Level) -> Vec<Segment> {
    let here = level.world.query::<&DebugHere>().next();
    here.map_or_else(Vec::new, |(_, here)| here.0.get().1.to_vec())
}

fn of(segments: &[Segment], color: [f32; 4]) -> Vec<&Segment> {
    segments.iter().filter(|s| s.color == color).collect()
}

#[test]
fn the_setting_draws_bounds_contacts_and_sleep_state() {
    let config = engine_state::settings::global_config();
    crate::settings::register(config);
    crate::settings::choose_debug_draw(config, true);

    let mut level = Level::new();
    level.floor();
    level.crate_([0.0, 0.5, 0.0], "Default");
    level.run(0.3);
    let awake = segments(&level);
    assert_eq!(of(&awake, FIXED).len(), 12, "the floor's box");
    assert_eq!(of(&awake, AWAKE).len(), 12, "the crate's box");
    let contacts = of(&awake, CONTACT);
    assert!(!contacts.is_empty(), "the crate touches the floor");
    assert!(
        contacts.iter().any(|s| (s.to - s.from).y.abs() > 0.3),
        "a normal points up or down"
    );
    assert!(
        contacts.iter().all(|s| s.from.y.abs() < 0.5),
        "at the floor"
    );

    level.run(6.0);
    let asleep = segments(&level);
    assert_eq!(of(&asleep, ASLEEP).len(), 12, "the crate sleeps");
    assert!(of(&asleep, AWAKE).is_empty());

    crate::settings::choose_debug_draw(config, false);
}
