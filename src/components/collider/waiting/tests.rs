use super::*;

/// Every collider whose place became known is looked at, and of those whose
/// geometry is there as many as are read in one frame.
#[test]
fn all_that_arrived_are_due_at_once() {
    let mut world = World::new();
    let now = Instant::now();
    let count = 3 * READ_AT_ONCE;
    for is_arriving in [true, false] {
        let mut waiting = StableMap::default();
        for _ in 0..count {
            let wait = Wait {
                since: now,
                next: now,
                is_arriving,
            };
            waiting.insert(world.spawn(), wait);
        }
        let expected = if is_arriving { count } else { READ_AT_ONCE };
        assert_eq!(due(&world, &waiting).len(), expected);
    }
}
