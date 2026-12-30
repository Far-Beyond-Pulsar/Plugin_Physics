//! The simulation goes on from the level after it panicked.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;

use physics_api::drive::{BodyDriver, BodyDriverHere, Member, Step, StepPush, StepScene};

use super::*;

/// Panics in so many of the next steps.
#[derive(Default)]
struct Breaks(AtomicU32);

impl BodyDriver for Breaks {
    fn name(&self) -> &'static str {
        "test.breaks"
    }
    fn members(&self, _: &mut Vec<Member>) {}
    fn step(&self, _: &Step, _: &dyn StepScene, _: &mut Vec<StepPush>) {
        let left = |left: u32| left.checked_sub(1);
        if (self.0)
            .try_update(Ordering::AcqRel, Ordering::Acquire, left)
            .is_ok()
        {
            panic!("a step broke");
        }
    }
}

/// A level whose simulation breaks when it is told to.
fn breakable() -> (Level, Arc<Breaks>) {
    let mut level = Level::new();
    let breaks = Arc::new(Breaks::default());
    let driver = level.world.spawn();
    level.world.insert(driver, BodyDriverHere(breaks.clone()));
    (level, breaks)
}

#[test]
fn a_body_still_rests_on_the_floor_after_a_panic() {
    let (mut level, breaks) = breakable();
    level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Default");
    let (crate_, _) = level.crate_([0.0, 0.5, 0.0], "Default");
    let (falls, _) = level.crate_([5.0, 4.0, 0.0], "Default");
    level.run(0.5);
    let before = simulated_counts(&level.state);

    breaks.0.store(1, Ordering::Release);
    level.run(3.0);
    assert_eq!(breaks.0.load(Ordering::Acquire), 0, "it broke");
    assert_eq!(simulated_counts(&level.state), before);
    for object in [crate_, falls] {
        let height = level.at(object).y;
        assert!((height - 0.5).abs() < 0.03, "at {height} m");
    }
    let floor = level.ray([20.0, 5.0, 0.0], [20.0, -5.0, 0.0], &Filter::default());
    assert!(floor.is_some(), "a query finds the floor");
}

#[test]
fn a_body_goes_on_at_its_speed_after_a_panic() {
    let (mut level, breaks) = breakable();
    let (object, body) = level.floating([0.0, 5.0, 0.0], 1.0);
    let mut component = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
    component.linear_velocity = [2.0, 0.0, 0.0];
    drop(component);
    level.run(0.5);
    breaks.0.store(1, Ordering::Release);
    level.run(2.0);
    assert!(close(level.velocity(body).x, 2.0, 1.0e-3));
    let x = level.at(object).x;
    assert!((4.5..5.01).contains(&x), "{x} m after 2.5 s");
}

/// Who counts what is in a trigger is not left with one too many.
#[test]
fn what_is_in_a_trigger_leaves_it_and_enters_it_again() {
    use crate::components::{TRIGGER_ENTER, TRIGGER_EXIT};
    use pulsar_events::gamma::{Channel, SubscribeOptions};

    let (mut level, breaks) = breakable();
    let trigger = level.object([0.0, 5.0, 0.0]);
    let mut volume = cuboid([2.0; 3], "Default");
    volume.is_trigger = true;
    level.attach(trigger, volume);
    level.floating([0.0, 5.0, 0.0], 1.0);
    // Registers the events.
    level.run(2.0 * FRAME);
    let heard = Arc::new(std::sync::Mutex::new(Vec::new()));
    let subscribed = [TRIGGER_ENTER, TRIGGER_EXIT].map(|spec| {
        let heard = heard.clone();
        let event = level.hub.descriptor_by_name(&spec.qualified_name());
        level.hub.bus().subscribe_dyn(
            event.expect("it is registered").id,
            SubscribeOptions::channel(Channel::Entity(trigger.bits())),
            move |_| heard.lock().unwrap().push(spec),
        )
    });
    breaks.0.store(1, Ordering::Release);
    level.run(0.5);
    assert_eq!(*heard.lock().unwrap(), [TRIGGER_EXIT, TRIGGER_ENTER]);
    drop(subscribed);
}

/// A level that breaks every simulation does not cost a full read a frame.
#[test]
fn physics_stands_still_after_many_panics() {
    let (mut level, breaks) = breakable();
    let (crate_, _) = level.crate_([0.0, 50.0, 0.0], "Default");
    breaks.0.store(100, Ordering::Release);
    level.run(1.0);
    assert_eq!(breaks.0.load(Ordering::Acquire), 100 - MAX_PANICS as u32);
    assert_eq!(level.at(crate_).y, 50.0);
}
