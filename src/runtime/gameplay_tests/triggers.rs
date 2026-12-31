//! The list of who is in a trigger now.

use super::*;

fn inside(level: &mut Level, trigger: Entity) -> Vec<Entity> {
    call(level, "physics::in_trigger", vec![trigger.into_value()])
}

#[test]
fn a_trigger_says_who_is_in_it_until_they_leave() {
    let mut level = Level::new();
    let trigger = level.object([0.0, 5.0, 0.0]);
    let mut volume = cuboid([2.0; 3], "Default");
    volume.is_trigger = true;
    level.attach(trigger, volume);
    let (first, _) = level.floating([0.0, 5.0, 0.0], 1.0);
    // Two colliders of one object count as one visitor.
    let (second, _) = level.floating([1.2, 5.0, 0.0], 1.0);
    level.attach(second, cuboid([0.2; 3], "Default"));
    level.run(0.2);
    let mut both = vec![first, second];
    both.sort_unstable_by_key(|object| object.bits());
    assert_eq!(inside(&mut level, trigger), both);
    assert!(inside(&mut level, first).is_empty(), "it has no trigger");

    let mut moved = level.world.get_mut::<Transform>(second).unwrap();
    moved.get_mut().position = [20.0, 5.0, 0.0];
    drop(moved);
    level.run(0.2);
    assert_eq!(inside(&mut level, trigger), [first]);

    for instance in attachments::instances(&level.world, first) {
        level.world.despawn(instance);
    }
    level.world.despawn(first);
    level.run(0.2);
    assert!(inside(&mut level, trigger).is_empty());
}

/// A trigger hears only what its layer collides with, as solid colliders do.
/// `Player` and `Enemy` meet `World` and not each other.
#[test]
fn a_trigger_hears_only_the_layers_it_collides_with() {
    let mut level = Level::layered();
    let trigger = level.object([0.0, 5.0, 0.0]);
    let mut volume = cuboid([2.0; 3], "Enemy");
    volume.is_trigger = true;
    level.attach(trigger, volume);
    let visitor = |level: &mut Level, x: f64, layer: &str| {
        let object = level.object([x, 5.0, 0.0]);
        let collider = level.attach(object, cuboid([0.2; 3], layer));
        let mut still = RigidBodyComponent::default();
        still.gravity_scale = 0.0;
        level.attach(object, still);
        (object, collider)
    };
    let (world, _) = visitor(&mut level, -1.0, "World");
    let (player, its_collider) = visitor(&mut level, 1.0, "Player");
    level.run(0.2);
    assert_eq!(inside(&mut level, trigger), [world]);

    let relayer = |level: &mut Level, layer: &str| {
        let held = level.world.get_mut::<ColliderComponent>(its_collider);
        held.unwrap().layer = layer.to_owned();
        level.run(0.2);
    };
    relayer(&mut level, "World");
    let mut both = vec![world, player];
    both.sort_unstable_by_key(|object| object.bits());
    assert_eq!(inside(&mut level, trigger), both);
    relayer(&mut level, "Player");
    assert_eq!(inside(&mut level, trigger), [world]);
}
