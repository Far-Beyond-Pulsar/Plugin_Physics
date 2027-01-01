//! A `Transform`, velocity or size that physics cannot use never reaches the
//! simulation.

use super::parents::{put, slab, stands};
use super::*;
use crate::behavior::Rejected;
use pulsar_world_registry::pulsar_scene_model::Name;

#[test]
fn an_object_that_is_nowhere_is_left_out_until_it_is_somewhere() {
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Default");
    let (lost, body) = level.crate_([f64::NAN, 3.0, 0.0], "Default");
    let (other, _) = level.crate_([5.0, 3.0, 0.0], "Default");
    level.run(2.0);
    assert!(
        close(level.at(other).y as f32, 0.5, 0.03),
        "{}",
        level.at(other)
    );
    assert!(level.at(lost).x.is_nan(), "{}", level.at(lost));
    // The floor and the other crate; not the lost one.
    assert_eq!(simulated_counts(&level.state), (1, 2));
    assert_eq!(level.velocity(body), Vec3::ZERO);

    put(&mut level, lost, |at| at.position = [-5.0, 3.0, 0.0]);
    level.run(2.0);
    assert!(
        close(level.at(lost).y as f32, 0.5, 0.03),
        "{}",
        level.at(lost)
    );
    assert_eq!(simulated_counts(&level.state), (2, 3));
}

#[test]
fn a_move_to_nowhere_is_not_followed() {
    let mut level = Level::new();
    let floor = level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Default");
    let (crate_, _) = level.crate_([0.0, 0.5, 0.0], "Default");
    level.run(0.5);
    put(&mut level, floor, |at| at.position[1] = f64::INFINITY);
    put(&mut level, crate_, |at| at.rotation[0] = f32::NAN);
    level.run(1.0);
    let hit = level.ray([20.0, 5.0, 0.0], [20.0, -5.0, 0.0], &Filter::default());
    assert!(hit.is_some(), "the floor is where it was");
    assert_eq!(simulated_counts(&level.state), (1, 2));
}

#[test]
fn what_is_under_an_object_that_is_nowhere_stays_where_it_was() {
    let mut level = Level::new();
    let parent = level.object([0.0, 0.0, 0.0]);
    slab(&mut level, parent, [0.0, 0.0, 0.0]);
    level.run(0.1);
    put(&mut level, parent, |at| at.position[0] = f64::NAN);
    level.run(0.1);
    stands(&level, 0.0, 0.0, 0.0);
    put(&mut level, parent, |at| at.position = [10.0, 2.0, 0.0]);
    level.run(0.1);
    stands(&level, 10.0, 0.0, 2.0);
}

#[test]
fn a_velocity_that_is_not_a_number_is_not_taken() {
    let mut level = Level::new();
    let (object, body) = level.floating([0.0, 5.0, 0.0], 1.0);
    let mut component = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
    component.linear_velocity = [2.0, 0.0, 0.0];
    component.angular_velocity = [f32::NAN, 0.0, 0.0];
    drop(component);
    level.run(0.5);
    let mut component = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
    component.linear_velocity = [f32::INFINITY, 0.0, 0.0];
    drop(component);
    level.run(0.5);
    let held = level.world.get::<RigidBodyComponent>(body).unwrap();
    assert_eq!(held.angular_velocity, [0.0; 3]);
    assert!(
        close(level.velocity(body).x, 2.0, 1.0e-3),
        "{}",
        level.velocity(body)
    );
    let x = level.at(object).x;
    assert!((1.7..2.05).contains(&x), "{x} m after 1 s");
}

#[test]
fn a_character_told_to_walk_at_no_number_stands() {
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [20.0, 0.5, 20.0], "Default");
    let object = level.object([0.0, 1.5, 0.0]);
    let walker = level.attach(object, CharacterControllerComponent::default());
    level.run(1.0);
    let stood = level.at(object);
    let mut component = level
        .world
        .get_mut::<CharacterControllerComponent>(walker)
        .unwrap();
    component.desired_velocity = [f32::NAN, 0.0, 0.0];
    component.vertical_velocity = f32::INFINITY;
    drop(component);
    level.run(1.0);
    let held = level
        .world
        .get::<CharacterControllerComponent>(walker)
        .unwrap();
    assert_eq!(held.desired_velocity, [0.0; 3]);
    assert!(held.vertical_velocity.is_finite());
    assert!(
        level.at(object).distance(stood) < 0.05,
        "{}",
        level.at(object)
    );
}

/// What was logged, each once however often it was read.
fn said(level: &Level) -> Vec<String> {
    level.world.extension::<Rejected>().said()
}

fn named(level: &mut Level, object: Entity, name: &str) {
    level.world.insert(object, Name(name.to_owned()));
}

#[test]
fn a_collider_size_that_is_not_finite_is_not_taken() {
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Default");
    let changes: [fn(&mut ColliderComponent); 5] = [
        |it| it.half_extents = [f32::INFINITY, 0.5, 0.5],
        |it| it.center = [0.0, f32::NAN, 0.0],
        |it| it.rotation = [f32::NAN, 0.0, 0.0],
        |it| (it.shape, it.radius) = (ColliderShape::Sphere, f32::INFINITY),
        |it| (it.shape, it.height) = (ColliderShape::Capsule, f32::NAN),
    ];
    for (i, change) in changes.iter().enumerate() {
        let object = level.object([i as f64 * 3.0, 3.0, 0.0]);
        named(&mut level, object, &format!("bad{i}"));
        let mut collider = cuboid([0.5; 3], "Default");
        change(&mut collider);
        collider.affects_fluids = true;
        #[cfg(feature = "gpu")]
        assert_eq!(collider.collision_source(), Default::default(), "{i}");
        level.attach(object, collider);
        level.attach(object, RigidBodyComponent::default());
    }
    let (other, _) = level.crate_([-5.0, 3.0, 0.0], "Default");
    level.run(2.0);
    assert!(close(level.at(other).y as f32, 0.5, 0.03));
    // The floor and the good crate.
    assert_eq!(simulated_counts(&level.state).1, 2);
    let said = said(&level);
    assert_eq!(said.len(), changes.len(), "{said:?}");
    assert!(
        said[0].contains("`bad0`") && said[0].contains("collider size"),
        "{said:?}"
    );
}

#[test]
fn a_collider_edited_to_no_size_keeps_the_one_it_had() {
    let mut level = Level::new();
    let object = level.object([0.0; 3]);
    let collider = level.attach(object, cuboid([1.0; 3], "Default"));
    level.run(0.1);
    let mut held = level.world.get_mut::<ColliderComponent>(collider).unwrap();
    held.half_extents = [f32::NAN; 3];
    drop(held);
    level.run(0.5);
    let hit = level.ray([0.9, 5.0, 0.0], [0.9, -5.0, 0.0], &Filter::default());
    assert!(hit.is_some());
}

#[test]
fn what_is_under_a_scale_of_zero_waits_until_it_is_one_again() {
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Default");
    let parent = level.object([5.0, 0.0, 0.0]);
    put(&mut level, parent, |at| at.scale = [0.0; 3]);
    let child = slab(&mut level, parent, [0.0, 0.0, 0.0]);
    named(&mut level, child, "child");
    level.run(1.0);
    assert_eq!(simulated_counts(&level.state).1, 1, "only the floor");
    let said = said(&level);
    assert!(said
        .iter()
        .any(|it| it.contains("`child`") && it.contains("scale of zero")));

    put(&mut level, parent, |at| at.scale = [1.0; 3]);
    level.run(0.5);
    assert_eq!(simulated_counts(&level.state).1, 2);
}

#[test]
fn what_is_not_taken_of_a_velocity_or_a_capsule_is_said() {
    let mut level = Level::new();
    let (object, body) = level.floating([0.0, 5.0, 0.0], 1.0);
    named(&mut level, object, "thrown");
    let mut held = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
    held.linear_velocity = [f32::NAN; 3];
    drop(held);
    let walker = level.object([5.0, 5.0, 0.0]);
    named(&mut level, walker, "giant");
    let mut controller = CharacterControllerComponent::default();
    controller.radius = f32::INFINITY;
    level.attach(walker, controller);
    level.run(0.5);
    assert_eq!(level.at(walker).y, 5.0, "it was never given to physics");
    let said = said(&level);
    assert!(said
        .iter()
        .any(|it| it.contains("`thrown`") && it.contains("velocity")));
    assert!(said
        .iter()
        .any(|it| it.contains("`giant`") && it.contains("radius")));
}
