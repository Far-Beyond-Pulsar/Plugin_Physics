//! A `Transform` or a velocity that is not a number never reaches the
//! simulation.

use super::parents::{put, slab, stands};
use super::*;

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
    drop(held);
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
    drop(held);
    assert!(
        level.at(object).distance(stood) < 0.05,
        "{}",
        level.at(object)
    );
}
