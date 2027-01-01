//! Colliders on objects that are under other objects.

use super::*;
use crate::components::PhysicsGridComponent;
use pulsar_world_registry::pulsar_scene_model::SceneWorldExt;

pub(super) fn under(level: &mut Level, parent: Entity, position: [f64; 3]) -> Entity {
    let object = level.object(position);
    level.world.reparent(object, Some(parent)).unwrap();
    object
}

/// A slab whose top is `position[1]` over `parent`.
pub(super) fn slab(level: &mut Level, parent: Entity, position: [f64; 3]) -> Entity {
    let object = under(level, parent, position);
    let mut slab = cuboid([2.0, 0.5, 2.0], "Default");
    slab.center = [0.0, -0.5, 0.0];
    level.attach(object, slab);
    object
}

pub(super) fn put(level: &mut Level, object: Entity, edit: impl FnOnce(&mut TransformValue)) {
    let mut transform = level.world.get_mut::<Transform>(object).unwrap();
    edit(transform.get_mut());
}

/// How high what is at `x` and `z` is.
pub(super) fn top(level: &Level, x: f64, z: f64) -> Option<f32> {
    let hit = level.ray([x, 50.0, z], [x, -50.0, z], &Filter::default());
    hit.map(|hit| 50.0 - hit.distance)
}

pub(super) fn stands(level: &Level, x: f64, z: f64, height: f32) {
    let found = top(level, x, z);
    assert!(
        found.is_some_and(|top| close(top, height, 0.01)),
        "{found:?} at {x}, {z}"
    );
}

/// The steps of issue 2997.
#[test]
fn a_collider_is_where_its_object_is_in_the_world_and_goes_along() {
    let mut level = Level::new();
    let a = level.object([200.0, 0.0, 0.0]);
    slab(&mut level, a, [0.0, 0.0, 5.0]);
    level.run(0.1);
    stands(&level, 200.0, 5.0, 0.0);
    assert_eq!(top(&level, 0.0, 5.0), None);

    put(&mut level, a, |at| at.position = [100.0, 3.0, 0.0]);
    level.run(0.1);
    stands(&level, 100.0, 5.0, 3.0);
    assert_eq!(top(&level, 200.0, 5.0), None);
    // Every move after the first, too.
    put(&mut level, a, |at| {
        at.position = [100.0, 4.0, 0.0];
        at.rotation = [0.0, 90.0, 0.0];
    });
    level.run(0.1);
    stands(&level, 105.0, 0.0, 4.0);
    assert_eq!(top(&level, 100.0, 5.0), None);
}

#[test]
fn it_is_so_under_any_number_of_parents_of_any_size() {
    let mut level = Level::new();
    let top_most = level.object([10.0, 0.0, 0.0]);
    put(&mut level, top_most, |at| at.scale = [2.0; 3]);
    let middle = under(&mut level, top_most, [0.0, 0.0, 5.0]);
    let object = under(&mut level, middle, [5.0, 0.0, 0.0]);
    let mut cube = cuboid([1.0; 3], "Default");
    cube.scale_with_object = true;
    level.attach(object, cube);
    level.run(0.1);
    // Twice as far, and twice as large.
    stands(&level, 21.9, 10.0, 2.0);
    assert_eq!(top(&level, 22.1, 10.0), None);

    // The middle one, then what is over it, then its size.
    put(&mut level, middle, |at| at.position[2] = 10.0);
    level.run(0.1);
    stands(&level, 20.0, 20.0, 2.0);
    put(&mut level, top_most, |at| at.position[0] = 0.0);
    level.run(0.1);
    stands(&level, 10.0, 20.0, 2.0);
    put(&mut level, top_most, |at| at.scale = [1.0; 3]);
    level.run(0.1);
    stands(&level, 5.0, 10.0, 1.0);
    assert_eq!(top(&level, 6.1, 10.0), None);
    // Its own place on what moves.
    put(&mut level, object, |at| at.position[0] = 8.0);
    level.run(0.1);
    stands(&level, 8.0, 10.0, 1.0);
    assert_eq!(top(&level, 5.0, 10.0), None);
}

/// One that is given another parent, comes later, or loses its parent.
#[test]
fn it_goes_with_the_parent_it_has_now() {
    let mut level = Level::new();
    let (a, b) = (
        level.object([20.0, 0.0, 0.0]),
        level.object([-20.0, 0.0, 0.0]),
    );
    let first = slab(&mut level, a, [0.0, 0.0, 0.0]);
    level.run(0.1);
    put(&mut level, a, |at| at.position[2] = 10.0);
    level.run(0.1);
    // Under one that moves already.
    slab(&mut level, a, [0.0, 0.0, 10.0]);
    level.world.reparent(first, Some(b)).unwrap();
    level.run(0.1);
    stands(&level, -20.0, 0.0, 0.0);
    stands(&level, 20.0, 20.0, 0.0);
    assert_eq!(top(&level, 20.0, 10.0), None);
    put(&mut level, a, |at| at.position[1] = 2.0);
    put(&mut level, b, |at| at.position[1] = 1.0);
    level.run(0.1);
    stands(&level, -20.0, 0.0, 1.0);
    stands(&level, 20.0, 20.0, 2.0);
    level.world.reparent(first, None).unwrap();
    level.run(0.1);
    stands(&level, 0.0, 0.0, 0.0);
    put(&mut level, b, |at| at.position[1] = 5.0);
    level.run(0.1);
    stands(&level, 0.0, 0.0, 0.0);
}

/// What lies on it goes where it goes, when a script moves what it is under.
#[test]
fn what_lies_on_a_moved_parents_collider_is_taken_along() {
    let mut level = Level::new();
    let a = level.object([0.0; 3]);
    slab(&mut level, a, [3.0, 0.0, 0.0]);
    let (falls, _) = level.crate_([3.0, 0.5, 0.0], "Default");
    level.run(0.5);
    for frame in 1..=120 {
        // It speeds up and goes 2 m/s.
        let time = f64::from(frame) * f64::from(FRAME);
        let along = if time < 1.0 {
            time * time
        } else {
            2.0 * time - 1.0
        };
        put(&mut level, a, |at| at.position[2] = along);
        level.frame(FRAME);
    }
    let at = level.at(falls);
    assert!((at.z - 3.0).abs() < 0.2, "{at}");
    assert!((at.y - 0.5).abs() < 0.05, "{at}");
}

/// The colliders under an object with a body are that body's.
#[test]
fn a_body_has_the_colliders_under_its_object() {
    let mut level = Level::new();
    level.floor();
    // A table: legs under a board, none of them an object with a body.
    let table = level.object([0.0, 3.0, 0.0]);
    level.attach(table, cuboid([1.0, 0.1, 1.0], "Default"));
    let body = RigidBodyComponent::default();
    let instance = level.attach(table, body);
    for (x, z) in [(-0.9, -0.9), (0.9, -0.9), (-0.9, 0.9), (0.9, 0.9)] {
        let leg = under(&mut level, table, [x, -0.6, z]);
        level.attach(leg, cuboid([0.1, 0.5, 0.1], "Default"));
    }
    level.run(2.0);
    let at = level.at(table);
    assert!((at.y - 1.1).abs() < 0.05, "it stands on its legs: {at}");
    let around = Shape::Box {
        half_extents: Vec3::splat(5.0),
    };
    let around = Placed::at(around, DVec3::new(0.0, 5.5, 0.0));
    let found = level.physics().overlaps(&around, &Filter::default());
    assert_eq!(found.len(), 5, "{found:?}");

    // It loses its body: what is under it stands where it is.
    level.world.despawn(instance);
    put(&mut level, table, |at| at.position[1] = 5.0);
    level.run(0.5);
    stands(&level, 0.0, 0.0, 5.1);
    let down = level.ray([0.9, 2.0, 0.9], [0.9, 10.0, 0.9], &Filter::default());
    assert!(close(down.unwrap().distance, 1.9, 0.01));
}

/// Of each kind of body, however it is moved, and when it comes later.
#[test]
fn it_goes_with_a_kinematic_parent_and_a_part_of_it_moves_on_that() {
    let mut level = Level::new();
    let lift = level.object([10.0, 0.0, 0.0]);
    let arm = under(&mut level, lift, [0.0; 3]);
    slab(&mut level, arm, [0.0, 0.0, 5.0]);
    level.run(0.1);
    stands(&level, 10.0, 5.0, 0.0);
    // Something moved it before it had a body.
    put(&mut level, lift, |at| at.position[1] = 0.5);
    level.run(0.1);
    let mut body = RigidBodyComponent::default();
    body.body_type = BodyType::Kinematic;
    level.attach(lift, body);
    level.run(0.1);
    stands(&level, 10.0, 5.0, 0.5);
    put(&mut level, lift, |at| at.position[1] = 2.0);
    level.run(0.1);
    stands(&level, 10.0, 5.0, 2.0);
    put(&mut level, arm, |at| at.rotation[1] = 90.0);
    level.run(0.1);
    stands(&level, 15.0, 0.0, 2.0);
    put(&mut level, lift, |at| at.position[0] = 0.0);
    level.run(0.1);
    stands(&level, 5.0, 0.0, 2.0);
    assert_eq!(top(&level, 10.0, 5.0), None);
}

/// Far out, where an f32 has half a metre: a house on a planet that turns.
#[test]
fn it_is_exact_on_something_as_large_as_a_planet() {
    const RADIUS: f64 = 6.0e6;
    let mut level = Level::new();
    let planet = level.object([0.0, -RADIUS, 0.0]);
    slab(&mut level, planet, [0.0, RADIUS, 0.0]);
    slab(&mut level, planet, [3000.0, RADIUS, 0.0]);
    level.run(0.1);
    stands(&level, 0.0, 0.0, 0.0);
    for _ in 0..30 {
        put(&mut level, planet, |at| at.position[0] += 0.5);
        level.frame(FRAME);
    }
    level.run(0.1);
    stands(&level, 16.9, 0.0, 0.0);
    stands(&level, 3013.1, 0.0, 0.0);
    assert_eq!(top(&level, 12.9, 0.0), None);
    assert_eq!(top(&level, 3017.1, 0.0), None);
}

/// In a ship with a physics grid the grid has what is under it, as before.
#[test]
fn a_physics_grid_has_what_is_under_its_object() {
    let mut level = Level::new();
    let fleet = level.object([0.0; 3]);
    let ship = under(&mut level, fleet, [10.0, 0.0, 0.0]);
    let grid = PhysicsGridComponent {
        half_extents: [5.0; 3],
        ..PhysicsGridComponent::default()
    };
    level.attach(ship, grid);
    slab(&mut level, ship, [0.0, 1.0, 0.0]);
    level.run(0.1);
    stands(&level, 10.0, 0.0, 1.0);
    put(&mut level, ship, |at| at.position[2] = 20.0);
    level.run(0.1);
    stands(&level, 10.0, 20.0, 1.0);
}

/// What does not move is told once.
#[test]
fn a_parent_at_rest_sends_nothing() {
    let mut level = Level::new();
    let a = level.object([0.0; 3]);
    for x in 0..20 {
        slab(&mut level, a, [f64::from(x) * 5.0, 0.0, 0.0]);
    }
    level.run(0.1);
    put(&mut level, a, |at| at.position[1] = 1.0);
    level.run(0.5);
    let hierarchy = level
        .world
        .extension::<std::sync::Mutex<crate::hierarchy::Hierarchy>>();
    let none = HashSet::new();
    let touched = |moved| crate::behavior::Touched {
        rescan: false,
        changed: Vec::new(),
        removed: Vec::new(),
        relinked: &[],
        reparented: &[],
        moved,
        carried: &[],
    };
    let mut hierarchy = hierarchy.lock().unwrap();
    let still = hierarchy.follow(&level.world, &touched(&none));
    assert!(still.reread.is_empty() && still.carriers.is_empty());
    // One that moves is one, whatever is under it.
    let one = HashSet::from([a]);
    let moves = hierarchy.follow(&level.world, &touched(&one));
    assert!(moves.reread.is_empty(), "{:?}", moves.reread);
    assert_eq!(moves.carriers.len(), 1);
}

/// What moves others is looked at when something happens to it, and only then.
#[test]
fn a_carrier_nothing_happens_to_is_not_looked_at() {
    let mut level = Level::new();
    let parents: Vec<Entity> = (0..3)
        .map(|i| {
            let parent = level.object([f64::from(i) * 10.0, 0.0, 0.0]);
            slab(&mut level, parent, [0.0, 1.0, 0.0]);
            parent
        })
        .collect();
    level.run(0.1);
    for &parent in &parents {
        put(&mut level, parent, |at| at.position[2] = 20.0);
    }
    level.run(0.1);
    let hierarchy = level
        .world
        .extension::<std::sync::Mutex<crate::hierarchy::Hierarchy>>();
    let looked = || hierarchy.lock().unwrap().looked;

    let before = looked();
    level.run(0.5);
    assert_eq!(looked(), before, "nothing happened");

    put(&mut level, parents[0], |at| at.position[2] = 30.0);
    level.run(0.1);
    assert_eq!(looked(), before + 1, "the one that moved");
    stands(&level, 0.0, 30.0, 1.0);

    // One that gets a body goes with that, and is no carrier any more.
    let body = RigidBodyComponent {
        body_type: BodyType::Kinematic,
        ..RigidBodyComponent::default()
    };
    let body = level.attach(parents[1], body);
    level.run(0.1);
    assert_eq!(looked(), before + 2);
    put(&mut level, parents[1], |at| at.position[2] = 40.0);
    level.run(0.1);
    assert_eq!(looked(), before + 2, "its body takes it");
    stands(&level, 10.0, 40.0, 1.0);

    // Switched off, it is one that something moves again.
    level
        .world
        .get_mut::<RigidBodyComponent>(body)
        .unwrap()
        .enabled = false;
    level.run(0.1);
    put(&mut level, parents[1], |at| at.position[2] = 50.0);
    level.run(0.1);
    stands(&level, 10.0, 50.0, 1.0);
}

/// What a character carries is part of it: it is not in its own way.
#[test]
fn a_character_is_not_in_the_way_of_what_it_carries() {
    let mut level = Level::new();
    level.floor();
    let who = level.object([0.0, 1.0, 0.0]);
    let mut walker = CharacterControllerComponent::default();
    walker.desired_velocity = [3.0, 0.0, 0.0];
    level.attach(who, walker);
    let shield = under(&mut level, who, [0.5, 0.0, 0.0]);
    level.attach(shield, cuboid([0.1, 0.4, 0.4], "Default"));
    level.run(2.0);
    let x = level.at(who).x;
    assert!((5.0..6.5).contains(&x), "{x}");
    let hit = level.ray([x + 5.0, 1.0, 0.0], [x, 1.0, 0.0], &Filter::default());
    let hit = hit.expect("the shield");
    assert_eq!(hit.object, Some(shield));
    assert!(close(hit.distance, 4.4, 0.1), "{}", hit.distance);
}
