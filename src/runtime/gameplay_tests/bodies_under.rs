//! Rigid bodies on objects that are under other objects.

use super::parents::{put, slab, stands, top, under};
use super::*;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::reparent_keeping_world;
use pulsar_world_registry::pulsar_scene_model::SceneWorldExt;

fn body(kind: BodyType) -> RigidBodyComponent {
    let mut body = RigidBodyComponent::default();
    body.body_type = kind;
    body
}

/// A one-metre crate of `kind` under `parent`; its object and its component.
fn crate_under(
    level: &mut Level,
    parent: Entity,
    position: [f64; 3],
    kind: BodyType,
) -> (Entity, Entity) {
    let object = under(level, parent, position);
    level.attach(object, cuboid([0.5; 3], "Default"));
    let instance = level.attach(object, body(kind));
    (object, instance)
}

fn world_at(level: &Level, object: Entity) -> DVec3 {
    world_transform_of(&level.world, object)
        .unwrap()
        .position
        .into()
}

fn near(a: DVec3, b: [f64; 3], by: f64) {
    assert!(a.distance(b.into()) < by, "{a} is not at {b:?}");
}

#[test]
fn a_body_of_each_kind_is_where_its_object_is_in_the_world() {
    for kind in [BodyType::Dynamic, BodyType::Kinematic, BodyType::Static] {
        let mut level = Level::new();
        let top_most = level.object([10.0, 0.0, 0.0]);
        put(&mut level, top_most, |at| {
            at.scale = [2.0; 3];
            at.rotation = [0.0, 90.0, 0.0];
        });
        let middle = under(&mut level, top_most, [0.0, 0.0, 5.0]);
        let (object, _) = crate_under(&mut level, middle, [0.0, 1.0, 0.0], kind);
        // Its shape takes the size of what it is under.
        let collider = attachments::instances(&level.world, object)[0];
        let mut shape = level.world.get_mut::<ColliderComponent>(collider).unwrap();
        shape.scale_with_object = true;
        drop(shape);
        level.fixed([20.0, 0.5, 0.0], [2.0, 0.5, 2.0], "Default");
        let before = level.world.get::<Transform>(object).unwrap().load();
        level.run(1.0);
        near(world_at(&level, object), [20.0, 2.0, 0.0], 0.02);
        stands(&level, 20.0, 0.0, 3.0);
        assert_eq!(
            top(&level, 21.9, 0.0),
            Some(1.0),
            "{kind:?}: it is 2 m wide"
        );
        assert_eq!(top(&level, 0.0, 0.0), None);
        let after = level.world.get::<Transform>(object).unwrap().load();
        assert_eq!(after.scale, before.scale);
    }
}

/// It falls down in the world, whichever way its parent is turned and mirrored.
#[test]
fn a_dynamic_body_falls_and_rests_under_a_turned_and_mirrored_parent() {
    let mut level = Level::new();
    level.floor();
    let parent = level.object([5.0, 10.0, 0.0]);
    put(&mut level, parent, |at| {
        at.rotation = [0.0, 0.0, 90.0];
        at.scale = [-2.0, 2.0, 2.0];
    });
    let (object, _) = crate_under(&mut level, parent, [2.0, 0.0, 0.0], BodyType::Dynamic);
    let start = world_at(&level, object);
    near(start, [5.0, 6.0, 0.0], 1.0e-4);
    level.run(3.0);
    near(world_at(&level, object), [5.0, 0.5, 0.0], 0.02);
    // On screen it stands as it does in the simulation.
    let shown = world_transform_of(&level.world, object).unwrap();
    let hit = level.ray([5.0, 5.0, 0.0], [5.0, 0.0, 0.0], &Filter::default());
    assert_eq!(hit.unwrap().object, Some(object));
    assert!(shown.position[1] > 0.45, "{shown:?}");
}

/// A script that moves the parent does not move a dynamic body, awake or asleep,
/// and nothing is written while all of it rests.
#[test]
fn a_dynamic_body_stays_where_physics_has_it_when_its_parent_moves() {
    for asleep in [false, true] {
        let mut level = Level::new();
        level.floor();
        let folder = level.object([0.0; 3]);
        let (object, instance) =
            crate_under(&mut level, folder, [3.0, 0.5, 0.0], BodyType::Dynamic);
        // One that is under it goes along with it, not with the folder.
        let lid = under(&mut level, object, [0.0, 1.0, 0.0]);
        level.run(if asleep { 4.0 } else { 0.2 });
        for _ in 0..60 {
            put(&mut level, folder, |at| {
                at.position[0] += 0.1;
                at.rotation[1] += 1.0;
            });
            level.frame(FRAME);
            near(world_at(&level, object), [3.0, 0.5, 0.0], 0.02);
            near(world_at(&level, lid), [3.0, 1.5, 0.0], 0.03);
        }
        assert!(level.velocity(instance).length() < 0.05);
        level.run(4.0);
        let mut cursor = level.world.open_change_cursor_coalesced::<Transform>();
        level.run(0.5);
        let mut news = Vec::new();
        let _ = level.world.read_changes(&mut cursor, &mut news);
        assert!(news.is_empty(), "{news:?}");
    }
}

/// It is put where a script writes its transform, under what it is under.
#[test]
fn a_dynamic_body_goes_where_its_own_transform_is_put() {
    let mut level = Level::new();
    level.floor();
    let folder = level.object([10.0, 0.0, 0.0]);
    let (object, _) = crate_under(&mut level, folder, [0.0, 0.5, 0.0], BodyType::Dynamic);
    level.run(0.5);
    put(&mut level, folder, |at| at.position[2] = 5.0);
    put(&mut level, object, |at| at.position = [2.0, 0.5, 0.0]);
    level.run(0.5);
    near(world_at(&level, object), [12.0, 0.5, 5.0], 0.02);
}

#[test]
fn a_kinematic_body_goes_with_its_parent_and_takes_along_what_lies_on_it() {
    for kind in [BodyType::Kinematic, BodyType::Static] {
        let mut level = Level::new();
        let track = level.object([0.0; 3]);
        let lift = slab(&mut level, track, [3.0, 0.0, 0.0]);
        level.attach(lift, body(kind));
        let (rides, _) = level.crate_([3.0, 0.5, 0.0], "Default");
        level.run(0.5);
        for frame in 1..=120 {
            let time = f64::from(frame) * f64::from(FRAME);
            let along = if time < 1.0 {
                time * time
            } else {
                2.0 * time - 1.0
            };
            put(&mut level, track, |at| at.position[2] = along);
            level.frame(FRAME);
        }
        near(level.at(rides), [3.0, 0.5, 3.0], 0.2);
        // Its own way on it, and at rest again.
        put(&mut level, lift, |at| at.position[0] = 20.0);
        level.run(0.2);
        stands(&level, 20.0, 3.0, 0.0);
        let there = level.ray([3.0, 5.0, 3.0], [3.0, -5.0, 3.0], &Filter::default());
        let there = there.and_then(|hit| hit.object);
        assert_ne!(there, Some(lift), "{kind:?}");
    }
}

/// What physics moves takes along what is on it, and is not pushed by that.
#[test]
fn a_kinematic_body_goes_with_a_dynamic_parent_and_does_not_push_it() {
    let mut level = Level::new();
    let (tank, instance) = level.floating([0.0, 5.0, 0.0], 100.0);
    // It is in the hull by half.
    let (turret, _) = crate_under(&mut level, tank, [0.0, 0.5, 0.0], BodyType::Kinematic);
    level.run(1.0);
    near(level.at(tank), [0.0, 5.0, 0.0], 1.0e-3);
    let mut moves = level.world.get_mut::<RigidBodyComponent>(instance).unwrap();
    moves.linear_velocity = [3.0, 0.0, 0.0];
    drop(moves);
    level.run(2.0);
    let at = level.at(tank);
    near(at, [6.0, 5.0, 0.0], 0.15);
    near(world_at(&level, turret), [at.x, 5.5, 0.0], 1.0e-3);
    // The simulation has it there, a frame or two behind.
    let hit = level.ray([at.x, 9.0, 0.0], [at.x, 5.0, 0.0], &Filter::default());
    let hit = hit.unwrap();
    assert_eq!(hit.object, Some(turret));
    assert!(close(hit.distance, 3.0, 0.01), "{}", hit.distance);
    // Others are met by it.
    let (stone, _) = level.floating([at.x + 3.0, 5.8, 0.0], 1.0);
    level.run(1.0);
    assert!(level.at(stone).x > at.x + 3.2, "{}", level.at(stone));
}

/// A sword in a hand: it is not in the way of who holds it.
#[test]
fn a_character_is_not_in_the_way_of_a_kinematic_body_it_carries() {
    let mut level = Level::new();
    level.floor();
    let who = level.object([0.0, 1.0, 0.0]);
    let mut walker = CharacterControllerComponent::default();
    walker.desired_velocity = [3.0, 0.0, 0.0];
    level.attach(who, walker);
    crate_under(&mut level, who, [0.5, 0.0, 0.0], BodyType::Kinematic);
    level.run(2.0);
    let at = level.at(who);
    assert!((5.0..6.5).contains(&at.x) && at.y < 1.1, "{at}");
}

/// Picked up, carried and dropped.
#[test]
fn a_body_goes_with_the_parent_it_has_now() {
    let mut level = Level::new();
    level.floor();
    let hand = level.object([0.0, 2.0, 0.0]);
    let (thing, instance) = level.crate_([10.0, 0.5, 0.0], "Default");
    level.run(1.0);
    let hold = |level: &mut Level, kind| {
        let mut body = level.world.get_mut::<RigidBodyComponent>(instance);
        body.as_mut().unwrap().body_type = kind;
    };
    // Snapped to the hand.
    level.world.reparent(thing, Some(hand)).unwrap();
    put(&mut level, thing, |at| at.position = [1.0, 0.0, 0.0]);
    hold(&mut level, BodyType::Kinematic);
    level.run(0.1);
    stands(&level, 1.0, 0.0, 2.5);
    put(&mut level, hand, |at| at.position[2] = 3.0);
    level.run(0.1);
    stands(&level, 1.0, 3.0, 2.5);
    // Let go.
    reparent_keeping_world(&mut level.world, thing, None).unwrap();
    hold(&mut level, BodyType::Dynamic);
    level.run(2.0);
    near(level.at(thing), [1.0, 0.5, 3.0], 0.05);
    // Under another one it is where its transform then says.
    level.world.reparent(thing, Some(hand)).unwrap();
    put(&mut level, hand, |at| at.position = [-5.0, 0.0, 0.0]);
    level.run(1.0);
    near(world_at(&level, thing), [-4.0, 0.5, 3.0], 0.05);
}

/// Many bodies in a folder that rests are told of once.
#[test]
fn bodies_under_a_parent_at_rest_are_not_told_again() {
    let mut level = Level::new();
    let folder = level.object([0.0; 3]);
    for x in 0..20 {
        let at = [f64::from(x) * 5.0, 0.0, 0.0];
        crate_under(&mut level, folder, at, BodyType::Static);
    }
    level.run(0.2);
    let bodies = behaviors().iter().position(|b| b.name == "rigid_body");
    let read = behaviors()[bodies.unwrap()].read;
    let none = HashSet::new();
    let mut told = |carried: &[Entity]| {
        let touched = Touched {
            rescan: false,
            changed: Vec::new(),
            removed: Vec::new(),
            relinked: &[],
            reparented: &[],
            moved: &none,
            carried,
        };
        read(&mut level.world, &touched)
            .map_or(0, |part| crate::components::bodies_told_of(part).len())
    };
    assert_eq!(told(&[]), 0);
    assert_eq!(told(&[folder]), 20);
}
