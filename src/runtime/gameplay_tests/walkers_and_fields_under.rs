//! Characters and force fields on objects that are under other objects.

use super::parents::{put, slab, under};
use super::*;
use crate::components::PhysicsGridComponent;
use crate::math::At;
use pulsar_world_registry::pulsar_scene_model::hierarchy_transform::reparent_keeping_world;
use pulsar_world_registry::pulsar_scene_model::motion::Mirrored;
use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, SpawnObject};

fn walker_under(level: &mut Level, parent: Entity, position: [f64; 3]) -> (Entity, Entity) {
    let object = under(level, parent, position);
    let walker = level.attach(object, CharacterControllerComponent::default());
    (object, walker)
}

fn shown(level: &Level, object: Entity) -> TransformValue {
    world_transform_of(&level.world, object).unwrap()
}

fn world_at(level: &Level, object: Entity) -> DVec3 {
    shown(level, object).position.into()
}

fn walk(level: &mut Level, walker: Entity, velocity: [f32; 3]) {
    let mut walker = level
        .world
        .get_mut::<CharacterControllerComponent>(walker)
        .unwrap();
    walker.desired_velocity = velocity;
}

/// What a ray down at `x` and `z` hits first.
fn hit_at(level: &Level, x: f64, z: f64) -> Option<Entity> {
    let hit = level.ray([x, 50.0, z], [x, -50.0, z], &Filter::default());
    hit.and_then(|hit| hit.object)
}

#[test]
fn a_character_starts_where_its_object_is_and_walks_in_the_world() {
    let mut level = Level::new();
    level.floor();
    let folder = level.object([10.0, 1.0, 0.0]);
    put(&mut level, folder, |at| {
        at.rotation = [0.0, 90.0, 0.0];
        at.scale = [2.0; 3];
    });
    let (hero, walker) = walker_under(&mut level, folder, [0.0, 0.5, 2.0]);
    let start = world_at(&level, hero);
    assert!(
        start.distance(DVec3::new(14.0, 2.0, 0.0)) < 1.0e-4,
        "{start}"
    );
    level.run(1.0);
    let stood = world_at(&level, hero);
    assert!(
        (stood.x - 14.0).abs() < 0.01 && stood.z.abs() < 0.01,
        "{stood}"
    );
    assert!(stood.y < 1.1, "it fell onto the floor: {stood}");
    assert_eq!(hit_at(&level, 14.0, 0.0), Some(hero));
    walk(&mut level, walker, [0.0, 0.0, 3.0]);
    level.run(1.0);
    let went = world_at(&level, hero) - stood;
    assert!(
        (2.7..3.2).contains(&went.z) && went.x.abs() < 0.01,
        "{went}"
    );
}

/// It keeps its place and its facing when its parent goes, and what is under it
/// goes with it.
#[test]
fn a_character_stays_where_it_stands_when_its_parent_moves() {
    let mut level = Level::new();
    level.floor();
    let folder = level.object([0.0; 3]);
    let (hero, walker) = walker_under(&mut level, folder, [3.0, 1.0, 0.0]);
    let hat = under(&mut level, hero, [0.0, 1.0, 0.0]);
    level.run(1.0);
    let stood = world_at(&level, hero);
    for _ in 0..60 {
        put(&mut level, folder, |at| {
            at.position[0] += 0.1;
            at.rotation[1] += 1.0;
        });
        level.frame(FRAME);
        assert!(world_at(&level, hero).distance(stood) < 0.01);
        assert!(world_at(&level, hat).distance(stood + DVec3::Y) < 0.01);
        assert!(shown(&level, hero).rotation[1].abs() < 0.05);
    }
    // Turned by gameplay, it stays turned that way, and still where it is.
    put(&mut level, hero, |at| at.rotation[1] += 40.0);
    level.frame(FRAME);
    for _ in 0..30 {
        put(&mut level, folder, |at| at.rotation[1] -= 2.0);
        level.frame(FRAME);
    }
    let now = shown(&level, hero);
    assert!((now.rotation[1] - 40.0).abs() < 0.05, "{now:?}");
    assert!(DVec3::from(now.position).distance(stood) < 0.01, "{now:?}");
    // Walking while the parent goes, it goes as fast as it is asked to.
    walk(&mut level, walker, [0.0, 0.0, 3.0]);
    level.run(0.1);
    let from = world_at(&level, hero);
    for _ in 0..60 {
        put(&mut level, folder, |at| at.position[0] += 0.1);
        level.frame(FRAME);
    }
    let went = world_at(&level, hero) - from;
    assert!(
        (2.7..3.3).contains(&went.z) && went.x.abs() < 0.01,
        "{went}"
    );
}

#[test]
fn a_character_goes_where_its_own_transform_or_its_new_parent_puts_it() {
    let mut level = Level::new();
    level.floor();
    let folder = level.object([10.0, 0.0, 0.0]);
    let (hero, _) = walker_under(&mut level, folder, [0.0, 1.0, 0.0]);
    level.run(0.5);
    put(&mut level, folder, |at| at.position[2] = 5.0);
    put(&mut level, hero, |at| at.position = [2.0, 1.0, 0.0]);
    level.run(0.5);
    assert_eq!(hit_at(&level, 12.0, 5.0), Some(hero));
    // Into another folder: where its transform says there.
    let other = level.object([-10.0, 0.0, 0.0]);
    level.world.reparent(hero, Some(other)).unwrap();
    level.run(0.5);
    assert_eq!(hit_at(&level, -8.0, 0.0), Some(hero));
    // And out of it, kept where it is.
    let before = world_at(&level, hero);
    reparent_keeping_world(&mut level.world, hero, None).unwrap();
    level.run(0.5);
    assert!(world_at(&level, hero).distance(before) < 0.02);
    assert_eq!(hit_at(&level, -8.0, 0.0), Some(hero));
}

/// A passenger who is a child of the lift: the lift takes it once, not twice.
#[test]
fn a_character_rides_the_platform_it_is_under() {
    let mut level = Level::new();
    let track = level.object([0.0; 3]);
    let lift = slab(&mut level, track, [3.0, 0.0, 0.0]);
    let mut kinematic = RigidBodyComponent::default();
    kinematic.body_type = BodyType::Kinematic;
    level.attach(lift, kinematic);
    let (hero, _) = walker_under(&mut level, lift, [0.0, 1.0, 0.0]);
    level.run(1.0);
    let stood = world_at(&level, hero);
    for _ in 0..120 {
        put(&mut level, track, |at| at.position[2] += 0.03);
        level.frame(FRAME);
    }
    level.run(0.2);
    let went = world_at(&level, hero) - stood;
    assert!((went.z - 3.6).abs() < 0.1, "{went}");
    assert!(went.x.abs() < 0.02 && went.y.abs() < 0.02, "{went}");
}

/// One that another machine moves is where the scene shows it, also when that is
/// because of what it is under.
#[test]
fn a_mirrored_character_is_met_where_it_is_shown() {
    let mut level = Level::new();
    level.floor();
    let folder = level.object([0.0; 3]);
    let (hero, _) = walker_under(&mut level, folder, [3.0, 1.0, 0.0]);
    level.world.insert(hero, Mirrored::default());
    level.run(0.5);
    for _ in 0..30 {
        put(&mut level, folder, |at| at.position[0] += 0.2);
        level.frame(FRAME);
    }
    level.run(0.1);
    let at = world_at(&level, hero);
    assert!((at.x - 9.0).abs() < 1.0e-3, "it goes along: {at}");
    assert_eq!(hit_at(&level, 9.0, 0.0), Some(hero));
}

fn field(kind: ForceFieldKind, radius: f32) -> ForceFieldComponent {
    let mut field = ForceFieldComponent::default();
    field.kind = kind;
    field.radius = radius;
    field.falloff = crate::components::FalloffMode::Constant;
    field
}

fn speed(level: &Level, body: Entity) -> DVec3 {
    level.velocity(body).as_dvec3()
}

/// Its centre is where its object is, and it pushes along its object's axes.
#[test]
fn a_force_field_is_where_its_object_is_and_turned_like_it() {
    let mut level = Level::new();
    let folder = level.object([100.0, 0.0, 0.0]);
    put(&mut level, folder, |at| at.rotation = [0.0, 0.0, -90.0]);
    let fan = under(&mut level, folder, [0.0, 5.0, 0.0]);
    level.attach(fan, field(ForceFieldKind::Directional, 3.0));
    // Turned by a quarter, up is along x.
    let (_, near) = level.floating([105.0, 1.0, 0.0], 1.0);
    let (_, far) = level.floating([0.0, 5.0, 0.0], 1.0);
    level.run(0.25);
    let pushed = speed(&level, near);
    assert!(pushed.x > 0.5 && pushed.y.abs() < 0.01, "{pushed}");
    assert_eq!(speed(&level, far), DVec3::ZERO);
}

/// It goes along with a parent that a script moves, and stops where it stops.
#[test]
fn a_force_field_goes_along_with_what_it_is_under() {
    let mut level = Level::new();
    let top_most = level.object([0.0; 3]);
    let folder = under(&mut level, top_most, [0.0; 3]);
    let fan = under(&mut level, folder, [0.0; 3]);
    level.attach(fan, field(ForceFieldKind::Directional, 3.0));
    let (_, before) = level.floating([0.0, 1.0, 0.0], 1.0);
    let (_, after) = level.floating([50.0, 1.0, 0.0], 1.0);
    level.run(0.1);
    assert!(speed(&level, before).y > 0.0);
    assert_eq!(speed(&level, after), DVec3::ZERO);
    put(&mut level, top_most, |at| at.position[0] = 50.0);
    level.run(0.1);
    let left = speed(&level, before);
    level.run(0.2);
    assert_eq!(speed(&level, before), left, "nothing pushes there now");
    assert!(speed(&level, after).y > 0.0);
}

/// On a body, or under one, it is where the simulation has the body and not
/// where the scene had it a frame ago: a metre back, at this speed.
#[test]
fn a_force_field_goes_with_the_body_that_carries_it() {
    for on_the_body in [true, false] {
        let mut level = Level::new();
        let (truck, body) = level.floating([0.0; 3], 1000.0);
        let magnet = if on_the_body {
            truck
        } else {
            under(&mut level, truck, [0.0, 0.0, 0.1])
        };
        level.attach(magnet, field(ForceFieldKind::Radial, 3.0));
        let (_, stone) = level.floating([0.0, 2.0, 0.0], 1.0);
        for body in [body, stone] {
            let mut body = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
            body.linear_velocity = [60.0, 0.0, 0.0];
            body.linear_damping = 0.0;
        }
        level.run(0.2);
        let pulled = speed(&level, stone) - speed(&level, body);
        assert!(pulled.y < -0.5, "{on_the_body}: {pulled}");
        assert!(pulled.x.abs() < 0.02, "{on_the_body}: {pulled}");
    }
}

/// An object that is listed under its parent, as a level's are.
fn placed(level: &mut Level, position: [f64; 3], parent: Option<Entity>) -> Entity {
    let transform = TransformValue {
        position,
        ..TransformValue::default()
    };
    let spec = SpawnObject::new("test")
        .with_parent(parent)
        .with_transform(transform);
    level.world.spawn_object(spec).unwrap()
}

/// A child of a ship with a physics grid is aboard as anyone in it is.
#[test]
fn a_character_that_is_a_child_of_a_ship_walks_about_in_flight() {
    let mut level = Level::new();
    let ship = placed(&mut level, [0.0; 3], None);
    let grid = PhysicsGridComponent {
        half_extents: [5.0; 3],
        ..PhysicsGridComponent::default()
    };
    level.attach(ship, grid);
    let deck = placed(&mut level, [0.0, -0.5, 0.0], Some(ship));
    level.attach(deck, cuboid([4.0, 0.5, 4.0], "Default"));
    let hero = placed(&mut level, [-1.5, 1.0, 0.0], Some(ship));
    let walker = level.attach(hero, CharacterControllerComponent::default());
    level.run(1.0);
    let aboard = |level: &Level| {
        let ship = At::of(&shown(level, ship));
        ship.sees(&At::of(&shown(level, hero))).translation
    };
    let stood = aboard(&level);
    assert!((stood.x + 1.5).abs() < 0.02 && stood.y > 0.8, "{stood}");
    let fly = |level: &mut Level| {
        put(level, ship, |at| {
            at.position[0] += 1.0;
            at.position[1] += 0.2;
            at.rotation[1] += 1.0;
        });
        level.frame(FRAME);
    };
    for _ in 0..60 {
        fly(&mut level);
        assert!(aboard(&level).distance(stood) < 0.02, "{}", aboard(&level));
    }
    let ahead = At::of(&shown(&level, ship)).rotation * glam::Vec3::X;
    walk(&mut level, walker, (ahead * 2.0).into());
    for _ in 0..30 {
        fly(&mut level);
    }
    assert!(aboard(&level).x > stood.x + 0.5, "{}", aboard(&level));
}
