use std::sync::{Arc, Mutex};

use glam::{DVec3, Vec3};
use physics_api::drive::{BodyDriver, Member, Step, StepPush, StepScene};
use physics_api::world::{Filter, Ray};
use pulsar_scenedb::{Entity, World};
use pulsar_solids::loose::{LooseBody, LooseId, LooseMoved, LooseSource, PlacedLoose};
use pulsar_solids::{Met, Placement, Region};
use rapier3d::prelude::*;

use super::*;
use crate::assets::material::SurfaceType;
use crate::behavior::Output;
use crate::components::character_tests::Walker;
use crate::sim::ColliderInfo;
use crate::space::Group;

const DT: f32 = 1.0 / 60.0;

struct Ship {
    instance: Entity,
    object: Entity,
    at: At,
    cfg: PhysicsGridComponent,
}

impl Ship {
    fn new(sim: &mut Sim, world: &mut World, at: DVec3, cfg: PhysicsGridComponent) -> Self {
        let ship = Self {
            instance: world.spawn(),
            object: world.spawn(),
            at: At::upright(at),
            cfg,
        };
        ship.tell(sim);
        ship
    }

    /// The scene has the ship at `at`.
    fn tell(&self, sim: &mut Sim) {
        let frame = frame_id(&format!("{:?}", self.object));
        upsert(
            sim,
            self.instance,
            self.object,
            self.cfg.clone(),
            self.at,
            frame,
        );
    }

    /// Where `local` of the ship is in the world.
    fn world(&self, local: DVec3) -> DVec3 {
        Placement::from(self.at).to_world(local)
    }

    /// Where `world` is as the ship sees it.
    fn local(&self, world: DVec3) -> DVec3 {
        Placement::from(self.at).to_local(world)
    }

    /// A slab of the interior, its top at `top` of the ship.
    fn floor(&self, sim: &mut Sim, group: Group, top: f64) {
        let at = At {
            position: self.world(DVec3::new(0.0, top - 0.5, 0.0)),
            ..self.at
        };
        let pose = sim.space.pose(group, &at);
        let slab = ColliderBuilder::cuboid(5.0, 0.5, 10.0).position(pose);
        sim.colliders.insert(slab.build(), group);
    }
}

fn weightless() -> PhysicsGridComponent {
    PhysicsGridComponent {
        gravity: GridGravity::Weightless,
        ..Default::default()
    }
}

/// A half-metre box of its own object.
fn crate_at(sim: &mut Sim, owner: Entity, at: DVec3, body: RigidBodyBuilder) -> RigidBodyHandle {
    let body = sim.insert_body(owner, &At::upright(at), body.build());
    let shape = ColliderBuilder::cuboid(0.25, 0.25, 0.25).build();
    sim.colliders
        .insert_with_parent(shape, body, &mut sim.bodies);
    body
}

fn place_of(sim: &Sim, body: RigidBodyHandle) -> DVec3 {
    sim.at(&sim.bodies[body]).position
}

fn group_of(sim: &Sim, body: RigidBodyHandle) -> Group {
    Group::of(sim.bodies[body].user_data)
}

fn run(sim: &mut Sim) -> Output {
    sim.run(Vec::new(), DT)
}

#[test]
fn a_body_and_a_character_rest_in_a_ship_that_speeds_up_turns_and_jumps() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let start = DVec3::new(100.0, 0.0, 0.0);
    let mut ship = Ship::new(&mut sim, &mut world, start, Default::default());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let owner = world.spawn();
    let at = ship.world(DVec3::new(-2.0, 1.0, 0.0));
    let cargo = crate_at(&mut sim, owner, at, RigidBodyBuilder::dynamic());
    let at = ship.world(DVec3::new(2.0, 1.0, 2.0));
    let mut walker = Walker::new(&mut sim, &mut world, at);
    for _ in 0..120 {
        walker.go(&mut sim, Vector::ZERO);
    }
    assert_eq!(group_of(&sim, cargo), Group::grid(0));
    assert!(walker.grounded);
    let rest = ship.local(place_of(&sim, cargo));
    let stood = ship.local(walker.at);

    let mut speed = 0.0;
    for frame in 0..240 {
        // 20 m/s², rolling over, and once somewhere else altogether.
        speed += 20.0 * f64::from(DT);
        ship.at.position.x += speed * f64::from(DT);
        if frame == 120 {
            ship.at.position += DVec3::new(5.0e5, 300.0, -7.0e5);
        }
        let turned = frame as f32 * DT;
        ship.at.rotation = Rotation::from_rotation_y(turned) * Rotation::from_rotation_z(turned);
        ship.tell(&mut sim);
        walker.go(&mut sim, Vector::ZERO);

        let moved = ship.local(place_of(&sim, cargo)).distance(rest);
        assert!(
            moved < 0.02,
            "frame {frame}: the box moved {moved} m in the ship"
        );
        let moved = ship.local(walker.at).distance(stood);
        assert!(moved < 0.05, "frame {frame}: the character moved {moved} m");
        assert!(walker.grounded, "frame {frame}");
        let up = ship.at.rotation * Vector::Y;
        assert!(
            (walker.stance * Vector::Y).distance(up) < 0.01,
            "frame {frame}"
        );
        // What shows it between results goes with the ship.
        assert_eq!(walker.ride.as_ref().map(|r| r.ground), Some(ship.object));
    }
}

#[test]
fn a_character_walks_the_way_it_is_told_in_a_turned_ship() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.at.rotation = Rotation::from_rotation_y(std::f32::consts::FRAC_PI_2);
    ship.tell(&mut sim);
    run(&mut sim);
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let mut walker = Walker::new(&mut sim, &mut world, ship.world(DVec3::Y));
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    let from = walker.at;
    for _ in 0..60 {
        ship.at.position.x += 1.0;
        ship.tell(&mut sim);
        // 2 m/s along the world's X, over the deck.
        walker.go(
            &mut sim,
            walker.stance.inverse() * Vector::new(2.0, 0.0, 0.0),
        );
    }
    let walked = walker.at - from - DVec3::X * 60.0;
    assert!(walked.distance(DVec3::X * 2.0) < 0.2, "{walked}");
}

#[test]
fn crossing_at_speed_keeps_place_and_velocity_in_the_world() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let owner = world.spawn();
    let start = DVec3::new(9.0, 0.0, -13.0);
    let flies = RigidBodyBuilder::dynamic()
        .linvel(Vector::new(0.0, 0.0, 20.0))
        .can_sleep(false);
    let body = crate_at(&mut sim, owner, start, flies);

    let (mut entered, mut left, mut aboard) = (0, 0, 0);
    for frame in 1..=42 {
        ship.at.position.x += 30.0 * f64::from(DT);
        ship.tell(&mut sim);
        for event in run(&mut sim).events {
            entered += usize::from(event.spec == GRID_ENTERED);
            left += usize::from(event.spec == GRID_LEFT);
            assert_eq!(event.other, Some(owner));
        }
        let wanted = start + DVec3::Z * 20.0 * f64::from(frame) * f64::from(DT);
        let off = place_of(&sim, body).distance(wanted);
        assert!(off < 0.01, "frame {frame}: {off} m off its path");
        aboard += usize::from(group_of(&sim, body).is_grid());
    }
    assert!(aboard > 10, "{aboard}");
    assert_eq!((entered, left), (1, 1));
    assert_eq!(group_of(&sim, body), Group::HOME);
    let velocity = sim.bodies[body].linvel();
    assert!(
        velocity.distance(Vector::new(0.0, 0.0, 20.0)) < 0.01,
        "{velocity:?}"
    );
}

#[test]
fn a_doorway_does_not_flicker() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let _ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let owner = world.spawn();
    let still = RigidBodyBuilder::dynamic();
    let body = crate_at(&mut sim, owner, DVec3::new(4.9, 0.0, 0.0), still);
    run(&mut sim);
    assert_eq!(group_of(&sim, body), Group::grid(0));
    // The box ends at x = 5, and the margin at 5.25.
    for (x, aboard) in [(5.15, true), (5.4, false), (5.15, false), (4.9, true)] {
        sim.put(body, &At::upright([x, 0.0, 0.0]));
        run(&mut sim);
        assert_eq!(group_of(&sim, body).is_grid(), aboard, "at {x}");
        assert!((place_of(&sim, body).x - x).abs() < 1.0e-3);
    }
}

#[test]
fn two_ships_each_have_their_own_down() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut one = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    let upward = PhysicsGridComponent {
        gravity_vector: [0.0, 9.81, 0.0],
        ..Default::default()
    };
    let at = DVec3::new(100.0, 0.0, 0.0);
    let mut two = Ship::new(&mut sim, &mut world, at, upward);
    one.floor(&mut sim, Group::grid(0), 0.0);
    two.floor(&mut sim, Group::grid(1), 2.0);
    let [a, b] = [(); 2].map(|()| world.spawn());
    let at = one.world(DVec3::Y);
    let low = crate_at(&mut sim, a, at, RigidBodyBuilder::dynamic());
    let at = two.world(DVec3::Y * -0.5);
    let below = crate_at(&mut sim, b, at, RigidBodyBuilder::dynamic());
    for _ in 0..240 {
        one.at.position.x -= 40.0 * f64::from(DT);
        two.at.position.y += 25.0 * f64::from(DT);
        one.tell(&mut sim);
        two.tell(&mut sim);
        run(&mut sim);
    }
    assert_eq!(group_of(&sim, low), Group::grid(0));
    assert_eq!(group_of(&sim, below), Group::grid(1));
    // One lies on the top of its floor, the other fell up against its slab.
    let low = one.local(place_of(&sim, low));
    assert!((low.y - 0.25).abs() < 0.02, "{low}");
    let below = two.local(place_of(&sim, below));
    assert!((below.y - 0.75).abs() < 0.02, "{below}");
}

#[test]
fn what_was_in_a_removed_grid_goes_on_in_the_world() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let owner = world.spawn();
    let at = DVec3::new(0.0, 0.5, 0.0);
    let cargo = crate_at(&mut sim, owner, at, RigidBodyBuilder::dynamic());
    // It is taken aboard before the ship leaves.
    run(&mut sim);
    for _ in 0..90 {
        ship.at.position.x += 10.0 * f64::from(DT);
        ship.tell(&mut sim);
        run(&mut sim);
    }
    let before = place_of(&sim, cargo);
    assert!((before.x - ship.at.position.x).abs() < 0.02, "{before}");

    remove(&mut sim, ship.instance);
    assert!(!sim.space.has_grids() && sim.space.is_simple());
    assert_eq!(group_of(&sim, cargo), Group::HOME);
    assert!(place_of(&sim, cargo).distance(before) < 0.01);
    let velocity = sim.bodies[cargo].linvel();
    assert!((velocity.x - 10.0).abs() < 0.05, "{velocity:?}");
    let events = run(&mut sim).events;
    assert!(events.iter().any(|event| event.spec == GRID_LEFT));
    let went = place_of(&sim, cargo).x - before.x;
    assert!((went - 10.0 * f64::from(DT)).abs() < 0.01, "{went}");
}

#[test]
fn contents_of_a_ship_that_is_a_body_go_with_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let tumbles = RigidBodyBuilder::dynamic()
        .linvel(Vector::new(15.0, 0.0, 0.0))
        .angvel(Vector::new(0.0, 1.0, 0.5))
        .can_sleep(false);
    let hull = crate_at(&mut sim, ship.object, DVec3::ZERO, tumbles);
    let owner = world.spawn();
    let at = DVec3::new(3.0, 1.0, -4.0);
    let cargo = crate_at(&mut sim, owner, at, RigidBodyBuilder::dynamic());
    run(&mut sim);
    let seen =
        |sim: &Sim| Placement::from(sim.at(&sim.bodies[hull])).to_local(place_of(sim, cargo));
    let rest = seen(&sim);
    for frame in 0..180 {
        run(&mut sim);
        let moved = seen(&sim).distance(rest);
        assert!(moved < 0.02, "frame {frame}: {moved} m");
    }
}

#[test]
fn queries_see_a_turned_interior_where_it_is() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    // A hull around the whole volume, on the ship's object.
    let hull = sim
        .colliders
        .insert(ColliderBuilder::cuboid(6.0, 4.0, 11.0).build(), Group::HOME);
    let info = ColliderInfo {
        instance: ship.instance,
        owner: ship.object,
        sensor: false,
        surface: SurfaceType::Default,
    };
    sim.collider_info.insert(hull, info);
    run(&mut sim);
    sim.scene();

    ship.at.position = DVec3::new(200.0, 50.0, -30.0);
    ship.at.rotation = Rotation::from_rotation_z(std::f32::consts::FRAC_PI_2);
    ship.tell(&mut sim);
    run(&mut sim);
    // The hull has no body, so the test puts it there itself.
    if let Some(collider) = sim.colliders.get_mut(hull) {
        collider.set_position(Pose::from_parts(
            ship.at.position.as_vec3(),
            ship.at.rotation,
        ));
    }
    let scene = sim.scene();
    // From inside, down in the ship's axes, which is +X in the world.
    let ray = Ray {
        origin: ship.world(DVec3::new(1.0, 2.0, 3.0)),
        direction: ship.at.rotation * Vec3::NEG_Y,
        length: 10.0,
    };
    let hit = scene.raycast(&ray, &Filter::default()).expect("the floor");
    assert!((hit.distance - 2.0).abs() < 1.0e-3, "{}", hit.distance);
    assert!(hit.point.distance(ship.world(DVec3::new(1.0, 0.0, 3.0))) < 1.0e-3);
    assert!(hit.normal.distance(ship.at.rotation * Vec3::Y) < 1.0e-3);
    assert_eq!(hit.found.object, None);
}

/// A door and a lift are hierarchy children with bodies: they are where the
/// hierarchy has them in the ship, however the ship goes, and move in it when a
/// script moves them.
#[test]
fn bodies_under_the_ship_work_inside() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let [door, buoy] = [(); 2].map(|()| world.spawn());
    let at = DVec3::new(2.0, 1.0, 0.0);
    let shut = crate_at(
        &mut sim,
        door,
        at,
        RigidBodyBuilder::kinematic_position_based(),
    );
    // Outside the volume, and the ship's all the same.
    let far = DVec3::new(30.0, 0.0, 0.0);
    let loose = crate_at(&mut sim, buoy, far, RigidBodyBuilder::dynamic());
    let local = |at: DVec3| Pose::from_translation(at.as_vec3());
    set_interior(
        &mut sim,
        vec![
            (door, ship.object, local(at)),
            (buoy, ship.object, local(far)),
        ],
    );
    for frame in 0..120 {
        ship.at.position.x += 30.0 * f64::from(DT);
        ship.at.rotation = Rotation::from_rotation_y(frame as f32 * DT);
        ship.tell(&mut sim);
        run(&mut sim);
        for (body, seat) in [(shut, at), (loose, far)] {
            assert_eq!(group_of(&sim, body), Group::grid(0), "frame {frame}");
            let moved = ship.local(place_of(&sim, body)).distance(seat);
            assert!(moved < 0.01, "frame {frame}: {moved} m");
        }
    }
    // The script opens the door.
    let open = DVec3::new(2.0, 3.0, 0.0);
    update_interior(&mut sim, vec![(door, ship.object, local(open))]);
    for _ in 0..3 {
        run(&mut sim);
    }
    let moved = ship.local(place_of(&sim, shut)).distance(open);
    assert!(moved < 0.01, "{moved} m");
}

#[test]
fn a_character_walks_as_told_in_a_turned_ship_that_stands_still() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.at.rotation = Rotation::from_rotation_y(std::f32::consts::FRAC_PI_2);
    ship.tell(&mut sim);
    run(&mut sim);
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let walker = Walker::new(&mut sim, &mut world, ship.world(DVec3::Y));
    assert_walks_along_x(&mut sim, walker);
}

/// No grid at all: a floor that is turned stops nobody either.
#[test]
fn a_character_walks_as_told_on_a_turned_floor_in_the_world() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let floor = ColliderBuilder::cuboid(5.0, 0.5, 10.0).position(Pose::from_parts(
        Vector::Y * -0.5,
        Rotation::from_rotation_y(std::f32::consts::FRAC_PI_2),
    ));
    sim.colliders.insert(floor.build(), Group::HOME);
    let walker = Walker::new(&mut sim, &mut world, DVec3::Y);
    assert_walks_along_x(&mut sim, walker);
}

/// A floor in the world that is turned, so that its normal comes out rounded.
fn turned_floor(sim: &mut Sim) {
    let floor = ColliderBuilder::cuboid(20.0, 0.5, 20.0).position(Pose::from_parts(
        Vector::Y * -0.5,
        Rotation::from_rotation_y(std::f32::consts::FRAC_PI_2),
    ));
    sim.colliders.insert(floor.build(), Group::HOME);
}

/// Where a character rests on [`turned_floor`], over its top.
fn rest_height() -> f64 {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    turned_floor(&mut sim);
    let mut walker = Walker::new(&mut sim, &mut world, DVec3::Y);
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    walker.at.y
}

/// Several heights, so that some fall ends well above the floor in its last
/// step: walking must not take the rest of the fall away.
#[test]
fn a_character_that_walks_while_it_falls_on_a_turned_floor_lands() {
    let rest = rest_height();
    for height in [2.0, 2.05, 2.1, 2.2, 2.35, 2.5] {
        let mut world = World::new();
        let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
        turned_floor(&mut sim);
        let mut walker = Walker::new(&mut sim, &mut world, DVec3::Y * height);
        for _ in 0..120 {
            walker.go(&mut sim, Vector::new(2.0, 0.0, 0.0));
        }
        let off = walker.at.y - rest;
        assert!(
            walker.grounded && off.abs() < 0.02,
            "from {height}: {off} m"
        );
        assert!(walker.at.x > 3.0, "from {height}: {}", walker.at.x);
    }
}

/// How far over where it rested a character gets that walks into a slope of 70
/// degrees for two seconds, on a floor turned by `turn` about the vertical.
fn rise_at_a_steep_slope(turn: f32) -> f64 {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let floor = ColliderBuilder::cuboid(20.0, 0.5, 20.0).position(Pose::from_parts(
        Vector::Y * -0.5,
        Rotation::from_rotation_y(turn),
    ));
    sim.colliders.insert(floor.build(), Group::HOME);
    // From the floor at x = 2 up toward +X.
    let steep = 70.0_f32.to_radians();
    let foot = Vector::new(2.0, 0.0, 0.0);
    let ramp = ColliderBuilder::cuboid(2.0, 0.1, 5.0).position(Pose::from_parts(
        foot + Vector::new(steep.cos(), steep.sin(), 0.0) * 2.0,
        Rotation::from_rotation_z(steep),
    ));
    sim.colliders.insert(ramp.build(), Group::HOME);
    let mut walker = Walker::new(&mut sim, &mut world, DVec3::Y);
    // It starts a little over the floor: rest first.
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    let rest = walker.at.y;
    let mut rise = 0.0_f64;
    for _ in 0..120 {
        walker.go(&mut sim, Vector::new(2.0, 0.0, 0.0));
        rise = rise.max(walker.at.y - rest);
    }
    assert!(walker.at.x > 1.0, "never reached it: {}", walker.at.x);
    rise
}

/// Beside a floor that is not turned, where the walk is never taken again:
/// pushing against a slope lifts a character by a few millimetres there too.
#[test]
fn a_character_on_a_turned_floor_does_not_climb_a_steep_slope() {
    let level = rise_at_a_steep_slope(0.0);
    let turned = rise_at_a_steep_slope(std::f32::consts::FRAC_PI_2);
    assert!(level < 0.02, "climbs a level floor's slope: {level} m");
    assert!(
        turned < level + 0.003,
        "{turned} m, {level} m on a level floor"
    );
}

/// A second of rest, then a second of walking at 2 m/s along the world's X.
fn assert_walks_along_x(sim: &mut Sim, mut walker: Walker) {
    for _ in 0..60 {
        walker.go(sim, Vector::ZERO);
    }
    let from = walker.at;
    for _ in 0..60 {
        let wanted = walker.stance.inverse() * Vector::new(2.0, 0.0, 0.0);
        walker.go(sim, wanted);
    }
    let walked = walker.at - from;
    assert!(walked.distance(DVec3::X * 2.0) < 0.2, "{walked}");
}

/// Where a character is in its ship over two seconds of walking with one jump,
/// while the ship does `flies` before each step.
fn walk_and_jump(flies: impl Fn(&mut At, u16)) -> Vec<DVec3> {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let mut walker = Walker::new(&mut sim, &mut world, ship.world(DVec3::Y));
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    (0..120)
        .map(|frame| {
            flies(&mut ship.at, frame);
            ship.tell(&mut sim);
            if frame == 30 {
                walker.jump(&mut sim, 4.0);
            }
            walker.go(&mut sim, Vector::new(0.0, 0.0, 2.0));
            ship.local(walker.at)
        })
        .collect()
}

#[test]
fn a_character_walks_and_jumps_in_a_rolling_ship_as_in_a_still_one() {
    let still = walk_and_jump(|_, _| {});
    let flown = walk_and_jump(|at, frame| {
        let time = f32::from(frame + 1) * DT;
        at.position.x += 20.0 * f64::from(time * DT);
        at.rotation = Rotation::from_rotation_z(time) * Rotation::from_rotation_x(0.5 * time);
    });
    let highest = still.iter().map(|at| at.y).fold(f64::MIN, f64::max);
    assert!(highest > still[0].y + 0.5, "no jump: {highest}");
    let walked = still[119].z - still[0].z;
    assert!(walked > 3.5, "{walked}");
    for (frame, (still, flown)) in still.iter().zip(&flown).enumerate() {
        let off = still.distance(*flown);
        assert!(off < 0.005, "frame {frame}: {off} m apart");
    }
}

/// Ten boxes on each other in a ship that starts at `start` and flies a loop.
fn stack_through_a_loop(start: DVec3) {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let cfg = PhysicsGridComponent {
        half_extents: [5.0, 8.0, 10.0],
        ..Default::default()
    };
    let mut ship = Ship::new(&mut sim, &mut world, start, cfg);
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let stack: Vec<_> = (0..10)
        .map(|level| {
            let owner = world.spawn();
            let at = ship.world(DVec3::Y * (0.25 + 0.5 * f64::from(level)));
            crate_at(&mut sim, owner, at, RigidBodyBuilder::dynamic())
        })
        .collect();
    for _ in 0..240 {
        run(&mut sim);
    }
    let rest: Vec<_> = stack
        .iter()
        .map(|&body| ship.local(place_of(&sim, body)))
        .collect();
    for (level, at) in rest.iter().enumerate() {
        assert!((at.y - 0.25 - 0.5 * level as f64).abs() < 0.05, "{at}");
    }
    for frame in 1..=360_u16 {
        let turned = f32::from(frame) / 360.0 * std::f32::consts::TAU;
        let (sin, cos) = f64::from(turned).sin_cos();
        ship.at.position = start + DVec3::new(0.0, 50.0 * (1.0 - cos), -50.0 * sin);
        ship.at.rotation = Rotation::from_rotation_x(turned);
        ship.tell(&mut sim);
        run(&mut sim);
        for (level, (&body, rest)) in stack.iter().zip(&rest).enumerate() {
            assert_eq!(group_of(&sim, body), Group::grid(0));
            let moved = ship.local(place_of(&sim, body)).distance(*rest);
            assert!(
                moved < 0.01,
                "frame {frame}: box {level} moved {moved} m from {start}"
            );
        }
    }
}

#[test]
fn a_stack_stays_put_through_a_loop_near_the_origin_and_far_from_it() {
    stack_through_a_loop(DVec3::new(1.0e3, 0.0, 0.0));
    stack_through_a_loop(DVec3::new(1.0e7, 0.0, 0.0));
}

#[test]
fn a_character_that_walks_out_of_a_flying_ship_keeps_its_speed() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    // Narrower than the floor, so the doorway has ground under it.
    let cfg = PhysicsGridComponent {
        half_extents: [3.0, 3.0, 10.0],
        ..Default::default()
    };
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, cfg);
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let mut walker = Walker::new(&mut sim, &mut world, ship.world(DVec3::new(2.0, 1.0, 0.0)));
    let flies = 20.0 * f64::from(DT);
    for _ in 0..60 {
        ship.at.position.z += flies;
        ship.tell(&mut sim);
        walker.go(&mut sim, Vector::ZERO);
    }
    assert!(walker.ride.is_some(), "not aboard");
    for frame in 0..90 {
        ship.at.position.z += flies;
        ship.tell(&mut sim);
        let before = walker.at;
        let wanted = walker.stance.inverse() * Vector::new(2.0, 0.0, 0.0);
        walker.go(&mut sim, wanted);
        let went = walker.at - before;
        assert!(
            (went.x - 2.0 * f64::from(DT)).abs() < 0.01 && (went.z - flies).abs() < 0.03,
            "frame {frame}: {went}"
        );
    }
    assert!(walker.ride.is_none(), "still aboard");
}

/// A ship flies over a character that stands: in the world it stays over the
/// same spot when it is taken aboard and when it is left behind.
#[test]
fn a_ship_that_passes_over_a_character_does_not_shift_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let floor = ColliderBuilder::cuboid(5.0, 0.5, 5.0).translation(Vector::Y * -0.5);
    sim.colliders.insert(floor.build(), Group::HOME);
    let cfg = PhysicsGridComponent {
        half_extents: [5.0, 30.0, 10.0],
        ..Default::default()
    };
    let start = DVec3::new(0.0, 0.0, -20.0);
    let mut ship = Ship::new(&mut sim, &mut world, start, cfg);
    let mut walker = Walker::new(&mut sim, &mut world, DVec3::Y);
    for _ in 0..60 {
        walker.go(&mut sim, Vector::ZERO);
    }
    let stood = walker.at;
    let mut aboard = 0;
    for frame in 0..150 {
        ship.at.position.z += 20.0 * f64::from(DT);
        ship.tell(&mut sim);
        walker.go(&mut sim, Vector::ZERO);
        aboard += usize::from(walker.ride.is_some());
        let off = (walker.at - stood) * DVec3::new(1.0, 0.0, 1.0);
        assert!(off.length() < 0.03, "frame {frame}: {off}");
    }
    assert!(aboard > 30 && walker.ride.is_none(), "{aboard}");
}

/// A driver that does what a test says.
struct Does<F>(F);

impl<F: Fn(&Step, &dyn StepScene, &mut Vec<StepPush>) + Send + Sync> BodyDriver for Does<F> {
    fn name(&self) -> &'static str {
        "test.grid"
    }
    fn members(&self, _: &mut Vec<Member>) {}
    fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>) {
        (self.0)(step, scene, out);
    }
}

/// Where a body that a driver pushes ahead and steers goes in its ship over two
/// seconds, while the ship does `flies` before each step; and the last pull the
/// driver was told of, beside the ship's last turn.
fn drive_in_the_hold(flies: impl Fn(&mut At, u16)) -> (Vec<DVec3>, Vec3, Rotation) {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, Default::default());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let [rover, outside] = [(); 2].map(|()| world.spawn());
    let at = ship.world(DVec3::new(0.0, 0.25, -5.0));
    let body = crate_at(&mut sim, rover, at, RigidBodyBuilder::dynamic());
    crate_at(
        &mut sim,
        outside,
        DVec3::new(500.0, 0.0, 0.0),
        RigidBodyBuilder::dynamic(),
    );
    for _ in 0..60 {
        run(&mut sim);
    }
    let pull = Arc::new(Mutex::new(Vec3::ZERO));
    let told = pull.clone();
    sim.drivers = vec![Arc::new(Does(
        move |step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>| {
            assert_eq!(scene.frame_gravity(outside), None);
            *told.lock().unwrap() = scene.frame_gravity(rover).expect("aboard");
            let state = scene.body(rover).expect("the rover");
            let ahead = state.rotation * Vec3::Z * state.mass * 9.0 * step.seconds;
            let steer = state.rotation * Vec3::Y * state.mass * 0.02 * step.seconds;
            out.push(StepPush::on(rover, ahead).twisting(steer).waking(true));
        },
    ))];
    let path = (0..120)
        .map(|frame| {
            flies(&mut ship.at, frame);
            ship.tell(&mut sim);
            run(&mut sim);
            ship.local(place_of(&sim, body))
        })
        .collect();
    let pull = *pull.lock().unwrap();
    (path, pull, ship.at.rotation)
}

#[test]
fn what_a_driver_drives_goes_the_same_way_in_a_moving_hold() {
    let (still, ..) = drive_in_the_hold(|_, _| {});
    let (flown, pull, turned) = drive_in_the_hold(|at, frame| {
        let time = f32::from(frame + 1) * DT;
        at.position.x += 30.0 * f64::from(DT);
        at.rotation = Rotation::from_rotation_z(time) * Rotation::from_rotation_y(0.5 * time);
    });
    assert!(still[119].distance(still[0]) > 2.0, "{}", still[119]);
    for (frame, (still, flown)) in still.iter().zip(&flown).enumerate() {
        let off = still.distance(*flown);
        assert!(off < 0.02, "frame {frame}: {off} m apart");
    }
    let down = turned * Vec3::new(0.0, -9.81, 0.0);
    assert!(pull.distance(down) < 1.0e-3, "{pull} {down}");
}

/// A level keeps places in the world and velocities as they are told aboard
/// (relative to the ship, in the world's axes). Loaded from those, everything is
/// where it was in the ship, and goes on as it went.
#[test]
fn what_was_saved_aboard_is_loaded_aboard() {
    let ship_at = At {
        position: DVec3::new(300.0, 20.0, -40.0),
        rotation: Rotation::from_rotation_y(std::f32::consts::FRAC_PI_2),
    };
    let load = |world: &mut World, at: DVec3, velocity: Vector| {
        let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
        let mut ship = Ship::new(&mut sim, world, ship_at.position, Default::default());
        ship.at = ship_at;
        ship.tell(&mut sim);
        run(&mut sim);
        ship.floor(&mut sim, Group::grid(0), 0.0);
        let owner = world.spawn();
        let flies = RigidBodyBuilder::dynamic().linvel(velocity);
        let cargo = crate_at(&mut sim, owner, at, flies);
        (sim, ship, cargo)
    };
    let mut world = World::new();
    let start = Placement::from(ship_at).to_world(DVec3::new(-2.0, 2.0, 0.0));
    let (mut first, ship, cargo) = load(&mut world, start, Vector::new(1.0, 0.0, 2.0));
    let mut walker = Walker::new(
        &mut first,
        &mut world,
        ship.world(DVec3::new(2.0, 1.0, 2.0)),
    );
    for _ in 0..10 {
        walker.go(&mut first, Vector::ZERO);
    }
    let group = group_of(&first, cargo);
    assert_eq!(group, Group::grid(0));
    let saved = place_of(&first, cargo);
    let velocity = first.space.out_axes(group, first.bodies[cargo].linvel());

    let (mut second, again, loaded) = load(&mut world, saved, velocity);
    let mut back = Walker::new(&mut second, &mut world, walker.at);
    for _ in 0..10 {
        walker.go(&mut first, Vector::ZERO);
        back.go(&mut second, Vector::ZERO);
    }
    assert_eq!(group_of(&second, loaded), Group::grid(0));
    let off = ship
        .local(place_of(&first, cargo))
        .distance(again.local(place_of(&second, loaded)));
    assert!(off < 0.01, "cargo {off} m off");
    let off = ship.local(walker.at).distance(again.local(back.at));
    assert!(off < 0.05, "character {off} m off");
    assert!(back.ride.is_some() && back.grounded);
}

#[test]
fn several_components_on_one_object_are_one_grid_with_all_their_volumes() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let aft = world.spawn();
    let cfg = PhysicsGridComponent {
        center: [20.0, 0.0, 0.0],
        ..weightless()
    };
    let frame = frame_id(&format!("{:?}", ship.object));
    upsert(&mut sim, aft, ship.object, cfg, ship.at, frame);
    let owner = world.spawn();
    let still = RigidBodyBuilder::dynamic().can_sleep(false);
    let body = crate_at(&mut sim, owner, DVec3::new(20.0, 0.0, 0.0), still);
    run(&mut sim);
    assert_eq!(group_of(&sim, body), Group::grid(0));

    // The first box goes, and the grid stays with the second.
    remove(&mut sim, ship.instance);
    run(&mut sim);
    assert_eq!(group_of(&sim, body), Group::grid(0));
    remove(&mut sim, aft);
    assert_eq!(group_of(&sim, body), Group::HOME);
}

#[test]
fn joined_bodies_cross_as_one() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let [a, b] = [(); 2].map(|()| world.spawn());
    // The second is outside the box, their common centre inside.
    let inside = RigidBodyBuilder::dynamic().can_sleep(false);
    let inside = crate_at(&mut sim, a, DVec3::new(4.4, 0.0, 0.0), inside);
    let outside = RigidBodyBuilder::dynamic().can_sleep(false);
    let outside = crate_at(&mut sim, b, DVec3::new(5.4, 0.0, 0.0), outside);
    let weld = FixedJointBuilder::new()
        .local_anchor1(Vector::new(0.5, 0.0, 0.0))
        .local_anchor2(Vector::new(-0.5, 0.0, 0.0));
    sim.impulse_joints.insert(inside, outside, weld, true);
    run(&mut sim);
    for body in [inside, outside] {
        assert_eq!(group_of(&sim, body), Group::grid(0));
    }
    let rest = [inside, outside].map(|body| ship.local(place_of(&sim, body)));
    for frame in 0..60 {
        ship.at.position.y += 30.0 * f64::from(DT);
        ship.at.rotation = Rotation::from_rotation_y(frame as f32 * DT);
        ship.tell(&mut sim);
        run(&mut sim);
        for (body, rest) in [inside, outside].into_iter().zip(rest) {
            let moved = ship.local(place_of(&sim, body)).distance(rest);
            assert!(moved < 0.02, "frame {frame}: {moved} m");
        }
    }
}

#[test]
fn a_rover_with_a_grid_of_its_own_rides_in_a_carrier() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let room = PhysicsGridComponent {
        half_extents: [20.0, 10.0, 20.0],
        ..weightless()
    };
    let mut carrier = Ship::new(&mut sim, &mut world, DVec3::ZERO, room);
    let [rover, instance, cargo] = [(); 3].map(|()| world.spawn());
    let at = DVec3::new(3.0, 0.0, 0.0);
    let dynamic = || RigidBodyBuilder::dynamic().can_sleep(false);
    let hull = crate_at(&mut sim, rover, at, dynamic());
    let cab = PhysicsGridComponent {
        half_extents: [2.0, 2.0, 2.0],
        ..weightless()
    };
    let frame = frame_id("rover");
    upsert(&mut sim, instance, rover, cab, At::upright(at), frame);
    let load = crate_at(&mut sim, cargo, at + DVec3::X, dynamic());
    run(&mut sim);
    assert_eq!(group_of(&sim, hull), Group::grid(0));
    assert_eq!(group_of(&sim, load), Group::grid(1));

    let rest = [hull, load].map(|body| carrier.local(place_of(&sim, body)));
    for frame in 0..90 {
        carrier.at.position.z += 30.0 * f64::from(DT);
        carrier.at.rotation = Rotation::from_rotation_x(frame as f32 * DT);
        carrier.tell(&mut sim);
        run(&mut sim);
        assert_eq!(group_of(&sim, hull), Group::grid(0), "frame {frame}");
        assert_eq!(group_of(&sim, load), Group::grid(1), "frame {frame}");
        for (body, rest) in [hull, load].into_iter().zip(rest) {
            let moved = carrier.local(place_of(&sim, body)).distance(rest);
            assert!(moved < 0.05, "frame {frame}: {moved} m");
        }
    }
}

/// A metre of rod between two bodies that stand a metre apart along X.
fn rod() -> FixedJointBuilder {
    FixedJointBuilder::new()
        .local_anchor1(Vector::new(0.5, 0.0, 0.0))
        .local_anchor2(Vector::new(-0.5, 0.0, 0.0))
}

fn under(object: Entity, ship: &Ship, at: DVec3) -> (Entity, Entity, Pose) {
    let local = Pose::from_translation(ship.local(at).as_vec3());
    (object, ship.object, local)
}

#[test]
fn a_bollard_on_the_dock_keeps_what_a_ship_has_tied_to_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let [cargo, bollard] = [(); 2].map(|()| world.spawn());
    let places = [DVec3::new(4.0, 0.0, 0.0), DVec3::new(5.0, 0.0, 0.0)];
    let loose = RigidBodyBuilder::dynamic().can_sleep(false);
    let tied = crate_at(&mut sim, cargo, places[0], loose);
    let stands = crate_at(&mut sim, bollard, places[1], RigidBodyBuilder::fixed());
    set_interior(&mut sim, vec![under(cargo, &ship, places[0])]);
    sim.impulse_joints.insert(tied, stands, rod(), true);
    run(&mut sim);
    for frame in 0..60 {
        ship.at.position.y += 30.0 * f64::from(DT);
        ship.tell(&mut sim);
        let events = run(&mut sim).events;
        assert!(events.is_empty(), "frame {frame}: {} events", events.len());
        for (body, place) in [tied, stands].into_iter().zip(places) {
            assert_eq!(group_of(&sim, body), Group::HOME, "frame {frame}");
            let moved = place_of(&sim, body).distance(place);
            assert!(moved < 0.02, "frame {frame}: {moved} m");
        }
    }
    // Cast off, the cargo is the ship's again.
    let joints: Vec<_> = sim.impulse_joints.iter().map(|(joint, _)| joint).collect();
    for joint in joints {
        sim.impulse_joints.remove(joint, true);
    }
    run(&mut sim);
    assert_eq!(group_of(&sim, tied), Group::grid(0));
    assert_eq!(group_of(&sim, stands), Group::HOME);
}

#[test]
fn a_joint_to_the_world_from_under_a_ship_goes_with_the_ship() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let lamp = world.spawn();
    let at = DVec3::new(2.0, 0.0, 0.0);
    let hangs = RigidBodyBuilder::dynamic().can_sleep(false);
    let hangs = crate_at(&mut sim, lamp, at, hangs);
    set_interior(&mut sim, vec![under(lamp, &ship, at)]);
    let place = At::upright(at + DVec3::X);
    let post = sim.insert_at(&place, RigidBodyBuilder::fixed().build());
    sim.impulse_joints.insert(hangs, post, rod(), true);
    // Both are taken aboard before the ship leaves.
    run(&mut sim);
    for frame in 0..60 {
        ship.at.position.y += 30.0 * f64::from(DT);
        ship.tell(&mut sim);
        run(&mut sim);
        assert_eq!(group_of(&sim, post), Group::grid(0), "frame {frame}");
        let moved = ship.local(place_of(&sim, hangs)).distance(at);
        assert!(moved < 0.05, "frame {frame}: {moved} m");
    }
}

#[test]
fn a_rover_drives_its_jointed_wheels_into_a_carrier() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let room = PhysicsGridComponent {
        half_extents: [20.0, 10.0, 20.0],
        ..weightless()
    };
    let mut carrier = Ship::new(&mut sim, &mut world, DVec3::ZERO, room);
    let cab = PhysicsGridComponent {
        half_extents: [0.4, 0.4, 0.4],
        ..weightless()
    };
    // It comes in through the side at 10 m/s.
    let start = DVec3::new(22.0, 0.0, 0.0);
    let rover = Ship::new(&mut sim, &mut world, start, cab);
    let drives = || {
        let body = RigidBodyBuilder::dynamic().can_sleep(false);
        body.linvel(Vector::new(-10.0, 0.0, 0.0))
    };
    let hull = crate_at(&mut sim, rover.object, start, drives());
    let wheels = [-1.0, 1.0].map(|side| {
        let owner = world.spawn();
        let at = start + DVec3::new(side, 0.0, 0.0);
        let wheel = crate_at(&mut sim, owner, at, drives());
        let axle =
            RevoluteJointBuilder::new(Vector::Z).local_anchor1(Vector::new(side as f32, 0.0, 0.0));
        sim.impulse_joints.insert(hull, wheel, axle, true);
        wheel
    });
    let bodies = [hull, wheels[0], wheels[1]];
    run(&mut sim);
    for body in bodies {
        assert_eq!(group_of(&sim, body), Group::HOME);
    }
    let mut entered = 0;
    for _ in 0..30 {
        let events = run(&mut sim).events;
        entered += events.iter().filter(|e| e.spec == GRID_ENTERED).count();
    }
    // All of it at once, once each, and as fast as before.
    assert_eq!(entered, 3);
    for body in bodies {
        assert_eq!(group_of(&sim, body), Group::grid(0));
    }
    let gone = place_of(&sim, hull).x - start.x;
    let wanted = -10.0 * 31.0 * f64::from(DT);
    assert!((gone - wanted).abs() < 0.2, "{gone} m, not {wanted}");

    for &body in &bodies {
        sim.bodies[body].set_linvel(Vector::ZERO, true);
    }
    let rest = bodies.map(|body| carrier.local(place_of(&sim, body)));
    for frame in 0..90 {
        carrier.at.position.z += 30.0 * f64::from(DT);
        carrier.at.rotation = Rotation::from_rotation_x(frame as f32 * DT);
        carrier.tell(&mut sim);
        run(&mut sim);
        for (body, rest) in bodies.into_iter().zip(rest) {
            assert_eq!(group_of(&sim, body), Group::grid(0), "frame {frame}");
            let moved = carrier.local(place_of(&sim, body)).distance(rest);
            assert!(moved < 0.05, "frame {frame}: {moved} m");
        }
    }
}

#[test]
fn a_rope_from_a_carrier_does_not_pull_a_ship_outside_aboard() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let room = PhysicsGridComponent {
        half_extents: [8.0, 8.0, 8.0],
        ..weightless()
    };
    let carrier = Ship::new(&mut sim, &mut world, DVec3::ZERO, room);
    let cab = PhysicsGridComponent {
        half_extents: [0.4, 0.4, 0.4],
        ..weightless()
    };
    let at = DVec3::new(20.0, 0.0, 0.0);
    let shuttle = Ship::new(&mut sim, &mut world, at, cab);
    let drifts = || RigidBodyBuilder::dynamic().can_sleep(false);
    let hull = crate_at(&mut sim, carrier.object, DVec3::ZERO, drifts());
    let towed = crate_at(&mut sim, shuttle.object, at, drifts());
    let winch = world.spawn();
    let hook = crate_at(&mut sim, winch, DVec3::ZERO, drifts());
    set_interior(&mut sim, vec![under(winch, &carrier, DVec3::ZERO)]);
    let rope = RopeJointBuilder::new(25.0);
    sim.impulse_joints.insert(hook, towed, rope, true);
    sim.impulse_joints.insert(hull, towed, rope, true);
    for frame in 0..30 {
        run(&mut sim);
        for body in [hull, towed, hook] {
            assert_eq!(group_of(&sim, body), Group::HOME, "frame {frame}");
        }
    }
}

#[test]
fn what_joins_the_cargo_of_two_ships_does_not_swing_between_them() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let near = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let beside = DVec3::new(12.0, 0.0, 0.0);
    let far = Ship::new(&mut sim, &mut world, beside, weightless());
    let places = [DVec3::new(5.5, 0.0, 0.0), DVec3::new(6.5, 0.0, 0.0)];
    let owners = [(); 2].map(|()| world.spawn());
    let bodies = [0, 1].map(|index| {
        let loose = RigidBodyBuilder::dynamic().can_sleep(false);
        crate_at(&mut sim, owners[index], places[index], loose)
    });
    set_interior(
        &mut sim,
        vec![
            under(owners[0], &near, places[0]),
            under(owners[1], &far, places[1]),
        ],
    );
    sim.impulse_joints.insert(bodies[0], bodies[1], rod(), true);
    run(&mut sim);
    let home = group_of(&sim, bodies[0]);
    for frame in 0..60 {
        let events = run(&mut sim).events;
        assert!(events.is_empty(), "frame {frame}: {} events", events.len());
        for (body, place) in bodies.into_iter().zip(places) {
            assert_eq!(group_of(&sim, body), home, "frame {frame}");
            let moved = place_of(&sim, body).distance(place);
            assert!(moved < 0.02, "frame {frame}: {moved} m");
        }
    }
}

/// A ship that speeds up at 5 m/s² along X for a second: where a box that
/// floats in it goes, seen from the ship.
fn float_in_a_ship_that_speeds_up(feel_motion: f32) -> DVec3 {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let cfg = PhysicsGridComponent {
        feel_motion,
        ..weightless()
    };
    let mut ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, cfg);
    let owner = world.spawn();
    let floats = RigidBodyBuilder::dynamic().can_sleep(false);
    let body = crate_at(&mut sim, owner, DVec3::ZERO, floats);
    run(&mut sim);
    for frame in 1..=60 {
        let time = f64::from(frame) * f64::from(DT);
        ship.at.position.x = 2.5 * time * time;
        ship.tell(&mut sim);
        run(&mut sim);
    }
    ship.local(place_of(&sim, body))
}

#[test]
fn the_ships_speeding_up_is_felt_only_where_asked_for() {
    let still = float_in_a_ship_that_speeds_up(0.0);
    assert!(still.length() < 0.01, "{still}");
    // Left behind by half of 5 m/s² over a second, less what the smoothing of
    // the first steps takes.
    let felt = float_in_a_ship_that_speeds_up(1.0);
    assert!(felt.x < -1.7 && felt.x > -2.7, "{felt}");
}

#[test]
fn what_rests_in_a_hovering_ship_weighs_on_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let cfg = PhysicsGridComponent {
        push_back: true,
        ..Default::default()
    };
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, cfg);
    // It holds its own weight, and no more.
    let hovers = RigidBodyBuilder::dynamic()
        .gravity_scale(0.0)
        .additional_mass(10.0)
        .can_sleep(false);
    let hull = sim.insert_body(ship.object, &ship.at, hovers.build());
    ship.floor(&mut sim, Group::grid(0), 0.0);
    let owner = world.spawn();
    let rests = RigidBodyBuilder::dynamic().can_sleep(false);
    let cargo = crate_at(&mut sim, owner, DVec3::new(0.0, 0.25, 0.0), rests);
    for _ in 0..60 {
        run(&mut sim);
    }
    let before = f64::from(sim.bodies[hull].linvel().y);
    for _ in 0..60 {
        run(&mut sim);
    }
    let gained = f64::from(sim.bodies[hull].linvel().y) - before;
    let load = f64::from(sim.bodies[cargo].mass());
    let ship_mass = f64::from(sim.bodies[hull].mass());
    let wanted = -9.81 * load / ship_mass;
    assert!(
        (gained - wanted).abs() < 0.3 * wanted.abs(),
        "{gained} {wanted}"
    );
}

/// A ship moored by a joint from its body to the world: the fixed body the
/// joint holds on to is not taken aboard.
#[test]
fn a_ship_that_is_moored_to_the_world_stays_moored() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let drifts = RigidBodyBuilder::dynamic()
        .linvel(Vector::new(5.0, 0.0, 0.0))
        .can_sleep(false);
    let hull = crate_at(&mut sim, ship.object, DVec3::ZERO, drifts);
    let at = At::upright(DVec3::ZERO);
    let post = sim.insert_at(&at, RigidBodyBuilder::fixed().build());
    sim.impulse_joints
        .insert(hull, post, FixedJointBuilder::new(), true);
    for _ in 0..60 {
        run(&mut sim);
    }
    assert_eq!(group_of(&sim, post), Group::HOME);
    let went = place_of(&sim, hull).length();
    assert!(went < 0.05, "{went} m");
}

#[test]
fn what_floats_in_a_hovering_ship_does_not_weigh_on_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0, -9.81, 0.0]);
    let cfg = PhysicsGridComponent {
        push_back: true,
        ..Default::default()
    };
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, cfg);
    let hovers = RigidBodyBuilder::dynamic()
        .gravity_scale(0.0)
        .additional_mass(10.0)
        .can_sleep(false);
    let hull = sim.insert_body(ship.object, &ship.at, hovers.build());
    let owner = world.spawn();
    let floats = RigidBodyBuilder::dynamic()
        .gravity_scale(0.0)
        .can_sleep(false);
    crate_at(&mut sim, owner, DVec3::new(0.0, 1.0, 0.0), floats);
    for _ in 0..60 {
        run(&mut sim);
    }
    let speed = sim.bodies[hull].linvel().length();
    assert!(speed < 0.01, "{speed} m/s");
}

/// A room in a ship is a grid with no body of its own: right after a step, what
/// is beside it is tested against where the room is then.
#[test]
fn a_room_in_a_ship_that_flies_fast_takes_nothing_from_beside_it() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let wide = PhysicsGridComponent {
        half_extents: [20.0, 10.0, 10.0],
        ..weightless()
    };
    let carrier = Ship::new(&mut sim, &mut world, DVec3::ZERO, wide);
    let flies = RigidBodyBuilder::dynamic()
        .linvel(Vector::new(100.0, 0.0, 0.0))
        .additional_mass(100.0)
        .can_sleep(false);
    sim.insert_body(carrier.object, &carrier.at, flies.build());
    let small = PhysicsGridComponent {
        half_extents: [1.0, 1.0, 1.0],
        margin: 0.0,
        ..weightless()
    };
    let at = DVec3::new(5.0, 0.0, 0.0);
    let room = Ship::new(&mut sim, &mut world, at, small);
    let local = Pose::from_translation(at.as_vec3());
    set_interior(&mut sim, vec![(room.object, carrier.object, local)]);
    let owner = world.spawn();
    let still = RigidBodyBuilder::dynamic().can_sleep(false);
    // 1.5 m before the room's middle: the room reaches from 4 to 6.
    let body = crate_at(&mut sim, owner, DVec3::new(3.5, 0.0, 0.0), still);
    for frame in 0..30 {
        run(&mut sim);
        assert_eq!(group_of(&sim, body), Group::grid(0), "frame {frame}");
    }
}

/// What another plugin has as a ship's hull: every line meets it a metre on.
struct Shell;

impl LooseSource for Shell {
    fn near(&self, _: &Region, _: &mut Vec<LooseId>) {}

    fn body(&self, _: LooseId) -> Option<LooseBody> {
        None
    }

    fn changes(&self, cursor: u64, _: &mut Vec<LooseId>) -> u64 {
        cursor
    }

    fn raycast(&self, _: &pulsar_solids::Ray) -> Option<(LooseId, Met)> {
        let met = Met {
            distance: 1.0,
            normal: DVec3::Y,
        };
        Some((LooseId(0), met))
    }

    fn moved(&self, _: &[LooseMoved]) {}
}

#[test]
fn a_hull_that_is_another_plugins_geometry_is_not_met_from_inside() {
    let mut world = World::new();
    let mut sim = Sim::with_gravity([0.0; 3]);
    let ship = Ship::new(&mut sim, &mut world, DVec3::ZERO, weightless());
    let component = world.spawn();
    sim.loose.show(vec![PlacedLoose {
        component,
        object: ship.object,
        source: Arc::new(Shell),
    }]);
    run(&mut sim);
    let scene = sim.scene();
    let ray = |origin| Ray {
        origin,
        direction: Vec3::NEG_Y,
        length: 10.0,
    };
    let inside = ray(DVec3::ZERO);
    assert!(scene.raycast(&inside, &Filter::default()).is_none());
    assert!(scene.raycast_all(&inside, &Filter::default()).is_empty());
    // From outside it is the ship.
    let outside = ray(DVec3::new(0.0, 50.0, 0.0));
    let hit = scene
        .raycast(&outside, &Filter::default())
        .expect("the hull");
    assert_eq!(hit.found.object, Some(ship.object));
}
