use glam::{DVec3, Vec3};
use physics_api::world::{Filter, Ray};
use pulsar_scenedb::{Entity, World};
use pulsar_solids::Placement;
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
