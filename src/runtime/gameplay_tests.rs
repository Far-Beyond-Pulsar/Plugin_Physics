//! Layers, materials, queries and pushes as a level sees them: components in
//! a SceneDB world, the simulation on its thread, answers from
//! `physics_api::world` and from the script functions.

use super::*;
use crate::assets::material::{PhysicsMaterial, SurfaceType};
use crate::assets::Asset;
use crate::components::{
    BodyType, CharacterControllerComponent, ColliderComponent, ColliderShape, ForceFieldComponent,
    ForceFieldKind, RigidBodyComponent,
};
use crate::groups::tests::table;
use glam::{DVec3, Vec3};
use physics_api::world::{
    self, Blast, Filter, LayerMask, Physics, Placed, Push, PushKind, Ray, Shape,
};
use pulsar_scenedb::Component;
use pulsar_script_vm::{Host, NativeRegistry, Obj, ScriptValue, Value};
use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
use pulsar_world_registry::{tick_live_components, ComponentRuntimeState};
use std::path::PathBuf;
use std::sync::OnceLock;

mod bodies_under;
mod debug_lines;
mod non_finite;
mod panics;
mod parents;
mod scale;
mod slopes;
mod triggers;
mod walkers_and_fields_under;

const FRAME: f32 = 1.0 / 60.0;

/// A level in play.
struct Level {
    world: World,
    state: ComponentRuntimeState,
    hub: EventHub,
}

impl Level {
    fn new() -> Self {
        Self {
            world: World::new(),
            state: ComponentRuntimeState::default(),
            hub: EventHub::new(),
        }
    }

    /// One whose project has the layers of [`table`].
    fn layered() -> Self {
        layers_on();
        Self::new()
    }

    fn object(&mut self, position: [f64; 3]) -> Entity {
        let object = self.world.spawn();
        let value = TransformValue {
            position,
            ..TransformValue::default()
        };
        self.world.insert(object, Transform::new(value));
        object
    }

    fn attach<T: Component>(&mut self, object: Entity, value: T) -> Entity {
        let instance =
            attachments::spawn_instance(&mut self.world, object, NewInstance::new("test")).unwrap();
        self.world.insert(instance, value);
        instance
    }

    /// An object with a collider, on `layer`, that never moves.
    fn fixed(&mut self, position: [f64; 3], half: [f32; 3], layer: &str) -> Entity {
        let object = self.object(position);
        self.attach(object, cuboid(half, layer));
        object
    }

    /// A wide floor whose top is at height 0, on the layer `World`.
    fn floor(&mut self) -> Entity {
        self.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "World")
    }

    /// A one-metre crate that moves; its object and its body component.
    fn crate_(&mut self, position: [f64; 3], layer: &str) -> (Entity, Entity) {
        let object = self.object(position);
        self.attach(object, cuboid([0.5; 3], layer));
        let body = self.attach(object, RigidBodyComponent::default());
        (object, body)
    }

    /// One that nothing pulls down.
    fn floating(&mut self, position: [f64; 3], mass: f32) -> (Entity, Entity) {
        let (object, body) = self.crate_(position, "Default");
        let mut component = self.world.get_mut::<RigidBodyComponent>(body).unwrap();
        component.gravity_scale = 0.0;
        component.linear_damping = 0.0;
        component.angular_damping = 0.0;
        component.mass = mass;
        drop(component);
        (object, body)
    }

    fn frame(&mut self, seconds: f32) {
        tick_live_components(&mut self.world, &self.hub, seconds, 1, &mut self.state);
        wait_idle(&self.state);
        self.hub.flush(pulsar_events::FlushPoint::AfterSystems);
    }

    fn run(&mut self, seconds: f32) {
        for _ in 0..(seconds / FRAME).round() as usize {
            self.frame(FRAME);
        }
    }

    fn at(&self, object: Entity) -> DVec3 {
        let transform = self.world.get::<Transform>(object).unwrap();
        DVec3::from(transform.load().position)
    }

    fn velocity(&self, body: Entity) -> Vec3 {
        let body = self.world.get::<RigidBodyComponent>(body).unwrap();
        Vec3::from(body.linear_velocity)
    }

    fn physics(&self) -> &dyn Physics {
        world::of(&self.world).expect("something is simulated")
    }

    fn ray(&self, from: [f64; 3], to: [f64; 3], filter: &Filter) -> Option<world::Hit> {
        self.physics().raycast(&between(from, to), filter)
    }
}

fn between(from: [f64; 3], to: [f64; 3]) -> Ray {
    let from = DVec3::from(from);
    let line = (DVec3::from(to) - from).as_vec3();
    Ray::new(from, line, line.length())
}

fn cuboid(half: [f32; 3], layer: &str) -> ColliderComponent {
    let mut collider = ColliderComponent::default();
    collider.half_extents = half;
    collider.layer = layer.to_owned();
    collider
}

/// A folder for this process's test files.
fn files() -> &'static PathBuf {
    static FOLDER: OnceLock<PathBuf> = OnceLock::new();
    FOLDER.get_or_init(|| {
        let folder =
            std::env::temp_dir().join(format!("pulsar-physics-tests-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        folder
    })
}

fn write(name: &str, asset: &impl Asset) -> String {
    let path = files().join(name);
    std::fs::write(&path, asset.to_text()).unwrap();
    path.to_str().unwrap().to_owned()
}

/// Give the project [`table`]. Every test of this process then has it; one
/// that names no layer is on `Default`, which collides with itself.
fn layers_on() {
    static ON: OnceLock<()> = OnceLock::new();
    ON.get_or_init(|| {
        let path = write("test.physlayers", &table());
        let config = engine_state::settings::global_config();
        crate::settings::register(config);
        crate::settings::choose_collision_layers(config, &path);
    });
}

fn material(name: &str, change: impl FnOnce(&mut PhysicsMaterial)) -> String {
    let mut material = PhysicsMaterial::default();
    change(&mut material);
    write(name, &material)
}

fn close(a: f32, b: f32, by: f32) -> bool {
    (a - b).abs() <= by
}

/// What queries search follows an object, and keeps nothing where it was.
#[test]
fn queries_find_a_moved_object_where_it_is_and_nowhere_else() {
    for moves in [false, true] {
        let mut level = Level::new();
        let object = if moves {
            level.floating([0.0; 3], 1.0).0
        } else {
            level.fixed([0.0; 3], [0.5; 3], "Default")
        };
        level.run(0.1);
        let found = |level: &Level, x: f64| {
            let filter = Filter::default();
            let near = Placed::at(Shape::Sphere { radius: 0.2 }, DVec3::new(x, 0.0, 0.0));
            let ray = between([x, 5.0, 0.0], [x, -5.0, 0.0]);
            let rays = level.physics().raycast_all(&ray, &filter).len();
            (rays, level.physics().overlaps(&near, &filter).len())
        };
        assert_eq!(found(&level, 0.0), (1, 1));
        for (from, to) in [(0.0, 40.0), (40.0, -7.0)] {
            level
                .world
                .get_mut::<Transform>(object)
                .unwrap()
                .get_mut()
                .position = [to, 0.0, 0.0];
            level.run(0.1);
            assert_eq!(found(&level, from), (0, 0), "moves: {moves}, from {from}");
            assert_eq!(found(&level, to), (1, 1), "moves: {moves}, to {to}");
        }
    }
}

// ── Joints ──────────────────────────────────────────────────────────────────

/// The side the editor draws a joint's travel on (`crate::outline`).
#[test]
fn a_sliders_limits_are_of_the_connected_end_against_this_one() {
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let joint = crate::components::JointComponent {
        kind: crate::components::JointKind::Slider,
        connected_anchor: [0.0, 5.0, 0.0],
        axis: [0.0, 1.0, 0.0],
        limits_enabled: true,
        limit_min: 0.0,
        limit_max: 2.0,
        ..Default::default()
    };
    level.attach(object, joint);
    level.run(3.0);
    assert!(
        (level.at(object).y - 3.0).abs() < 0.05,
        "{}",
        level.at(object)
    );
}

/// The component says that its joint broke, what a save keeps of it says so
/// too, and a level loaded from that does not join it again.
#[test]
fn a_broken_joint_is_still_broken_after_a_save_and_load() {
    use crate::components::{JointComponent, JointKind};
    let joint = JointComponent {
        kind: JointKind::Fixed,
        connected_anchor: [0.0, 5.0, 0.0],
        // A one-metre crate weighs more.
        break_force: 1.0,
        ..Default::default()
    };
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let held = level.attach(object, joint);
    level.run(1.0);
    let now = level.world.get::<JointComponent>(held).unwrap().clone();
    assert!(now.broken, "it broke");

    let saved = serde_json::to_string(&now).unwrap();
    let mut loaded: JointComponent = serde_json::from_str(&saved).unwrap();
    assert!(loaded.broken);
    // Nothing but that keeps it from holding the crate now.
    loaded.break_force = 0.0;
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    level.attach(object, loaded);
    level.run(1.0);
    assert!(level.at(object).y < 3.0, "{}", level.at(object));
}

// ── Fast bodies ─────────────────────────────────────────────────────────────

/// A small ball at 100 m/s goes 1.7 m in a step, past a wall 4 cm thick. It
/// does not get through, with `continuous_collision` or without: the solver
/// sees the wall coming.
#[test]
fn a_small_fast_body_stops_at_a_thin_wall() {
    for continuous in [false, true] {
        let mut level = Level::new();
        level.fixed([0.0, 0.0, 0.0], [0.02, 2.0, 2.0], "Default");
        let object = level.object([-4.2, 0.0, 0.0]);
        level.attach(object, cuboid([0.05; 3], "Default"));
        let mut body = RigidBodyComponent::default();
        body.gravity_scale = 0.0;
        body.linear_damping = 0.0;
        body.linear_velocity = [100.0, 0.0, 0.0];
        body.continuous_collision = continuous;
        level.attach(object, body);
        level.run(0.5);
        let x = level.at(object).x;
        assert!(x < 0.0, "continuous {continuous}: at {x}");
    }
}

/// The same wall across speeds from a throw to a rifle shot, with and without
/// `continuous_collision`.
#[test]
fn no_speed_takes_a_small_body_through_a_thin_wall() {
    for speed in [5.0_f32, 20.0, 60.0, 100.0, 250.0] {
        for continuous in [false, true] {
            let mut level = Level::new();
            level.fixed([0.0, 0.0, 0.0], [0.02, 2.0, 2.0], "Default");
            let object = level.object([-4.2, 0.0, 0.0]);
            level.attach(object, cuboid([0.05; 3], "Default"));
            let mut body = RigidBodyComponent::default();
            body.gravity_scale = 0.0;
            body.linear_damping = 0.0;
            body.linear_velocity = [speed, 0.0, 0.0];
            body.continuous_collision = continuous;
            level.attach(object, body);
            level.run(1.5);
            let x = level.at(object).x;
            assert!(x < 0.0, "{speed} m/s, continuous {continuous}: at {x}");
        }
    }
}

/// A kinematic body moved at 15 m/s, as a ram or a lift is, takes a crate
/// that moves with it and never passes through.
#[test]
fn a_fast_kinematic_body_does_not_pass_through_a_dynamic_one() {
    for continuous in [false, true] {
        let mut level = Level::new();
        let (crate_, body) = level.floating([0.0, 0.0, 0.0], 5.0);
        level
            .world
            .get_mut::<RigidBodyComponent>(body)
            .unwrap()
            .continuous_collision = continuous;
        let ram = level.object([-3.0, 0.0, 0.0]);
        level.attach(ram, cuboid([0.25, 1.0, 1.0], "Default"));
        let mut kinematic = RigidBodyComponent::default();
        kinematic.body_type = BodyType::Kinematic;
        level.attach(ram, kinematic);
        level.run(0.1);
        for step in 1..=30 {
            let x = -3.0 + 15.0 * f64::from(step) * f64::from(FRAME);
            let mut moved = level.world.get_mut::<Transform>(ram).unwrap();
            moved.get_mut().position = [x, 0.0, 0.0];
            drop(moved);
            level.frame(FRAME);
            // Their centres touch at 0.75 m apart.
            let ahead = level.at(crate_).x - x;
            assert!(ahead > 0.1, "{continuous}, step {step}: {ahead}");
        }
        level.run(0.1);
        assert!(level.at(crate_).x > 5.0, "{}", level.at(crate_));
    }
}

// ── Joints across loading ───────────────────────────────────────────────────

/// The object a joint holds on to is unloaded while this one stays, and comes
/// back: the joint lets go, and holds again.
#[test]
fn a_joint_holds_again_when_its_partner_is_loaded_again() {
    use crate::components::{JointComponent, JointKind};
    use pulsar_world_registry::pulsar_scene_model::Name;
    fn post(level: &mut Level) -> Entity {
        let post = level.object([0.0, 8.0, 0.0]);
        level.attach(post, cuboid([0.5; 3], "Default"));
        let mut still = RigidBodyComponent::default();
        still.body_type = BodyType::Static;
        level.attach(post, still);
        level.world.insert(post, Name("post".to_string()));
        post
    }
    let mut level = Level::new();
    let first = post(&mut level);
    let (hung, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let joint = JointComponent {
        kind: JointKind::Fixed,
        connected_object: "post".into(),
        anchor: [0.0, 1.5, 0.0],
        connected_anchor: [0.0, -1.5, 0.0],
        ..Default::default()
    };
    level.attach(hung, joint);
    level.run(1.0);
    assert!((level.at(hung).y - 5.0).abs() < 0.1, "{}", level.at(hung));

    for instance in attachments::instances(&level.world, first) {
        level.world.despawn(instance);
    }
    level.world.despawn(first);
    level.run(0.4);
    assert!(level.at(hung).y < 4.5, "let go: {}", level.at(hung));

    post(&mut level);
    level.run(2.0);
    assert!((level.at(hung).y - 5.0).abs() < 0.1, "{}", level.at(hung));
}

// ── Large floors ────────────────────────────────────────────────────────────

/// A character dropped on a floor `half` metres out to each side, walked for a
/// second: the lowest its origin ever was, where it ended and whether it stands.
fn dropped_and_walked(half: f32, at: [f64; 2]) -> (f64, DVec3, bool) {
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [half, 0.5, half], "Default");
    let object = level.object([at[0], 1.5, at[1]]);
    let walker = level.attach(object, CharacterControllerComponent::default());
    let mut lowest = f64::MAX;
    for frame in 0..180 {
        if frame == 120 {
            let mut walker = level
                .world
                .get_mut::<CharacterControllerComponent>(walker)
                .unwrap();
            walker.desired_velocity = [2.0, 0.0, 1.0];
        }
        level.frame(FRAME);
        lowest = lowest.min(level.at(object).y);
    }
    let walker = level
        .world
        .get::<CharacterControllerComponent>(walker)
        .unwrap();
    (lowest, level.at(object), walker.grounded)
}

#[test]
fn a_character_stands_on_a_floor_of_any_size() {
    let (_, small, grounded) = dropped_and_walked(5.0, [0.0, 0.0]);
    assert!(grounded && small.y > 0.5, "on a small floor: {small}");
    assert!(small.x > 1.0, "walks: {small}");
    for half in [50.0, 150.0, 400.0, 500.0, 1000.0, 5000.0] {
        for at in [[0.0, 0.0], [f64::from(half) * 0.6, f64::from(half) * -0.3]] {
            let (lowest, end, grounded) = dropped_and_walked(half, at);
            let case = format!("half extent {half} at {at:?}: lowest {lowest}, ended {end}");
            assert!(grounded, "not grounded, {case}");
            assert!(lowest > small.y - 0.05, "sank, {case}");
            assert!((end.y - small.y).abs() < 0.02, "rests elsewhere, {case}");
            assert!(
                (end.x - at[0] - small.x).abs() < 0.1,
                "walks otherwise, {case}"
            );
        }
    }
}

// ── Layers ──────────────────────────────────────────────────────────────────

#[test]
fn layers_that_do_not_collide_pass_through_each_other() {
    let mut level = Level::layered();
    level.fixed([0.0, -0.5, 0.0], [50.0, 0.5, 50.0], "Enemy");
    let (enemy, _) = level.crate_([0.0, 1.0, 0.0], "World");
    let (player, _) = level.crate_([5.0, 1.0, 0.0], "Player");
    level.run(1.0);
    assert!(
        (level.at(enemy).y - 0.5).abs() < 0.05,
        "rests: {}",
        level.at(enemy)
    );
    assert!(
        level.at(player).y < -1.0,
        "falls through: {}",
        level.at(player)
    );
}

#[test]
fn a_layer_changed_in_play_takes_effect() {
    let mut level = Level::layered();
    level.floor();
    let object = level.object([0.0, 0.5, 0.0]);
    let collider = level.attach(object, cuboid([0.5; 3], "Player"));
    level.attach(object, RigidBodyComponent::default());
    level.fixed([80.0, -0.5, 0.0], [1.0, 0.5, 1.0], "Enemy");
    // Long enough to fall asleep.
    level.run(4.0);
    assert!((level.at(object).y - 0.5).abs() < 0.05);

    // The project's layers have no pair of Player and Enemy.
    let mut moved = level.world.get_mut::<Transform>(object).unwrap();
    moved.get_mut().position = [80.0, 0.5, 0.0];
    drop(moved);
    level.run(0.5);
    assert!(level.at(object).y < -0.1, "{}", level.at(object));

    // And back: on a layer that meets the ledge it stays.
    let mut component = level.world.get_mut::<ColliderComponent>(collider).unwrap();
    component.layer = "World".into();
    drop(component);
    let mut moved = level.world.get_mut::<Transform>(object).unwrap();
    moved.get_mut().position = [80.0, 0.6, 0.0];
    drop(moved);
    level.run(1.0);
    assert!(level.at(object).y > 0.4, "{}", level.at(object));
}

#[test]
fn a_sleeping_body_falls_when_its_floor_leaves_its_layer() {
    let mut level = Level::layered();
    let floor = level.floor();
    let (player, _) = level.crate_([0.0, 0.5, 0.0], "Player");
    level.run(4.0);
    assert!((level.at(player).y - 0.5).abs() < 0.05);
    let collider = attachments::instances(&level.world, floor)[0];
    let mut component = level.world.get_mut::<ColliderComponent>(collider).unwrap();
    component.layer = "Enemy".into();
    drop(component);
    level.run(1.0);
    assert!(level.at(player).y < -1.0, "{}", level.at(player));
}

#[test]
fn a_character_walks_through_what_its_layer_ignores_and_stands_on_the_rest() {
    let mut level = Level::layered();
    level.floor();
    level.fixed([2.0, 1.0, 0.0], [0.2, 2.0, 5.0], "Enemy");
    let wall = 6.0;
    level.fixed([wall, 1.0, 0.0], [0.2, 2.0, 5.0], "World");
    let hero = level.object([0.0, 1.0, 0.0]);
    let mut walker = CharacterControllerComponent::default();
    walker.layer = "Player".into();
    walker.desired_velocity = [4.0, 0.0, 0.0];
    level.attach(hero, walker);
    level.run(3.0);
    let at = level.at(hero);
    assert!(
        at.x > 4.0 && at.x < wall,
        "through one wall, not the other: {at}"
    );
    assert!(at.y > 0.5, "stands on the floor: {at}");
}

#[test]
fn those_of_a_crowd_do_not_stop_each_other() {
    let mut level = Level::new();
    level.floor();
    let mut put = |x: f64, z: f64, speed: f32, in_crowd: bool| {
        let object = level.object([x, 1.0, z]);
        let mut walker = CharacterControllerComponent::default();
        (walker.desired_velocity, walker.in_crowd) = ([speed, 0.0, 0.0], in_crowd);
        (object, level.attach(object, walker))
    };
    // Two of a crowd meet head on, one of it and someone else, and a third pair
    // of whom one leaves it.
    let pairs = [(0.0, true), (5.0, false), (10.0, true)].map(|(z, in_crowd)| {
        let (walks, _) = put(-1.5, z, 2.0, true);
        let (stands, controller) = put(1.5, z, 0.0, in_crowd);
        (walks, stands, controller)
    });
    level.run(0.2);
    let controller = pairs[2].2;
    let mut leaves = (level.world)
        .get_mut::<CharacterControllerComponent>(controller)
        .unwrap();
    leaves.in_crowd = false;
    drop(leaves);
    level.run(2.0);
    // Whoever stands and is walked into is pushed along.
    let [through, stopped, late] =
        pairs.map(|(walks, stands, _)| level.at(stands).x - level.at(walks).x);
    assert!(through < -1.0, "held {through} m before it");
    assert!(stopped > 0.6, "{stopped} m between them");
    assert!(late > 0.6, "{late} m between them, one having left");
}

#[test]
fn a_removed_character_leaves_nothing_behind() {
    let mut level = Level::new();
    level.floor();
    let hero = level.object([0.0, 3.0, 0.0]);
    let mut walker = CharacterControllerComponent::default();
    walker.gravity_scale = 0.0;
    let controller = level.attach(hero, walker);
    level.run(0.2);
    let across = |level: &Level| level.ray([-5.0, 3.0, 0.0], [5.0, 3.0, 0.0], &Filter::default());
    assert_eq!(across(&level).unwrap().object, Some(hero));
    level
        .world
        .remove::<CharacterControllerComponent>(controller);
    level.run(0.2);
    assert_eq!(across(&level), None);
    assert_eq!(simulated_counts(&level.state), (0, 1));
}

#[test]
fn a_force_field_moves_only_its_layers() {
    let mut level = Level::layered();
    let mut field = ForceFieldComponent::default();
    field.kind = ForceFieldKind::Directional;
    field.affected_layer = "Enemy".into();
    field.radius = 50.0;
    let center = level.object([0.0; 3]);
    level.attach(center, field);
    let mut speeds = Vec::new();
    let bodies = [("Enemy", 0.0), ("Player", 5.0)].map(|(layer, x)| {
        let (_, body) = level.crate_([x, 0.0, 0.0], layer);
        let mut component = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
        component.gravity_scale = 0.0;
        body
    });
    level.run(0.5);
    for body in bodies {
        speeds.push(level.velocity(body).length());
    }
    assert!(speeds[0] > 0.0 && speeds[1] == 0.0, "{speeds:?}");
}

// ── Materials ───────────────────────────────────────────────────────────────

fn made_of(
    level: &mut Level,
    position: [f64; 3],
    shape: ColliderShape,
    material: &str,
) -> (Entity, Entity) {
    let object = level.object(position);
    let mut collider = ColliderComponent::default();
    collider.shape = shape;
    collider.radius = 0.5;
    collider.physics_material = material.to_owned().into();
    level.attach(object, collider);
    let body = level.attach(object, RigidBodyComponent::default());
    (object, body)
}

#[test]
fn a_materials_friction_and_bounce_are_felt() {
    use crate::assets::material::CombineRule;
    let ice = material("ice.physmat", |m| {
        m.friction = 0.0;
        m.friction_combine = CombineRule::Min;
    });
    let rubber = material("rubber.physmat", |m| {
        m.restitution = 0.9;
        m.restitution_combine = CombineRule::Max;
    });
    let mut level = Level::new();
    level.fixed([0.0, -0.5, 0.0], [500.0, 0.5, 50.0], "");

    let slide = |level: &mut Level, z: f64, material: &str| {
        let (object, body) = made_of(level, [0.0, 0.5, z], ColliderShape::Box, material);
        let mut body = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
        body.linear_velocity = [5.0, 0.0, 0.0];
        body.linear_damping = 0.0;
        drop(body);
        object
    };
    let plain = slide(&mut level, 0.0, "");
    let icy = slide(&mut level, 5.0, &ice);
    let (ball, _) = made_of(&mut level, [0.0, 3.5, 10.0], ColliderShape::Sphere, &rubber);
    let (dull, _) = made_of(&mut level, [0.0, 3.5, 15.0], ColliderShape::Sphere, "");
    let (mut highest, mut dull_highest, mut landed) = (0.0_f64, 0.0_f64, false);
    for _ in 0..120 {
        level.frame(FRAME);
        landed |= level.at(ball).y < 0.7;
        if landed {
            highest = highest.max(level.at(ball).y);
            dull_highest = dull_highest.max(level.at(dull).y);
        }
    }
    assert!(level.at(plain).x < 4.0, "stops: {}", level.at(plain));
    assert!(level.at(icy).x > 9.0, "slides on: {}", level.at(icy));
    // 0.9 of the speed is 0.81 of the 3 m it fell, above 0.5.
    assert!((2.4..3.2).contains(&highest), "bounces to {highest}");
    assert!(dull_highest < 1.0, "does not bounce: {dull_highest}");
}

#[test]
fn a_materials_density_makes_the_mass_unless_the_body_sets_it() {
    // A one-metre cube of 7800 kg/m³, pushed by the same impulse.
    let steel = material("steel.physmat", |m| m.density = 7800.0);
    let speed = |material: &str, mass: f32| {
        let mut level = Level::new();
        let (object, body) = made_of(&mut level, [0.0; 3], ColliderShape::Box, material);
        let mut component = level.world.get_mut::<RigidBodyComponent>(body).unwrap();
        component.gravity_scale = 0.0;
        component.linear_damping = 0.0;
        component.mass = mass;
        drop(component);
        level.run(0.1);
        let push = PushKind::Impulse(Vec3::X * 7800.0);
        level.physics().push(Push::on(object, push));
        level.run(0.1);
        level.velocity(body).x
    };
    assert!(
        close(speed(&steel, 0.0), 1.0, 0.01),
        "{}",
        speed(&steel, 0.0)
    );
    // The body's own mass is all of it, whatever its colliders are made of.
    assert!(
        close(speed(&steel, 100.0), 78.0, 0.1),
        "{}",
        speed(&steel, 100.0)
    );
    assert!(close(speed("", 100.0), 78.0, 0.1), "{}", speed("", 100.0));
}

#[test]
fn an_edited_material_changes_a_running_level() {
    let path = material("edited.physmat", |m| m.surface = SurfaceType::Metal);
    let mut level = Level::new();
    let object = level.object([0.0; 3]);
    let mut collider = cuboid([1.0; 3], "");
    collider.physics_material = path.clone().into();
    level.attach(object, collider);
    level.run(0.1);
    let surface = |level: &Level| {
        let hit = level.ray([0.0, 5.0, 0.0], [0.0; 3], &Filter::default());
        hit.unwrap().surface
    };
    // What the rest of the engine is told the solid thing is made of.
    let solid = |level: &Level| {
        let (mut sources, mut columns) = (Vec::new(), pulsar_solids::SolidColumns::default());
        crate::solids::sources(&level.world, &mut sources);
        let area = pulsar_solids::ColumnArea {
            min: [-0.5; 2],
            cell: 1.0,
            size: [1; 2],
        };
        assert!(sources[0].source.columns(&area, &mut columns));
        let mut found = None;
        columns.solid(1, |solids| {
            found = solids.first().map(|solid| solid.surface)
        });
        found
    };
    assert_eq!(surface(&level), SurfaceType::Metal.id());
    assert_eq!(solid(&level), Some(SurfaceType::Metal.id()));

    material("edited.physmat", |m| m.surface = SurfaceType::Wood);
    crate::project_files::asset_changed(&mut level.world, path.as_ref());
    level.run(0.1);
    assert_eq!(surface(&level), SurfaceType::Wood.id());
    assert_eq!(solid(&level), Some(SurfaceType::Wood.id()));
}

// ── Queries ─────────────────────────────────────────────────────────────────

#[test]
fn a_ray_finds_the_first_solid_collider() {
    let mut level = Level::layered();
    let near = level.fixed([0.0, 0.0, 0.0], [0.5; 3], "Enemy");
    let far = level.fixed([4.0, 0.0, 0.0], [0.5; 3], "World");
    let mut trigger = cuboid([0.5; 3], "World");
    trigger.is_trigger = true;
    let zone = level.object([-3.0, 0.0, 0.0]);
    level.attach(zone, trigger);
    level.run(0.1);

    let (from, to) = ([-10.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
    let hit = level.ray(from, to, &Filter::default()).unwrap();
    assert_eq!(hit.object, Some(near));
    assert_eq!(
        hit.component,
        attachments::instances(&level.world, near).first().copied()
    );
    assert!(close(hit.distance, 9.5, 1e-4), "{hit:?}");
    assert!((hit.point - DVec3::new(-0.5, 0.0, 0.0)).length() < 1e-4);
    assert!((hit.normal - Vec3::NEG_X).length() < 1e-4);

    let found = |filter: &Filter| level.ray(from, to, filter).and_then(|hit| hit.object);
    let physics = level.physics();
    assert_eq!(found(&Filter::on(physics.layers("World"))), Some(far));
    assert_eq!(found(&Filter::on(physics.layers("Player"))), None);
    assert_eq!(found(&Filter::on(physics.layers("Plyaer"))), None);
    assert_eq!(
        found(&Filter {
            ignore: &[near],
            ..Filter::default()
        }),
        Some(far)
    );
    assert_eq!(
        found(&Filter {
            triggers: true,
            ..Filter::default()
        }),
        Some(zone)
    );
    assert_eq!(
        found(&Filter {
            only_dynamic: true,
            ..Filter::default()
        }),
        None
    );

    let all = physics.raycast_all(&between(from, to), &Filter::default());
    let objects: Vec<_> = all.iter().filter_map(|hit| hit.object).collect();
    assert_eq!(objects, [near, far]);

    // Too short, going nowhere, and not a number.
    assert!(level
        .ray(from, [-1.0, 0.0, 0.0], &Filter::default())
        .is_none());
    assert!(level.ray(from, from, &Filter::default()).is_none());
    assert!(level.ray([f64::NAN; 3], to, &Filter::default()).is_none());
}

#[test]
fn a_query_that_starts_inside_answers_at_once_and_against_its_direction() {
    let mut level = Level::new();
    level.fixed([0.0; 3], [1.0; 3], "");
    level.run(0.1);
    let hit = level
        .ray([0.0; 3], [5.0, 0.0, 0.0], &Filter::default())
        .unwrap();
    assert_eq!((hit.distance, hit.normal), (0.0, Vec3::NEG_X));
    let ball = Placed::at(Shape::Sphere { radius: 0.2 }, DVec3::ZERO);
    let hit = level
        .physics()
        .sweep(&ball, Vec3::X, 5.0, &Filter::default())
        .unwrap();
    assert_eq!((hit.distance, hit.normal), (0.0, Vec3::NEG_X));
}

#[test]
fn a_sweep_stops_where_the_shape_touches() {
    let mut level = Level::new();
    let wall = level.fixed([5.0, 0.0, 0.0], [0.5, 1.0, 1.0], "");
    level.run(0.1);
    // Passes the wall's top edge by less than its radius: a ray would miss.
    let start = DVec3::new(0.0, 1.2, 0.0);
    let ball = Placed::at(Shape::Sphere { radius: 0.5 }, start);
    let ray = Ray::new(start, Vec3::X, 10.0);
    assert!(level.physics().raycast(&ray, &Filter::default()).is_none());
    let hit = level
        .physics()
        .sweep(&ball, Vec3::X, 10.0, &Filter::default())
        .unwrap();
    assert_eq!(hit.object, Some(wall));
    // The edge is 0.2 below the centre: 4.5 - sqrt(0.5² - 0.2²).
    assert!(close(hit.distance, 4.5 - 0.21_f32.sqrt(), 0.01), "{hit:?}");
    assert!(
        (hit.point - DVec3::new(4.5, 1.0, 0.0)).length() < 0.02,
        "{hit:?}"
    );
    assert!(level
        .physics()
        .sweep(&ball, Vec3::X, 3.0, &Filter::default())
        .is_none());
    assert!(level
        .physics()
        .sweep(&ball, Vec3::NEG_X, 10.0, &Filter::default())
        .is_none());
}

/// A slab that stood across the x axis 5 m along it lies elsewhere by now, and
/// so does what stood behind it. Whoever saw it there finds it there.
#[test]
fn a_query_finds_what_moved_where_its_player_saw_it() {
    use pulsar_world_registry::pulsar_scene_model::past::{Moved, Pose, Shift};
    let mut level = Level::layered();
    let half = [2.0, 0.5, 0.25];
    let slab = level.fixed([40.0, 3.0, 40.0], half, "Enemy");
    let wall = level.fixed([9.0, 0.0, 0.0], [0.5, 2.0, 2.0], "World");
    level.run(0.1);
    let quarter = glam::DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2);
    let now = Pose {
        position: DVec3::new(40.0, 3.0, 40.0),
        rotation: glam::DQuat::IDENTITY,
    };
    let then = Pose {
        position: DVec3::new(5.0, 0.0, 0.0),
        rotation: quarter,
    };
    let moved = Moved::from([(slab, Shift { now, then })]);
    let seen = Filter {
        moved: Some(&moved),
        ..Filter::default()
    };
    let physics = level.physics();

    // Turned, it is 0.25 m thick along x and reaches 2 m to each side.
    let (from, to) = ([0.0, 0.2, 1.5], [20.0, 0.2, 1.5]);
    let hit = level.ray(from, to, &seen).unwrap();
    assert_eq!(hit.object, Some(slab));
    assert!(close(hit.distance, 4.75, 1e-3), "{hit:?}");
    assert!((hit.point - DVec3::new(4.75, 0.2, 1.5)).length() < 1e-3);
    assert!((hit.normal - Vec3::NEG_X).length() < 1e-3, "{hit:?}");
    let now_hit = level.ray(from, to, &Filter::default()).unwrap();
    assert_eq!(now_hit.object, Some(wall), "it is not there any more");
    let all = physics.raycast_all(&between(from, to), &seen);
    let objects: Vec<_> = all.iter().filter_map(|hit| hit.object).collect();
    assert_eq!(objects, [slab, wall]);

    // Nor is it where it is now.
    let (above, below) = ([40.0, 9.0, 40.0], [40.0, 0.0, 40.0]);
    assert!(level.ray(above, below, &seen).is_none());
    assert!(level.ray(above, below, &Filter::default()).is_some());

    // The rest of the filter holds.
    let ignoring = Filter {
        ignore: &[slab],
        ..seen
    };
    let others = Filter {
        layers: physics.layers("World"),
        ..seen
    };
    for filter in [ignoring, others] {
        let found = level.ray(from, to, &filter).and_then(|hit| hit.object);
        assert_eq!(found, Some(wall));
    }

    let start = DVec3::from(from);
    let ball = Placed::at(Shape::Sphere { radius: 0.5 }, start);
    let hit = physics.sweep(&ball, Vec3::X, 20.0, &seen).unwrap();
    assert_eq!(hit.object, Some(slab));
    assert!(close(hit.distance, 4.25, 0.01), "{hit:?}");
    assert!((hit.point.x - 4.75).abs() < 0.01, "{hit:?}");
    assert!((hit.normal - Vec3::NEG_X).length() < 0.01, "{hit:?}");

    let finds = |x: f64, z: f64, filter: &Filter| {
        let ball = Placed::at(Shape::Sphere { radius: 0.5 }, DVec3::new(x, 0.0, z));
        let found = physics.overlaps(&ball, filter);
        found.iter().any(|found| found.object == Some(slab))
    };
    assert!(finds(5.0, 2.2, &seen) && !finds(5.0, 2.2, &Filter::default()));
    assert!(!finds(7.0, 0.0, &seen), "it was turned");
}

#[test]
fn an_overlap_finds_what_the_shape_touches() {
    let mut level = Level::layered();
    let one = level.fixed([0.0; 3], [0.5; 3], "World");
    let two = level.fixed([3.0, 0.0, 0.0], [0.5; 3], "Enemy");
    level.fixed([9.0, 0.0, 0.0], [0.5; 3], "World");
    level.run(0.1);
    let physics = level.physics();
    let find = |shape: Shape, x: f64, filter: &Filter| {
        let mut found: Vec<_> = physics
            .overlaps(&Placed::at(shape, DVec3::X * x), filter)
            .into_iter()
            .filter_map(|found| found.object)
            .collect();
        found.sort_by_key(|&object| [one, two].iter().position(|&o| o == object));
        found
    };
    let sphere = Shape::Sphere { radius: 1.1 };
    let all = Filter::default();
    assert_eq!(find(sphere, 1.5, &all), [one, two]);
    assert_eq!(
        find(sphere, 1.5, &Filter::on(physics.layers("Enemy"))),
        [two]
    );
    assert_eq!(find(sphere, 6.0, &all), []);
    // Inside its bounds, outside its corner: a sphere is not its box.
    let corner = Placed::at(Shape::Sphere { radius: 0.5 }, DVec3::new(0.9, 0.9, 0.0));
    assert!(physics.overlaps(&corner, &all).is_empty());
    let half_extents = Vec3::splat(0.5);
    let boxed = Placed::at(Shape::Box { half_extents }, DVec3::new(0.9, 0.9, 0.0));
    assert_eq!(physics.overlaps(&boxed, &all).len(), 1);
    let standing = Shape::Capsule {
        radius: 0.2,
        height: 4.0,
    };
    assert_eq!(find(standing, 3.0, &all), [two]);
}

#[test]
fn queries_follow_what_moves_and_forget_what_goes() {
    let mut level = Level::new();
    let (falling, body) = level.crate_([0.0, 50.0, 0.0], "");
    level.run(1.0);
    let down = |level: &Level| level.ray([0.0, 100.0, 0.0], [0.0, -100.0, 0.0], &Filter::default());
    // Exactly where the object is shown, though the body is further already.
    let top = level.at(falling).y + 0.5;
    let hit = down(&level).unwrap();
    assert!(
        top < 49.0 && (hit.point.y - top).abs() < 1e-4,
        "{hit:?} {top}"
    );

    // Teleported, then removed.
    let mut moved = level.world.get_mut::<Transform>(falling).unwrap();
    moved.get_mut().position = [30.0, 0.0, 0.0];
    drop(moved);
    level
        .world
        .get_mut::<RigidBodyComponent>(body)
        .unwrap()
        .body_type = BodyType::Kinematic;
    level.run(0.1);
    assert!(down(&level).is_none());
    let there = |level: &Level| level.ray([30.0, 9.0, 0.0], [30.0, -9.0, 0.0], &Filter::default());
    assert_eq!(there(&level).unwrap().object, Some(falling));
    // Something keeps the simulation going.
    level.fixed([0.0, 0.0, 90.0], [0.5; 3], "");
    for instance in attachments::instances(&level.world, falling) {
        level.world.despawn(instance);
    }
    level.world.despawn(falling);
    level.run(0.1);
    assert!(there(&level).is_none());
}

#[test]
fn nothing_is_there_to_ask_without_a_simulation() {
    let mut level = Level::new();
    assert!(world::of(&level.world).is_none());
    let object = level.object([0.0; 3]);
    let collider = level.attach(object, cuboid([1.0; 3], ""));
    level.run(0.1);
    assert!(world::of(&level.world).is_some());
    // Its last component went: so did the scene.
    level.world.despawn(collider);
    level.run(0.1);
    assert!(world::of(&level.world).is_none());
}

// ── Pushes ──────────────────────────────────────────────────────────────────

#[test]
fn an_impulse_changes_the_speed_by_its_share_of_the_mass() {
    let mut level = Level::new();
    let (object, body) = level.floating([0.0; 3], 2.0);
    level.run(0.1);
    level.physics().push(Push::on(
        object,
        PushKind::Impulse(Vec3::new(6.0, 0.0, 0.0)),
    ));
    level.run(0.1);
    assert!((level.velocity(body) - Vec3::X * 3.0).length() < 1e-3);
    let spin = |level: &Level| {
        let body = level.world.get::<RigidBodyComponent>(body).unwrap();
        Vec3::from(body.angular_velocity).length()
    };
    assert!(spin(&level) < 1e-4);

    // Off its centre it turns too.
    let top = level.at(object) + DVec3::Y * 0.5;
    level
        .physics()
        .push(Push::on(object, PushKind::Impulse(Vec3::X)).at(top));
    level.run(0.1);
    assert!(spin(&level) > 0.1);
    // Nothing that is not a number gets in.
    level
        .physics()
        .push(Push::on(object, PushKind::Impulse(Vec3::NAN)));
    level.run(0.1);
    assert!(level.velocity(body).is_finite());
}

#[test]
fn an_impulse_in_the_frame_a_body_is_made_is_felt() {
    let mut level = Level::new();
    level.fixed([0.0, -50.0, 0.0], [0.5; 3], "");
    level.run(0.1);
    let (object, body) = level.floating([0.0; 3], 1.0);
    level
        .physics()
        .push(Push::on(object, PushKind::Impulse(Vec3::X * 4.0)));
    level.run(0.1);
    assert!(
        close(level.velocity(body).x, 4.0, 1e-3),
        "{}",
        level.velocity(body)
    );
}

#[test]
fn a_force_does_the_same_at_any_frame_rate() {
    let speed = |frames_a_second: u32| {
        let mut level = Level::new();
        let (object, body) = level.floating([0.0; 3], 2.0);
        level.run(0.1);
        for _ in 0..frames_a_second {
            level
                .physics()
                .push(Push::on(object, PushKind::Force(Vec3::X * 10.0)));
            level.frame(1.0 / frames_a_second as f32);
        }
        level.run(0.1);
        level.velocity(body).x
    };
    // 10 N on 2 kg for one second.
    for rate in [30, 60, 144] {
        assert!(close(speed(rate), 5.0, 0.02), "{rate}: {}", speed(rate));
    }
}

#[test]
fn a_push_wakes_a_sleeping_body_and_leaves_a_static_one() {
    let mut level = Level::new();
    let floor = level.floor();
    let (object, _) = level.crate_([0.0, 0.5, 0.0], "");
    level.run(4.0);
    let rest = level.at(object);
    level
        .physics()
        .push(Push::on(floor, PushKind::Impulse(Vec3::Y * 1.0e6)));
    level
        .physics()
        .push(Push::on(object, PushKind::Impulse(Vec3::Y * 1.0e4)));
    level.run(0.2);
    assert!(level.at(object).y > rest.y + 0.2, "{}", level.at(object));
    assert_eq!(level.at(floor).y, -0.5);
}

#[test]
fn a_blast_pushes_what_is_near_away_and_less_with_distance() {
    let mut level = Level::new();
    let near = level.floating([2.0, 0.0, 0.0], 1.0);
    let mid = level.floating([-5.0, 0.0, 0.0], 1.0);
    let out = level.floating([0.0, 0.0, 12.0], 1.0);
    let shooter = level.floating([0.0, 2.0, 0.0], 1.0);
    level.run(0.1);
    level.physics().blast(Blast {
        center: DVec3::ZERO,
        radius: 10.0,
        impulse: 10.0,
        layers: LayerMask::ALL,
        ignore: Some(shooter.0),
    });
    level.run(0.1);
    let x = |body: (Entity, Entity)| level.velocity(body.1);
    assert!((x(near) - Vec3::X * 8.0).length() < 1e-2, "{}", x(near));
    assert!((x(mid) - Vec3::NEG_X * 5.0).length() < 1e-2, "{}", x(mid));
    assert_eq!((x(out), x(shooter)), (Vec3::ZERO, Vec3::ZERO));
}

/// Run a joint's script method on `object`.
fn joint_call(level: &mut Level, object: Entity, name: &str, args: &[f32]) -> Value {
    let to = value(level, "JointComponent::of", &mut [object.into_value()]);
    let mut all = vec![to];
    all.extend(args.iter().map(|&v| f64::from(v).into_value()));
    value(level, &format!("JointComponent::{name}"), &mut all)
}

fn broken(level: &mut Level, object: Entity) -> bool {
    bool::from_value(&joint_call(level, object, "is_broken", &[])).unwrap()
}

/// A crate that nothing pulls down, on a joint of `kind` to the world.
fn motored(level: &mut Level, kind: crate::components::JointKind) -> (Entity, Entity) {
    let (object, _) = level.floating([0.0, 5.0, 0.0], 1.0);
    let joint = crate::components::JointComponent {
        kind,
        connected_anchor: [0.0, 5.0, 0.0],
        axis: [0.0, 1.0, 0.0],
        ..Default::default()
    };
    let instance = level.attach(object, joint);
    level.run(0.1);
    (object, instance)
}

#[test]
fn a_motor_drives_a_slider_to_its_target_and_at_its_speed() {
    let mut level = Level::new();
    let (object, _) = motored(&mut level, crate::components::JointKind::Slider);
    // Measured as the limits are: the world's end is 2 m along the axis from
    // the object, so the object is 2 m below it.
    joint_call(&mut level, object, "move_motor", &[2.0, 1000.0]);
    level.run(2.0);
    assert!(
        (level.at(object).y - 3.0).abs() < 0.05,
        "{}",
        level.at(object)
    );

    joint_call(&mut level, object, "drive_motor", &[-1.0, 1000.0]);
    level.run(1.0);
    assert!(
        (level.at(object).y - 4.0).abs() < 0.1,
        "{}",
        level.at(object)
    );

    joint_call(&mut level, object, "stop_motor", &[]);
    let now = level.at(object).y;
    level.run(0.5);
    // It coasts.
    assert!(level.at(object).y > now + 0.3, "{}", level.at(object));
}

#[test]
fn a_motor_pushes_no_harder_than_its_strength() {
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let joint = crate::components::JointComponent {
        kind: crate::components::JointKind::Slider,
        connected_anchor: [0.0, 5.0, 0.0],
        axis: [0.0, 1.0, 0.0],
        motor: crate::components::MotorMode::Position,
        // A kilogram and more weighs over 9 N.
        motor_strength: 1.0,
        ..Default::default()
    };
    level.attach(object, joint);
    level.run(1.0);
    assert!(level.at(object).y < 4.0, "{}", level.at(object));
}

#[test]
fn a_motor_turns_a_hinge() {
    let mut level = Level::new();
    let (object, _) = motored(&mut level, crate::components::JointKind::Hinge);
    joint_call(&mut level, object, "move_motor", &[90.0, 1000.0]);
    level.run(2.0);
    let turned = |level: &Level| {
        let value = level.world.get::<Transform>(object).unwrap().load();
        value.rotation[1]
    };
    assert!(
        (turned(&level).abs() - 90.0).abs() < 2.0,
        "{}",
        turned(&level)
    );
}

#[test]
fn a_script_breaks_and_reconnects_a_joint() {
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let joint = crate::components::JointComponent {
        connected_anchor: [0.0, 5.0, 0.0],
        ..Default::default()
    };
    level.attach(object, joint);
    level.run(0.5);
    assert!((level.at(object).y - 5.0).abs() < 0.05);
    assert!(!broken(&mut level, object));

    joint_call(&mut level, object, "break_joint", &[]);
    assert!(broken(&mut level, object));
    level.run(0.5);
    assert!(level.at(object).y < 4.0, "{}", level.at(object));

    joint_call(&mut level, object, "reconnect_joint", &[]);
    level.run(2.0);
    assert!(!broken(&mut level, object));
    assert!(
        (level.at(object).y - 5.0).abs() < 0.1,
        "{}",
        level.at(object)
    );
}

#[test]
fn a_joint_broken_by_its_load_says_so_and_can_be_reconnected() {
    let mut level = Level::new();
    let (object, _) = level.crate_([0.0, 5.0, 0.0], "Default");
    let joint = crate::components::JointComponent {
        connected_anchor: [0.0, 5.0, 0.0],
        // Less than the crate weighs.
        break_force: 1.0,
        ..Default::default()
    };
    let instance = level.attach(object, joint);
    level.run(0.5);
    assert!(broken(&mut level, object));

    level
        .world
        .get_mut::<crate::components::JointComponent>(instance)
        .unwrap()
        .break_force = 0.0;
    level.run(0.1);
    assert!(!broken(&mut level, object), "an edit mends it");
}

// ── Scripts ─────────────────────────────────────────────────────────────────

/// Call the native `name` as a script does.
fn call<T: ScriptValue>(level: &mut Level, name: &str, mut args: Vec<Value>) -> T {
    let value = value(level, name, &mut args);
    T::from_value(&value).unwrap_or_else(|| panic!("{name} returned {value:?}"))
}

fn value(level: &mut Level, name: &str, args: &mut [Value]) -> Value {
    static NATIVES: OnceLock<NativeRegistry> = OnceLock::new();
    let natives = NATIVES.get_or_init(NativeRegistry::with_engine_natives);
    let native = natives.get(name).unwrap_or_else(|| panic!("no {name}"));
    assert_eq!(native.sig.params.len(), args.len(), "{name}{}", native.sig);
    let mut host = Host::new(&mut level.world, Entity::DANGLING);
    native.call(&mut host, args).unwrap()
}

fn vec3(x: f32, y: f32, z: f32) -> Value {
    Obj(Vec3::new(x, y, z)).into_value()
}

#[test]
fn scripts_ask_and_push() {
    let mut level = Level::layered();
    let (object, body) = level.floating([0.0; 3], 2.0);
    level.fixed([0.0, 0.0, 5.0], [0.5; 3], "World");
    level.run(0.1);
    let nobody = || Entity::DANGLING.into_value();
    let any = || String::new().into_value();

    type Hit = (bool, Entity, Obj<Vec3>, Obj<Vec3>, f64, String);
    let line = || vec![vec3(-5.0, 0.0, 0.0), vec3(5.0, 0.0, 0.0), any(), nobody()];
    let hit: Hit = call(&mut level, "physics::raycast", line());
    assert!(hit.0 && hit.1 == object && (hit.4 - 4.5).abs() < 1e-3);
    assert_eq!((hit.3 .0, hit.5.as_str()), (Vec3::NEG_X, "default"));
    let mut args = line();
    args[3] = object.into_value();
    let miss: Hit = call(&mut level, "physics::raycast", args);
    assert!(!miss.0 && miss.1 == Entity::DANGLING && miss.2 .0 == Vec3::X * 5.0);
    assert!((miss.4 - 10.0).abs() < 1e-4);

    type Hits = (Vec<Entity>, Vec<Obj<Vec3>>, Vec<Obj<Vec3>>, Vec<f64>);
    let hits: Hits = call(&mut level, "physics::raycast_all", line());
    assert_eq!(
        (hits.0, hits.1.len(), hits.2.len(), hits.3.len()),
        (vec![object], 1, 1, 1)
    );

    let mut args = line();
    args.insert(2, 1.0_f64.into_value());
    let swept: Hit = call(&mut level, "physics::sweep_sphere", args);
    assert!(swept.0 && (swept.4 - 3.5).abs() < 1e-2, "{}", swept.4);

    let around = |layers: &str| {
        let layers = layers.to_owned().into_value();
        vec![vec3(0.0, 0.0, 0.0), 6.0_f64.into_value(), layers, nobody()]
    };
    let found: Vec<Entity> = call(&mut level, "physics::overlap_sphere", around("Default"));
    assert_eq!(found, [object]);
    let found: Vec<Entity> = call(&mut level, "physics::overlap_sphere", around(""));
    assert_eq!(found.len(), 2);
    let args = vec![vec3(0.0, 0.0, 0.0), vec3(2.0, 2.0, 2.0), any(), nobody()];
    let found: Vec<Entity> = call(&mut level, "physics::overlap_box", args);
    assert_eq!(found, [object]);

    let of = "RigidBodyComponent::of";
    let reference = value(&mut level, of, &mut [object.into_value()]);
    for (method, amount) in [("add_impulse", 4.0), ("add_force", 120.0)] {
        let args = vec![reference.clone(), vec3(amount, 0.0, 0.0)];
        call::<()>(&mut level, &format!("RigidBodyComponent::{method}"), args);
        level.frame(FRAME);
    }
    level.run(0.1);
    // 4 N·s, and 120 N for a sixtieth of a second, on 2 kg.
    assert!(
        close(level.velocity(body).x, 3.0, 0.01),
        "{}",
        level.velocity(body)
    );

    let args = vec![
        vec3(level.at(object).x as f32, -1.0, 0.0),
        2.0_f64.into_value(),
        8.0_f64.into_value(),
        any(),
        nobody(),
    ];
    call::<()>(&mut level, "physics::radial_impulse", args);
    level.run(0.1);
    // Half the impulse at half the radius.
    assert!(
        close(level.velocity(body).y, 2.0, 0.1),
        "{}",
        level.velocity(body)
    );
}

// ── Drivers ─────────────────────────────────────────────────────────────────

/// A driver placed in the scene drives while it is there. One that panics
/// takes the simulation down as anything in a step does: it starts again.
#[test]
fn a_driver_in_the_scene_drives_until_it_is_taken_away() {
    use physics_api::drive::{BodyDriver, BodyDriverHere, Member, Step, StepPush, StepScene};

    struct Lifts {
        object: Entity,
        panics: std::sync::atomic::AtomicBool,
        steps: Mutex<Vec<u64>>,
        speeds: Mutex<Vec<f32>>,
    }
    impl BodyDriver for Lifts {
        fn name(&self) -> &'static str {
            "test.lifts"
        }
        fn members(&self, out: &mut Vec<Member>) {
            let object = self.object;
            out.push(Member { object, reach: 1.0 });
        }
        fn step(&self, step: &Step, scene: &dyn StepScene, out: &mut Vec<StepPush>) {
            lock(&self.steps).push(step.index);
            if self.panics.swap(false, Ordering::Relaxed) {
                panic!("a driver's bug");
            }
            if let Some(body) = scene.body(self.object) {
                lock(&self.speeds).push(body.linear.y);
                let lift = Vec3::Y * 6.0 * body.mass * step.seconds;
                out.push(StepPush::on(self.object, lift));
            }
        }
    }

    let mut level = Level::new();
    let (object, body) = level.floating([0.0; 3], 3.0);
    let lifts = Arc::new(Lifts {
        object,
        panics: false.into(),
        steps: Mutex::default(),
        speeds: Mutex::default(),
    });
    let mine = level.world.spawn();
    level.world.insert(mine, BodyDriverHere(lifts.clone()));
    level.run(0.5);
    let steps = std::mem::take(&mut *lock(&lifts.steps));
    assert!(steps.iter().copied().eq(0..steps.len() as u64), "{steps:?}");
    // Each step finds what every push before it did, the first one's too.
    let speeds = std::mem::take(&mut *lock(&lifts.speeds));
    assert_eq!(speeds.len(), steps.len());
    for (step, &speed) in speeds.iter().enumerate() {
        let expected = 6.0 * step as f32 * FRAME;
        assert!(close(speed, expected, 0.02), "{step}: {speed} {expected}");
    }
    // The world has the last run's result a frame later.
    let shown = level.velocity(body).y;
    let last = *speeds.last().unwrap();
    assert!(
        (last - 0.02..last + 0.12).contains(&shown),
        "{shown} {last}"
    );

    lifts.panics.store(true, Ordering::Relaxed);
    level.run(0.1);
    let steps = std::mem::take(&mut *lock(&lifts.steps));
    assert!(steps[0] > 0 && steps[1] == 0, "{steps:?}");

    drop(level.world.remove::<BodyDriverHere>(mine));
    level.run(0.1);
    assert_eq!(*lock(&lifts.steps), [0; 0]);
    assert_eq!(Arc::strong_count(&lifts), 1, "nobody holds it");
}

/// A level saved before a body could be given a centre of mass and inertia,
/// and a collider a rotation.
#[test]
fn a_level_without_a_balance_has_its_bodies_balanced_by_their_shape() {
    use engine_backend::scene::{RuntimeLevel, SceneWorldExt};
    use physics_api::drive::{
        BodyDriver, BodyDriverHere, BodyState, Member, Step, StepPush, StepScene,
    };

    const SAVED: &str = r#"{
        "version": "2.1",
        "objects": [{
            "id": "plank", "name": "Plank", "object_type": "Empty",
            "transform": {"position": [3.0, 1.0, -2.0], "rotation": [0.0, 0.0, 0.0], "scale": [1.0, 1.0, 1.0]},
            "parent": null, "visible": true, "locked": false, "props": {},
            "component_instances": [
                {"index": 0, "class_name": "ColliderComponent", "data": {
                    "shape": "Box", "half_extents": [1.0, 0.5, 0.25], "center": [0.5, 0.0, 0.0]
                }},
                {"index": 1, "class_name": "RigidBodyComponent", "data": {
                    "enabled": true, "body_type": "Dynamic", "mass": 6.0, "gravity_scale": 0.0,
                    "can_sleep": true, "continuous_collision": false,
                    "linear_damping": 0.0, "angular_damping": 0.0,
                    "lock_position_x": false, "lock_position_y": false, "lock_position_z": false,
                    "lock_rotation_x": false, "lock_rotation_y": false, "lock_rotation_z": false,
                    "linear_velocity": [0.0, 0.0, 0.0], "angular_velocity": [0.0, 0.0, 0.0]
                }}
            ]
        }],
        "components": {},
        "metadata": {}
    }"#;

    struct Looks(Entity, Mutex<Option<BodyState>>);
    impl BodyDriver for Looks {
        fn name(&self) -> &'static str {
            "test.looks"
        }
        fn members(&self, _: &mut Vec<Member>) {}
        fn step(&self, _: &Step, scene: &dyn StepScene, _: &mut Vec<StepPush>) {
            *lock(&self.1) = scene.body(self.0);
        }
    }

    let path = files().join("before_balance.level");
    std::fs::write(&path, SAVED).unwrap();
    let mut level = Level::new();
    RuntimeLevel::load_into(&path, &mut level.world).unwrap();
    let plank = level.world.entity_for("plank").unwrap();
    let bodies = attachments::enabled_components_of::<RigidBodyComponent>(&level.world, plank);
    let (_, body) = bodies[0];
    let colliders = attachments::enabled_components_of::<ColliderComponent>(&level.world, plank);
    assert_eq!(colliders[0].1.rotation, [0.0; 3]);
    assert!(!body.custom_center_of_mass);
    assert_eq!((body.center_of_mass, body.inertia), ([0.0; 3], [0.0; 3]));

    let looks = Arc::new(Looks(plank, Mutex::default()));
    let mine = level.world.spawn();
    level.world.insert(mine, BodyDriverHere(looks.clone()));
    level.run(0.1);
    let state = lock(&looks.1).expect("the plank is simulated");
    assert!(close(state.mass, 6.0, 1.0e-3), "{}", state.mass);
    // Where the collider is, not the object.
    let center = (state.center_of_mass - DVec3::new(3.5, 1.0, -2.0)).length();
    assert!(center < 1.0e-3, "{}", state.center_of_mass);
    // m/3 (b² + c²) of the half extents.
    let inertia = Vec3::new(0.625, 2.125, 2.5);
    let turns = state.inverse_inertia * inertia;
    assert!((turns - Vec3::ONE).length() < 1.0e-2, "{turns}");
}

// ── Shapes ──────────────────────────────────────────────────────────────────

/// A collider's rotation turns its shape about the shape's centre, in the
/// object's space, on top of the axis it runs along; a change is followed.
#[test]
fn a_turned_collider_is_where_it_is_turned_to() {
    let mut level = Level::new();
    let object = level.object([0.0; 3]);
    let mut capsule = ColliderComponent::default();
    capsule.shape = ColliderShape::Capsule;
    capsule.axis = crate::components::ColliderAxis::X;
    (capsule.radius, capsule.height) = (0.25, 4.0);
    capsule.center = [10.0, 0.0, 0.0];
    capsule.rotation = [0.0, 90.0, 0.0];
    let instance = level.attach(object, capsule);
    level.run(0.1);
    // How far down a ray falls 1.5 m along X and along Z from its centre.
    let under = |level: &Level| {
        [[11.5, 0.0], [10.0, 1.5]].map(|[x, z]| {
            level
                .ray([x, 5.0, z], [x, -5.0, z], &Filter::default())
                .map(|hit| hit.distance)
        })
    };
    let [x, z] = under(&level);
    assert!(
        x.is_none() && close(z.unwrap(), 4.75, 1.0e-3),
        "{x:?} {z:?}"
    );

    level
        .world
        .get_mut::<ColliderComponent>(instance)
        .unwrap()
        .rotation = [0.0; 3];
    level.run(0.1);
    let [x, z] = under(&level);
    assert!(
        z.is_none() && close(x.unwrap(), 4.75, 1.0e-3),
        "{x:?} {z:?}"
    );
}
