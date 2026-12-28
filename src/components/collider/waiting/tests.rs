use std::sync::LazyLock;
use std::thread::ThreadId;

use engine_backend::scene::level_streaming::StreamingClassRegistration;
use pulsar_scenedb::handle_ledger::{HandleId, HandleLedgerRegistration};
use pulsar_scenedb::{register_loader, AssetId, Component};
use pulsar_world_registry::pulsar_scene_model::attachments::{spawn_instance, NewInstance};
use pulsar_world_registry::pulsar_scene_model::{SceneWorldExt, SpawnObject, Transform};

use super::*;
use crate::components::collider::{read, ColliderShape, COLLIDER_CLASS_NAME};
use crate::components::{ForceFieldComponent, FORCE_FIELD_CLASS_NAME};

/// The kind of the meshes that a test names.
const KIND: &str = "physics-test-mesh";

// Physics has no class that shows something: in these tests a force field that is
// off shows ground (`test.ground` of the level tests). One whose layer is
// `mesh/<name>` names that mesh.
pulsar_scenedb::inventory::submit! {
    HandleLedgerRegistration {
        component_id: pulsar_scenedb::component_id::<ForceFieldComponent>,
        collect_from_value: |value, named| {
            // SAFETY: SceneDB calls it with a live value of the type above.
            let field = unsafe { &*value.cast::<ForceFieldComponent>() };
            named.extend(mesh_of(field));
        },
    }
}

/// The threads on which a class was asked how far it goes.
static ASKED_ON: LazyLock<Mutex<HashSet<ThreadId>>> = LazyLock::new(Mutex::default);

// It goes as far as it is strong, and takes a moment to say so, as from a disk.
pulsar_plugins::inventory::submit! {
    StreamingClassRegistration {
        origin: "physics:waiting_test",
        class_name: FORCE_FIELD_CLASS_NAME,
        reach: |value| {
            ASKED_ON.lock().unwrap().insert(std::thread::current().id());
            std::thread::sleep(Duration::from_millis(50));
            let field = value.downcast_ref::<ForceFieldComponent>()?;
            Some(field.strength)
        },
        in_metres: false,
        as_loaded: None,
    }
}

fn mesh_of(field: &ForceFieldComponent) -> Option<HandleId> {
    let mesh = field.affected_layer.strip_prefix("mesh/")?;
    Some(AssetId::declare(KIND, mesh).handle())
}

fn object(world: &mut World, parent: Option<Entity>) -> Entity {
    let spec = SpawnObject::new("o").with_parent(parent);
    world.spawn_object(spec).unwrap()
}

fn attach<T: Component>(world: &mut World, object: Entity, class: &str, value: T) -> Entity {
    let instance = spawn_instance(world, object, NewInstance::new(class)).unwrap();
    world.insert(instance, value);
    instance
}

/// A component of `object` that names `mesh` and `shows` something.
fn show(world: &mut World, object: Entity, mesh: &str, shows: bool) -> Entity {
    let field = ForceFieldComponent {
        enabled: !shows,
        affected_layer: format!("mesh/{mesh}"),
        ..ForceFieldComponent::default()
    };
    attach(world, object, FORCE_FIELD_CLASS_NAME, field)
}

/// A collider made of what `object` shows.
fn solid(world: &mut World, object: Entity) -> Entity {
    let collider = ColliderComponent {
        shape: ColliderShape::TriangleMesh,
        ..ColliderComponent::default()
    };
    attach(world, object, COLLIDER_CLASS_NAME, collider)
}

/// Load every mesh that is named by now.
fn load(world: &mut World) {
    register_loader(KIND, |_| Ok(Arc::new(())));
    assert!(world.resolve_assets_blocking(Duration::from_secs(20)));
}

/// Something else in the world is loading from now on.
fn keep_loading(world: &mut World) {
    let elsewhere = object(world, None);
    show(world, elsewhere, "elsewhere", false);
    assert!(world.asset_work_pending());
}

/// What a frame reads in which these colliders are new or edited.
fn frame(world: &mut World, changed: &[Entity]) -> Vec<Row<Input>> {
    let touched = Touched {
        rescan: false,
        changed: changed.to_vec(),
        removed: Vec::new(),
        relinked: &[],
        reparented: &[],
        moved: &HashSet::new(),
    };
    let part = read(world, &touched);
    part.map_or_else(Vec::new, |part| {
        part.downcast::<Rows<Input>>().unwrap().upsert
    })
}

/// The collider has waited this much longer.
fn age(world: &World, collider: Entity, by: Duration) {
    let waiting = world.extension::<Waiting>();
    let mut waiting = waiting.0.lock().unwrap();
    let wait = waiting.get_mut(&collider).expect("it waits");
    wait.since -= by;
    wait.next -= by;
    if let Some(since) = &mut wait.loaded_since {
        *since -= by;
    }
}

/// The objects whose triangles the row brings.
fn shown(row: &Row<Input>) -> Vec<Entity> {
    let soup = row.cfg.geometry.as_ref().expect("it has its geometry");
    let mut shown: Vec<Entity> = soup.shown.iter().copied().collect();
    shown.sort_unstable_by_key(|object| object.bits());
    shown
}

/// A door that moves, or a trigger, has a collider of its own: it leaves no solid
/// copy of itself in the house, also when the house is read alone.
#[test]
fn a_mesh_collider_leaves_out_what_one_under_it_is_made_of() {
    let mut world = World::new();
    let house = object(&mut world, None);
    show(&mut world, house, "house", true);
    let door = object(&mut world, Some(house));
    show(&mut world, door, "door", true);
    let (outer, inner) = (solid(&mut world, house), solid(&mut world, door));
    load(&mut world);
    keep_loading(&mut world);

    let rows = frame(&mut world, &[outer]);
    assert_eq!(rows.len(), 1);
    assert_eq!(shown(&rows[0]), [house]);

    // Together, neither waits for what is the other's.
    let rows = frame(&mut world, &[outer, inner]);
    let shown: Vec<_> = rows.iter().map(|row| (row.owner, shown(row))).collect();
    assert_eq!(shown, [(house, vec![house]), (door, vec![door])]);
}

/// A lamp shows no triangles though its mesh is loaded: the house is solid a
/// moment later, whatever else in the world loads.
#[test]
fn what_shows_nothing_is_waited_for_only_a_moment() {
    let mut world = World::new();
    let house = object(&mut world, None);
    show(&mut world, house, "house", true);
    let lamp = object(&mut world, Some(house));
    let light = show(&mut world, lamp, "lamp", false);
    let collider = solid(&mut world, house);
    load(&mut world);
    keep_loading(&mut world);

    // It may take its mesh in yet.
    let rows = frame(&mut world, &[collider]);
    assert!(rows[0].cfg.waits && rows[0].cfg.geometry.is_none());
    age(&world, collider, TAKES_IN);
    let rows = frame(&mut world, &[]);
    assert_eq!(rows.len(), 1);
    assert_eq!(shown(&rows[0]), [house]);
    assert!(frame(&mut world, &[]).is_empty(), "it waits no more");

    // One that takes it in meanwhile is part of the collider at once.
    let rows = frame(&mut world, &[collider]);
    assert!(rows[0].cfg.waits);
    let mut field = world.get_mut::<ForceFieldComponent>(light).unwrap();
    field.enabled = false;
    drop(field);
    let rows = frame(&mut world, &[]);
    assert_eq!(shown(&rows[0]), [house, lamp]);
}

/// A house that takes longer to load than bodies wait is solid as far as it is
/// there, and all of it once the rest is.
#[test]
fn what_loads_after_the_longest_wait_is_added() {
    let mut world = World::new();
    let house = object(&mut world, None);
    show(&mut world, house, "house", true);
    load(&mut world);
    let door = object(&mut world, Some(house));
    let late = show(&mut world, door, "late", false);
    let collider = solid(&mut world, house);

    let rows = frame(&mut world, &[collider]);
    assert!(rows[0].cfg.waits && rows[0].cfg.geometry.is_none());
    age(&world, collider, MAX_WAIT);
    let rows = frame(&mut world, &[]);
    assert_eq!(shown(&rows[0]), [house]);
    assert!(!rows[0].cfg.waits && !rows[0].cfg.is_remade);

    // Looked at again, it stays what it is.
    age(&world, collider, MAX_WAIT);
    assert!(frame(&mut world, &[]).is_empty());
    let rows = frame(&mut world, &[collider]);
    assert!(!rows[0].cfg.waits && rows[0].cfg.geometry.is_none());

    load(&mut world);
    let mut field = world.get_mut::<ForceFieldComponent>(late).unwrap();
    field.enabled = false;
    drop(field);
    age(&world, collider, LOOK_AGAIN);
    let rows = frame(&mut world, &[]);
    assert_eq!(shown(&rows[0]), [house, door]);
    assert!(rows[0].cfg.is_remade);
    assert!(frame(&mut world, &[]).is_empty(), "it waits no more");
}

/// Of a house that play brings in, a worker finds out how far it goes. No frame
/// waits for that: bodies wait around the house until then, and after that where
/// it will be.
#[test]
fn no_frame_waits_for_how_far_a_new_house_goes() {
    let mut world = World::new();
    let house = object(&mut world, None);
    let shown = show(&mut world, house, "house", false);
    let mut field = world.get_mut::<ForceFieldComponent>(shown).unwrap();
    field.strength = 200.0;
    drop(field);
    let collider = solid(&mut world, house);
    let across = |rows: &[Row<Input>]| {
        let place = rows[0].cfg.place.expect("bodies wait for it");
        (place.max - place.min).max_element() * 0.5 - AROUND
    };

    let started = Instant::now();
    let rows = frame(&mut world, &[collider]);
    assert!((across(&rows) - UNTIL_KNOWN).abs() < 0.01);
    let rows = loop {
        let rows = frame(&mut world, &[]);
        if !rows.is_empty() {
            break rows;
        }
        assert!(started.elapsed() < Duration::from_secs(20), "nobody says");
        std::thread::yield_now();
    };
    assert!(rows[0].cfg.waits);
    assert!((across(&rows) - 200.0).abs() < 0.01);
    assert!(frame(&mut world, &[]).is_empty(), "it is told once");
    let this = std::thread::current().id();
    assert!(!ASKED_ON.lock().unwrap().contains(&this), "a frame asked");

    // Twice as large, it goes twice as far.
    let mut at = world.get::<Transform>(house).unwrap().load();
    at.scale = [2.0; 3];
    world.insert(house, Transform::new(at));
    let started = Instant::now();
    let mut rows = frame(&mut world, &[collider]);
    while rows.is_empty() || (across(&rows) - 400.0).abs() > 0.01 {
        assert!(started.elapsed() < Duration::from_secs(20), "it is not");
        rows = frame(&mut world, &[]);
        std::thread::yield_now();
    }
}

/// Bodies wait where the collider will be, which need not be where its object is.
#[test]
fn the_place_of_a_collider_beside_its_object_is_known() {
    let mut world = World::new();
    let house = object(&mut world, None);
    show(&mut world, house, "house", false);
    let collider = solid(&mut world, house);
    let mut component = world.get_mut::<ColliderComponent>(collider).unwrap();
    component.center = [0.0, 300.0, 0.0];
    drop(component);
    let rows = frame(&mut world, &[collider]);
    let place = rows[0].cfg.place.expect("bodies wait for it");
    let middle = (place.min + place.max) * 0.5;
    assert!(middle.distance(DVec3::Y * 300.0) < 0.01, "{middle}");
}

/// Every collider whose place became known is looked at, and of those whose
/// geometry is there as many as are read in one frame.
#[test]
fn all_that_arrived_are_due_at_once() {
    let mut world = World::new();
    let now = Instant::now();
    let count = 3 * READ_AT_ONCE;
    for is_arriving in [true, false] {
        let mut waiting = StableMap::default();
        for _ in 0..count {
            let wait = Wait {
                is_arriving,
                ..Wait::new(now)
            };
            waiting.insert(world.spawn(), wait);
        }
        let expected = if is_arriving { count } else { READ_AT_ONCE };
        assert_eq!(due(&world, &mut waiting).len(), expected);
    }
}
