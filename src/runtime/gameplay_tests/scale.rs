//! Colliders on scaled objects.

use super::*;

/// Give `object` another scale, as the editor and scripts do.
fn scale(level: &mut Level, object: Entity, scale: [f32; 3]) {
    let mut transform = level.world.get_mut::<Transform>(object).unwrap();
    transform.get_mut().scale = scale;
}

/// How high the ground is at `x` and 0.
fn height(level: &Level, x: f64) -> Option<f32> {
    let hit = level.ray([x, 50.0, 0.0], [x, -50.0, 0.0], &Filter::default());
    hit.map(|hit| 50.0 - hit.distance)
}

/// A built-in cube is 200 m at scale 1, and a level makes a floor of one by
/// scaling it. A collider that scales with its object is as large as the cube
/// and stays so; one that does not is metres, as in every level saved before.
#[test]
fn a_collider_is_as_large_as_its_scaled_object() {
    let mut level = Level::new();
    let floor = level.object([0.0, 0.0, 0.0]);
    scale(&mut level, floor, [0.1, 0.01, 0.1]);
    let mut cube = cuboid([100.0; 3], "Default");
    cube.scale_with_object = true;
    level.attach(floor, cube);
    let old = level.object([40.0, 0.0, 0.0]);
    scale(&mut level, old, [0.1, 0.01, 0.1]);
    level.attach(old, cuboid([10.0, 1.0, 10.0], "Default"));
    let (falls, _) = level.crate_([2.0, 2.5, 0.0], "Default");
    level.run(1.5);
    for x in [9.9, 30.1] {
        let top = height(&level, x).expect("ground");
        assert!(close(top, 1.0, 1.0e-3), "{top} at {x}");
    }
    assert_eq!(height(&level, 10.1), None);
    let on = level.at(falls).y;
    assert!((on - 1.5).abs() < 0.02, "{on}");

    // While it is simulated.
    scale(&mut level, floor, [0.2, 0.02, 0.1]);
    scale(&mut level, old, [0.2, 0.02, 0.1]);
    level.run(0.1);
    let top = height(&level, 19.9).expect("the floor is wider");
    assert!(close(top, 2.0, 1.0e-3), "{top}");
    assert_eq!(height(&level, 20.1), None);
    let top = height(&level, 30.1).expect("the old one is there");
    assert!(close(top, 1.0, 1.0e-3), "{top}");
    assert_eq!(height(&level, 29.9), None);
}

/// Scaling a body scales what it collides with and where that is on it.
#[test]
fn a_scaled_body_rests_as_it_looks() {
    let mut level = Level::new();
    let ground = level.object([0.0, -0.5, 0.0]);
    level.attach(ground, cuboid([20.0, 0.5, 20.0], "Default"));
    for (x, size) in [(-5.0, 1.0), (5.0, 2.0)] {
        let object = level.object([x, 4.0, 0.0]);
        scale(&mut level, object, [size as f32; 3]);
        let mut cube = cuboid([0.5; 3], "Default");
        // Its underside is at its object.
        (cube.center, cube.scale_with_object) = ([0.0, 0.5, 0.0], true);
        level.attach(object, cube);
        level.attach(object, RigidBodyComponent::default());
        level.run(2.0);
        let y = level.at(object).y;
        assert!(y.abs() < 0.02, "{size}: {y}");
        let top = height(&level, x).expect("it is there");
        assert!(close(top, size as f32, 0.02), "{size}: {top}");
        let bulk = level.physics().bulk(object).expect("a body");
        let off = (bulk.size - Vec3::splat(size as f32)).length();
        assert!(off < 0.02, "{size}: {bulk:?}");
    }
}
