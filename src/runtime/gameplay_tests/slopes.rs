//! A dynamic body on an incline, either side of the friction angle. With no
//! materials named, both colliders have a friction of 0.5: the angle is
//! `atan(0.5)`, 26.6 degrees.

use super::parents::put;
use super::*;

/// A flat box laid on a slope of `degrees` for two seconds: how far down the
/// slope it went, and how far off it.
fn laid_on(degrees: f32) -> (f64, f64) {
    let mut level = Level::new();
    let slope = level.fixed([0.0; 3], [20.0, 0.5, 5.0], "Default");
    put(&mut level, slope, |at| at.rotation = [0.0, 0.0, degrees]);
    let angle = f64::from(degrees).to_radians();
    let up = DVec3::new(-angle.sin(), angle.cos(), 0.0);
    let down = DVec3::new(-angle.cos(), -angle.sin(), 0.0);
    // Half the slope's thickness and half the box's.
    let start = up * 0.7;
    let object = level.object(start.to_array());
    put(&mut level, object, |at| at.rotation = [0.0, 0.0, degrees]);
    level.attach(object, cuboid([0.5, 0.2, 0.5], "Default"));
    level.attach(object, RigidBodyComponent::default());
    level.run(2.0);
    let moved = level.at(object) - start;
    (moved.dot(down), moved.dot(up))
}

#[test]
fn a_box_holds_on_a_slope_under_the_friction_angle() {
    let (along, off) = laid_on(20.0);
    assert!(along.abs() < 0.03, "slid {along} m");
    assert!(off.abs() < 0.03, "left the slope by {off} m");
}

#[test]
fn a_box_slides_down_a_slope_over_the_friction_angle() {
    // (sin 33 - 0.5 cos 33) g is 1.23 m/s2: 2.5 m in two seconds.
    let (along, off) = laid_on(33.0);
    assert!((1.8..2.8).contains(&along), "slid {along} m");
    assert!(off.abs() < 0.05, "left the slope by {off} m");
}
