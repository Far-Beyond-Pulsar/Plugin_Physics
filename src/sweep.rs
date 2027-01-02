//! Sweeps that are as exact against a large box or triangle as against a small
//! one.
//!
//! Parry finds where two convex shapes meet from their outermost points. With
//! those a few hundred metres apart, f32 leaves too little for where the
//! surface is: a car wheel (0.3 m) swept down on a floor 10 km wide stopped
//! up to 15 cm beside it. So a face far larger than the sweep is cut down to
//! the part the sweep can reach, and more: its cut edges are never met. Far
//! from the shape's origin it goes wrong the same way, so that part is met
//! around the sweep.
//!
//! A character's capsule is swept this way too: with the library's own sweep
//! it could pass through a floor a kilometre wide.
//!
//! A cylinder that lands on its side meets a face along a line, and Parry says
//! one of the line's ends, whichever is lower by what f32 leaves. A car's
//! weight then jumped from one edge of its tyres to the other in every step:
//! it rocked, crept down a slope with its brakes on, and never slept. So the
//! point is the line's middle, and goes to an end as the cylinder tips.

use rapier3d::parry::query::details::{
    cast_shapes_composite_shape_shape, cast_shapes_heightfield_shape, NonlinearRigidMotion,
    ShapeCastOptions,
};
use rapier3d::parry::query::{
    ClosestPoints, Contact, DefaultQueryDispatcher, QueryDispatcher, ShapeCastHit, Unsupported,
};
use rapier3d::parry::shape::{Cuboid, Cylinder, Shape, Triangle};
use rapier3d::prelude::{Pose, Vector};

/// A shape is large from this many times the sweep's size on.
const LARGE: f32 = 32.0;

/// How far a cylinder on its side tips (the sine) until only its end touches:
/// a millimetre under a tyre 20 cm wide.
const TIPPED: f32 = 0.01;

/// Parry's own answers, but for sweeps of a shape against a much larger one.
pub(crate) struct Sweeps;

/// What a sweep can reach of a shape.
enum Part<S> {
    /// All of it: it is not large.
    Whole,
    Some(S),
    Nothing,
}

/// A ball around all of a sweep, with room to spare.
#[derive(Clone, Copy)]
struct Reach {
    center: Vector,
    radius: f32,
}

impl Reach {
    /// Of `shape` at `pose`, moving at `velocity` for at most `seconds`.
    fn of(shape: &dyn Shape, pose: &Pose, velocity: Vector, seconds: f32, gap: f32) -> Self {
        let ball = shape.compute_bounding_sphere(pose);
        let half = velocity * (seconds * 0.5);
        Self {
            center: ball.center + half,
            radius: (ball.radius + half.length()) * 1.5 + gap,
        }
    }

    /// Whether a shape this far across, or away, is large.
    fn is_small_beside(self, size: f32) -> bool {
        size > LARGE * self.radius
    }

    /// The part of `cuboid` around the sweep, and its centre.
    fn cuboid(self, cuboid: &Cuboid) -> Part<(Vector, Cuboid)> {
        let whole = cuboid.half_extents;
        if !self.is_small_beside(whole.max_element()) {
            return Part::Whole;
        }
        let low = (self.center - Vector::splat(self.radius)).max(-whole);
        let high = (self.center + Vector::splat(self.radius)).min(whole);
        let half = (high - low) * 0.5;
        if half.min_element() < 0.0 {
            return Part::Nothing;
        }
        Part::Some(((low + high) * 0.5, Cuboid::new(half)))
    }

    /// The same triangle, smaller, with all the sweep can reach of it.
    fn triangle(self, triangle: &Triangle) -> Part<Triangle> {
        let corners = [triangle.a, triangle.b, triangle.c];
        let side = |i: usize| corners[(i + 2) % 3] - corners[(i + 1) % 3];
        let longest = (0..3).map(|i| side(i).length()).fold(0.0, f32::max);
        if !self.is_small_beside(longest) {
            return Part::Whole;
        }
        // How far a point is inside the side across from each corner, and how
        // far that corner is.
        let Some(normal) = side(0).cross(side(1)).try_normalize() else {
            return Part::Whole;
        };
        let mut inward = [Vector::ZERO; 3];
        for (i, inward) in inward.iter_mut().enumerate() {
            *inward = normal.cross(side(i)).normalize_or_zero();
        }
        let inside = |i: usize| inward[i].dot(self.center - corners[(i + 1) % 3]);
        let across = |i: usize| inward[i].dot(corners[i] - corners[(i + 1) % 3]);
        if (0..3).any(|i| inside(i) < -self.radius) {
            return Part::Nothing;
        }
        // Shrink it towards a point of it, on every side the sweep is near:
        // those sides stay where they are, and the others come closer.
        let mut weights = [0.0; 3];
        for (i, weight) in weights.iter_mut().enumerate() {
            if inside(i) > 4.0 * self.radius {
                *weight = inside(i) / across(i);
            }
        }
        let sum: f32 = weights.iter().sum();
        if sum <= 0.0 {
            return Part::Whole;
        }
        let weights = weights.map(|weight| weight / sum);
        let mut size: f32 = 0.0;
        for (i, &weight) in weights.iter().enumerate() {
            if weight > 0.0 {
                size = size.max(1.0 - (inside(i) - self.radius) / (weight * across(i)));
            }
        }
        if !(f32::EPSILON..0.5).contains(&size) {
            return Part::Whole;
        }
        let point = corners[0] * weights[0] + corners[1] * weights[1] + corners[2] * weights[2];
        let [a, b, c] = corners.map(|corner| point + (corner - point) * size);
        Part::Some(Triangle::new(a, b, c))
    }
}

/// How far from a face's normal (its sine) f32 may leave what is met there.
const SAME: f32 = 0.03;

/// The normal of the side of `face` that was met with `normal`; `None` when
/// that was an edge or a corner.
fn side_met(face: &dyn Shape, normal: Vector) -> Option<Vector> {
    let side = if let Some(triangle) = face.as_triangle() {
        let side = triangle.normal()?;
        side * side.dot(normal).signum()
    } else {
        let size = normal.abs();
        let most = size.max_element();
        Vector::select(
            size.cmpeq(Vector::splat(most)),
            normal.signum(),
            Vector::ZERO,
        )
    };
    (side.cross(normal).length() < SAME && side.dot(normal) > 0.0).then_some(side)
}

/// Where and with which normal the side of a `cylinder` weighs on the `face`
/// it met; `None` when it came otherwise. `pose` is the cylinder's when it did.
fn weighs(
    face: &dyn Shape,
    cylinder: &Cylinder,
    pose: &Pose,
    hit: &ShapeCastHit,
) -> Option<(Vector, Vector)> {
    let normal = side_met(face, hit.normal1)?;
    let axis = pose.rotation * Vector::Y;
    let tipped = axis.dot(normal);
    if tipped.is_nan() || tipped.abs() >= TIPPED {
        return None;
    }
    let down = (axis * tipped - normal).normalize_or_zero();
    let along = axis * (-cylinder.half_height * tipped / TIPPED);
    let middle = pose.translation + down * cylinder.radius + along;
    let on_face = middle - normal * (middle - hit.witness1).dot(normal);
    // The line may go past the face's end.
    Some((face.project_local_point(on_face, true).point, normal))
}

impl QueryDispatcher for Sweeps {
    fn cast_shapes(
        &self,
        pos12: &Pose,
        local_vel12: Vector,
        g1: &dyn Shape,
        g2: &dyn Shape,
        options: ShapeCastOptions,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        let reach = || {
            let gap = options.target_distance;
            Reach::of(g2, pos12, local_vel12, options.max_time_of_impact, gap)
        };
        // Around `center` instead of the shape's origin.
        let cast = |part: &dyn Shape, center: Vector| {
            let mut pose = *pos12;
            pose.translation -= center;
            let hit = DefaultQueryDispatcher.cast_shapes(&pose, local_vel12, part, g2, options)?;
            Ok(hit.map(|mut hit| {
                if let Some(cylinder) = g2.as_cylinder() {
                    pose.translation += local_vel12 * hit.time_of_impact;
                    if let Some((point, normal)) = weighs(part, cylinder, &pose, &hit) {
                        (hit.witness1, hit.normal1) = (point, normal);
                    }
                }
                hit.witness1 += center;
                hit
            }))
        };
        if let Some(cuboid) = g1.as_cuboid() {
            match reach().cuboid(cuboid) {
                Part::Whole => return cast(cuboid, Vector::ZERO),
                Part::Some((center, part)) => return cast(&part, center),
                Part::Nothing => return Ok(None),
            }
        } else if let Some(triangle) = g1.as_triangle() {
            let reach = reach();
            let mut part = *triangle;
            // Once brings a side the sweep is not near close to it; the next
            // time that one stays and the rest follows.
            for _ in 0..3 {
                match reach.triangle(&part) {
                    Part::Whole => break,
                    Part::Some(smaller) => part = smaller,
                    Part::Nothing => return Ok(None),
                }
            }
            if reach.is_small_beside(reach.center.length()) {
                let center = reach.center;
                let [a, b, c] = [part.a, part.b, part.c].map(|corner| corner - center);
                return cast(&Triangle::new(a, b, c), center);
            }
            return cast(&part, Vector::ZERO);
        } else if let Some(field) = g1.as_heightfield() {
            return cast_shapes_heightfield_shape(self, pos12, local_vel12, field, g2, options);
        } else if let Some(parts) = g1.as_composite_shape() {
            let hit =
                cast_shapes_composite_shape_shape(self, pos12, local_vel12, parts, g2, options);
            return Ok(hit);
        }
        DefaultQueryDispatcher.cast_shapes(pos12, local_vel12, g1, g2, options)
    }

    fn intersection_test(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
    ) -> Result<bool, Unsupported> {
        DefaultQueryDispatcher.intersection_test(pos12, g1, g2)
    }

    fn distance(&self, pos12: &Pose, g1: &dyn Shape, g2: &dyn Shape) -> Result<f32, Unsupported> {
        DefaultQueryDispatcher.distance(pos12, g1, g2)
    }

    fn contact(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        prediction: f32,
    ) -> Result<Option<Contact>, Unsupported> {
        DefaultQueryDispatcher.contact(pos12, g1, g2, prediction)
    }

    fn closest_points(
        &self,
        pos12: &Pose,
        g1: &dyn Shape,
        g2: &dyn Shape,
        max_dist: f32,
    ) -> Result<ClosestPoints, Unsupported> {
        DefaultQueryDispatcher.closest_points(pos12, g1, g2, max_dist)
    }

    fn cast_shapes_nonlinear(
        &self,
        motion1: &NonlinearRigidMotion,
        g1: &dyn Shape,
        motion2: &NonlinearRigidMotion,
        g2: &dyn Shape,
        start_time: f32,
        end_time: f32,
        stop_at_penetration: bool,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        DefaultQueryDispatcher.cast_shapes_nonlinear(
            motion1,
            g1,
            motion2,
            g2,
            start_time,
            end_time,
            stop_at_penetration,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d::parry::shape::{Cylinder, HeightField, TriMesh};
    use rapier3d::prelude::Rotation;

    fn at(x: f32, y: f32, z: f32) -> Vector {
        Vector::new(x, y, z)
    }

    /// A car's wheel comes down 0.29 m onto grounds of every size, in their
    /// middle and at their edge.
    #[test]
    fn a_wheel_finds_the_ground_whatever_its_size() {
        for half in [2.0, 50.0, 100.0, 500.0, 1000.0, 5000.0] {
            let corners = [
                at(-half, 0.0, -half),
                at(half, 0.0, -half),
                at(half, 0.0, half),
                at(-half, 0.0, half),
            ];
            let mesh = TriMesh::new(corners.to_vec(), vec![[0, 2, 1], [0, 3, 2]]).unwrap();
            let heights = rapier3d::parry::utils::Array2::repeat(3, 3, 0.0);
            let field = HeightField::new(heights, at(half * 2.0, 1.0, half * 2.0));
            let grounds: [(&str, &dyn Shape, f32); 3] = [
                ("box", &Cuboid::new(at(half, 0.5, half)), 0.5),
                ("mesh", &mesh, 0.0),
                ("field", &field, 0.0),
            ];
            for (name, ground, top) in grounds {
                for i in 0..200 {
                    let i = i as f32;
                    let edge = if (i as usize).is_multiple_of(4) {
                        half - 1.0
                    } else {
                        0.0
                    };
                    let place = at(
                        edge + (i * 0.713).sin() * 0.5,
                        top + 0.6,
                        (i * 0.31).cos() * 0.5,
                    );
                    let turn = Rotation::from_rotation_y((i * 0.37).sin() * 0.6)
                        * Rotation::from_rotation_z(-std::f32::consts::FRAC_PI_2);
                    let wheel = Cylinder::new(0.1, 0.31);
                    let hit = Sweeps
                        .cast_shapes(
                            &Pose::from_parts(place, turn),
                            at(0.0, -1.0, 0.0),
                            ground,
                            &wheel,
                            ShapeCastOptions::with_max_time_of_impact(0.6),
                        )
                        .unwrap();
                    let hit = hit.unwrap_or_else(|| panic!("{name} of {half}, {i}: missed"));
                    let off = hit.time_of_impact - 0.29;
                    assert!(off.abs() < 2.0e-3, "{name} of {half}, {i}: {off}");
                    assert!(hit.normal1.y > 0.99, "{name} of {half}, {i}: {hit:?}");
                    let touched = hit.witness1 - at(place.x, top, place.z);
                    assert!(touched.length() < 0.15, "{name} of {half}, {i}: {hit:?}");
                }
            }
        }
    }

    /// A tyre standing on boxes and meshes weighs on its middle, on the lower
    /// edge once it leans, and on what is under it at a kerb.
    #[test]
    fn a_wheel_stands_on_its_middle() {
        let slab = Cuboid::new(at(4.0, 0.5, 4.0));
        let corners = [(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)];
        let corners = corners.map(|(x, z)| at(x, 0.5, z)).to_vec();
        let mesh = TriMesh::new(corners, vec![[0, 2, 1], [0, 3, 2]]).unwrap();
        let large = Cuboid::new(at(1000.0, 0.5, 1000.0));
        let grounds: [(&str, &dyn Shape); 3] = [("box", &slab), ("mesh", &mesh), ("large", &large)];
        let stands = |ground: &dyn Shape, x: f32, lean: f32| {
            let turn = Rotation::from_rotation_z(lean - std::f32::consts::FRAC_PI_2);
            let hit = Sweeps.cast_shapes(
                &Pose::from_parts(at(x, 1.1, 1.0), turn),
                at(0.0, -1.0, 0.0),
                ground,
                &Cylinder::new(0.1, 0.31),
                ShapeCastOptions::with_max_time_of_impact(0.6),
            );
            let hit = hit.unwrap().expect("ground");
            assert!((hit.time_of_impact - 0.29).abs() < 0.02, "{hit:?}");
            assert!((hit.witness1.y - 0.5).abs() < 2.0e-3, "{hit:?}");
            assert!((hit.witness1.z - 1.0).abs() < 5.0e-2, "{hit:?}");
            hit.witness1.x - x
        };
        for (name, ground) in grounds {
            // Its weight moves with the lean, and never jumps.
            let mut last = stands(ground, 0.0, -0.03);
            assert!((last.abs() - 0.1).abs() < 0.012, "{name}: {last}");
            let first = last;
            for i in -29..=30 {
                let next = stands(ground, 0.0, i as f32 * 0.001);
                assert!((next - last).abs() < 0.015, "{name}, {i}: {last} {next}");
                last = next;
                if i == 0 {
                    assert!(next.abs() < 2.0e-3, "{name}: {next}");
                }
            }
            assert!((first + last).abs() < 0.024, "{name}: {first} {last}");
        }
        // Half of it past the edge.
        let kerb = stands(&slab, 4.05, 0.0);
        assert!((-0.1..=-0.045).contains(&kerb), "{kerb}");
    }

    /// Beside a large face there is nothing to find, and its true edge is met.
    #[test]
    fn a_cut_face_ends_where_the_whole_one_did() {
        let ground = Cuboid::new(at(1000.0, 0.5, 1000.0));
        let wall = Triangle::new(
            at(0.0, 0.0, 0.0),
            at(2000.0, 0.0, 0.0),
            at(0.0, 0.0, 2000.0),
        );
        let ball = rapier3d::parry::shape::Ball::new(0.3);
        let cast = |ground: &dyn Shape, place: Vector, way: Vector| {
            Sweeps
                .cast_shapes(
                    &Pose::from_parts(place, Rotation::IDENTITY),
                    way,
                    ground,
                    &ball,
                    ShapeCastOptions::with_max_time_of_impact(1.0),
                )
                .unwrap()
                .map(|hit| hit.time_of_impact)
        };
        let down = at(0.0, -1.0, 0.0);
        assert_eq!(cast(&ground, at(1000.4, 1.2, 0.0), down), None);
        let side = cast(&ground, at(1000.8, 0.0, 3.0), at(-1.0, 0.0, 0.0));
        assert!((side.unwrap() - 0.5).abs() < 2.0e-3, "{side:?}");
        assert_eq!(cast(&wall, at(-0.4, 0.7, 5.0), down), None);
        assert_eq!(cast(&wall, at(1000.4, 0.7, 1000.4), down), None);
        let edge = cast(&wall, at(-0.8, 0.0, 5.0), at(1.0, 0.0, 0.0));
        assert!((edge.unwrap() - 0.5).abs() < 2.0e-3, "{edge:?}");
        let inside = cast(&wall, at(999.0, 0.7, 999.0), down);
        assert!((inside.unwrap() - 0.4).abs() < 2.0e-3, "{inside:?}");
    }

    /// Triangles of any shape and turn, swept from anywhere over them.
    #[test]
    fn a_ball_finds_a_large_triangle_anywhere() {
        let ball = rapier3d::parry::shape::Ball::new(0.3);
        let mut seed = 7_u32;
        let mut roll = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1 << 24) as f32
        };
        for case in 0..2000 {
            let size = [30.0, 300.0, 3000.0][case % 3];
            let mut corner = || at(roll() - 0.5, roll() - 0.5, roll() - 0.5) * size;
            let (a, b, c) = (corner(), corner(), corner());
            let normal = (b - a).cross(c - a);
            // A sliver is as thin as f32 is coarse.
            if normal.length() < 0.05 * size * size {
                continue;
            }
            let normal = normal.normalize();
            // Often at a corner or a side.
            let mut share = || roll().powi(6);
            let (u, v) = (share(), share());
            let (u, v) = if u + v > 1.0 {
                (1.0 - u, 1.0 - v)
            } else {
                (u, v)
            };
            let place = a + (b - a) * u + (c - a) * v + normal * 0.7;
            let hit = Sweeps.cast_shapes(
                &Pose::from_parts(place, Rotation::IDENTITY),
                -normal,
                &Triangle::new(a, b, c),
                &ball,
                ShapeCastOptions::with_max_time_of_impact(1.0),
            );
            let hit = hit.unwrap().unwrap_or_else(|| panic!("{case}: missed"));
            let off = hit.time_of_impact - 0.4;
            assert!(off.abs() < 1.0e-6 * size + 1.0e-3, "{case}: {off}");
        }
    }
}
