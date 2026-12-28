//! The room of a physics grid, in its object's axes: any number of boxes and
//! convex shapes, one for each [`PhysicsGridComponent`] on the object.

use glam::DVec3;

use crate::components::PhysicsGridComponent;

/// Corners of a convex shape past this many are left out: the faces are found
/// by trying every three of them.
const MOST_POINTS: usize = 64;

/// How far a corner may stand over a face, metres.
const ON_FACE: f64 = 1.0e-4;

#[derive(Debug, PartialEq)]
struct Part {
    min: DVec3,
    max: DVec3,
    /// The faces of a convex shape, as `normal . p <= offset`; none for a box.
    faces: Vec<(DVec3, f64)>,
    /// How much further something that is inside stays inside.
    margin: f64,
}

impl Part {
    fn of(cfg: &PhysicsGridComponent) -> Self {
        let finite =
            |v: [f32; 3]| DVec3::from(v.map(|v| if v.is_finite() { f64::from(v) } else { 0.0 }));
        let margin = f64::from(cfg.margin.max(0.0));
        let points: Vec<DVec3> = cfg
            .points
            .iter()
            .take(MOST_POINTS)
            .map(|&point| finite(point))
            .collect();
        if let Some(faces) = faces(&points) {
            let min = points.iter().copied().fold(DVec3::MAX, DVec3::min);
            let max = points.iter().copied().fold(DVec3::MIN, DVec3::max);
            return Self {
                min,
                max,
                faces,
                margin,
            };
        }
        let (center, half) = (finite(cfg.center), finite(cfg.half_extents).abs());
        Self {
            min: center - half,
            max: center + half,
            faces: Vec::new(),
            margin,
        }
    }
}

/// The faces of the convex shape around `points`; `None` when they enclose no
/// space.
fn faces(points: &[DVec3]) -> Option<Vec<(DVec3, f64)>> {
    let mut faces: Vec<(DVec3, f64)> = Vec::new();
    for (i, &a) in points.iter().enumerate() {
        for (j, &b) in points.iter().enumerate().skip(i + 1) {
            for &c in points.iter().skip(j + 1) {
                let Some(normal) = (b - a).cross(c - a).try_normalize() else {
                    continue;
                };
                let offset = normal.dot(a);
                let (mut under, mut over) = (false, false);
                for &p in points {
                    let off = normal.dot(p) - offset;
                    under |= off < -ON_FACE;
                    over |= off > ON_FACE;
                }
                let face = match (under, over) {
                    (true, false) => (normal, offset),
                    (false, true) => (-normal, -offset),
                    // All of them in one plane: flat.
                    (false, false) => return None,
                    (true, true) => continue,
                };
                let known = |&(n, d): &(DVec3, f64)| {
                    n.dot(face.0) > 1.0 - 1.0e-9 && (d - face.1).abs() <= ON_FACE
                };
                if !faces.iter().any(known) {
                    faces.push(face);
                }
            }
        }
    }
    (faces.len() >= 4).then_some(faces)
}

/// The room of one grid.
#[derive(Debug, Default, PartialEq)]
pub struct Volume {
    parts: Vec<Part>,
}

impl Volume {
    pub(crate) fn of<'a>(cfgs: impl IntoIterator<Item = &'a PhysicsGridComponent>) -> Self {
        Self {
            parts: cfgs.into_iter().map(Part::of).collect(),
        }
    }

    /// Whether `p` (the object's axes) is inside; `leaving`: each part a
    /// margin further, for what is inside already.
    pub fn holds(&self, p: DVec3, leaving: bool) -> bool {
        self.parts.iter().any(|part| {
            let margin = if leaving { part.margin } else { 0.0 };
            p.cmpge(part.min - margin).all()
                && p.cmple(part.max + margin).all()
                && part.faces.iter().all(|&(n, d)| n.dot(p) <= d + margin)
        })
    }

    /// The box around all of it.
    pub fn bounds(&self) -> (DVec3, DVec3) {
        let min = self.parts.iter().map(|part| part.min);
        let max = self.parts.iter().map(|part| part.max);
        let min = min.fold(DVec3::MAX, DVec3::min);
        let max = max.fold(DVec3::MIN, DVec3::max);
        if min.cmple(max).all() {
            (min, max)
        } else {
            (DVec3::ZERO, DVec3::ZERO)
        }
    }

    /// How large it is, m^3, counting what parts share twice: of the grids
    /// that hold something, the smallest is the one it is in.
    pub fn size(&self) -> f64 {
        let size = |part: &Part| (part.max - part.min).element_product();
        self.parts.iter().map(size).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boxes_and_a_convex_shape_are_one_room() {
        let cube = PhysicsGridComponent {
            half_extents: [1.0, 1.0, 1.0],
            margin: 0.5,
            ..Default::default()
        };
        // A roof-shaped wedge beside it.
        let wedge = PhysicsGridComponent {
            points: vec![
                [3.0, 0.0, 0.0],
                [5.0, 0.0, 0.0],
                [3.0, 2.0, 0.0],
                [3.0, 0.0, 2.0],
                [5.0, 0.0, 2.0],
                [3.0, 2.0, 2.0],
            ],
            margin: 0.1,
            ..Default::default()
        };
        let volume = Volume::of([&cube, &wedge]);
        assert!(volume.holds(DVec3::ZERO, false));
        assert!(volume.holds(DVec3::new(3.5, 0.5, 1.0), false));
        // Above the slope, inside the box around the wedge.
        assert!(!volume.holds(DVec3::new(4.5, 1.5, 1.0), false));
        assert!(!volume.holds(DVec3::new(2.0, 0.0, 0.0), false));
        // The cube's margin, not the wedge's.
        assert!(volume.holds(DVec3::new(1.4, 0.0, 0.0), true));
        assert!(!volume.holds(DVec3::new(1.4, 0.0, 0.0), false));
        let (min, max) = volume.bounds();
        assert_eq!((min, max), (DVec3::splat(-1.0), DVec3::new(5.0, 2.0, 2.0)));
    }

    #[test]
    fn corners_that_enclose_nothing_leave_the_box() {
        let flat = PhysicsGridComponent {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0]],
            ..Default::default()
        };
        let volume = Volume::of([&flat]);
        assert!(volume.holds(DVec3::new(4.0, 2.0, 9.0), false));
    }
}
