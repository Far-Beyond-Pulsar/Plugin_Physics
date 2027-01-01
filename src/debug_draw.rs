//! What the simulation shows of itself over a running game, with the project
//! setting "Show Physics Debug": each collider's bounds, coloured by whether its
//! body is awake, and each contact with its normal.
//!
//! The simulation thread writes the segments after a run; the render side reads
//! them through [`DebugHere`] on one of the session's components.

use std::sync::{Arc, Mutex, PoisonError};

use glam::DVec3;
use rapier3d::math::Vector;

use crate::sim::Sim;
use crate::space::Group;

pub(crate) const AWAKE: [f32; 4] = [0.3, 1.0, 0.3, 1.0];
pub(crate) const ASLEEP: [f32; 4] = [0.3, 0.5, 1.0, 1.0];
pub(crate) const FIXED: [f32; 4] = [0.6, 0.6, 0.6, 1.0];
pub(crate) const CONTACT: [f32; 4] = [1.0, 0.2, 0.2, 1.0];
/// Length of a contact's normal and half the size of its cross, metres.
const NORMAL: f32 = 0.4;
const MARK: f32 = 0.05;
/// The most colliders and contacts drawn, so a large level stays usable.
const MOST: usize = 4000;

/// One line in world space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Segment {
    pub(crate) from: DVec3,
    pub(crate) to: DVec3,
    pub(crate) color: [f32; 4],
}

/// The last segments, and a number that changes with them.
#[derive(Default)]
pub(crate) struct DebugLines(Mutex<(u64, Arc<Vec<Segment>>)>);

impl DebugLines {
    pub(crate) fn set(&self, segments: Vec<Segment>) {
        let mut held = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        if *held.1 != segments {
            *held = (held.0 + 1, Arc::new(segments));
        }
    }

    pub(crate) fn get(&self) -> (u64, Arc<Vec<Segment>>) {
        let held = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        (held.0, Arc::clone(&held.1))
    }
}

/// Where the render side finds the running simulation's [`DebugLines`].
pub(crate) struct DebugHere(pub(crate) Arc<DebugLines>);

impl Sim {
    /// The segments that show the simulation as it is now.
    pub(crate) fn debug_segments(&mut self) -> Vec<Segment> {
        let mut is_cut = self.colliders.len() > MOST;
        let mut segments = Vec::new();
        for (_, collider) in self.colliders.iter().take(MOST) {
            let group = Group::of(collider.user_data);
            let color = match collider.parent().and_then(|body| self.bodies.get(body)) {
                Some(body) if body.is_dynamic() && body.is_sleeping() => ASLEEP,
                Some(body) if !body.is_fixed() => AWAKE,
                _ => FIXED,
            };
            let bounds = collider.compute_aabb();
            let corner = |i: usize| {
                let pick = |bit: usize, low: f32, high: f32| if i & bit == 0 { low } else { high };
                self.space.world(
                    group,
                    Vector::new(
                        pick(1, bounds.mins.x, bounds.maxs.x),
                        pick(2, bounds.mins.y, bounds.maxs.y),
                        pick(4, bounds.mins.z, bounds.maxs.z),
                    ),
                )
            };
            for i in 0..8 {
                for bit in [1, 2, 4] {
                    if i & bit == 0 {
                        segments.push(segment(corner(i), corner(i | bit), color));
                    }
                }
            }
        }
        let mut contacts = 0;
        for pair in self.narrow_phase.contact_pairs() {
            let Some(first) = self.colliders.get(pair.collider1) else {
                continue;
            };
            let group = Group::of(first.user_data);
            let pose = *first.position();
            for manifold in pair.solver_manifolds() {
                for contact in &manifold.points {
                    // A point predicted but not yet touching is not a contact.
                    if contact.dist > 0.0 {
                        continue;
                    }
                    if contacts >= MOST {
                        is_cut = true;
                        continue;
                    }
                    contacts += 1;
                    let local: Vector = manifold
                        .subshape_pos1()
                        .map_or(contact.local_p1, |shape| *shape * contact.local_p1);
                    let at: Vector = pose * local;
                    let to = at + manifold.data.normal * NORMAL;
                    let mut line = |a: Vector, b: Vector| {
                        let (a, b) = (self.space.world(group, a), self.space.world(group, b));
                        segments.push(segment(a, b, CONTACT));
                    };
                    line(at, to);
                    for axis in [Vector::X, Vector::Y, Vector::Z] {
                        line(at - axis * MARK, at + axis * MARK);
                    }
                }
            }
        }
        if is_cut && !std::mem::replace(&mut self.said_debug_cut, true) {
            tracing::warn!(
                "Show Physics Debug draws at most {MOST} colliders and {MOST} contacts: there are \
                 more, so some are not drawn"
            );
        }
        segments
    }
}

fn segment(from: impl Into<DVec3>, to: impl Into<DVec3>, color: [f32; 4]) -> Segment {
    Segment {
        from: from.into(),
        to: to.into(),
        color,
    }
}

#[cfg(test)]
mod tests {
    use rapier3d::geometry::ColliderBuilder;

    use super::*;

    #[derive(Clone, Default)]
    struct Log(Arc<Mutex<Vec<u8>>>);

    impl std::io::Write for Log {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn what_is_not_drawn_is_said_once() {
        let log = Log::default();
        let writer = log.clone();
        let subscriber = tracing_subscriber::fmt()
            .with_ansi(false)
            .with_writer(move || writer.clone())
            .finish();
        let mut sim = Sim::default();
        let lines = || String::from_utf8(log.0.lock().unwrap().clone()).unwrap();
        tracing::subscriber::with_default(subscriber, || {
            let add = |sim: &mut Sim| {
                sim.colliders
                    .insert(ColliderBuilder::ball(0.5), Group::default());
            };
            (0..MOST).for_each(|_| add(&mut sim));
            assert_eq!(sim.debug_segments().len(), MOST * 12);
            assert_eq!(lines(), "");
            add(&mut sim);
            for _ in 0..2 {
                assert_eq!(sim.debug_segments().len(), MOST * 12);
            }
        });
        assert_eq!(lines().matches("are not drawn").count(), 1, "{}", lines());
    }
}
