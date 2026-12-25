//! How ground goes through a run while the scene moves it.
//!
//! The scene says once a frame where a source of ground is
//! ([`pulsar_solids::SolidSource::frame`]). The simulation takes steps of its own length, a
//! little behind. So ground goes toward where it was last said to be at the
//! speed that brings it there when the simulation has come as far, and what is
//! on it feels one steady motion.

use glam::{DQuat, DVec3};
use pulsar_solids::Placement;

use crate::space::FASTEST;

/// Turning faster than this is a jump, radians per second.
const FASTEST_TURN: f64 = 10.0;
/// No run is shorter, seconds.
const SHORTEST: f64 = 1.0e-6;

/// What a new place means for ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Aim {
    /// It is there, or goes there as it went before.
    Goes,
    /// It was still until now.
    Starts,
    /// It is there at once; it was here before.
    Jumped(Placement),
}

/// Where ground is, was and goes.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    /// Where the scene has it.
    pub next: Placement,
    /// Where it is in the simulation.
    now: Placement,
    /// Where it was when the run began.
    before: Placement,
    /// Its way to `next`, metres and radians per second.
    velocity: DVec3,
    spin: DVec3,
    /// It has moved: it may again.
    moves: bool,
}

/// `by`, a turn in radians around its own direction.
fn turned(by: DVec3) -> DQuat {
    DQuat::from_scaled_axis(by)
}

impl Motion {
    pub fn new(at: Placement) -> Self {
        Self {
            next: at,
            now: at,
            before: at,
            velocity: DVec3::ZERO,
            spin: DVec3::ZERO,
            moves: false,
        }
    }

    pub fn now(&self) -> &Placement {
        &self.now
    }

    pub fn moves(&self) -> bool {
        self.moves
    }

    /// A run begins that ends `seconds` from now, when it is to be at `next`:
    /// at once when `jump`, or when that is too far to go.
    pub fn aim(&mut self, seconds: f64, jump: bool) -> Aim {
        self.before = self.now;
        (self.velocity, self.spin) = (DVec3::ZERO, DVec3::ZERO);
        if self.next == self.now || seconds < SHORTEST {
            return Aim::Goes;
        }
        let mut turn = self.next.rotation * self.now.rotation.inverse();
        // The short way round.
        if turn.w < 0.0 {
            turn = -turn;
        }
        let velocity = (self.next.position - self.now.position) / seconds;
        let spin = turn.to_scaled_axis() / seconds;
        let too_fast = velocity.length() > f64::from(FASTEST) || spin.length() > FASTEST_TURN;
        if jump || too_fast || !(velocity + spin).is_finite() {
            self.now = self.next;
            return Aim::Jumped(std::mem::replace(&mut self.before, self.next));
        }
        (self.velocity, self.spin) = (velocity, spin);
        if std::mem::replace(&mut self.moves, true) {
            Aim::Goes
        } else {
            Aim::Starts
        }
    }

    /// Whether it is on its way in this run.
    pub fn goes(&self) -> bool {
        self.velocity != DVec3::ZERO || self.spin != DVec3::ZERO
    }

    /// Where it is `seconds` from now.
    pub fn after(&self, seconds: f64) -> Placement {
        if !self.goes() {
            return self.now;
        }
        Placement {
            position: self.now.position + self.velocity * seconds,
            rotation: (turned(self.spin * seconds) * self.now.rotation).normalize(),
        }
    }

    /// Goes on for `seconds`; returns where it was.
    pub fn step(&mut self, seconds: f64) -> Placement {
        let next = self.after(seconds);
        std::mem::replace(&mut self.now, next)
    }

    pub fn spin(&self) -> DVec3 {
        self.spin
    }

    /// How fast what stands on it at `p` (world) goes with it.
    pub fn velocity_at(&self, p: DVec3) -> DVec3 {
        self.velocity + self.spin.cross(p - self.now.position)
    }

    /// Where the run took what was at `p` on it, and how it turned it.
    pub fn carried(&self, p: DVec3) -> (DVec3, DQuat) {
        let turn = self.now.rotation * self.before.rotation.inverse();
        (self.now.to_world(self.before.to_local(p)), turn.normalize())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, turn: f64) -> Placement {
        Placement {
            position: DVec3::new(x, 0.0, 0.0),
            rotation: DQuat::from_rotation_y(turn),
        }
    }

    /// Frames of another length than the steps do not show in the speed.
    #[test]
    fn it_goes_steadily_whatever_the_frames() {
        const STEP: f64 = 1.0 / 60.0;
        let mut motion = Motion::new(at(0.0, 0.0));
        let (mut time, mut left, mut steps) = (0.0, 0.0, 0);
        for frame in 0..300 {
            let seconds = [0.004, 0.02, 0.011][frame % 3];
            time += seconds;
            left += seconds;
            motion.next = at(time * 30.0, time * 0.1);
            let aim = motion.aim(left, false);
            assert_eq!(aim == Aim::Starts, frame == 0);
            while left >= STEP {
                let before = motion.step(STEP);
                left -= STEP;
                steps += 1;
                let moved = motion.now().position.x - before.position.x;
                assert!((moved / STEP - 30.0).abs() < 1.0e-6, "{moved}");
                let expected = at(
                    f64::from(steps) * STEP * 30.0,
                    f64::from(steps) * STEP * 0.1,
                );
                assert!(motion.now().position.distance(expected.position) < 1.0e-6);
                assert!(motion.now().rotation.angle_between(expected.rotation) < 1.0e-6);
            }
        }
        assert!(steps > 200);
    }

    #[test]
    fn what_is_on_it_is_carried_and_turned() {
        let mut motion = Motion::new(at(1.0e7, 0.0));
        motion.next = at(1.0e7 + 1.0, 0.5);
        motion.aim(0.1, false);
        let p = DVec3::new(1.0e7 + 100.0, 3.0, 0.0);
        let velocity = motion.velocity_at(p);
        assert!((velocity - DVec3::new(10.0, 0.0, -500.0)).length() < 1.0e-6);
        motion.step(0.1);
        let (moved, turn) = motion.carried(p);
        assert!(moved.distance(motion.next.to_world(DVec3::new(100.0, 3.0, 0.0))) < 1.0e-6);
        assert!(turn.angle_between(DQuat::from_rotation_y(0.5)) < 1.0e-6);
    }

    #[test]
    fn a_place_too_far_to_go_to_is_a_jump() {
        let mut motion = Motion::new(at(0.0, 0.0));
        motion.next = at(1.0e6, 0.0);
        assert_eq!(motion.aim(0.1, false), Aim::Jumped(at(0.0, 0.0)));
        assert_eq!((*motion.now(), motion.moves()), (at(1.0e6, 0.0), false));
        assert_eq!(motion.after(1.0), at(1.0e6, 0.0));
    }
}
