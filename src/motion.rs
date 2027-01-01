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

/// What a run changes for what lies on ground, beyond going with it.
#[derive(Clone, Copy, Debug)]
pub struct Aim {
    /// The ground before.
    pub was: Motion,
    /// It is elsewhere at once.
    pub jumped: bool,
    /// It does not go on as it went: it is still after a jump.
    pub halts: bool,
    /// It was still until now.
    pub starts: bool,
}

/// Where ground is, was and goes.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    /// Where the scene has it.
    pub next: Placement,
    /// Where the scene had it for the run before.
    told: Placement,
    /// Where it is in the simulation.
    now: Placement,
    /// Where it was when the run began.
    before: Placement,
    /// Its way to `next`, metres and radians per second.
    velocity: DVec3,
    spin: DVec3,
    /// It has moved: it may again.
    moves: bool,
    /// It jumped and did not go on yet.
    halted: bool,
    /// How much of the run no step took yet.
    left: f64,
    /// No run began with it yet.
    new: bool,
}

/// `by`, a turn in radians around its own direction.
fn turned(by: DVec3) -> DQuat {
    DQuat::from_scaled_axis(by)
}

impl Motion {
    pub fn new(at: Placement) -> Self {
        Self {
            next: at,
            told: at,
            now: at,
            before: at,
            velocity: DVec3::ZERO,
            spin: DVec3::ZERO,
            moves: false,
            halted: false,
            left: 0.0,
            new: true,
        }
    }

    pub fn now(&self) -> &Placement {
        &self.now
    }

    pub fn moves(&self) -> bool {
        self.moves
    }

    /// A run begins that ends `seconds` from now, when it is to be at `next`:
    /// at once when that is too far to go.
    ///
    /// `late`: the run before did not take all of its time, and the scene went
    /// on for this long since. Then the ground is at once as far before `next`
    /// as it goes in the run: it neither hurries nor stands still.
    pub fn aim(&mut self, seconds: f64, late: Option<f64>) -> Option<Aim> {
        // No time went by to go on in.
        if late.is_some_and(|long| long < SHORTEST) {
            return None;
        }
        let was = *self;
        self.new = false;
        // For how long the scene went on: the rest was left before.
        let since = seconds - std::mem::replace(&mut self.left, seconds);
        let told = std::mem::replace(&mut self.told, self.next);
        self.before = self.now;
        (self.velocity, self.spin) = (DVec3::ZERO, DVec3::ZERO);
        if self.next == self.now || seconds < SHORTEST {
            return None;
        }
        // It does not come to its speed in the time before it began to go.
        let began = (!self.moves || self.halted) && seconds - since > SHORTEST && since > SHORTEST;
        let late = late.or(began.then_some(since));
        let (from, long) = late.map_or((self.now, seconds), |long| (told, long));
        let mut turn = self.next.rotation * from.rotation.inverse();
        // The short way round.
        if turn.w < 0.0 {
            turn = -turn;
        }
        let velocity = (self.next.position - from.position) / long;
        let spin = turn.to_scaled_axis() / long;
        let too_fast = velocity.length() > f64::from(FASTEST) || spin.length() > FASTEST_TURN;
        let halts = too_fast || !(velocity + spin).is_finite();
        if !halts {
            (self.velocity, self.spin) = (velocity, spin);
        }
        let jumped = halts || late.is_some();
        if jumped {
            self.now = self.next;
            self.now = self.after(-seconds);
            self.before = self.now;
        }
        let starts = self.goes() && (!self.moves || self.halted);
        // What jumps in every run is too fast to go there, and moves.
        self.moves |= starts || halts && self.halted;
        self.halted = halts || self.halted && !starts;
        (jumped || starts).then_some(Aim {
            was,
            jumped,
            halts,
            starts,
        })
    }

    /// It was at `was` when the scene was last looked at, and is on its way
    /// from there: for a simulation that sees it for the first time. Without
    /// that it would stand in its first run, while what goes with it already
    /// goes on.
    pub fn came_from(&mut self, was: Placement) {
        if !self.new || was == self.next {
            return;
        }
        (self.now, self.told, self.before) = (was, was, was);
        (self.moves, self.new) = (true, false);
    }

    /// It moves in the scene. If it did before it was seen here, what is put on it
    /// goes as fast as that already.
    pub fn in_flight(&mut self) {
        self.moves |= self.new;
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
        self.left -= seconds;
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
            let aim = motion.aim(left, None);
            assert_eq!(aim.is_some_and(|aim| aim.starts), frame == 0);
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
        motion.aim(0.1, None);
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
        let aim = motion.aim(0.1, None).expect("a jump");
        assert_eq!(*aim.was.now(), at(0.0, 0.0));
        assert!(aim.jumped && aim.halts && !aim.starts);
        assert_eq!((*motion.now(), motion.moves()), (at(1.0e6, 0.0), false));
        assert_eq!(motion.after(1.0), at(1.0e6, 0.0));
        assert!(motion.aim(0.1, None).is_none(), "it is there");
        // From there it goes on, and what lies on it has to start with it.
        motion.next = at(1.0e6 + 1.0, 0.0);
        let aim = motion.aim(0.1, None).expect("a start");
        assert!(aim.starts && !aim.jumped);
        motion.step(0.1);
        motion.next = at(1.0e6 + 2.0, 0.0);
        assert!(motion.aim(0.1, None).is_none(), "it goes on");
    }

    /// Steps are not always as long as frames: the first one that takes it along may
    /// come later than it began to go.
    #[test]
    fn it_goes_at_its_speed_from_the_beginning() {
        let mut motion = Motion::new(at(0.0, 0.0));
        assert!(motion.aim(0.09, None).is_none());
        motion.next = at(9.0, 0.0);
        let aim = motion.aim(0.18, None).expect("a start");
        assert!(aim.starts && aim.jumped);
        assert!((motion.velocity_at(DVec3::ZERO).x - 100.0).abs() < 1.0e-9);
        motion.step(0.1);
        assert!((motion.now().position.x - 1.0).abs() < 1.0e-9);
        motion.next = at(18.0, 0.0);
        assert!(motion.aim(0.17, None).is_none(), "it goes on");
        assert!((motion.velocity_at(DVec3::ZERO).x - 100.0).abs() < 1.0e-9);
    }

    #[test]
    fn ground_too_fast_to_go_anywhere_moves() {
        let mut motion = Motion::new(at(0.0, 0.0));
        for (run, moves) in [(1.0, false), (2.0, true), (3.0, true)] {
            motion.next = at(1.0e6 * run, 0.0);
            assert!(motion.aim(0.1, None).expect("a jump").jumped);
            assert_eq!((motion.now(), motion.moves()), (&motion.next, moves));
        }
    }

    /// Whatever time the simulation did not take, the ground goes as fast as
    /// in the scene, and is where the scene has it when the run ends.
    #[test]
    fn it_goes_no_faster_after_a_run_that_waited() {
        let mut motion = Motion::new(at(0.0, 0.0));
        let scene = |time: f64| at(time * 30.0, time * 0.5);
        motion.next = scene(0.1);
        motion.aim(0.1, None);
        for frame in 2..5 {
            motion.next = scene(f64::from(frame) * 0.1);
            let aim = motion.aim(0.12, Some(0.1)).expect("the scene went on");
            assert!(aim.jumped && !aim.halts && !aim.starts);
            let speed = motion.velocity_at(motion.now().position);
            assert!((speed.x - 30.0).abs() < 1.0e-6, "{speed}");
            let (carried, _) = motion.carried(DVec3::ONE);
            assert!(
                carried.distance(DVec3::ONE) < 1.0e-9,
                "not twice: {carried}"
            );
            let then = motion.after(0.12);
            assert!(then.position.distance(motion.next.position) < 1.0e-9);
            assert!(then.rotation.angle_between(motion.next.rotation) < 1.0e-6);
        }
        assert!(motion.aim(0.02, Some(0.0)).is_none(), "no time went by");
        assert!(motion.goes());
    }
}
