//! Bodies whose ground is not there yet stay where they are, and everything
//! else goes on.
//!
//! A body never falls through ground that is still loading. For the steps of a
//! run it is held: it is as heavy as the ground, so nothing moves it, and it
//! goes with ground that moves. What it touches or is joined to is held with
//! it, or it would come loose or be stopped by it. After the steps it has the
//! speed over its ground that it had, so nobody else ever sees it held.

use std::collections::HashSet;

use glam::DVec3;
use pulsar_solids::Placement;
use rapier3d::prelude::*;

use crate::ground::Carrier;
use crate::math::{metres, single};
use crate::sim::Sim;

#[derive(Default)]
pub struct Holds(Vec<Held>);

struct Held {
    body: RigidBodyHandle,
    axes: LockedAxes,
    damping: (f32, f32),
    /// Its speed and spin over its ground, in the frame of that.
    speed: (DVec3, DVec3),
    /// What moves and takes it along.
    ground: Option<Carrier>,
    /// Where it is, in the frame of that ground.
    at: Placement,
}

impl Holds {
    /// Hold the `lacking` and what hangs together with them.
    pub fn take(sim: &mut Sim, lacking: HashSet<RigidBodyHandle>) -> Self {
        if lacking.is_empty() {
            return Self::default();
        }
        let held = together(sim, &lacking);
        // Characters do not move by forces: they stay by themselves.
        sim.held = lacking;
        let hold = |body| Held::take(sim, body);
        Self(held.into_iter().filter_map(hold).collect())
    }

    /// Before a step of `seconds`, when the ground went on already.
    pub fn go_along(&self, sim: &mut Sim, seconds: f32) {
        for held in &self.0 {
            held.go_along(sim, f64::from(seconds));
        }
    }

    /// After the steps.
    pub fn release(self, sim: &mut Sim) {
        for held in self.0 {
            held.release(sim);
        }
    }
}

/// The dynamic ones of `bodies`, with all that they touch or are joined to.
fn together(sim: &mut Sim, bodies: &HashSet<RigidBodyHandle>) -> Vec<RigidBodyHandle> {
    let moves = |sim: &Sim, handle: RigidBodyHandle| {
        let body = sim.bodies.get(handle);
        body.is_some_and(|body| body.is_enabled() && body.is_dynamic())
    };
    let bodies = bodies.iter().copied();
    let mut all: Vec<_> = bodies.filter(|&body| moves(sim, body)).collect();
    let mut known: HashSet<_> = all.iter().copied().collect();
    let mut next = 0;
    while let Some(&body) = all.get(next) {
        next += 1;
        let joints = sim.impulse_joints.attached_enabled_joints(body);
        let joined = joints.flat_map(|(a, b, ..)| [a, b]);
        let others = sim.touching(body).chain(joined);
        let first = all.len();
        let news = others.filter(|&other| moves(sim, other) && known.insert(other));
        all.extend(news);
        for &other in &all[first..] {
            sim.ground.wait_with(other, body);
        }
    }
    all
}

impl Held {
    fn take(sim: &mut Sim, handle: RigidBodyHandle) -> Option<Self> {
        let ground = sim.ground.carrier(sim, handle);
        let body = sim.bodies.get(handle)?;
        // It stays by itself.
        if body.is_sleeping() && ground.is_none() {
            return None;
        }
        let mut at: Placement = sim.at(body).into();
        let mut speed = (metres(body.linvel()), metres(body.angvel()));
        if let Some(motion) = ground.and_then(|key| sim.ground.motion(key)) {
            let back = motion.now().rotation.inverse();
            let over = speed.0 - motion.velocity_at(at.position);
            speed = (back * over, back * (speed.1 - motion.spin()));
            at = motion.now().sees(&at);
        }
        let held = Self {
            body: handle,
            axes: body.locked_axes(),
            damping: (body.linear_damping(), body.angular_damping()),
            speed,
            ground,
            at,
        };
        let body = sim.bodies.get_mut(handle)?;
        body.set_locked_axes(LockedAxes::all(), false);
        body.set_linear_damping(0.0);
        body.set_angular_damping(0.0);
        Some(held)
    }

    fn go_along(&self, sim: &mut Sim, seconds: f64) {
        let Some(body) = sim.bodies.get(self.body) else {
            return;
        };
        let motion = self.ground.and_then(|key| sim.ground.motion(key));
        let to = motion.map_or(self.at, |motion| motion.now().then(&self.at));
        let is: Placement = sim.at(body).into();
        // Its middle is what goes straight.
        let middle = metres(body.local_center_of_mass());
        let velocity = (to.to_world(middle) - is.to_world(middle)) / seconds;
        let mut turn = to.rotation * is.rotation.inverse();
        if turn.w < 0.0 {
            turn = -turn;
        }
        let spin = turn.normalize().to_scaled_axis() / seconds;
        if let Some(body) = sim.bodies.get_mut(self.body) {
            let moves = motion_wakes(velocity, spin);
            body.set_linvel(single(velocity), moves);
            body.set_angvel(single(spin), moves);
        }
    }

    fn release(self, sim: &mut Sim) {
        let Some(body) = sim.bodies.get(self.body) else {
            return;
        };
        let at = sim.at(body).position;
        let mut speed = self.speed;
        if let Some(motion) = self.ground.and_then(|key| sim.ground.motion(key)) {
            let turn = motion.now().rotation;
            speed.0 = turn * speed.0 + motion.velocity_at(at);
            speed.1 = turn * speed.1 + motion.spin();
        }
        if let Some(body) = sim.bodies.get_mut(self.body) {
            body.set_locked_axes(self.axes, true);
            body.set_linear_damping(self.damping.0);
            body.set_angular_damping(self.damping.1);
            // It may have come to rest while it was held.
            body.set_linvel(single(speed.0), true);
            body.set_angvel(single(speed.1), true);
            body.wake_up(true);
        }
    }
}

fn motion_wakes(velocity: DVec3, spin: DVec3) -> bool {
    velocity != DVec3::ZERO || spin.length_squared() > 1.0e-12
}

#[cfg(test)]
mod tests;
