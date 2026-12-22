//! A kinematic capsule mover (player or NPC) with step and slope handling.

use std::collections::{HashMap, HashSet};

use engine_class_derive::{engine_class, world_component};
use pulsar_scenedb::{component_id, Entity, World};
use rapier3d::control::{
    CharacterAutostep, CharacterCollision, CharacterLength, KinematicCharacterController,
};
use rapier3d::parry::query::{DefaultQueryDispatcher, ShapeCastOptions};
use rapier3d::pipeline::QueryFilter;
use rapier3d::prelude::*;

use crate::assets::material::SurfaceType;
use crate::behavior::{
    read_rows, Output, Part, PhysEvent, PhysicsBehavior, Rows, Touched, WriteCtx,
};
use crate::declare_events;
use crate::groups::DEFAULT_LAYER;
use crate::math::{array, euler_degrees_from_quat, pose, simulated, vector};
use crate::sim::{ColliderInfo, Sim};

/// The class name scripts and level files use.
pub const CHARACTER_CONTROLLER_CLASS_NAME: &str = "CharacterControllerComponent";

#[engine_class(category = "Physics", clone, debug, serialize, deserialize)]
#[category("Capsule", category_color = "#FF6B6B")]
#[category("Movement", category_color = "#F4C542")]
#[category("Motion", category_color = "#4ECDC4")]
#[serde(default)]
pub struct CharacterControllerComponent {
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Capsule")]
    pub radius: f32,
    /// Total height including both caps. While it changes the feet and the
    /// object's origin stay where they are: the capsule gets shorter from the
    /// top, and grows back once there is room above it (see `capsule_height`).
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Capsule")]
    pub height: f32,
    /// Gap kept between the capsule and surfaces.
    #[property(min = 0.0, max = 1.0, step = 0.001, category = "Capsule")]
    pub skin_width: f32,
    /// Tallest ledge it walks up without jumping.
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub step_height: f32,
    /// Steepest slope, in degrees, it can walk up.
    #[property(min = 0.0, max = 89.0, step = 0.5, category = "Movement")]
    pub slope_limit_degrees: f32,
    /// Distance below its feet it still counts as grounded and snaps down.
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub snap_to_ground: f32,
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Movement")]
    pub gravity_scale: f32,
    /// A layer of the project's collision layers (Project Settings, Physics),
    /// which decides what it walks into and what hits it.
    #[property(category = "Capsule")]
    pub layer: String,
    /// Pushes dynamic bodies it walks into.
    #[property(category = "Movement")]
    pub push_dynamic_bodies: bool,
    /// Kilograms the controller pushes with: a body much lighter than this
    /// takes the character's speed, a heavier one shares it.
    #[property(min = 0.0, max = 100000.0, step = 1.0, category = "Movement")]
    pub mass: f32,
    /// The most force, in newtons, it pushes a body with. A body whose
    /// friction holds more than this does not move, and one that does move
    /// gains speed by its mass, so a heavy crate is slow to get going.
    #[property(min = 0.0, max = 1000000.0, step = 10.0, category = "Movement")]
    pub push_force: f32,
    /// Where the controller should move, in metres per second (horizontal
    /// walking; scripts write it every frame). Gravity and jumping act on
    /// `vertical_velocity`, not here.
    #[property(category = "Motion")]
    pub desired_velocity: [f32; 3],
    /// Vertical speed in metres per second. Gravity changes it; set it
    /// positive to jump. Zeroed while grounded and falling.
    #[property(min = -1000.0, max = 1000.0, step = 0.1, category = "Motion")]
    pub vertical_velocity: f32,
    /// Whether the controller stood on ground after its last move (written
    /// by the simulation).
    #[property(category = "Motion")]
    pub grounded: bool,
    /// The capsule's height now (written by the simulation): `height`, or
    /// less while something overhead keeps it from growing to that.
    #[property(min = 0.0, max = 100.0, step = 0.01, category = "Motion")]
    pub capsule_height: f32,
}

impl Default for CharacterControllerComponent {
    fn default() -> Self {
        Self {
            radius: 0.35,
            height: 1.8,
            skin_width: 0.02,
            step_height: 0.35,
            slope_limit_degrees: 45.0,
            snap_to_ground: 0.2,
            gravity_scale: 1.0,
            layer: DEFAULT_LAYER.into(),
            push_dynamic_bodies: true,
            mass: 80.0,
            push_force: 600.0,
            desired_velocity: [0.0; 3],
            vertical_velocity: 0.0,
            grounded: false,
            capsule_height: 1.8,
        }
    }
}

impl CharacterControllerComponent {
    /// The capsule it asks for.
    fn capsule(&self) -> Size {
        let radius = self.radius.max(0.01);
        Size { radius, height: self.height.max(2.0 * radius) }
    }
}

/// A capsule's size: the height includes both caps.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Size {
    radius: f32,
    height: f32,
}

impl Size {
    /// Half the straight part between the caps.
    fn half_cylinder(&self) -> f32 {
        self.height * 0.5 - self.radius
    }

    /// The capsule standing on the point `feet` below the object's origin.
    fn standing(&self, feet: f32) -> Capsule {
        let low = Vector::Y * (self.radius - feet);
        Capsule::new(low, low + Vector::Y * (2.0 * self.half_cylinder()), self.radius)
    }
}

#[world_component]
impl CharacterControllerComponent {}

// ---------------------------------------------------------------------------
// Physics behavior
// ---------------------------------------------------------------------------

declare_events! {
    /// The controller landed on ground.
    pub const GROUNDED = (CHARACTER_CONTROLLER_CLASS_NAME, "grounded");
    /// The controller left the ground (walked off, jumped).
    pub const AIRBORNE = (CHARACTER_CONTROLLER_CLASS_NAME, "airborne");
}

impl CharacterControllerComponent {
    fn controller(&self) -> KinematicCharacterController {
        KinematicCharacterController {
            up: Vector::Y,
            offset: CharacterLength::Absolute(self.skin_width.max(0.001)),
            slide: true,
            autostep: (self.step_height > 0.0).then(|| CharacterAutostep {
                max_height: CharacterLength::Absolute(self.step_height),
                min_width: CharacterLength::Absolute((self.radius * 0.5).max(0.01)),
                // A body it pushes is not climbed onto.
                include_dynamic_bodies: !self.push_dynamic_bodies,
            }),
            max_slope_climb_angle: self.slope_limit_degrees.to_radians(),
            min_slope_slide_angle: self.slope_limit_degrees.to_radians(),
            snap_to_ground: (self.snap_to_ground > 0.0)
                .then_some(CharacterLength::Absolute(self.snap_to_ground)),
            ..KinematicCharacterController::default()
        }
    }
}

/// What the simulation thread remembers about one controller. `cfg` is the
/// working copy the per-run movement reads (no `World` there); every edit in
/// SceneDB replaces it.
struct Tracked {
    owner: Entity,
    collider: ColliderHandle,
    cfg: CharacterControllerComponent,
    /// The capsule it has now: what `cfg` asks for, or the last one while
    /// that does not fit.
    capsule: Size,
    /// How far below the object's origin its feet are: half the height it
    /// started with. A change of size keeps it, so the object (its mesh, its
    /// camera) does not jump when the capsule gets shorter.
    feet: f32,
    /// Vertical speed the simulation carries between runs. A component
    /// value that is neither the last one the simulation reported nor the
    /// one it last held was set by a script (a jump) and wins.
    vertical: f32,
    /// The speed the simulation last reported.
    vertical_token: f32,
    /// The speed the component held when last read. When the simulation
    /// runs late the component still holds it, which is no script's write.
    vertical_seen: f32,
    grounded: bool,
    /// The kinematic body it stood on after its last move.
    platform: Option<RigidBodyHandle>,
}

#[derive(Default)]
struct State {
    controllers: HashMap<Entity, Tracked>,
    /// Where each stood-on platform was before the first step of this run.
    platform_starts: HashMap<RigidBodyHandle, Pose>,
}

fn read(world: &mut World, touched: &Touched) -> Option<Part> {
    read_rows::<CharacterControllerComponent>(world, touched, |_| true)
        .map(|rows| Box::new(rows) as Part)
}

fn forget(state: &mut State, sim: &mut Sim, instance: Entity) {
    if let Some(t) = state.controllers.remove(&instance) {
        sim.collider_info.remove(&t.collider);
        sim.colliders
            .remove(t.collider, &mut sim.islands, &mut sim.bodies, true);
        sim.remove_body(t.owner);
    }
}

/// Put the capsule on its layer.
fn dress(sim: &mut Sim, t: &Tracked) {
    let layer = &t.cfg.layer;
    if !sim.layers.knows(layer) {
        sim.problems.layer(layer, sim.layers.on());
    }
    let groups = sim.layers.groups(layer);
    if let Some(collider) = sim.colliders.get_mut(t.collider) {
        collider.set_collision_groups(groups);
    }
}

fn settle(sim: &mut Sim) {
    if sim.refresh {
        sim.with_state::<State, _>(|state, sim| {
            state.controllers.values().for_each(|t| dress(sim, t));
        });
    }
}

fn apply(sim: &mut Sim, part: Part) {
    let Ok(rows) = part.downcast::<Rows<CharacterControllerComponent>>() else {
        return;
    };
    sim.with_state::<State, _>(|state, sim| {
        if rows.replace {
            let live: HashSet<Entity> = rows.upsert.iter().map(|r| r.instance).collect();
            let stale: Vec<Entity> = state
                .controllers
                .keys()
                .filter(|i| !live.contains(i))
                .copied()
                .collect();
            for instance in stale {
                forget(state, sim, instance);
            }
        }
        for instance in rows.remove {
            forget(state, sim, instance);
        }
        for row in rows.upsert {
            if let Some(t) = state.controllers.get_mut(&row.instance) {
                if row.moved {
                    if let Some(body) = sim
                        .owner_body
                        .get(&row.owner)
                        .and_then(|&h| sim.bodies.get_mut(h))
                    {
                        body.set_position(
                            pose(simulated(row.transform.position), row.transform.rotation),
                            true,
                        );
                        sim.colliders.touch_body(body);
                    }
                }
                let held = row.cfg.vertical_velocity;
                if held != t.vertical_token && held != t.vertical_seen {
                    t.vertical = held;
                    t.vertical_token = held;
                }
                t.vertical_seen = held;
                // A new size is taken by the next run, where it fits.
                let layer = std::mem::replace(&mut t.cfg, row.cfg).layer;
                if layer != t.cfg.layer {
                    dress(sim, t);
                }
                continue;
            }
            // One body per object.
            if sim.owner_body.contains_key(&row.owner) {
                continue;
            }
            let body = RigidBodyBuilder::kinematic_position_based()
                .pose(pose(
                    simulated(row.transform.position),
                    row.transform.rotation,
                ))
                .build();
            let body = sim.insert_body(row.owner, body);
            sim.walking
                .insert(body, vector([0.0, row.cfg.vertical_velocity, 0.0]));
            let capsule = row.cfg.capsule();
            let feet = capsule.height * 0.5;
            let collider = ColliderBuilder::new(SharedShape::new(capsule.standing(feet))).build();
            let handle = sim
                .colliders
                .insert_with_parent(collider, body, &mut sim.bodies);
            sim.collider_info.insert(
                handle,
                ColliderInfo {
                    instance: row.instance,
                    owner: row.owner,
                    sensor: false,
                    surface: SurfaceType::Default,
                },
            );
            let tracked = Tracked {
                owner: row.owner,
                collider: handle,
                capsule,
                feet,
                vertical: row.cfg.vertical_velocity,
                vertical_token: row.cfg.vertical_velocity,
                vertical_seen: row.cfg.vertical_velocity,
                grounded: row.cfg.grounded,
                platform: None,
                cfg: row.cfg,
            };
            dress(sim, &tracked);
            state.controllers.insert(row.instance, tracked);
        }
    });
}

/// What stops a controller: the solid colliders its layer collides with.
/// Triggers are walked through, not into.
fn walls(sim: &Sim, t: &Tracked, body: RigidBodyHandle) -> QueryFilter<'static> {
    let groups = sim
        .colliders
        .get(t.collider)
        .map_or_else(InteractionGroups::all, Collider::collision_groups);
    QueryFilter::default()
        .exclude_rigid_body(body)
        .exclude_sensors()
        .groups(groups)
}

/// Give a controller the capsule it asks for, if that fits where it stands.
/// A smaller one always does; a taller one needs the room above (it is asked
/// again every run until there is), so a character stays low under a ceiling.
fn resize(sim: &mut Sim, t: &mut Tracked, handle: RigidBodyHandle) {
    let wanted = t.cfg.capsule();
    if wanted == t.capsule {
        return;
    }
    let Some(body) = sim.bodies.get(handle) else {
        return;
    };
    if wanted.radius > t.capsule.radius || wanted.height > t.capsule.height {
        // What it stands on and leans against is not in the way: the sides
        // and the feet are tested in by the gap the controller keeps.
        let gap = t.cfg.skin_width.clamp(0.001, wanted.radius * 0.5);
        let mut room = wanted.standing(t.feet);
        room.radius -= gap;
        room.segment.b.y += gap;
        let dispatcher = DefaultQueryDispatcher;
        let filter = walls(sim, t, handle);
        let queries =
            sim.broad_phase.as_query_pipeline(&dispatcher, &sim.bodies, &sim.colliders, filter);
        if queries.intersect_shape(*body.position(), &room).next().is_some() {
            return;
        }
    }
    if let Some(collider) = sim.colliders.get_mut(t.collider) {
        collider.set_shape(SharedShape::new(wanted.standing(t.feet)));
        t.capsule = wanted;
    }
}

/// Push the dynamic bodies a controller walked into this run.
///
/// Rapier's own push tops a body up to the character's speed on every run,
/// whatever its mass, so a crate of half a tonne moves like a ball. Here each
/// body gets the impulse that would bring it to the character's walking speed
/// (shared by the two masses), but never more than `push_force` over the
/// run: friction and mass then decide how far it goes. The push is
/// horizontal, at the character's side, so a box can tip and a ball rolls.
fn push(sim: &mut Sim, cfg: &CharacterControllerComponent, hits: &[CharacterCollision], seconds: f32) {
    if cfg.mass <= 0.0 || cfg.push_force <= 0.0 || seconds <= 0.0 {
        return;
    }
    let walk = Vector::new(cfg.desired_velocity[0], 0.0, cfg.desired_velocity[2]);
    let mut pushed: HashSet<RigidBodyHandle> = HashSet::new();
    for hit in hits {
        let Some(collider) = sim.colliders.get(hit.handle) else {
            continue;
        };
        let Some(parent) = collider.parent() else {
            continue;
        };
        let bounds = collider.compute_aabb();
        let Some(body) = sim.bodies.get_mut(parent) else {
            continue;
        };
        // Once per body, the first contact (a slide reports it again).
        if !body.is_dynamic() || !pushed.insert(parent) {
            continue;
        }
        // The hit's normal is the obstacle's, facing the character; the push
        // runs the other way.
        let normal = -Vector::new(hit.hit.normal1.x, 0.0, hit.hit.normal1.z);
        // Standing on it, or touching it from above: no push.
        if normal.length() < 0.3 {
            continue;
        }
        let normal = normal.normalize();
        let speed = walk.dot(normal);
        if speed <= 0.0 {
            continue;
        }
        // At the character's side, at its height clamped to the body's, half
        // way to the body's centre of mass: enough leverage to tip a box
        // without spinning a ball in place.
        let centre = hit.character_pos.translation;
        let side = centre + normal * cfg.radius.max(0.01);
        let mass_centre = body.center_of_mass();
        let height = centre.y.clamp(bounds.mins.y, bounds.maxs.y);
        let point = Vector::new(side.x, mass_centre.y + 0.5 * (height - mass_centre.y), side.z);
        let shortfall = speed - body.velocity_at_point(point).dot(normal);
        if shortfall <= 0.0 {
            continue;
        }
        let body_mass = body.mass();
        let shared = if body_mass > 0.0 {
            body_mass * cfg.mass / (body_mass + cfg.mass)
        } else {
            cfg.mass
        };
        let impulse = (shortfall * shared).min(cfg.push_force * seconds);
        body.apply_impulse_at_point(normal * impulse, point, true);
    }
}

/// Note where the platforms are before they move.
fn before_step(sim: &mut Sim, _out: &mut Output) {
    sim.with_state::<State, _>(|state, sim| {
        for platform in state.controllers.values().filter_map(|t| t.platform) {
            if let Some(body) = sim.bodies.get(platform) {
                state
                    .platform_starts
                    .entry(platform)
                    .or_insert(*body.position());
            }
        }
    });
}

/// How far the platform under the point `feet` took it in this run's steps,
/// less what the controller's own move adds for it.
///
/// Rapier carries a character by the platform's velocity now. A platform
/// moved by its transform reaches its target in the first step of a run and is
/// still in the rest, so after two steps or more that velocity is zero.
fn carry(
    sim: &Sim,
    platform: RigidBodyHandle,
    start: &Pose,
    feet: Vector,
    seconds: f32,
) -> Vector {
    let Some(body) = sim.bodies.get(platform) else {
        return Vector::ZERO;
    };
    let moved = body
        .position()
        .transform_point(start.inverse_transform_point(feet))
        - feet;
    moved - body.velocity_at_point(feet) * seconds
}

/// The kinematic body right under a capsule standing at `position`.
fn platform_under(
    sim: &Sim,
    t: &Tracked,
    body: RigidBodyHandle,
    position: &Pose,
) -> Option<RigidBodyHandle> {
    let dispatcher = DefaultQueryDispatcher;
    let queries = sim.broad_phase.as_query_pipeline(
        &dispatcher,
        &sim.bodies,
        &sim.colliders,
        walls(sim, t, body),
    );
    let (under, _) = queries.cast_shape(
        position,
        -Vector::Y,
        &t.capsule.standing(t.feet),
        ShapeCastOptions {
            max_time_of_impact: t.cfg.skin_width.max(0.001) + 0.05,
            ..ShapeCastOptions::default()
        },
    )?;
    let platform = sim.colliders.get(under)?.parent()?;
    let kind = sim.bodies.get(platform)?.body_type();
    (kind == RigidBodyType::KinematicPositionBased).then_some(platform)
}

/// One controller's results.
struct MoveOut {
    owner: Entity,
    instance: Entity,
    position: [f32; 3],
    vertical: f32,
    grounded: bool,
    capsule_height: f32,
}

/// Move every controller by what it wants this run, collide, and report.
fn after_steps(sim: &mut Sim, seconds: f32, out: &mut Output) {
    let mut results = Vec::new();
    sim.with_state::<State, _>(|state, sim| {
        for (&instance, t) in &mut state.controllers {
            let Some(&handle) = sim.owner_body.get(&t.owner) else {
                continue;
            };
            resize(sim, t, handle);
            let Some(body) = sim.bodies.get(handle) else {
                continue;
            };
            let cfg = &t.cfg;
            let position = *body.position();
            if t.grounded && t.vertical < 0.0 {
                t.vertical = 0.0;
            }
            t.vertical += sim.gravity[1] * cfg.gravity_scale * seconds;
            let feet = position.translation - Vector::Y * t.feet;
            let carried = t
                .platform
                .and_then(|platform| {
                    let start = state.platform_starts.get(&platform)?;
                    Some(carry(sim, platform, start, feet, seconds))
                })
                .unwrap_or(Vector::ZERO);
            let [x, y, z] = cfg.desired_velocity;
            sim.walking
                .insert(handle, vector([x, y + t.vertical, z]) + carried / seconds);
            let walk = vector([
                cfg.desired_velocity[0] * seconds,
                (cfg.desired_velocity[1] + t.vertical) * seconds,
                cfg.desired_velocity[2] * seconds,
            ]);
            let desired = walk + carried;
            let shape = t.capsule.standing(t.feet);
            let dispatcher = DefaultQueryDispatcher;
            let queries = sim.broad_phase.as_query_pipeline(
                &dispatcher,
                &sim.bodies,
                &sim.colliders,
                walls(sim, t, handle),
            );
            let controller = cfg.controller();
            let mut hits = Vec::new();
            let movement =
                controller.move_shape(seconds, &queries, &shape, &position, desired, |hit| {
                    hits.push(hit)
                });
            // What it walked into takes the push (the move above only stops
            // at it), applied before the next step.
            if cfg.push_dynamic_bodies {
                push(sim, cfg, &hits, seconds);
            }
            let new_position = array(position.translation + movement.translation);
            // Landing or hitting a ceiling stops vertical motion.
            if (movement.grounded && t.vertical < 0.0)
                || (!movement.grounded
                    && movement.translation.y < desired.y - 1e-4
                    && t.vertical > 0.0)
            {
                t.vertical = 0.0;
            }
            let r = position.rotation;
            let rotation = euler_degrees_from_quat([r.x, r.y, r.z, r.w]);
            let target = pose(new_position, rotation);
            t.platform = if movement.grounded {
                platform_under(sim, t, handle, &target)
            } else {
                None
            };
            if let Some(body) = sim.bodies.get_mut(handle) {
                body.set_next_kinematic_position(target);
            }

            if movement.grounded != t.grounded {
                t.grounded = movement.grounded;
                out.events.push(PhysEvent {
                    spec: if movement.grounded {
                        GROUNDED
                    } else {
                        AIRBORNE
                    },
                    owner: t.owner,
                    component: instance,
                    other: None,
                });
            }
            t.vertical_token = t.vertical;
            results.push(MoveOut {
                owner: t.owner,
                instance,
                position: new_position,
                vertical: t.vertical,
                grounded: t.grounded,
                capsule_height: t.capsule.height,
            });
        }
        state.platform_starts.clear();
    });
    if !results.is_empty() {
        out.batches.push((NAME, Box::new(results)));
    }
}

/// Game thread: write the controllers' new positions and state into SceneDB.
fn write_back(world: &mut World, batch: Part, ctx: &mut WriteCtx) {
    let Ok(results) = batch.downcast::<Vec<MoveOut>>() else {
        return;
    };
    for r in *results {
        if !ctx.write_transform(world, r.owner, |t| t.position = r.position.map(f64::from)) {
            continue;
        }
        if let Some(mut c) = world.get_mut::<CharacterControllerComponent>(r.instance) {
            if c.vertical_velocity != r.vertical {
                c.vertical_velocity = r.vertical;
            }
            if c.grounded != r.grounded {
                c.grounded = r.grounded;
            }
            if c.capsule_height != r.capsule_height {
                c.capsule_height = r.capsule_height;
            }
        }
    }
}

const NAME: &str = "character_controller";

inventory::submit! {
    PhysicsBehavior {
        name: NAME,
        order: 5,
        component: component_id::<CharacterControllerComponent>,
        read,
        apply,
        settle: Some(settle),
        before_step: Some(before_step),
        after_steps: Some(after_steps),
        write_back: Some(write_back),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::behavior::Row;

    fn row(instance: Entity, owner: Entity, vertical_velocity: f32) -> Part {
        Box::new(Rows {
            replace: false,
            upsert: vec![Row {
                instance,
                owner,
                transform: Default::default(),
                moved: false,
                cfg: CharacterControllerComponent {
                    vertical_velocity,
                    ..Default::default()
                },
            }],
            remove: Vec::new(),
        })
    }

    /// The component lags the simulation by a run (the thread was late): the
    /// old speed it still holds must not replace the newer one, while a speed
    /// a script writes must.
    #[test]
    fn a_late_run_keeps_gravity_and_a_jump_still_applies() {
        let mut world = World::new();
        let (instance, owner) = (world.spawn(), world.spawn());
        let mut sim = Sim::with_gravity([0.0, -10.0, 0.0]);
        let speed = |sim: &mut Sim| {
            sim.with_state::<State, _>(|state, _| state.controllers[&instance].vertical)
        };
        apply(&mut sim, row(instance, owner, 0.0));
        after_steps(&mut sim, 0.1, &mut Output::default());
        // Nothing came back yet: the component is rewritten, still at 0.
        apply(&mut sim, row(instance, owner, 0.0));
        after_steps(&mut sim, 0.1, &mut Output::default());
        assert!((speed(&mut sim) + 2.0).abs() < 1e-4, "{}", speed(&mut sim));
        // A script jumps.
        apply(&mut sim, row(instance, owner, 5.0));
        assert_eq!(speed(&mut sim), 5.0);
    }

    /// A character rides a kinematic platform whether a run has one step or
    /// two.
    #[test]
    fn a_character_rides_a_moving_platform_at_any_frame_rate() {
        for frame in [1.0 / 60.0, 1.0 / 30.0] {
            let mut world = World::new();
            let (instance, owner) = (world.spawn(), world.spawn());
            let mut sim = Sim::default();
            let platform = sim.insert_body(
                world.spawn(),
                RigidBodyBuilder::kinematic_position_based().build(),
            );
            let slab = ColliderBuilder::cuboid(20.0, 0.5, 5.0).build();
            sim.colliders
                .insert_with_parent(slab, platform, &mut sim.bodies);
            // Standing on the slab's top, at 0.5.
            let mut start = row(instance, owner, 0.0)
                .downcast::<Rows<CharacterControllerComponent>>()
                .unwrap();
            start.upsert[0].transform.position = [-10.0, 1.42, 0.0];
            apply(&mut sim, start);
            let body = sim.owner_body[&owner];
            for _ in 0..30 {
                sim.run(Vec::new(), frame);
            }
            let from = sim.bodies[body].translation().x;
            // 3 m/s for two seconds.
            let frames = (2.0 / frame).round() as usize;
            for i in 1..=frames {
                let to = Vector::new(3.0 * frame * i as f32, 0.0, 0.0);
                sim.bodies[platform].set_next_kinematic_translation(to);
                sim.run(Vec::new(), frame);
            }
            for _ in 0..5 {
                sim.run(Vec::new(), frame);
            }
            let ridden = sim.bodies[body].translation().x - from;
            assert!((5.4..6.4).contains(&ridden), "{frame}: rode {ridden}");
        }
    }
}
