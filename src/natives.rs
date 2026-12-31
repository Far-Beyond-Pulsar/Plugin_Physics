//! The `physics::` functions of scripts and Blueprints: rays, sweeps and
//! overlaps, and the blast. They ask the simulated scene of the running level
//! ([`physics_api::world`]); with none, nothing is found and nothing moves.
//!
//! `layers` names layers of the project's `.physlayers` table, separated by
//! commas; empty is every layer. `ignore` is an object to pass through,
//! usually the one that asks; none ignores nothing. Pushing one object is on
//! its `RigidBodyComponent`.
//!
//! In an event that a player called on the server, rays, sweeps and overlaps
//! find others where that player saw them ([`Filter::as_seen`]).

use glam::{DVec3, Vec3};
use physics_api::world::{self, Blast, Filter, Found, Hit, Physics, Placed, Ray, Shape};
use pulsar_scenedb::Entity;
use pulsar_script_vm::{Host, NativeBuilder, NativeFn, Obj};
use pulsar_solids::Passage;

use crate::components;
use crate::math::At;

/// What the plugin's root registers.
pub fn all() -> Vec<NativeFn> {
    vec![
        raycast(),
        raycast_all(),
        raycast_through_openings(),
        sweep_sphere(),
        overlap_sphere(),
        overlap_box(),
        in_trigger(),
        radial_impulse(),
        grid_of(),
        grid_at(),
        to_grid(),
        from_grid(),
        to_grid_direction(),
        from_grid_direction(),
    ]
}

/// Hit, object, point, normal, distance, surface.
type HitOutputs = (bool, Entity, Obj<Vec3>, Obj<Vec3>, f64, String);

/// Run `ask` on the simulated scene with what `layers` and `ignore` select.
fn find<T: Default>(
    host: &Host,
    layers: &str,
    ignore: Entity,
    ask: impl FnOnce(&dyn Physics, &Filter) -> T,
) -> T {
    let Some(physics) = world::of(host.world()) else {
        return T::default();
    };
    let ignore = [ignore];
    let filter = Filter {
        ignore: &ignore,
        ..Filter::on(physics.layers(layers)).as_seen(host.world())
    };
    ask(physics, &filter)
}

fn object(found: &Found) -> Entity {
    found.object.unwrap_or(Entity::DANGLING)
}

fn hit_outputs(hit: Option<Hit>, end: Vec3, length: f64) -> HitOutputs {
    match hit {
        Some(hit) => (
            true,
            object(&hit),
            Obj(hit.point.as_vec3()),
            Obj(hit.normal),
            hit.distance.into(),
            hit.surface.to_owned(),
        ),
        // The far end, so a tracer can be drawn either way.
        None => (
            false,
            Entity::DANGLING,
            Obj(end),
            Obj(Vec3::ZERO),
            length,
            String::new(),
        ),
    }
}

/// The objects of `found`, each once. Solid things that are no object (a
/// terrain) are left out.
fn objects(found: Vec<Found>) -> Vec<Entity> {
    let mut objects: Vec<Entity> = Vec::with_capacity(found.len());
    for object in found.iter().filter_map(|found| found.object) {
        if !objects.contains(&object) {
            objects.push(object);
        }
    }
    objects
}

fn sphere(center: Vec3, radius: f64) -> Placed {
    let radius = radius as f32;
    Placed::at(Shape::Sphere { radius }, center.as_dvec3())
}

fn node(name: &str, title: &str, doc: &str) -> NativeBuilder {
    NativeFn::builder(name)
        .doc(doc)
        .attr("category", "Physics")
        .attr("display_name", title)
}

fn raycast() -> NativeFn {
    node(
        "physics::raycast",
        "Raycast",
        "The first solid collider on the line from `start` to `end`. Without one, \
         `hit` is false and `point` is `end`. `surface` is what its physics material \
         names. Triggers are passed through.",
    )
    .attr("outputs", "hit,object,point,normal,distance,surface")
    .params(["start", "end", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, start: Obj<Vec3>, end: Obj<Vec3>, layers: String, ignore: Entity| {
            let line = end.0 - start.0;
            let ray = Ray::new(start.0.as_dvec3(), line, line.length());
            let hit = find(host, &layers, ignore, |physics, filter| {
                physics.raycast(&ray, filter)
            });
            hit_outputs(hit, end.0, ray.length.into())
        },
    )
}

/// The first thing on the line of `length` metres from `start` along the unit
/// `direction` that goes on through `passages`, and where the line ends. The
/// distance is along all of it.
fn first_through(
    physics: &dyn Physics,
    filter: &Filter,
    passages: &[Passage],
    (start, direction, length): (DVec3, Vec3, f32),
) -> (Option<Hit>, DVec3) {
    /// Metres before an opening at which a ray ends: a wall that carries the
    /// opening is behind it, not in it.
    const BEFORE_OPENING: f32 = 1.0e-3;
    let mut end = start;
    for leg in pulsar_solids::legs(passages, start, direction) {
        let left = length - leg.start;
        if left <= 0.0 {
            break;
        }
        end = leg.origin + leg.direction.as_dvec3() * f64::from(left);
        let reach = left.min(leg.length - BEFORE_OPENING);
        if reach <= 0.0 {
            continue;
        }
        let ray = Ray::new(leg.origin, leg.direction, reach);
        if let Some(hit) = physics.raycast(&ray, filter) {
            let distance = leg.start + hit.distance;
            return (Some(Hit { distance, ..hit }), end);
        }
    }
    (None, end)
}

fn raycast_through_openings() -> NativeFn {
    node(
        "physics::raycast_through_openings",
        "Raycast Through Openings",
        "`Raycast` for what one sees through a portal: the line goes in at an \
         opening, comes out of the one it leads to and goes on there, for as long \
         as from `start` to `end` in all. `point` and `normal` are where the hit \
         object stands, on the far side, and `distance` is along the whole line.",
    )
    .attr("outputs", "hit,object,point,normal,distance,surface")
    .params(["start", "end", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, start: Obj<Vec3>, end: Obj<Vec3>, layers: String, ignore: Entity| {
            let line = end.0 - start.0;
            let Some(direction) = line.try_normalize() else {
                return hit_outputs(None, end.0, 0.0);
            };
            let passages = pulsar_solids::passages(host.world());
            let line = (start.0.as_dvec3(), direction, line.length());
            let (hit, reached) = find(host, &layers, ignore, |physics, filter| {
                let (hit, reached) = first_through(physics, filter, &passages, line);
                (hit, Some(reached))
            });
            let reached = reached.map_or(end.0, |reached| reached.as_vec3());
            hit_outputs(hit, reached, line.2.into())
        },
    )
}

fn raycast_all() -> NativeFn {
    node(
        "physics::raycast_all",
        "Raycast All",
        "Every solid collider on the line from `start` to `end`, nearest first: the \
         same index of each list is one hit. An object with several colliders is \
         there once per collider.",
    )
    .attr("outputs", "objects,points,normals,distances")
    .params(["start", "end", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, start: Obj<Vec3>, end: Obj<Vec3>, layers: String, ignore: Entity| {
            let line = end.0 - start.0;
            let ray = Ray::new(start.0.as_dvec3(), line, line.length());
            let hits = find(host, &layers, ignore, |physics, filter| {
                physics.raycast_all(&ray, filter)
            });
            (
                hits.iter().map(|hit| object(hit)).collect::<Vec<_>>(),
                hits.iter()
                    .map(|hit| Obj(hit.point.as_vec3()))
                    .collect::<Vec<_>>(),
                hits.iter().map(|hit| Obj(hit.normal)).collect::<Vec<_>>(),
                hits.iter()
                    .map(|hit| f64::from(hit.distance))
                    .collect::<Vec<_>>(),
            )
        },
    )
}

fn sweep_sphere() -> NativeFn {
    node(
        "physics::sweep_sphere",
        "Sweep Sphere",
        "The first solid collider a sphere touches when its centre moves from `start` \
         to `end`: a thick raycast. `distance` is how far the centre gets, `point` \
         where it touches.",
    )
    .attr("outputs", "hit,object,point,normal,distance,surface")
    .params(["start", "end", "radius", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host,
         start: Obj<Vec3>,
         end: Obj<Vec3>,
         radius: f64,
         layers: String,
         ignore: Entity| {
            let line = end.0 - start.0;
            let hit = find(host, &layers, ignore, |physics, filter| {
                physics.sweep(&sphere(start.0, radius), line, line.length(), filter)
            });
            hit_outputs(hit, end.0, line.length().into())
        },
    )
}

fn overlap_sphere() -> NativeFn {
    node(
        "physics::overlap_sphere",
        "Overlap Sphere",
        "The objects with a solid collider in a sphere, each once.",
    )
    .attr("outputs", "objects")
    .params(["center", "radius", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, center: Obj<Vec3>, radius: f64, layers: String, ignore: Entity| {
            objects(find(host, &layers, ignore, |physics, filter| {
                physics.overlaps(&sphere(center.0, radius), filter)
            }))
        },
    )
}

fn overlap_box() -> NativeFn {
    node(
        "physics::overlap_box",
        "Overlap Box",
        "The objects with a solid collider in a box along the world's axes, each \
         once. `size` is its full size.",
    )
    .attr("outputs", "objects")
    .params(["center", "size", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, center: Obj<Vec3>, size: Obj<Vec3>, layers: String, ignore: Entity| {
            let half_extents = size.0 * 0.5;
            let shape = Placed::at(Shape::Box { half_extents }, center.0.as_dvec3());
            objects(find(host, &layers, ignore, |physics, filter| {
                physics.overlaps(&shape, filter)
            }))
        },
    )
}

fn in_trigger() -> NativeFn {
    node(
        "physics::in_trigger",
        "In Trigger",
        "The objects that are in a trigger collider of `object` now, each once: \
         those it heard `trigger_enter` of and no `trigger_exit` yet.",
    )
    .attr("outputs", "objects")
    .params(["object"])
    .side_effect_free()
    .build(|host: &mut Host, object: Entity| {
        world::of(host.world()).map_or_else(Vec::new, |physics| physics.inside(object))
    })
}

fn radial_impulse() -> NativeFn {
    node(
        "physics::radial_impulse",
        "Radial Impulse",
        "Push every dynamic body in a sphere away from its centre, as a blast does: \
         `impulse` newton-seconds at the centre, falling to none at `radius`. A \
         negative one pulls.",
    )
    .params(["center", "radius", "impulse", "layers", "ignore"])
    .build(
        |host: &mut Host,
         center: Obj<Vec3>,
         radius: f64,
         impulse: f64,
         layers: String,
         ignore: Entity| {
            if let Some(physics) = world::of(host.world()) {
                physics.blast(Blast {
                    center: center.0.as_dvec3(),
                    radius: radius as f32,
                    impulse: impulse as f32,
                    layers: physics.layers(&layers),
                    ignore: Some(ignore),
                });
            }
        },
    )
}

fn grid_of() -> NativeFn {
    node(
        "physics::grid_of",
        "Grid Of",
        "The object of the physics grid `object` is in: the one it is under, or else \
         the one whose box holds it. None when it is in none.",
    )
    .params(["object"])
    .side_effect_free()
    .build(|host: &mut Host, object: Entity| {
        components::grid_of(host.world(), object).unwrap_or(Entity::DANGLING)
    })
}

fn grid_at() -> NativeFn {
    node(
        "physics::grid_at",
        "Grid At",
        "The object of the physics grid whose box holds `point` (world). None when \
         no box does.",
    )
    .params(["point"])
    .side_effect_free()
    .build(|host: &mut Host, point: Obj<Vec3>| {
        components::grid_at(host.world(), point.0.as_dvec3(), None).unwrap_or(Entity::DANGLING)
    })
}

/// A node that says `point` in other axes: those of `grid`'s object, or the
/// world's. Without that object it says `point` as it is.
fn converted(name: &str, title: &str, doc: &str, convert: fn(&At, Vec3) -> Vec3) -> NativeFn {
    node(name, title, doc)
        .params(["grid", "point"])
        .side_effect_free()
        .build(move |host: &mut Host, grid: Entity, point: Obj<Vec3>| {
            let frame = components::frame_of_object(host.world(), grid);
            Obj(frame.map_or(point.0, |frame| convert(&frame, point.0)))
        })
}

fn to_grid() -> NativeFn {
    converted(
        "physics::to_grid",
        "To Grid",
        "Where `point` (world) is in the axes of the grid's object, metres from it.",
        |frame, point| {
            (frame.rotation.inverse().as_dquat() * (point.as_dvec3() - frame.position)).as_vec3()
        },
    )
}

fn from_grid() -> NativeFn {
    converted(
        "physics::from_grid",
        "From Grid",
        "Where in the world the `point` of the axes of the grid's object is.",
        |frame, point| (frame.position + frame.rotation.as_dquat() * point.as_dvec3()).as_vec3(),
    )
}

fn to_grid_direction() -> NativeFn {
    converted(
        "physics::to_grid_direction",
        "To Grid Direction",
        "The world direction `point` in the axes of the grid's object. A velocity \
         only turns: what the grid itself moves by is not taken off.",
        |frame, direction| frame.rotation.inverse() * direction,
    )
}

fn from_grid_direction() -> NativeFn {
    converted(
        "physics::from_grid_direction",
        "From Grid Direction",
        "The direction `point` of the grid's axes, in the world's.",
        |frame, direction| frame.rotation * direction,
    )
}
