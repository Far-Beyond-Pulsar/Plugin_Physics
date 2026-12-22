//! The `physics::` functions of scripts and Blueprints: rays, sweeps and
//! overlaps, and the blast. They ask the simulated scene of the running level
//! ([`physics_api::world`]); with none, nothing is found and nothing moves.
//!
//! `layers` names layers of the project's `.physlayers` table, separated by
//! commas; empty is every layer. `ignore` is an object to pass through,
//! usually the one that asks; none ignores nothing. Pushing one object is on
//! its `RigidBodyComponent`.

use glam::Vec3;
use physics_api::world::{self, Blast, Filter, Found, Hit, Physics, Placed, Ray, Shape};
use pulsar_scenedb::Entity;
use pulsar_script_vm::{Host, NativeBuilder, NativeFn, Obj};

/// What the plugin's root registers.
pub fn all() -> Vec<NativeFn> {
    vec![
        raycast(),
        raycast_all(),
        sweep_sphere(),
        overlap_sphere(),
        overlap_box(),
        radial_impulse(),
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
        ..Filter::on(physics.layers(layers))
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
