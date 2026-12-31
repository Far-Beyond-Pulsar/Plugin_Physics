//! How the three files are laid out, for a reader that has never seen one:
//! made from the asset models' tables and defaults.

use physics_api::{
    SkeletalBody, SkeletalConstraint, SkeletalJointKind, SkeletalMotion, SkeletalShape,
};
use serde::Serialize;
use serde_json::{json, Map, Value};

use crate::assets::layers::{self, CollisionLayers, MAX_LAYERS};
use crate::assets::material::{self, CombineRule, PhysicsMaterial, SurfaceType};
use crate::assets::{rig, Asset};

/// `value` as a file has it: a 32-bit number by its shortest name.
fn plain(value: &impl Serialize) -> Value {
    let text = serde_json::to_string(value).unwrap_or_default();
    serde_json::from_str(&text).unwrap_or_default()
}

/// The example file of the plugin's folder at `path`.
fn example(path: &str) -> Value {
    let file = crate::examples::FILES.iter().find(|file| file.path == path);
    file.and_then(|file| serde_json::from_slice(file.bytes).ok())
        .unwrap_or_default()
}

pub fn material() -> String {
    let default = PhysicsMaterial::default();
    let rules: Map<String, Value> = CombineRule::ALL
        .iter()
        .map(|rule| (rule.id().to_owned(), json!(rule.description())))
        .collect();
    let presets: Vec<Value> = material::PRESETS
        .iter()
        .map(|preset| {
            json!({
                "name": preset.name,
                "friction": plain(&preset.friction),
                "restitution": plain(&preset.restitution),
                "density": plain(&preset.density),
                "surface": preset.surface.id(),
            })
        })
        .collect();
    json!({
        "file": {
            "version": { "type": "whole number", "always": material::SCHEMA_VERSION },
            "friction": {
                "type": "number",
                "range": "0 or more; real surfaces rarely exceed 1.5",
                "default": plain(&default.friction),
                "help": "Friction coefficient: 0 is ice, about 1 is rubber on asphalt",
            },
            "restitution": {
                "type": "number",
                "range": "0 to 1; above 1 each bounce adds energy",
                "default": plain(&default.restitution),
                "help": "Bounciness: the fraction of its speed a body keeps after an impact",
            },
            "friction_combine": {
                "type": "a combine rule",
                "default": default.friction_combine.id(),
                "help": "How friction combines with the other surface's",
            },
            "restitution_combine": {
                "type": "a combine rule",
                "default": default.restitution_combine.id(),
                "help": "How restitution combines with the other surface's",
            },
            "density": {
                "type": "number",
                "unit": "kg/m³",
                "range": "more than 0; water is 1000",
                "default": plain(&default.density),
                "help": "Gives a body its mass when its own mass is 0",
            },
            "surface": {
                "type": "text",
                "one_of": SurfaceType::ALL.map(SurfaceType::id),
                "default": default.surface.id(),
                "help": "What it is made of, for footsteps, impact sounds and effects",
            },
            "description": { "type": "text", "default": "", "help": "Notes" },
        },
        "combine_rules": {
            "rules": rules,
            "when_two_differ": format!(
                "The later one in this order is used: {}",
                CombineRule::ALL.map(CombineRule::id).join(", ")
            ),
        },
        "starting_points": presets,
        "example": example("examples/materials/rubber.physmat"),
    })
    .to_string()
}

pub fn layers() -> String {
    // Debris falls on the ground and does not hinder the player.
    let mut table = CollisionLayers::default();
    table.add(Some("Player"));
    table.add(Some("Debris"));
    table.set_pair(1, 2, false);
    let example: Value = serde_json::from_str(&table.to_text()).unwrap_or_default();
    json!({
        "file": {
            "version": { "type": "whole number", "always": layers::SCHEMA_VERSION },
            "layers": {
                "type": "list of layers",
                "range": format!("at most {MAX_LAYERS}"),
                "help": "A layer's place in the list is its bit in the collision masks, so a new \
                         layer goes at the end. Keep one named \"Default\": what names no layer, \
                         or one that is not in the list, is on it",
            },
        },
        "layer": {
            "name": {
                "type": "text",
                "help": "Unique, whatever the case. Colliders name their layer by it",
            },
            "collides_with": {
                "type": "list of layer names",
                "default": [],
                "help": "Two layers collide only when each lists the other. A layer that lists \
                         itself collides with its own kind",
            },
            "color": {
                "type": "text",
                "form": "#rrggbb",
                "help": "Optional: its color in the editor",
            },
            "description": { "type": "text", "default": "", "help": "Notes" },
        },
        "use": "The project's Physics settings name the one file that is in use, as Collision \
                Layers. Without it everything collides with everything.",
        "example": example,
    })
    .to_string()
}

/// The names of `choices` in the file, each with what it means.
fn choices<T: Serialize + Copy>(choices: &[T], help: fn(T) -> &'static str) -> Value {
    let named = choices.iter().map(|choice| {
        let id = plain(choice).as_str().unwrap_or_default().to_owned();
        (id, json!(help(*choice)))
    });
    Value::Object(named.collect())
}

fn motion_help(motion: SkeletalMotion) -> &'static str {
    match motion {
        SkeletalMotion::Dynamic => "The simulation moves it",
        SkeletalMotion::Kinematic => "Follows the animation and pushes what it meets",
        SkeletalMotion::Fixed => "Stays where it is",
    }
}

fn shape_help(shape: SkeletalShape) -> &'static str {
    match shape {
        SkeletalShape::Box => "dimensions: half the width, half the height, half the depth",
        SkeletalShape::Sphere => "dimensions: radius, not used, not used",
        SkeletalShape::Capsule => {
            "dimensions: radius, half the height without the round ends, not used; along Y"
        }
        SkeletalShape::Cylinder => "dimensions: radius, half the height, not used; along Y",
    }
}

fn joint_help(kind: SkeletalJointKind) -> &'static str {
    match kind {
        SkeletalJointKind::Fixed => "Holds the two bones as one",
        SkeletalJointKind::Hinge => "Turns about axis",
        SkeletalJointKind::BallSocket => "Turns every way",
    }
}

pub fn rig() -> String {
    let motions = [
        SkeletalMotion::Dynamic,
        SkeletalMotion::Kinematic,
        SkeletalMotion::Fixed,
    ];
    let shapes = [
        SkeletalShape::Box,
        SkeletalShape::Sphere,
        SkeletalShape::Capsule,
        SkeletalShape::Cylinder,
    ];
    let joints = [
        SkeletalJointKind::Fixed,
        SkeletalJointKind::Hinge,
        SkeletalJointKind::BallSocket,
    ];
    json!({
        "file": {
            "version": { "type": "whole number", "always": rig::SCHEMA_VERSION },
            "skeletal_mesh": {
                "type": "the id of a skeletal mesh (.skmesh): a UUID in lower case, with hyphens",
                "required": true,
            },
            "bodies": { "type": "list of bodies", "help": "At most one for each bone" },
            "constraints": {
                "type": "list of joints",
                "help": "Each joins two bones that both have a body in this file",
            },
        },
        "body": {
            "bone_id": { "type": "a bone's id in the mesh's skeleton", "required": true },
            "motion": { "one_of": choices(&motions, motion_help) },
            "mass": { "type": "number", "unit": "kg", "range": "0 or more" },
            "shape": { "one_of": choices(&shapes, shape_help) },
            "center": {
                "type": "[x, y, z]",
                "unit": "m",
                "help": "The middle of the shape, from the bone along its axes",
            },
            "dimensions": {
                "type": "[a, b, c]",
                "unit": "m",
                "range": "0 or more",
                "help": "What each is depends on the shape",
            },
        },
        "body_defaults": plain(&SkeletalBody::default()),
        "joint": {
            "bone_id": { "type": "the bone that hangs", "required": true },
            "connected_bone_id": {
                "type": "the bone it hangs on, usually its parent",
                "required": true,
            },
            "kind": { "one_of": choices(&joints, joint_help) },
            "anchor": {
                "type": "[x, y, z]",
                "unit": "m",
                "help": "Where the joint holds bone_id's bone, from its origin along its axes",
            },
            "connected_anchor": {
                "type": "[x, y, z]",
                "unit": "m",
                "help": "Where the joint holds the other bone, from its origin along its axes. A \
                         bone hangs where it rests with anchor at zero and its place on its \
                         parent here",
            },
            "axis": { "type": "[x, y, z]", "help": "What a hinge turns about" },
            "limits_enabled": { "type": "true or false" },
            "limits_degrees": {
                "type": "[lowest, highest]",
                "unit": "degrees",
                "help": "How far a hinge turns, or a ball joint about each axis",
            },
        },
        "joint_defaults": plain(&SkeletalConstraint::default()),
        "start_from": format!(
            "{} makes the bodies and joints of a mesh's whole skeleton, with the bones' ids",
            super::generate::TOOL
        ),
        "example": example("examples/skeletal_physics/door_hinge.physasset"),
    })
    .to_string()
}
