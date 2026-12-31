//! The three asset types as an assistant reads, checks and writes them
//! (`plugin_editor_api::AssetFormat`), and what makes a skeletal physics asset
//! from a skeleton ([`generate`]).
//!
//! Parsing and validation are the asset models' own (`crate::assets`). An
//! editor repairs a wrong value and tells the person; here nobody looks on, so
//! a value that would be replaced or lost is refused.

mod describe;
pub mod generate;

use physics_api::SkeletalPhysicsAsset;
use plugin_editor_api::{
    strip_verbatim, AssetEditor, AssetFile, AssetFormat, AssetProblem, CheckedAsset, DocumentId,
    ProblemLevel,
};
use serde_json::{Map, Value};
use skeletal_assets::ids::SkeletalMeshId;
use skeletal_assets::skeleton::Skeleton;

use crate::assets::layers::CollisionLayers;
use crate::assets::material::PhysicsMaterial;
use crate::assets::rig::{load_skeleton_for_mesh, physics_assets_for_mesh};
use crate::assets::{rig, Asset, Issue, Severity};
use crate::editors::common::document::Document;
use crate::file_types::{COLLISION_LAYERS_EXT, PHYSICS_MATERIAL_EXT, SKELETAL_PHYSICS_EXT};

/// The formats this plugin adds.
pub fn formats(origin: &'static str) -> [AssetFormat; 3] {
    [
        AssetFormat {
            origin,
            extension: PHYSICS_MATERIAL_EXT,
            title: "Physics Material",
            summary: "How a surface slides, bounces and weighs: the friction, restitution and \
                      density of the colliders that name it.",
            describe: describe::material,
            check: check_material,
            editor: Some(AssetEditor::of::<Document<PhysicsMaterial>>()),
        },
        AssetFormat {
            origin,
            extension: COLLISION_LAYERS_EXT,
            title: "Collision Layers",
            summary: "The project's named collision layers and which of them collide.",
            describe: describe::layers,
            check: check_layers,
            editor: Some(AssetEditor::of::<Document<CollisionLayers>>()),
        },
        AssetFormat {
            origin,
            extension: SKELETAL_PHYSICS_EXT,
            title: "Skeletal Physics Asset",
            summary: "The rigid bodies and joints on the bones of one skeletal mesh, for \
                      ragdolls and physical animation.",
            describe: describe::rig,
            check: check_rig,
            editor: Some(AssetEditor::of::<Document<SkeletalPhysicsAsset>>()),
        },
    ]
}

// ── Checks ─────────────────────────────────────────────────────────────────

fn problem(level: ProblemLevel, at: impl Into<String>, message: impl Into<String>) -> AssetProblem {
    AssetProblem {
        level,
        at: at.into(),
        message: message.into(),
    }
}

fn issues<F>(found: Vec<Issue<F>>) -> impl Iterator<Item = AssetProblem> {
    found.into_iter().map(|issue| {
        let level = match issue.severity {
            Severity::Error => ProblemLevel::Error,
            Severity::Warning => ProblemLevel::Warning,
            Severity::Info => ProblemLevel::Note,
        };
        problem(level, issue.subject, issue.message)
    })
}

/// Refuse a text the parser had to repair. As an `Err` and not a problem: the
/// tools tell a field that is read from one that is ignored by whether nonsense
/// in it is taken.
fn unrepaired(notes: Vec<String>) -> Result<(), String> {
    if notes.is_empty() {
        return Ok(());
    }
    let notes = notes.join("; ");
    Err(format!(
        "It can only be read by replacing what is wrong in it: {notes}"
    ))
}

/// The JSON pointer to `key` in what `at` points to.
fn pointer(at: &str, key: &str) -> String {
    format!("{at}/{}", key.replace('~', "~0").replace('/', "~1"))
}

/// The fields in `extra`, which the object at `at` keeps without knowing them.
fn unknown<'a>(
    at: &'a str,
    extra: &'a Map<String, Value>,
) -> impl Iterator<Item = AssetProblem> + 'a {
    extra.keys().map(move |key| {
        problem(
            ProblemLevel::Note,
            pointer(at, key),
            "This version has no such field. It is kept and does nothing.",
        )
    })
}

/// The format version in `text`, when it is above the one `A` knows.
fn newer<A: Asset>(text: &str) -> Option<u64> {
    let file: Value = serde_json::from_str(text).ok()?;
    let version = file.get("version")?.as_u64()?;
    (version > u64::from(A::FORMAT_VERSION)).then_some(version)
}

/// `asset` as it is saved, with `problems` and whether a newer version of the
/// plugin wrote `text` or the file it would replace, worst first.
fn checked<A: Asset>(
    at: &AssetFile,
    text: &str,
    asset: &A,
    mut problems: Vec<AssetProblem>,
) -> CheckedAsset {
    let on_disk = || newer::<A>(&engine_fs::virtual_fs::read_to_string(&at.path).ok()?);
    let known = A::FORMAT_VERSION;
    let version = if let Some(version) = newer::<A>(text) {
        // In place of the asset's own word on it, which an editor goes on after.
        problems.retain(|problem| problem.at != "version");
        Some(format!(
            "Format version {version} is newer than this editor supports ({known})."
        ))
    } else {
        on_disk().map(|version| {
            format!(
                "A newer version of the plugin wrote the file in the project (format {version}; \
                 this one writes {known}). It is not written over."
            )
        })
    };
    problems.extend(version.map(|said| problem(ProblemLevel::Error, "/version", said)));
    problems.sort_by_key(|problem| problem.level);
    CheckedAsset {
        text: asset.to_text(),
        problems,
    }
}

fn check_material(at: &AssetFile, text: &str) -> Result<CheckedAsset, String> {
    let (material, notes) = PhysicsMaterial::parse(text)?;
    unrepaired(notes)?;
    let problems = issues(material.validate())
        .chain(unknown("", &material.extra))
        .collect();
    Ok(checked(at, text, &material, problems))
}

fn check_layers(at: &AssetFile, text: &str) -> Result<CheckedAsset, String> {
    let (table, notes) = CollisionLayers::parse(text)?;
    unrepaired(notes)?;
    let mut problems: Vec<_> = issues(table.validate())
        .chain(unknown("", &table.extra))
        .collect();
    for (index, layer) in table.layers.iter().enumerate() {
        problems.extend(unknown(&format!("/layers/{index}"), &layer.extra));
    }
    Ok(checked(at, text, &table, problems))
}

fn check_rig(at: &AssetFile, text: &str) -> Result<CheckedAsset, String> {
    let (asset, notes) = SkeletalPhysicsAsset::parse(text).map_err(|error| {
        if newer::<SkeletalPhysicsAsset>(text).is_some() {
            return error;
        }
        // The same reason, with its line and column.
        let placed = serde_json::from_str::<SkeletalPhysicsAsset>(text).err();
        placed.map_or(error, |placed| placed.to_string())
    })?;
    let given: Value = serde_json::from_str(text).map_err(|error| error.to_string())?;
    let mut lost = Vec::new();
    find_lost(&given, &file_value(&asset), "", &mut lost);
    if !lost.is_empty() {
        return Err(lost.join("; "));
    }

    // All it repairs is a version of 0, which loses nothing.
    let notes = notes.into_iter();
    let mut problems: Vec<_> = notes
        .map(|note| problem(ProblemLevel::Note, "/version", note))
        .chain(issues(rig::validate(&asset)))
        .chain(unknown("", &asset.extra))
        .collect();
    let (wrong, skeleton) = match mesh_skeleton(at, &given, &asset.skeletal_mesh) {
        Ok(skeleton) => (shared_mesh(at, &asset.skeletal_mesh), Some(skeleton)),
        Err(wrong) => (Some(wrong), None),
    };
    problems.extend(wrong);
    problems.extend(missing_bones(&asset, skeleton.as_ref()));
    Ok(checked(at, text, &asset, problems))
}

fn file_value(asset: &impl Asset) -> Value {
    serde_json::from_str(&asset.to_text()).unwrap_or_default()
}

/// Say what of `given` is not in `kept`, the same file as it would be saved: a
/// body and a joint keep no field they don't know.
fn find_lost(given: &Value, kept: &Value, at: &str, lost: &mut Vec<String>) {
    match (given, kept) {
        (Value::Object(given), Value::Object(kept)) => {
            for (key, value) in given {
                let at = pointer(at, key);
                match kept.get(key) {
                    Some(kept) => find_lost(value, kept, &at, lost),
                    None => lost.push(format!(
                        "{at}: this version has no such field, and saving the file would lose it"
                    )),
                }
            }
        }
        (Value::Array(given), Value::Array(kept)) => {
            for (index, (given, kept)) in given.iter().zip(kept).enumerate() {
                find_lost(given, kept, &format!("{at}/{index}"), lost);
            }
        }
        (Value::Number(number), Value::Null) => {
            lost.push(format!("{at}: {number} is too large a number"));
        }
        _ => {}
    }
}

fn mesh_problem(level: ProblemLevel, message: impl Into<String>) -> AssetProblem {
    problem(level, "/skeletal_mesh", message)
}

/// The skeleton of the mesh the asset is for, or what is wrong with the mesh.
fn mesh_skeleton(
    at: &AssetFile,
    given: &Value,
    mesh: &SkeletalMeshId,
) -> Result<Skeleton, AssetProblem> {
    // Without one the asset gets a random id, another each time it is read.
    if given.get("skeletal_mesh").is_none() {
        let message = "Name the skeletal mesh this is for, by its id.";
        return Err(mesh_problem(ProblemLevel::Error, message));
    }
    if SkeletalMeshId::parse(mesh.as_str()).as_ref() != Some(mesh) {
        let message = "This is not the id of a skeletal mesh: a UUID in lower case, with hyphens.";
        return Err(mesh_problem(ProblemLevel::Error, message));
    }
    // Looked up from the project: the file itself may not exist yet.
    match load_skeleton_for_mesh(&at.project, mesh) {
        Ok((_, skeleton)) => Ok(skeleton.skeleton()),
        Err(error) => {
            let message = format!(
                "The mesh's skeleton could not be read, so whether it has these bones is not \
                 known: {error}"
            );
            Err(mesh_problem(ProblemLevel::Warning, message))
        }
    }
}

/// The bodies and joints a game would leave out without a word: a body needs a
/// bone of the skeleton, and a joint needs a body at both ends. Without a
/// skeleton only the second is known.
fn missing_bones(asset: &SkeletalPhysicsAsset, skeleton: Option<&Skeleton>) -> Vec<AssetProblem> {
    let unknown = |bone: &str| skeleton.is_some_and(|skeleton| skeleton.bone(bone).is_none());
    let no_bone = |bone: &str| format!("The mesh's skeleton has no bone with the id \"{bone}\".");
    let mut problems = Vec::new();
    for (index, body) in asset.bodies.iter().enumerate() {
        // An empty id has a problem of its own (`rig::validate`).
        let bone = body.bone_id.as_str();
        if !bone.trim().is_empty() && unknown(bone) {
            let message = format!("{} The game would leave this body out.", no_bone(bone));
            let at = format!("/bodies/{index}/bone_id");
            problems.push(problem(ProblemLevel::Error, at, message));
        }
    }
    for (index, joint) in asset.constraints.iter().enumerate() {
        for (field, bone) in [
            ("bone_id", joint.bone_id.as_str()),
            ("connected_bone_id", joint.connected_bone_id.as_str()),
        ] {
            let why = if unknown(bone) {
                no_bone(bone)
            } else if !asset.bodies.iter().any(|body| body.bone_id == bone) {
                format!("The bone \"{bone}\" has no body.")
            } else {
                continue;
            };
            let message = format!("{why} The game would leave this joint out.");
            let at = format!("/constraints/{index}/{field}");
            problems.push(problem(ProblemLevel::Error, at, message));
        }
    }
    problems
}

/// Whether another asset is for the same mesh.
fn shared_mesh(at: &AssetFile, mesh: &SkeletalMeshId) -> Option<AssetProblem> {
    let same = DocumentId::for_path(&at.path);
    let others = match physics_assets_for_mesh(&at.project, mesh) {
        Ok(others) => others,
        Err(error) => {
            let message = format!("Could not look for other assets of this mesh: {error}");
            return Some(mesh_problem(ProblemLevel::Warning, message));
        }
    };
    let others: Vec<String> = others
        .iter()
        .filter(|other| DocumentId::for_path(other) != same)
        .map(|other| {
            let other = strip_verbatim(other.clone());
            let project = strip_verbatim(at.project.clone());
            let other = other.strip_prefix(&project).unwrap_or(&other);
            other.to_string_lossy().replace('\\', "/")
        })
        .collect();
    if others.is_empty() {
        return None;
    }
    let message = format!(
        "Other physics assets are for the same mesh, so which one it uses is not certain: {}",
        others.join(", ")
    );
    Some(mesh_problem(ProblemLevel::Warning, message))
}

#[cfg(test)]
mod tests;
