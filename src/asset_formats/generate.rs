//! The tool that makes a skeletal physics asset from a skeleton, as the
//! Generate button of its editor does.
//!
//! It answers with the file and writes nothing: the editor's asset file tools
//! do that, as for every other file.

use std::path::{Component, Path};

use physics_api::SkeletalPhysicsAsset;
use plugin_editor_api::{AiToolDefinition, AiToolEffect, AssetFile, PluginError, ProblemLevel};
use serde_json::{json, Value};
use skeletal_assets::ids::SkeletalMeshId;
use skeletal_assets::skmesh::SkeletalMeshAsset;

use crate::assets::rig::{generate, load_skeleton_for_mesh};
use crate::assets::Asset;
use crate::file_types::SKELETAL_PHYSICS_EXT;

/// The tool's name.
pub const TOOL: &str = "skeletal_physics_generate";

pub fn ai_tools() -> Vec<AiToolDefinition> {
    let description = "Make the bodies and joints of a skeletal physics asset (.physasset) from \
        its mesh's skeleton, as Generate in its editor does: a capsule on each bone, hung on its \
        parent by a ball joint with limits. Answers with the whole file and changes nothing. \
        To keep it, give `file` to asset_write as the whole content, with the \
        revision from asset_read; it replaces the bodies and joints that are there. The file has \
        to exist by then: make a new one with create_file_of_type. Change a few places \
        afterwards with the `parts` of asset_write.";
    let schema = json!({
        "type": "object",
        "properties": {
            "path": {
                "type": "string",
                "description": "The .physasset in the project it is for, such as \
                    \"physics/Guard.physasset\". It need not exist yet.",
            },
            "mesh": {
                "type": "string",
                "description": "The skeletal mesh: its .skmesh in the project, or its id. \
                    Default: the one the file at path names.",
            },
        },
        "required": ["path"],
    });
    vec![AiToolDefinition::new(TOOL, description, schema)
        .with_category("physics")
        .with_effect(AiToolEffect::ReadOnly)]
}

pub fn capabilities_for_file(file: &Path) -> Vec<String> {
    let ours = file
        .extension()
        .is_some_and(|it| it.eq_ignore_ascii_case(SKELETAL_PHYSICS_EXT));
    ours.then(|| TOOL.to_owned()).into_iter().collect()
}

pub fn execute_ai_tool(tool: &str, args: &Value) -> Result<Value, PluginError> {
    let run = || {
        if tool != TOOL {
            return Err(format!("the physics plugin has no tool `{tool}`"));
        }
        let text = |key: &str| match args.get(key) {
            None | Some(Value::Null) => Ok(None),
            Some(Value::String(text)) => Ok(Some(text.as_str())),
            Some(other) => Err(format!("`{key}` should be a string, found {other}")),
        };
        let path = text("path")?.ok_or("`path` is missing")?;
        let project = engine_state::get_project_path().ok_or("No project is open")?;
        answer(Path::new(&project), path, text("mesh")?)
    };
    run().map_err(|message| PluginError::Other { message })
}

/// The file of `project` at `path`, which has to end in `.extension`.
fn file(project: &Path, path: &str, extension: &str) -> Result<AssetFile, String> {
    let relative = path.replace('\\', "/");
    let own = Path::new(&relative);
    let inside = own
        .components()
        .all(|part| matches!(part, Component::Normal(_)));
    let right = own
        .extension()
        .is_some_and(|it| it.eq_ignore_ascii_case(extension));
    if !inside || !right {
        return Err(format!(
            "'{path}' is not a path in the project that ends in .{extension}"
        ));
    }
    Ok(AssetFile {
        project: project.to_path_buf(),
        path: project.join(own),
        relative,
    })
}

/// The mesh `named` by its id or its file.
fn mesh_id(project: &Path, named: &str) -> Result<SkeletalMeshId, String> {
    if let Some(id) = SkeletalMeshId::parse(named) {
        return Ok(id);
    }
    let mesh = file(project, named, "skmesh")?;
    let bytes = engine_fs::virtual_fs::read_file(&mesh.path).map_err(|error| error.to_string())?;
    SkeletalMeshAsset::peek_id(&bytes).ok_or(format!("{named} is not a skeletal mesh"))
}

fn answer(project: &Path, path: &str, mesh: Option<&str>) -> Result<Value, String> {
    let at = file(project, path, SKELETAL_PHYSICS_EXT)?;
    let held = if engine_fs::virtual_fs::is_file(&at.path) {
        let text =
            engine_fs::virtual_fs::read_to_string(&at.path).map_err(|error| error.to_string())?;
        let (asset, _) = SkeletalPhysicsAsset::parse(&text)
            .map_err(|error| format!("{} cannot be read: {error}", at.relative))?;
        Some(asset)
    } else {
        None
    };
    let mesh = match (mesh, &held) {
        (Some(named), _) => mesh_id(project, named)?,
        (None, Some(held)) => held.skeletal_mesh.clone(),
        (None, None) => {
            return Err(format!(
                "{} does not exist yet, so name the skeletal mesh in `mesh`",
                at.relative
            ))
        }
    };
    let (_, skeleton) = load_skeleton_for_mesh(&at.project, &mesh)?;

    let mut asset = held.unwrap_or_else(SkeletalPhysicsAsset::new_default);
    generate(&mut asset, mesh, &skeleton.skeleton());
    let checked = super::check_rig(&at, &asset.to_text())?;
    let problems: Vec<Value> = checked
        .problems
        .iter()
        .map(|problem| {
            let level = match problem.level {
                ProblemLevel::Error => "error",
                ProblemLevel::Warning => "warning",
                ProblemLevel::Note => "note",
            };
            json!({ "level": level, "at": problem.at, "message": problem.message })
        })
        .collect();
    let made: Value = serde_json::from_str(&checked.text).map_err(|error| error.to_string())?;
    Ok(json!({
        "path": at.relative,
        "written": false,
        "bodies": asset.bodies.len(),
        "joints": asset.constraints.len(),
        "problems": problems,
        "file": made,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_call_says_what_is_missing_or_not_in_the_project() {
        let project = std::env::temp_dir().join("physics_generate_no_project");
        let refused = |path: &str, mesh| answer(&project, path, mesh).unwrap_err();
        assert!(refused("physics/New.physasset", None).contains("`mesh`"));
        for path in ["../New.physasset", "/New.physasset", "New.physmat"] {
            assert!(
                refused(path, None).contains("not a path in the project"),
                "{path}"
            );
        }
        assert!(refused("New.physasset", Some("Guard.fbx")).contains(".skmesh"));

        let error = execute_ai_tool(TOOL, &json!({ "path": 5 })).unwrap_err();
        assert!(error.to_string().contains("`path`"), "{error}");
        assert!(execute_ai_tool("another", &json!({})).is_err());
    }

    /// The bodies and joints of a mesh's skeleton, for a file that is there and
    /// for one that is not, with nothing written.
    #[test]
    #[allow(clippy::disallowed_methods)]
    fn a_rig_is_made_from_the_skeleton_of_a_mesh() {
        use skeletal_assets::assets::SkeletonAsset;
        use skeletal_assets::math::{Transform, Vec3};
        use skeletal_assets::skeleton::{Bone, Skeleton};

        let project = std::env::temp_dir().join(format!("physics_generate_{}", std::process::id()));
        std::fs::create_dir_all(&project).unwrap();
        let index = engine_fs::open_project_file_index(&project)
            .unwrap()
            .expect("a local index");
        let write = |name: &str, bytes: &[u8]| {
            let path = project.join(name);
            std::fs::write(&path, bytes).unwrap();
            index.refresh_path(&path).unwrap();
            path
        };
        let bone = |id: &str, parent: Option<&str>| Bone {
            id: id.into(),
            name: id.into(),
            parent: parent.map(str::to_string),
            bind_transform: Transform {
                translation: Vec3::new(0.0, 1.0, 0.0),
                ..Transform::IDENTITY
            },
        };
        let skeleton = SkeletonAsset::new(Skeleton {
            bones: vec![bone("root", None), bone("arm", Some("root"))],
        });
        let path = write("Guard.skeleton", skeleton.to_text().as_bytes());
        index
            .record_typed_asset_id("skeleton", skeleton.id.as_str(), &path)
            .unwrap();
        let mesh = SkeletalMeshAsset::new(Some(skeleton.id.clone()));
        let path = write("Guard.skmesh", &mesh.encode());
        index
            .record_typed_asset_id("skmesh", mesh.id.as_str(), &path)
            .unwrap();

        let made = answer(&project, "Guard.physasset", Some("Guard.skmesh")).unwrap();
        assert_eq!((&made["bodies"], &made["joints"]), (&json!(2), &json!(1)));
        assert_eq!(made["file"]["skeletal_mesh"], json!(mesh.id));
        assert_eq!(made["file"]["bodies"][1]["bone_id"], json!("arm"));
        assert_eq!(made["problems"], json!([]));
        assert!(!project.join("Guard.physasset").exists());

        // The file's own mesh, and its fields this version doesn't know.
        let held = json!({ "skeletal_mesh": mesh.id, "bodies": [], "wear": 3 });
        write("Guard.physasset", held.to_string().as_bytes());
        let made = answer(&project, "Guard.physasset", None).unwrap();
        assert_eq!(made["bodies"], json!(2));
        assert_eq!(made["file"]["wear"], json!(3));
        // A second asset of one mesh is worth a word.
        let made = answer(&project, "Other.physasset", Some(mesh.id.as_str())).unwrap();
        assert_eq!(made["problems"][0]["level"], json!("warning"));
        let _ = std::fs::remove_dir_all(&project);
    }

    #[test]
    fn the_tool_only_reads_and_is_offered_for_its_files() {
        let tools = ai_tools();
        assert_eq!(tools[0].effect, Some(AiToolEffect::ReadOnly));
        assert_eq!(
            capabilities_for_file(Path::new("a/B.physasset")),
            [tools[0].name.as_str()]
        );
        assert!(capabilities_for_file(Path::new("a/B.physmat")).is_empty());
    }
}
