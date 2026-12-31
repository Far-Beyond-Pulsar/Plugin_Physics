use std::path::{Path, PathBuf};

use super::*;

/// A project with a skeletal mesh, Guard.skmesh, whose skeleton has the bones
/// `root` and, on it, `arm`.
pub(super) struct Guarded {
    pub project: PathBuf,
    pub mesh: SkeletalMeshId,
}

#[allow(clippy::disallowed_methods)]
pub(super) fn guarded(name: &str) -> Guarded {
    use skeletal_assets::assets::SkeletonAsset;
    use skeletal_assets::math::{Transform, Vec3};
    use skeletal_assets::skeleton::Bone;
    use skeletal_assets::skmesh::SkeletalMeshAsset;

    let project = std::env::temp_dir().join(format!("physics_{name}_{}", std::process::id()));
    std::fs::create_dir_all(&project).unwrap();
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
    let mesh = SkeletalMeshAsset::new(Some(skeleton.id.clone()));
    let text = skeleton.to_text();
    let skeleton_path = write(&project, "Guard.skeleton", text.as_bytes());
    let mesh_path = write(&project, "Guard.skmesh", &mesh.encode());
    let index = engine_fs::open_project_file_index(&project)
        .unwrap()
        .expect("a local index");
    for (kind, id, path) in [
        ("skeleton", skeleton.id.as_str(), skeleton_path),
        ("skmesh", mesh.id.as_str(), mesh_path),
    ] {
        index.record_typed_asset_id(kind, id, &path).unwrap();
    }
    Guarded {
        project,
        mesh: mesh.id,
    }
}

/// Write a file of `project`, whose index knows it from then on.
#[allow(clippy::disallowed_methods)]
pub(super) fn write(project: &Path, name: &str, bytes: &[u8]) -> PathBuf {
    let index = engine_fs::open_project_file_index(project)
        .unwrap()
        .expect("a local index");
    let path = project.join(name);
    std::fs::write(&path, bytes).unwrap();
    index.refresh_path(&path).unwrap();
    path
}

fn format(extension: &str) -> AssetFormat {
    let mut formats = formats("test").into_iter();
    formats.find(|it| it.extension == extension).unwrap()
}

/// A file of that type that is not on disk.
fn nowhere(extension: &str) -> AssetFile {
    let project = std::env::temp_dir().join("physics_formats_no_project");
    let relative = format!("physics/New.{extension}");
    AssetFile {
        path: project.join(&relative),
        project,
        relative,
    }
}

fn check(extension: &str, text: &str) -> Result<CheckedAsset, String> {
    (format(extension).check)(&nowhere(extension), text)
}

/// What stops `text` from being written.
fn refused(extension: &str, text: &str) -> String {
    match check(extension, text) {
        Err(reason) => reason,
        Ok(checked) => {
            assert!(!checked.works(), "not refused: {text}");
            format!("{} {}", checked.problems[0].at, checked.problems[0].message)
        }
    }
}

/// The door hinge example with `change` made to it.
fn rig_with(change: impl FnOnce(&mut Value)) -> String {
    let said: Value = serde_json::from_str(&describe::rig()).unwrap();
    let mut file = said["example"].clone();
    change(&mut file);
    file.to_string()
}

#[test]
fn the_example_of_every_description_can_be_written() {
    for format in formats("test") {
        let said: Value = serde_json::from_str(&(format.describe)()).unwrap();
        assert!(said["file"].is_object(), "{}", format.extension);
        let example = said["example"].to_string();
        let checked = check(format.extension, &example).unwrap();
        assert!(checked.works(), "{}: {:?}", format.extension, checked);
        let unknown: Vec<_> = (checked.problems.iter())
            .filter(|problem| problem.message.contains("no such field"))
            .collect();
        assert!(unknown.is_empty(), "{}: {unknown:?}", format.extension);
        // What is written checks the same.
        assert_eq!(
            check(format.extension, &checked.text).as_ref(),
            Ok(&checked)
        );
    }
}

/// The description names every field a file is saved with, and no other.
#[test]
fn the_descriptions_name_the_fields_of_the_files() {
    let keys = |value: &Value| {
        let mut keys: Vec<String> = value.as_object().unwrap().keys().cloned().collect();
        keys.sort();
        keys
    };
    let said = |text: String| serde_json::from_str::<Value>(&text).unwrap();
    let material = said(describe::material());
    assert_eq!(keys(&material["file"]), keys(&material["example"]));
    let layers = said(describe::layers());
    assert_eq!(keys(&layers["file"]), keys(&layers["example"]));
    let rig = said(describe::rig());
    assert_eq!(keys(&rig["file"]), keys(&rig["example"]));
    assert_eq!(keys(&rig["body"]), keys(&rig["body_defaults"]));
    assert_eq!(keys(&rig["joint"]), keys(&rig["joint_defaults"]));
}

#[test]
fn a_wrong_file_is_refused_with_the_reason() {
    for (extension, text, reason) in [
        ("physmat", "{ not json", "not valid JSON"),
        ("physmat", r#"{ "friction": -1 }"#, "0 or more"),
        ("physmat", r#"{ "friction": "slippery" }"#, "slippery"),
        ("physmat", r#"{ "friction": 1e40 }"#, "friction"),
        ("physmat", r#"{ "surface": "lava" }"#, "lava"),
        ("physmat", r#"{ "description": 5 }"#, "description"),
        ("physmat", r#"{ "version": 9 }"#, "newer"),
        ("physlayers", "{}", "layers"),
        ("physlayers", r#"{ "layers": [7] }"#, "layer 1"),
        ("physlayers", r#"{ "layers": [{ "name": "" }] }"#, "no name"),
        (
            "physlayers",
            r#"{ "layers": [{ "name": "A", "color": 5 }] }"#,
            "color",
        ),
        ("physlayers", r#"{ "version": 9, "layers": [] }"#, "newer"),
        ("physasset", "", "EOF"),
        ("physasset", r#"{ "version": 9, "bodies": 1 }"#, "newer"),
        ("physasset", r#"{ "bodies": [] }"#, "skeletal_mesh"),
        ("physasset", r#"{ "skeletal_mesh": "Guard" }"#, "UUID"),
    ] {
        let said = refused(extension, text);
        assert!(said.contains(reason), "{extension} {text}: {said}");
    }

    let shape = rig_with(|file| file["bodies"][0]["shape"] = "cone".into());
    let said = refused("physasset", &shape);
    assert!(said.contains("cone") && said.contains("line"), "{said}");
    let mass = rig_with(|file| file["bodies"][1]["mass"] = (-1).into());
    assert!(refused("physasset", &mass).contains("door"));
}

/// Everything the check returns is what a file can be read back as.
#[test]
fn a_number_a_file_cannot_hold_is_refused() {
    let far = rig_with(|file| file["bodies"][0]["center"][1] = 1e40.into());
    let said = refused("physasset", &far);
    assert!(said.starts_with("/bodies/0/center/1"), "{said}");
}

#[test]
fn unknown_fields_survive_or_the_file_is_refused() {
    let kept = |extension: &str, text: &str, at: &str| {
        let checked = check(extension, text).unwrap();
        assert!(checked.works(), "{checked:?}");
        let saved: Value = serde_json::from_str(&checked.text).unwrap();
        assert_eq!(saved.pointer(at), Some(&Value::from(3)), "{at}");
        let note = checked.problems.iter().find(|problem| problem.at == at);
        assert_eq!(note.unwrap().level, ProblemLevel::Note);
    };
    kept("physmat", r#"{ "friction": 0.5, "wear": 3 }"#, "/wear");
    let layers = r#"{ "layers": [{ "name": "Default", "wear": 3 }], "a/b": 3 }"#;
    kept("physlayers", layers, "/layers/0/wear");
    kept("physlayers", layers, "/a~1b");
    let rig = rig_with(|file| file["wear"] = 3.into());
    kept("physasset", &rig, "/wear");

    // A body and a joint keep no field they don't know.
    for list in ["bodies", "constraints"] {
        let text = rig_with(|file| file[list][0]["wear"] = 3.into());
        let said = refused("physasset", &text);
        assert!(said.starts_with(&format!("/{list}/0/wear")), "{said}");
    }
}

/// A field that holds its default is left out of the file. The tools see that it
/// is not a lost one by nonsense in it being refused.
#[test]
fn a_default_that_is_left_out_is_no_unknown_field() {
    for (extension, default, nonsense) in [
        (
            "physmat",
            r#"{ "surface": "default", "description": "" }"#,
            [r#"{ "surface": [1] }"#, r#"{ "description": [1] }"#],
        ),
        (
            "physlayers",
            r#"{ "layers": [{ "name": "Default", "color": null, "description": "" }] }"#,
            [
                r#"{ "layers": [{ "name": "Default", "color": [1] }] }"#,
                r#"{ "layers": [{ "name": "Default", "description": [1] }] }"#,
            ],
        ),
    ] {
        assert!(check(extension, default).unwrap().works());
        for text in nonsense {
            assert!(check(extension, text).is_err(), "{text}");
        }
    }
}

#[test]
fn problems_come_worst_first() {
    let text = r#"{ "friction": 3, "restitution": 0.99, "density": -1 }"#;
    let levels: Vec<_> = (check("physmat", text).unwrap().problems.iter())
        .map(|problem| problem.level)
        .collect();
    assert_eq!(
        levels,
        [
            ProblemLevel::Error,
            ProblemLevel::Warning,
            ProblemLevel::Note
        ]
    );
}

#[test]
#[allow(clippy::disallowed_methods)]
fn a_file_of_a_newer_version_is_not_written_over() {
    let project = std::env::temp_dir().join(format!("physics_newer_{}", std::process::id()));
    std::fs::create_dir_all(&project).unwrap();
    let at = AssetFile {
        path: project.join("Ice.physmat"),
        project: project.clone(),
        relative: "Ice.physmat".to_owned(),
    };
    let write = |text: &str| std::fs::write(Path::new(&at.path), text).unwrap();
    let ours = r#"{ "version": 1 }"#;
    write(ours);
    assert!(check_material(&at, ours).unwrap().works());
    write(r#"{ "version": 2 }"#);
    let checked = check_material(&at, ours).unwrap();
    assert!(!checked.works());
    assert!(checked.problems[0].message.contains("not written over"));
    let _ = std::fs::remove_dir_all(&project);
}

/// A game leaves out a body without a bone and a joint without a body, so
/// neither is written.
#[test]
#[allow(clippy::disallowed_methods)]
fn a_bone_that_is_not_there_is_refused_with_its_place() {
    let Guarded { project, mesh } = guarded("bones");
    let relative = "Guard.physasset".to_owned();
    let at = AssetFile {
        path: project.join(&relative),
        project: project.clone(),
        relative,
    };
    // Every error for bodies on `bodies` and one joint, with its place.
    let errors = |bodies: &[&str], joint: [&str; 2]| -> Vec<(String, String)> {
        let bodies: Vec<_> = (bodies.iter())
            .map(|bone| serde_json::json!({ "bone_id": bone }))
            .collect();
        let file = serde_json::json!({
            "skeletal_mesh": mesh,
            "bodies": bodies,
            "constraints": [{ "bone_id": joint[0], "connected_bone_id": joint[1] }],
        });
        let checked = check_rig(&at, &file.to_string()).unwrap();
        (checked.problems.into_iter())
            .filter(|problem| problem.level == ProblemLevel::Error)
            .map(|problem| (problem.at, problem.message))
            .collect()
    };
    let said = errors(&["root", "arm"], ["arm", "root"]);
    assert!(said.is_empty(), "{said:?}");

    let said = errors(&["root", "arm", "amr"], ["arm", "root"]);
    assert_eq!(said.len(), 1, "{said:?}");
    assert_eq!(said[0].0, "/bodies/2/bone_id");
    assert!(said[0].1.contains("no bone with the id \"amr\""));

    // The body of a joint's end is there, but its bone is not.
    let said = errors(&["root", "amr"], ["amr", "root"]);
    let places: Vec<_> = said.iter().map(|(at, _)| at.as_str()).collect();
    assert_eq!(places, ["/bodies/1/bone_id", "/constraints/0/bone_id"]);

    let said = errors(&["arm"], ["arm", "root"]);
    assert_eq!(said.len(), 1, "{said:?}");
    assert_eq!(said[0].0, "/constraints/0/connected_bone_id");
    assert!(said[0].1.contains("has no body"));
    let _ = std::fs::remove_dir_all(&project);
}

/// Which bodies there are is known without the skeleton; which bones are not.
#[test]
fn a_joint_without_a_body_is_refused_when_the_skeleton_cannot_be_read() {
    let text = rig_with(|file| {
        file["constraints"][0]["connected_bone_id"] = "nowhere".into();
    });
    let checked = check("physasset", &text).unwrap();
    let errors: Vec<_> = (checked.problems.iter())
        .filter(|problem| problem.level == ProblemLevel::Error)
        .map(|problem| problem.at.as_str())
        .collect();
    assert_eq!(errors, ["/constraints/0/connected_bone_id"]);
    let warned = |problem: &AssetProblem| {
        problem.level == ProblemLevel::Warning && problem.at == "/skeletal_mesh"
    };
    assert!(checked.problems.iter().any(warned));
}
