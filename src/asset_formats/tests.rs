use std::path::Path;

use super::*;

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
