//! Renders the real editors headlessly and drives them.
//!
//! Each test builds an editor in a test window, draws it, makes edits through
//! the shared document (as the panels' controls do), and draws again after
//! every step. That runs every panel's `render` against real state, which is
//! where re-entrant entity borrows and bad indices would show up.

use std::path::PathBuf;

use gpui::{TestAppContext, VisualTestContext};
use ui::dock::Panel;

use crate::assets::layers::CollisionLayers;
use crate::assets::material::{PhysicsMaterial, PRESETS};
use crate::editors::common::document::Status;
use crate::editors::layers::LayersEditor;
use crate::editors::material::MaterialEditor;
use crate::editors::rig::RigEditor;

fn temp_file(name: &str, content: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("physics_editor_ui_{}_{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(name);
    std::fs::write(&path, content).unwrap();
    path
}

/// A few frames: docks size themselves over the first couple.
fn draw(cx: &mut VisualTestContext) {
    for _ in 0..3 {
        cx.run_until_parked();
        cx.update(|window, cx| window.draw(cx).clear());
        // Let timed UI work finish (a checkbox's toggle animation holds its
        // state until its timer fires), so nothing is pending when the test
        // ends.
        cx.executor()
            .advance_clock(std::time::Duration::from_secs(1));
    }
    cx.run_until_parked();
}

#[gpui::test]
fn the_material_editor_renders_edits_undoes_and_saves(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file(
        "rubber.physmat",
        r#"{ "friction": 0.9, "surface": "rubber" }"#,
    );
    let (editor, cx) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path.clone(), None, window, cx));
    draw(cx);

    let doc = editor.update(cx, |e, _| e.doc.clone());
    // Merging is measured in real time, so on a slow machine the drag below
    // could split into several undo steps; pin it open for a stable test.
    doc.update(cx, |d, _| d.merge_all_same_key_edits());
    let unsaved = |editor: &gpui::Entity<MaterialEditor>, cx: &mut VisualTestContext| {
        editor.read_with(cx, |e, cx| e.tab_unsaved(cx))
    };
    assert_eq!(
        editor.read_with(cx, |e, cx| e.tab_name(cx)).as_deref(),
        Some("rubber")
    );
    assert_eq!(
        editor.read_with(cx, |e, cx| e.panel_file_path(cx)),
        Some(path.clone())
    );
    assert!(!unsaved(&editor, cx), "a freshly opened file is clean");

    // Edit through the document, the way the controls do.
    let ice = PRESETS.iter().find(|p| p.name == "Ice").unwrap();
    doc.update(cx, |d, cx| {
        d.edit("Apply preset", None, cx, |m| {
            m.friction = ice.friction;
            m.restitution = ice.restitution;
        })
    });
    draw(cx);
    assert!(unsaved(&editor, cx));
    assert_eq!(doc.read_with(cx, |d, _| d.asset().friction), 0.03);

    // A burst of slider-style edits is one undo step.
    for i in 1..=6 {
        doc.update(cx, |d, cx| {
            d.edit("Change friction", Some("friction"), cx, |m| {
                m.friction = 0.1 * i as f32
            })
        });
        draw(cx);
    }
    doc.update(cx, |d, cx| d.undo(cx));
    draw(cx);
    assert_eq!(
        doc.read_with(cx, |d, _| d.asset().friction),
        0.03,
        "one undo reverts the whole drag"
    );
    doc.update(cx, |d, cx| d.redo(cx));
    draw(cx);
    assert!((doc.read_with(cx, |d, _| d.asset().friction) - 0.6).abs() < 1e-5);

    doc.update(cx, |d, cx| d.undo(cx));
    doc.update(cx, |d, cx| d.undo(cx));
    draw(cx);
    assert!(
        !unsaved(&editor, cx),
        "undoing everything returns to the saved state"
    );
    assert_eq!(doc.read_with(cx, |d, _| d.asset().friction), 0.9);

    // Save and read it back.
    doc.update(cx, |d, cx| {
        d.edit("Change density", None, cx, |m| m.density = 2500.0)
    });
    doc.update(cx, |d, cx| d.save(cx));
    ui_common::document_io::wait_for_writes();
    draw(cx);
    assert!(!unsaved(&editor, cx));
    assert_eq!(
        doc.read_with(cx, |d, _| d.status().cloned()),
        Some(Status::Saved)
    );
    let (saved, _) =
        <PhysicsMaterial as crate::assets::Asset>::parse(&std::fs::read_to_string(&path).unwrap())
            .unwrap();
    assert_eq!(saved.density, 2500.0);
    assert_eq!(saved.friction, 0.9);

    // Out-of-range values render with their validation messages.
    doc.update(cx, |d, cx| {
        d.edit("Break it", None, cx, |m| {
            m.friction = -2.0;
            m.restitution = 3.0;
            m.density = 0.0;
        })
    });
    draw(cx);
    // The edit keeps friction at 0 or more and restitution at 2 or less; what
    // is left out of range shows its messages.
    let messages = doc.read_with(cx, |d, _| {
        d.asset()
            .validate()
            .into_iter()
            .map(|issue| issue.message)
            .collect::<Vec<_>>()
    });
    assert!(
        messages.iter().any(|m| m.contains("adds energy")),
        "{messages:?}"
    );
    assert!(
        messages
            .iter()
            .any(|m| m.contains("Density must be greater than 0")),
        "{messages:?}"
    );
    doc.update(cx, |d, cx| d.revert(cx));
    draw(cx);
    assert_eq!(
        doc.read_with(cx, |d, _| d.asset().density),
        2500.0,
        "revert reloads the file"
    );
}

#[gpui::test]
fn an_unreadable_material_is_protected_until_the_user_starts_over(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file("broken.physmat", "{ this is not json");
    let (editor, cx) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path.clone(), None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());

    assert!(doc.read_with(cx, |d, _| d.unreadable().is_some()));
    doc.update(cx, |d, cx| d.save(cx));
    assert_eq!(
        std::fs::read_to_string(&path).unwrap(),
        "{ this is not json",
        "save must not clobber it"
    );

    doc.update(cx, |d, cx| d.start_fresh(cx));
    draw(cx);
    assert!(doc.read_with(cx, |d, _| d.unreadable().is_none()));
    assert!(editor.read_with(cx, |e, cx| e.tab_unsaved(cx)));
    doc.update(cx, |d, cx| d.save(cx));
    ui_common::document_io::wait_for_writes();
    assert!(std::fs::read_to_string(&path).unwrap().contains("friction"));
}

#[gpui::test]
fn a_material_with_repaired_values_shows_what_was_changed(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file(
        "odd.physmat",
        r#"{ "friction": "high", "friction_combine": "sum" }"#,
    );
    let (editor, cx) = cx.add_window_view(|window, cx| MaterialEditor::new(path, None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());
    assert_eq!(doc.read_with(cx, |d, _| d.load_notes().len()), 2);
    doc.update(cx, |d, cx| d.dismiss_load_notes(cx));
    draw(cx);
    assert!(doc.read_with(cx, |d, _| d.load_notes().is_empty()));
}

#[gpui::test]
fn the_layers_editor_renders_and_every_edit_redraws_cleanly(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file(
        "world.physlayers",
        r#"{ "layers": [ { "name": "Default", "collides_with": ["Default"] } ] }"#,
    );
    let (editor, cx) =
        cx.add_window_view(|window, cx| LayersEditor::new(path.clone(), None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());
    let len = |doc: &gpui::Entity<_>, cx: &mut VisualTestContext| {
        doc.read_with(
            cx,
            |d: &crate::editors::common::document::Document<CollisionLayers>, _| d.asset().len(),
        )
    };
    assert_eq!(
        editor.read_with(cx, |e, cx| e.tab_name(cx)).as_deref(),
        Some("world")
    );

    // Grow the set, flip pairs, break a pairing, reorder, duplicate, remove.
    for name in ["Player", "Enemy", "Projectile", "Trigger"] {
        doc.update(cx, |d, cx| {
            d.edit("Add layer", None, cx, |s| {
                let _ = s.add(Some(name));
            })
        });
        draw(cx);
    }
    assert_eq!(len(&doc, cx), 5);
    doc.update(cx, |d, cx| {
        d.edit("Toggle", None, cx, |s| s.toggle_pair(1, 2))
    });
    draw(cx);
    doc.update(cx, |d, cx| {
        d.edit("Break a pair", None, cx, |s| {
            s.layers[3].collides_with.clear()
        })
    });
    draw(cx);
    assert!(doc.read_with(cx, |d, _| d
        .asset()
        .validate()
        .iter()
        .any(|i| i.message.contains("doesn't list it back"))));

    doc.update(cx, |d, cx| d.edit("Move", None, cx, |s| s.move_layer(4, 0)));
    doc.update(cx, |d, cx| {
        d.edit("Duplicate", None, cx, |s| {
            let _ = s.duplicate(2);
        })
    });
    draw(cx);
    assert_eq!(len(&doc, cx), 6);

    doc.update(cx, |d, cx| {
        d.edit("Fix", None, cx, |s| {
            for issue in s.validate() {
                if let Some(fix) = issue.fix {
                    s.apply_fix(&fix);
                }
            }
        })
    });
    draw(cx);

    // Undo all the way back, then redo: every intermediate state must render.
    for _ in 0..16 {
        doc.update(cx, |d, cx| d.undo(cx));
        draw(cx);
    }
    assert_eq!(len(&doc, cx), 1, "undo returns to the file as opened");
    assert!(!editor.read_with(cx, |e, cx| e.tab_unsaved(cx)));
    for _ in 0..16 {
        doc.update(cx, |d, cx| d.redo(cx));
        draw(cx);
    }
    assert_eq!(len(&doc, cx), 6);

    // The empty set has its own states in every panel.
    doc.update(cx, |d, cx| d.edit("Empty", None, cx, |s| s.layers.clear()));
    draw(cx);
    doc.update(cx, |d, cx| d.save(cx));
    ui_common::document_io::wait_for_writes();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("\"layers\": []"), "{text}");
}

#[gpui::test]
fn a_one_sided_pair_and_a_full_set_render_with_their_warnings(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file(
        "full.physlayers",
        r#"{ "layers": [ { "name": "Default", "collides_with": ["Default"] } ] }"#,
    );
    let (editor, cx) = cx.add_window_view(|window, cx| LayersEditor::new(path, None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());

    // All 32 layers: the matrix, graph and masks at their largest.
    doc.update(cx, |d, cx| {
        d.edit("Fill", None, cx, |s| while s.add(None).is_some() {})
    });
    draw(cx);
    assert_eq!(doc.read_with(cx, |d, _| d.asset().len()), 32);
    doc.update(cx, |d, cx| {
        d.edit("One-sided", None, cx, |s| {
            s.layers[31].collides_with.clear();
            s.layers[0].collides_with.push("Layer 31".to_string());
        })
    });
    draw(cx);
}

#[gpui::test]
fn a_layers_file_with_problems_opens_and_reports_them(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file(
        "messy.physlayers",
        r#"{ "layers": [ { "name": "A", "collides_with": ["A", "Ghost", "A"] }, { "name": "a" }, 7 ] }"#,
    );
    let (editor, cx) = cx.add_window_view(|window, cx| LayersEditor::new(path, None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());
    assert!(
        !doc.read_with(cx, |d, _| d.load_notes().is_empty()),
        "the skipped entry is reported"
    );
    assert!(doc.read_with(cx, |d, _| d
        .asset()
        .validate()
        .iter()
        .any(|i| i.fix.is_some())));
}

#[gpui::test]
fn reverting_unsaved_edits_asks_first(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file("ask.physmat", r#"{ "friction": 0.9 }"#);
    let (editor, cx) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path.clone(), None, window, cx));
    draw(cx);
    let (doc, confirm) = editor.update(cx, |e, _| (e.doc.clone(), e.confirm.clone()));
    let revert = |cx: &mut VisualTestContext| {
        cx.update(|window, cx| doc.update(cx, |d, cx| d.request_revert(&confirm, window, cx)));
        draw(cx);
    };

    // Nothing to lose: no question.
    revert(cx);
    assert!(!cx.update(|_, cx| confirm.is_open(cx)));

    doc.update(cx, |d, cx| {
        d.edit("Change friction", None, cx, |m| m.friction = 0.2)
    });
    revert(cx);
    assert!(cx.update(|_, cx| confirm.is_open(cx)));
    assert_eq!(doc.read_with(cx, |d, _| d.asset().friction), 0.2);

    cx.simulate_keystrokes("escape");
    draw(cx);
    assert!(
        doc.read_with(cx, |d, _| d.is_dirty()),
        "cancel keeps the edit"
    );

    revert(cx);
    cx.simulate_keystrokes("enter");
    draw(cx);
    assert!(!doc.read_with(cx, |d, _| d.is_dirty()));
    assert_eq!(doc.read_with(cx, |d, _| d.asset().friction), 0.9);
}

#[gpui::test]
fn generated_bodies_never_replace_an_edit_made_meanwhile(cx: &mut TestAppContext) {
    cx.update(ui::init);
    let path = temp_file("dummy.physasset", "{}");
    let (editor, cx) =
        cx.add_window_view(|window, cx| RigEditor::new(path.clone(), None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());

    let asked_for = doc.read_with(cx, |d, _| d.asset().clone());
    doc.update(cx, |d, cx| {
        d.edit("Physics.Edit.ChangeShape", None, cx, |a| a.version = 2)
    });
    assert!(!editor.update(cx, |e, cx| e.replace_bodies(
        &asked_for,
        |a| a.version = 9,
        cx
    )));
    assert_eq!(doc.read_with(cx, |d, _| d.asset().version), 2);

    let asked_for = doc.read_with(cx, |d, _| d.asset().clone());
    assert!(editor.update(cx, |e, cx| e.replace_bodies(
        &asked_for,
        |a| a.version = 9,
        cx
    )));
    assert_eq!(doc.read_with(cx, |d, _| d.asset().version), 9);
}

/// The asset file tools' way into an open editor: they see the file, and
/// what they write is one undo step that is saved.
#[gpui::test]
fn an_assistants_write_to_an_open_file_is_one_undo_step(cx: &mut TestAppContext) {
    use crate::assets::Asset as _;
    use plugin_editor_api::OpenAssetState;

    cx.update(ui::init);
    let path = temp_file("open.physmat", r#"{ "friction": 0.9 }"#);
    let format = crate::asset_formats::formats("test")
        .into_iter()
        .find(|format| format.extension == "physmat")
        .unwrap();
    let tools = format.editor.unwrap();
    assert_eq!(cx.update(|cx| (tools.look)(&path, cx)), None, "not open");

    let (editor, cx) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path.clone(), None, window, cx));
    draw(cx);
    let doc = editor.update(cx, |e, _| e.doc.clone());
    let look = |cx: &mut VisualTestContext| {
        let Some(OpenAssetState::Ready { text, saved, .. }) =
            cx.update(|_, cx| (tools.look)(&path, cx))
        else {
            panic!("the open file is not ready");
        };
        (PhysicsMaterial::parse(&text).unwrap().0, saved)
    };
    let (before, saved) = look(cx);
    assert_eq!((before.friction, saved), (0.9, true));

    let written = r#"{ "friction": 0.1, "density": 7.0, "surface": "ice", "wear": 3 }"#;
    cx.update(|_, cx| (tools.replace)(&path, written, cx))
        .unwrap();
    assert!(!look(cx).1, "not saved before the file has it");
    ui_common::document_io::wait_for_writes();
    draw(cx);
    let (after, saved) = look(cx);
    assert_eq!((after.friction, after.density, saved), (0.1, 7.0, true));
    let on_disk = std::fs::read_to_string(&path).unwrap();
    assert_eq!(PhysicsMaterial::parse(&on_disk).unwrap().0, after);
    assert!(on_disk.contains("wear"));

    doc.update(cx, |d, cx| d.undo(cx));
    draw(cx);
    assert_eq!(look(cx), (before, false), "one undo takes all of it back");
    assert!(!doc.read_with(cx, |d, _| d.can_undo()));
}

/// The tools take a file that is open and saved, and does not check as what its
/// editor holds, for one that another program changed. A file that was repaired
/// when it was opened is not that: the editor has something to save.
#[gpui::test]
fn a_repaired_file_is_not_saved_until_it_is_written(cx: &mut TestAppContext) {
    use plugin_editor_api::{AssetFile, AssetFormat, OpenAssetState};

    /// Whether the tools are told that it is saved, once that is seen to be true.
    fn saved(format: &AssetFormat, path: &std::path::Path, cx: &mut VisualTestContext) -> bool {
        let look = format.editor.unwrap().look;
        let Some(OpenAssetState::Ready { text, saved, .. }) = cx.update(|_, cx| look(path, cx))
        else {
            panic!("{} is not ready", path.display());
        };
        let file = AssetFile {
            project: path.parent().unwrap().to_path_buf(),
            path: path.to_path_buf(),
            relative: path.file_name().unwrap().to_string_lossy().into_owned(),
        };
        // What the tools compare (`ui_mcp`, `asset_tools::store::says_the_same`).
        let on_disk = std::fs::read_to_string(path).unwrap();
        let as_saved = |text: &str| (format.check)(&file, text).map(|checked| checked.text);
        let held = as_saved(&text).expect("what the editor holds is sound");
        let same = as_saved(&on_disk).is_ok_and(|on_disk| on_disk == held);
        assert_eq!(saved, same, "{}: {on_disk}", path.display());
        saved
    }

    cx.update(ui::init);
    let [material, layers, _] = crate::asset_formats::formats("test");

    let path = temp_file("fixed.physmat", r#"{ "friction": "oops", "density": 5 }"#);
    let (editor, view) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path.clone(), None, window, cx));
    draw(view);
    let doc = editor.update(view, |e, _| e.doc.clone());
    assert!(!saved(&material, &path, view));
    // The person has nothing to lose, and dismissing the notice saves nothing.
    assert!(!doc.read_with(view, |d, _| d.is_dirty()));
    doc.update(view, |d, cx| d.dismiss_load_notes(cx));
    assert!(!saved(&material, &path, view));
    // Save has something to write, although nothing was edited.
    doc.update(view, |d, cx| d.save(cx));
    ui_common::document_io::wait_for_writes();
    draw(view);
    assert!(saved(&material, &path, view));

    let path = temp_file(
        "fixed.physlayers",
        r#"{ "layers": [{ "name": "Default", "collides_with": ["Default"] }, 7] }"#,
    );
    let (editor, view) =
        cx.add_window_view(|window, cx| LayersEditor::new(path.clone(), None, window, cx));
    draw(view);
    assert!(!saved(&layers, &path, view));
    // Repaired by hand on disk, and read again.
    std::fs::write(&path, r#"{ "layers": [{ "name": "Default" }] }"#).unwrap();
    let doc = editor.update(view, |e, _| e.doc.clone());
    doc.update(view, |d, cx| d.revert(cx));
    draw(view);
    assert!(saved(&layers, &path, view));
}

/// Every editor announces its file, and one that could not be read is kept.
#[gpui::test]
fn the_tools_find_the_file_of_every_editor(cx: &mut TestAppContext) {
    use plugin_editor_api::OpenAssetState;

    cx.update(ui::init);
    let [material, layers, rig] =
        crate::asset_formats::formats("test").map(|it| it.editor.unwrap());
    let broken = temp_file("broken.physmat", "{ not json");
    let table = temp_file(
        "open.physlayers",
        r#"{ "layers": [{ "name": "Default" }] }"#,
    );
    let bones = temp_file("open.physasset", "{}");

    let (_material, cx) =
        cx.add_window_view(|window, cx| MaterialEditor::new(broken.clone(), None, window, cx));
    draw(cx);
    let state = cx.update(|_, cx| (material.look)(&broken, cx));
    assert!(matches!(state, Some(OpenAssetState::Unreadable(_))));
    assert!(cx
        .update(|_, cx| (material.replace)(&broken, "{}", cx))
        .is_err());
    assert_eq!(std::fs::read_to_string(&broken).unwrap(), "{ not json");

    let (_layers, cx) =
        cx.add_window_view(|window, cx| LayersEditor::new(table.clone(), None, window, cx));
    draw(cx);
    let state = cx.update(|_, cx| (layers.look)(&table, cx));
    assert!(matches!(state, Some(OpenAssetState::Ready { .. })));

    let (_rig, cx) =
        cx.add_window_view(|window, cx| RigEditor::new(bones.clone(), None, window, cx));
    draw(cx);
    let state = cx.update(|_, cx| (rig.look)(&bones, cx));
    assert!(matches!(state, Some(OpenAssetState::Ready { .. })));
}

/// What an editor shows outside its panels follows the document as well. In
/// the rig editor that is everything, also when the mesh stays the same.
#[gpui::test]
fn every_editor_redraws_when_its_document_changes(cx: &mut TestAppContext) {
    use std::cell::Cell;
    use std::rc::Rc;

    fn watch<E: 'static>(editor: &gpui::Entity<E>, cx: &mut VisualTestContext) -> Rc<Cell<usize>> {
        let count = Rc::new(Cell::new(0));
        let seen = count.clone();
        cx.update(|_, cx| {
            cx.observe(editor, move |_, _| seen.set(seen.get() + 1))
                .detach()
        });
        count
    }

    cx.update(ui::init);
    let path = temp_file("redraw.physmat", "{}");
    let (editor, view) =
        cx.add_window_view(|window, cx| MaterialEditor::new(path, None, window, cx));
    draw(view);
    let count = watch(&editor, view);
    let doc = editor.update(view, |e, _| e.doc.clone());
    doc.update(view, |d, cx| d.edit("Edit", None, cx, |m| m.density = 5.0));
    view.run_until_parked();
    assert!(count.get() > 0, "the material editor");

    let path = temp_file("redraw.physlayers", r#"{ "layers": [] }"#);
    let (editor, view) = cx.add_window_view(|window, cx| LayersEditor::new(path, None, window, cx));
    draw(view);
    let count = watch(&editor, view);
    let doc = editor.update(view, |e, _| e.doc.clone());
    doc.update(view, |d, cx| {
        d.edit("Edit", None, cx, |s| {
            let _ = s.add(None);
        })
    });
    view.run_until_parked();
    assert!(count.get() > 0, "the layers editor");

    let path = temp_file("redraw.physasset", "{}");
    let (editor, view) = cx.add_window_view(|window, cx| RigEditor::new(path, None, window, cx));
    draw(view);
    let count = watch(&editor, view);
    let doc = editor.update(view, |e, _| e.doc.clone());
    doc.update(view, |d, cx| d.edit("Edit", None, cx, |a| a.version = 2));
    view.run_until_parked();
    assert!(count.get() > 0, "the rig editor");
}
