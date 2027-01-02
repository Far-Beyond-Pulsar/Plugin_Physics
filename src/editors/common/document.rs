//! The physics editors' document: [`ui_asset_editor::document`] with what is
//! the physics editors' own.

#![cfg_attr(test, expect(clippy::disallowed_methods))]

use ui_asset_editor::document::{Kind, Text};

use crate::assets::Asset;

pub use ui_asset_editor::document::Link;
#[cfg(test)]
pub use ui_asset_editor::document::Status;

/// The physics editors' [`Kind`] of every physics asset type.
pub struct Editors;

pub type Document<A> = ui_asset_editor::document::Document<Editors, A>;

impl<A: Asset> Kind<A> for Editors {
    const LOG_NAME: &'static str = "physics";
    const START_OVER: &'static str = "Physics.Edit.StartOver";

    fn shared_fields() -> &'static [&'static str] {
        A::SHARED_FIELDS
    }

    fn new_default() -> A {
        A::new_default()
    }

    fn parse(text: &str) -> Result<(A, Vec<String>), String> {
        A::parse(text)
    }

    fn to_text(asset: &A) -> String {
        asset.to_text()
    }

    fn shared_value(asset: &A) -> Option<serde_json::Value> {
        asset.shared_value()
    }

    fn from_shared(_current: &A, value: serde_json::Value) -> Result<A, String> {
        A::from_shared(value)
    }

    fn format() -> Option<(&'static str, u32)> {
        Some(("version", A::FORMAT_VERSION))
    }

    fn text(text: Text<'_>) -> String {
        match text {
            Text::NewDocument => super::super::labels::new_document(A::KIND),
            Text::Edit(label) => rust_i18n::t!(label).to_string(),
            Text::Save => rust_i18n::t!("Physics.Toolbar.Save").to_string(),
            Text::SaveTip => rust_i18n::t!("Physics.Toolbar.SaveTip").to_string(),
            Text::RevertTip => rust_i18n::t!("Physics.Toolbar.RevertTip").to_string(),
            Text::Undo => rust_i18n::t!("Physics.Toolbar.Undo").to_string(),
            Text::UndoNamed(name) => {
                rust_i18n::t!("Physics.Toolbar.UndoNamed", name = name).to_string()
            }
            Text::Redo => rust_i18n::t!("Physics.Toolbar.Redo").to_string(),
            Text::RedoNamed(name) => {
                rust_i18n::t!("Physics.Toolbar.RedoNamed", name = name).to_string()
            }
            Text::StatusUnreadable => rust_i18n::t!("Physics.Status.Unreadable").to_string(),
            Text::StatusSaveFailed => rust_i18n::t!("Physics.Status.SaveFailed").to_string(),
            Text::StatusUnsaved => rust_i18n::t!("Physics.Status.Unsaved").to_string(),
            Text::StatusNotOnDisk => rust_i18n::t!("Physics.Status.NotOnDisk").to_string(),
            Text::StatusReloaded => rust_i18n::t!("Physics.Status.Reloaded").to_string(),
            Text::StatusSaved => rust_i18n::t!("Physics.Status.Saved").to_string(),
            Text::BannerUnreadable(error) => {
                rust_i18n::t!("Physics.Banner.Unreadable", error = error).to_string()
            }
            Text::StartOver => rust_i18n::t!("Physics.Banner.StartOver").to_string(),
            Text::BannerSaveFailed(error) => {
                rust_i18n::t!("Physics.Banner.SaveFailed", error = error).to_string()
            }
            Text::BannerRepaired(notes) => {
                rust_i18n::t!("Physics.Banner.Repaired", notes = notes).to_string()
            }
            Text::Dismiss => rust_i18n::t!("Physics.Banner.Dismiss").to_string(),
            Text::BannerChangedOnDisk => rust_i18n::t!("Physics.Banner.ChangedOnDisk").to_string(),
            Text::KeepMine => rust_i18n::t!("Physics.Banner.KeepMine").to_string(),
            Text::LoadTheirs => rust_i18n::t!("Physics.Banner.LoadTheirs").to_string(),
            Text::CancelSave => rust_i18n::t!("Physics.Banner.CancelSave").to_string(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Document, Editors};
    use crate::assets::material::PhysicsMaterial;
    use ui_asset_editor::document::{record, replay};

    /// A document whose file has been read.
    fn open<A: crate::assets::Asset>(
        cx: &mut gpui::TestAppContext,
        path: std::path::PathBuf,
    ) -> gpui::Entity<Document<A>> {
        use gpui::AppContext as _;
        let doc = cx.new(|cx| Document::open(Some(path), cx));
        cx.run_until_parked();
        doc
    }

    #[gpui::test]
    fn a_missing_file_is_a_new_asset_and_a_broken_one_is_protected(cx: &mut gpui::TestAppContext) {
        let dir = std::env::temp_dir().join(format!("physics_doc_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        let missing = open::<PhysicsMaterial>(cx, dir.join("nope.physmat"));
        assert!(missing.read_with(cx, |d, _| d.unreadable().is_none()));
        missing.read_with(cx, |d, _| {
            assert_eq!(d.asset(), &PhysicsMaterial::default())
        });
        assert!(missing.read_with(cx, |d, _| d.can_save()));

        let broken_path = dir.join("broken.physmat");
        std::fs::write(&broken_path, "{ definitely not json").unwrap();
        let broken = open::<PhysicsMaterial>(cx, broken_path.clone());
        assert!(broken.read_with(cx, |d, _| d.unreadable().is_some()));
        assert!(
            !broken.read_with(cx, |d, _| d.can_save()),
            "must not overwrite a file it couldn't read"
        );
        assert_eq!(
            std::fs::read_to_string(&broken_path).unwrap(),
            "{ definitely not json"
        );

        let repaired = dir.join("repaired.physmat");
        std::fs::write(&repaired, r#"{ "friction": "oops", "density": 5 }"#).unwrap();
        let doc = open::<PhysicsMaterial>(cx, repaired);
        assert!(doc.read_with(cx, |d, _| d.unreadable().is_none()));
        assert_eq!(doc.read_with(cx, |d, _| d.load_notes().len()), 1);
        assert_eq!(doc.read_with(cx, |d, _| d.asset().density), 5.0);

        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn undo_keeps_what_others_changed() {
        let mut asset = PhysicsMaterial::default();
        let before = asset.clone();
        asset.friction = 0.9;
        let change = record::<Editors, _>(&before, &asset);
        // Someone else then edits another field.
        asset.density = 5.0;
        replay::<Editors, _>(&mut asset, &change, true);
        assert_eq!((asset.friction, asset.density), (before.friction, 5.0));
        replay::<Editors, _>(&mut asset, &change, false);
        assert_eq!((asset.friction, asset.density), (0.9, 5.0));
    }
}
