//! The document behind an editor: one asset file, its edit history and its
//! saved/unsaved state.
//!
//! Every view of the file (the panels of one editor, a second editor window)
//! shares one `Entity<Document<A>>`. It notifies only when the asset changes,
//! so panels can read it in `render` without rebuilding on unrelated events.
//!
//! Editing is snapshot based: an edit stores the asset as it was, and undo and
//! redo swap it with the current one. Assets here are a few kilobytes, so this
//! is simpler and safer than inverse commands. Consecutive edits that share a
//! merge key (a slider drag, typing in a field) collapse into one undo step.

use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::{Duration, Instant};

use gpui::*;
use plugin_editor_api::undo::lock;
use plugin_editor_api::{DocumentId, SharedHistory, UndoEntry, UndoService};
use ui::collab::{share_model, Change, ModelShare, SharedModel};
use ui::confirm::{ConfirmHost, Confirmation};
use ui::input::InputState;

use crate::assets::Asset;

/// What `before` to `after` changed, as saved.
fn record<A: Asset>(before: &A, after: &A) -> Change {
    let value = |asset: &A| -> serde_json::Value { asset.shared_value().unwrap_or_default() };
    Change::between(&value(before), &value(after))
}

/// Undo or redo `change` on the asset as it is now: fields others changed
/// since keep their values.
fn replay<A: Asset>(asset: &mut A, change: &Change, back: bool) {
    let now: serde_json::Value = asset.shared_value().unwrap_or_default();
    let next = if back {
        change.revert(&now)
    } else {
        change.redo(&now)
    };
    match A::from_shared(next) {
        Ok(replayed) => *asset = replayed,
        Err(error) => tracing::warn!("couldn't undo or redo: {error}"),
    }
}

/// One undoable change: the fields this person changed.
pub struct AssetEdit<A> {
    change: Change,
    kind: std::marker::PhantomData<fn() -> A>,
    label: &'static str,
    key: Option<&'static str>,
    /// How close together same-key edits must be to fold into this entry.
    window: Duration,
    /// When the latest edit folded into this entry happened.
    at: Instant,
}

/// Edits closer together than this, with the same key, are one gesture.
const MERGE_WINDOW: Duration = Duration::from_millis(900);

impl<A: Send + 'static> UndoEntry for AssetEdit<A> {
    fn label(&self) -> String {
        rust_i18n::t!(self.label).to_string()
    }

    /// Edits with the same key in quick succession fold into the earliest,
    /// which then undoes the whole run.
    fn merge(&mut self, next: &Self) -> bool {
        let same_gesture = self.key.is_some()
            && self.key == next.key
            && next.at.saturating_duration_since(self.at) < self.window;
        if same_gesture {
            self.at = next.at;
            self.change.merge(&next.change);
        }
        same_gesture
    }
}

/// How the last file operation went, for the status bar.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Status {
    Saved,
    Reverted,
    SaveFailed(String),
}

/// What a view needs to take part in shared editing of a document.
#[derive(Clone, Default)]
pub struct Link {
    share: Option<Rc<ModelShare>>,
    /// Changes whenever others' edits were taken into the document.
    pub revision: u64,
}

impl Link {
    /// Show others' carets in `input`, which edits the field called `name`.
    pub fn caret<T: 'static>(
        &self,
        input: &Entity<InputState>,
        name: &str,
        window: &mut Window,
        cx: &mut Context<T>,
    ) {
        if let Some(share) = &self.share {
            share.caret(input, name, window, cx);
        }
    }
}

impl<A: Asset> SharedModel for Document<A> {
    fn shared_file(&self, _cx: &App) -> Option<PathBuf> {
        self.path.clone().filter(|_| self.unreadable.is_none())
    }

    fn shared_snapshot(&self, _cx: &App) -> Option<serde_json::Value> {
        if self.unreadable.is_some() {
            return None;
        }
        self.asset.shared_value()
    }

    fn shared_apply(
        &mut self,
        model: serde_json::Value,
        _window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if self.unreadable.is_some() {
            return;
        }
        match A::from_shared(model) {
            Ok(asset) => {
                if asset == self.asset {
                    return;
                }
                self.asset = asset;
                self.remote_revision += 1;
                self.remote_dirty = true;
                self.status = None;
                cx.notify();
            }
            Err(error) => tracing::warn!("physics: couldn't take a shared change: {error}"),
        }
    }
}

pub struct Document<A: Asset> {
    path: Option<PathBuf>,
    asset: A,
    history: SharedHistory<AssetEdit<A>>,
    /// Things repaired while loading, shown once.
    load_notes: Vec<String>,
    /// Set when the file existed but couldn't be read as this asset. The file
    /// is left alone until the user chooses to start over.
    unreadable: Option<String>,
    status: Option<Status>,
    /// See [`AssetEdit::window`]. Tests widen it: the window is measured in
    /// real time, so a slow machine would otherwise split a drag into steps.
    merge_window: Duration,
    share: Option<Rc<ModelShare>>,
    /// Counts the times others' edits replaced the asset.
    remote_revision: u64,
    /// Others' edits are not in the undo history, but are not saved either.
    remote_dirty: bool,
}

impl<A: Asset> Document<A> {
    /// Take part in shared editing of this file.
    pub fn share(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.share = Some(Rc::new(share_model(A::SHARED_FIELDS, window, cx)));
    }

    pub fn link(&self) -> Link {
        Link {
            share: self.share.clone(),
            revision: self.remote_revision,
        }
    }

    /// A document for the file at `path`. A file that can't be read doesn't
    /// stop the editor opening: it shows the problem and refuses to save
    /// over it until [`Self::start_fresh`].
    pub fn open(path: Option<PathBuf>) -> Self {
        let mut doc = Self {
            path,
            asset: A::new_default(),
            history: Default::default(),
            load_notes: Vec::new(),
            unreadable: None,
            status: None,
            merge_window: MERGE_WINDOW,
            share: None,
            remote_revision: 0,
            remote_dirty: false,
        };
        doc.load_from_disk();
        doc
    }

    fn load_from_disk(&mut self) {
        let Some(path) = &self.path else { return };
        match engine_fs::virtual_fs::read_to_string(path) {
            Ok(text) => match A::parse(&text) {
                Ok((asset, notes)) => {
                    self.asset = asset;
                    self.load_notes = notes;
                    self.unreadable = None;
                }
                Err(error) => {
                    self.unreadable = Some(error);
                }
            },
            // A file that doesn't exist yet is a new asset.
            Err(_) if !engine_fs::virtual_fs::exists(path).unwrap_or(true) => {}
            Err(error) => self.unreadable = Some(error.to_string()),
        }
    }

    /// Make same-key edits fold together however far apart they are in real time.
    #[cfg(test)]
    pub(crate) fn merge_all_same_key_edits(&mut self) {
        self.merge_window = Duration::MAX;
    }

    // ── Reading ────────────────────────────────────────────────────────────

    pub fn asset(&self) -> &A {
        &self.asset
    }

    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    pub fn file_name(&self) -> String {
        self.path.as_ref().and_then(|p| p.file_stem()).map_or_else(
            || super::super::labels::new_document(A::KIND),
            |n| n.to_string_lossy().into_owned(),
        )
    }

    pub fn load_notes(&self) -> &[String] {
        &self.load_notes
    }

    pub fn dismiss_load_notes(&mut self, cx: &mut Context<Self>) {
        self.load_notes.clear();
        cx.notify();
    }

    pub fn unreadable(&self) -> Option<&str> {
        self.unreadable.as_deref()
    }

    pub fn status(&self) -> Option<&Status> {
        self.status.as_ref()
    }

    pub fn is_dirty(&self) -> bool {
        self.remote_dirty || lock(&self.history).is_dirty()
    }

    pub fn can_undo(&self) -> bool {
        lock(&self.history).can_undo()
    }

    pub fn can_redo(&self) -> bool {
        lock(&self.history).can_redo()
    }

    pub fn undo_label(&self) -> Option<String> {
        lock(&self.history).undo_label()
    }

    pub fn redo_label(&self) -> Option<String> {
        lock(&self.history).redo_label()
    }

    pub fn can_save(&self) -> bool {
        self.path.is_some() && self.unreadable.is_none()
    }

    /// Share this file's history with every other view of it.
    pub fn adopt_undo(&mut self, service: &UndoService) {
        if let Some(path) = &self.path {
            service.adopt(&DocumentId::for_path(path), &mut self.history);
        }
    }

    // ── Editing ────────────────────────────────────────────────────────────

    /// Change the asset with `change`. Does nothing, and records nothing,
    /// when the asset comes out the same.
    pub fn edit(
        &mut self,
        label: &'static str,
        merge_key: Option<&'static str>,
        cx: &mut Context<Self>,
        change: impl FnOnce(&mut A),
    ) {
        let before = self.asset.clone();
        change(&mut self.asset);
        if self.asset == before {
            return;
        }
        self.status = None;
        lock(&self.history).push(AssetEdit {
            change: record(&before, &self.asset),
            kind: Default::default(),
            label,
            key: merge_key,
            window: self.merge_window,
            at: Instant::now(),
        });
        cx.notify();
    }

    pub fn undo(&mut self, cx: &mut Context<Self>) {
        let history = self.history.clone();
        let asset = &mut self.asset;
        let done = lock(&history)
            .undo(|edit| {
                replay(asset, &edit.change, true);
                true
            })
            .is_some();
        if done {
            self.status = None;
            cx.notify();
        }
    }

    pub fn redo(&mut self, cx: &mut Context<Self>) {
        let history = self.history.clone();
        let asset = &mut self.asset;
        let done = lock(&history)
            .redo(|edit| {
                replay(asset, &edit.change, false);
                true
            })
            .is_some();
        if done {
            self.status = None;
            cx.notify();
        }
    }

    /// Replace the unreadable file's contents with a fresh asset (the user
    /// chose to give up on what was there).
    pub fn start_fresh(&mut self, cx: &mut Context<Self>) {
        self.unreadable = None;
        self.remote_dirty = false;
        self.asset = A::new_default();
        lock(&self.history).clear();
        // Differs from the (unreadable) file on disk, so it's unsaved.
        lock(&self.history).push(AssetEdit {
            change: Change::default(),
            kind: Default::default(),
            label: "Physics.Edit.StartOver",
            key: None,
            window: self.merge_window,
            at: Instant::now(),
        });
        cx.notify();
    }

    // ── Files ──────────────────────────────────────────────────────────────

    pub fn save(&mut self, cx: &mut Context<Self>) {
        let Some(path) = self.path.clone() else {
            return;
        };
        if self.unreadable.is_some() {
            return;
        }
        match engine_fs::virtual_fs::write_file(&path, self.asset.to_text().as_bytes()) {
            Ok(()) => {
                lock(&self.history).mark_saved();
                self.remote_dirty = false;
                self.status = Some(Status::Saved);
            }
            Err(error) => {
                tracing::error!("couldn't save {}: {error}", path.display());
                self.status = Some(Status::SaveFailed(error.to_string()));
            }
        }
        cx.notify();
    }

    /// [`Self::revert`], asking first when there are unsaved changes to lose.
    pub fn request_revert(
        &mut self,
        confirm: &ConfirmHost,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if !self.is_dirty() {
            self.revert(cx);
            return;
        }
        let what = Confirmation::discard_unsaved(&[self.file_name().into()]);
        confirm.ask(what, window, cx, |doc, _, cx| doc.revert(cx));
    }

    /// Throw away unsaved changes and read the file again.
    pub fn revert(&mut self, cx: &mut Context<Self>) {
        self.load_from_disk();
        lock(&self.history).clear();
        self.remote_dirty = false;
        self.status = Some(Status::Reverted);
        cx.notify();
    }
}

#[cfg(test)]
mod tests {
    // Explicit imports: `super::*` would pull in `gpui::*`, whose own `test`
    // macro shadows the built-in `#[test]` attribute.
    use super::{record, replay, AssetEdit, Document, Instant, MERGE_WINDOW};
    use crate::assets::material::PhysicsMaterial;
    use plugin_editor_api::undo::lock;
    use plugin_editor_api::SharedHistory;
    use std::time::Duration;

    /// The document logic without GPUI: the same operations on the pieces.
    #[test]
    fn edits_undo_and_merge_by_key() {
        let history: SharedHistory<AssetEdit<PhysicsMaterial>> = Default::default();
        let mut asset = PhysicsMaterial::default();

        let push = |asset: &mut PhysicsMaterial, key: Option<&'static str>, value: f32| {
            let before = asset.clone();
            asset.friction = value;
            lock(&history).push(AssetEdit {
                change: record(&before, asset),
                kind: Default::default(),
                label: "friction",
                key,
                window: MERGE_WINDOW,
                at: Instant::now(),
            });
        };
        push(&mut asset, Some("friction"), 0.5);
        push(&mut asset, Some("friction"), 0.6);
        push(&mut asset, Some("friction"), 0.7);
        assert_eq!(lock(&history).len(), 1, "a drag is one undo step");

        // A later gesture on the same field is its own step.
        std::thread::sleep(MERGE_WINDOW + Duration::from_millis(50));
        push(&mut asset, Some("friction"), 0.9);
        assert_eq!(lock(&history).len(), 2);
        lock(&history).undo(|edit| {
            replay(&mut asset, &edit.change, true);
            true
        });
        assert_eq!(asset.friction, 0.7);
        lock(&history).redo(|edit| {
            replay(&mut asset, &edit.change, false);
            true
        });
        lock(&history).undo(|edit| {
            replay(&mut asset, &edit.change, true);
            true
        });
        lock(&history).undo(|edit| {
            replay(&mut asset, &edit.change, true);
            true
        });
        assert_eq!(asset.friction, 0.4);
        lock(&history).redo(|edit| {
            replay(&mut asset, &edit.change, false);
            true
        });
        assert_eq!(asset.friction, 0.7);

        let undone = lock(&history).undo(|edit| {
            replay(&mut asset, &edit.change, true);
            true
        });
        assert!(undone.is_some());
        assert_eq!(
            asset.friction, 0.4,
            "undo restores the state before the drag"
        );
        let redone = lock(&history).redo(|edit| {
            replay(&mut asset, &edit.change, false);
            true
        });
        assert!(redone.is_some());
        assert_eq!(asset.friction, 0.7);
    }

    #[test]
    fn a_missing_file_is_a_new_asset_and_a_broken_one_is_protected() {
        let dir = std::env::temp_dir().join(format!("physics_doc_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        let missing = Document::<PhysicsMaterial>::open(Some(dir.join("nope.physmat")));
        assert!(missing.unreadable().is_none());
        assert_eq!(missing.asset(), &PhysicsMaterial::default());
        assert!(missing.can_save());

        let broken_path = dir.join("broken.physmat");
        std::fs::write(&broken_path, "{ definitely not json").unwrap();
        let broken = Document::<PhysicsMaterial>::open(Some(broken_path.clone()));
        assert!(broken.unreadable().is_some());
        assert!(
            !broken.can_save(),
            "must not overwrite a file it couldn't read"
        );
        assert_eq!(
            std::fs::read_to_string(&broken_path).unwrap(),
            "{ definitely not json"
        );

        let repaired = dir.join("repaired.physmat");
        std::fs::write(&repaired, r#"{ "friction": "oops", "density": 5 }"#).unwrap();
        let doc = Document::<PhysicsMaterial>::open(Some(repaired));
        assert!(doc.unreadable().is_none());
        assert_eq!(doc.load_notes().len(), 1);
        assert_eq!(doc.asset().density, 5.0);

        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn undo_keeps_what_others_changed() {
        let mut asset = PhysicsMaterial::default();
        let before = asset.clone();
        asset.friction = 0.9;
        let change = record(&before, &asset);
        // Someone else then edits another field.
        asset.density = 5.0;
        replay(&mut asset, &change, true);
        assert_eq!((asset.friction, asset.density), (before.friction, 5.0));
        replay(&mut asset, &change, false);
        assert_eq!((asset.friction, asset.density), (0.9, 5.0));
    }
}
