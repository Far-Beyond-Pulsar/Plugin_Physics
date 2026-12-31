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
use ui_common::document_io;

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
    /// Changes whenever the document took something its own controls did not
    /// make, such as others' edits.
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
        self.path
            .clone()
            .filter(|_| self.unreadable.is_none() && !self.unread)
    }

    fn shared_snapshot(&self, _cx: &App) -> Option<serde_json::Value> {
        if self.unreadable.is_some() || self.unread {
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
        if self.unreadable.is_some() || self.unread {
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
    /// What was read had to be repaired, and the file does not have it yet.
    repaired: bool,
    /// Set when the file existed but couldn't be read as this asset. The file
    /// is left alone until the user chooses to start over.
    unreadable: Option<String>,
    status: Option<Status>,
    /// The running read of the file; dropping it skips it. While there is
    /// one, nothing edits or saves the document.
    loading: Option<Task<()>>,
    /// The file has not been read yet, so the document does not hold it.
    unread: bool,
    /// See [`AssetEdit::window`]. Tests widen it: the window is measured in
    /// real time, so a slow machine would otherwise split a drag into steps.
    merge_window: Duration,
    share: Option<Rc<ModelShare>>,
    /// Counts the times something other than this editor's own controls
    /// replaced the asset: others' edits, a read of the file, undo and redo,
    /// [`Self::replace`].
    remote_revision: u64,
    /// Others' edits are not in the undo history, but are not saved either.
    remote_dirty: bool,
}

impl<A: Asset> Document<A> {
    /// Draw the view `cx` is for again whenever `doc` changes. Every view that
    /// shows a document calls this: a docked panel keeps what it drew last, and
    /// one that only reads the document in `render` can go on showing it.
    pub fn redraw_with<V: 'static>(doc: &Entity<Self>, cx: &mut Context<V>) {
        cx.observe(doc, |_, _, cx| cx.notify()).detach();
    }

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
    ///
    /// The file is read off the UI thread: until then the document is loading
    /// ([`Self::is_loading`]).
    pub fn open(path: Option<PathBuf>, cx: &mut Context<Self>) -> Self {
        let mut doc = Self {
            path,
            asset: A::new_default(),
            history: Default::default(),
            load_notes: Vec::new(),
            repaired: false,
            unreadable: None,
            status: None,
            loading: None,
            unread: false,
            merge_window: MERGE_WINDOW,
            share: None,
            remote_revision: 0,
            remote_dirty: false,
        };
        if doc.path.is_some() {
            doc.unread = true;
            doc.load(false, cx);
        }
        doc
    }

    /// Read the file, off the UI thread, and take what it holds; `reverting`
    /// also drops the history. A later read replaces one still running.
    fn load(&mut self, reverting: bool, cx: &mut Context<Self>) {
        let Some(path) = self.path.clone() else {
            self.loaded(FileRead::Missing, reverting, cx);
            return;
        };
        self.loading = Some(document_io::read(
            cx,
            &path,
            read_file::<A>,
            move |doc, read, cx| doc.loaded(read, reverting, cx),
        ));
        cx.notify();
    }

    fn loaded(&mut self, read: FileRead<A>, reverting: bool, cx: &mut Context<Self>) {
        self.loading = None;
        self.unread = false;
        match read {
            FileRead::Asset(asset, notes) => {
                self.asset = asset;
                self.repaired = !notes.is_empty();
                self.load_notes = notes;
                self.unreadable = None;
            }
            FileRead::Missing => {}
            FileRead::Unreadable(error) => self.unreadable = Some(error),
        }
        if reverting {
            lock(&self.history).clear();
            self.remote_dirty = false;
            self.status = Some(Status::Reverted);
        }
        // Text boxes show what was read, as they do others' edits.
        self.remote_revision += 1;
        cx.notify();
    }

    /// Whether the file is being read.
    pub fn is_loading(&self) -> bool {
        self.loading.is_some()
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

    /// Whether the file still has what was repaired when it was read
    /// ([`Self::load_notes`], also once they are dismissed). The person has
    /// changed nothing, so this alone does not make the document dirty.
    pub fn is_repaired(&self) -> bool {
        self.repaired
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
        self.path.is_some() && self.unreadable.is_none() && self.loading.is_none()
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
        if self.loading.is_some() {
            return;
        }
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

    /// Hold `asset` instead, as one step that the editor's own controls did not
    /// make: a text box shows it even while it is being typed in. Whether
    /// anything changed.
    pub fn replace(&mut self, label: &'static str, asset: A, cx: &mut Context<Self>) -> bool {
        let before = self.asset.clone();
        self.edit(label, None, cx, |held| *held = asset);
        let changed = self.asset != before;
        if changed {
            self.remote_revision += 1;
        }
        changed
    }

    pub fn undo(&mut self, cx: &mut Context<Self>) {
        if self.loading.is_some() {
            return;
        }
        let history = self.history.clone();
        let asset = &mut self.asset;
        let done = lock(&history)
            .undo(|edit| {
                replay(asset, &edit.change, true);
                true
            })
            .is_some();
        if done {
            self.remote_revision += 1;
            self.status = None;
            cx.notify();
        }
    }

    pub fn redo(&mut self, cx: &mut Context<Self>) {
        if self.loading.is_some() {
            return;
        }
        let history = self.history.clone();
        let asset = &mut self.asset;
        let done = lock(&history)
            .redo(|edit| {
                replay(asset, &edit.change, false);
                true
            })
            .is_some();
        if done {
            self.remote_revision += 1;
            self.status = None;
            cx.notify();
        }
    }

    /// Replace the unreadable file's contents with a fresh asset (the user
    /// chose to give up on what was there).
    pub fn start_fresh(&mut self, cx: &mut Context<Self>) {
        if self.loading.is_some() {
            return;
        }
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

    /// Write the file, off the UI thread. The document stays unsaved until
    /// the file has it, and when the write fails.
    pub fn save(&mut self, cx: &mut Context<Self>) {
        let Some(path) = self.path.clone().filter(|_| self.can_save()) else {
            return;
        };
        let written = self.asset.clone();
        let text = written.to_text();
        document_io::write(
            cx,
            path,
            move |path| {
                check_not_newer(path, "version", A::FORMAT_VERSION)?;
                engine_fs::virtual_fs::save_file(path, text.as_bytes())
                    .map_err(|error| error.to_string())
            },
            move |doc, result, cx| doc.saved(&written, result, cx),
        );
    }

    /// The write of `written` ended.
    fn saved(&mut self, written: &A, result: Result<(), String>, cx: &mut Context<Self>) {
        match result {
            Ok(()) => {
                self.repaired = false;
                if self.asset == *written {
                    lock(&self.history).mark_saved();
                    self.remote_dirty = false;
                    self.status = Some(Status::Saved);
                } else {
                    // Changed since: the file has an older state than the one
                    // shown.
                    self.remote_dirty = true;
                }
            }
            Err(error) => self.status = Some(Status::SaveFailed(error)),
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
        self.load(true, cx);
    }
}

/// Refuses to write over a file of a format above `supported` (the number in
/// `key`): a newer version of the plugin wrote it, and a save would lose what
/// only that version knows. A missing or unreadable file passes.
fn check_not_newer(path: &Path, key: &str, supported: u32) -> Result<(), String> {
    let found = engine_fs::virtual_fs::read_to_string(path)
        .ok()
        .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
        .and_then(|file| file.get(key)?.as_u64());
    match found {
        Some(found) if found > u64::from(supported) => Err(format!(
            "not saved: a newer version wrote this file (format {found}; this one writes {supported})"
        )),
        _ => Ok(()),
    }
}

/// What reading a document's file gave.
enum FileRead<A> {
    Asset(A, Vec<String>),
    /// A file that doesn't exist yet is a new asset.
    Missing,
    Unreadable(String),
}

/// Read and parse the file at `path`. Blocks: not for the UI thread.
fn read_file<A: Asset>(path: &Path) -> FileRead<A> {
    match engine_fs::virtual_fs::read_to_string(path) {
        Ok(text) => match A::parse(&text) {
            Ok((asset, notes)) => FileRead::Asset(asset, notes),
            Err(error) => FileRead::Unreadable(error),
        },
        Err(_) if !engine_fs::virtual_fs::exists(path).unwrap_or(true) => FileRead::Missing,
        Err(error) => FileRead::Unreadable(error.to_string()),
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

    /// Text boxes with focus follow only a new revision.
    #[gpui::test]
    fn the_revision_rises_with_a_replace_an_undo_and_a_redo(cx: &mut gpui::TestAppContext) {
        use gpui::AppContext as _;
        let doc = cx.new(|cx| Document::<PhysicsMaterial>::open(None, cx));
        let first = doc.read_with(cx, |d, _| d.link().revision);
        let label = "Physics.Edit.ReplaceFile";

        let same = PhysicsMaterial::default();
        assert!(!doc.update(cx, |d, cx| d.replace(label, same, cx)));
        assert_eq!(doc.read_with(cx, |d, _| d.link().revision), first);
        assert!(!doc.read_with(cx, |d, _| d.can_undo()));

        doc.update(cx, |d, cx| d.edit(label, None, cx, |m| m.friction = 0.7));
        assert_eq!(doc.read_with(cx, |d, _| d.link().revision), first);

        let other = PhysicsMaterial {
            density: 5.0,
            ..Default::default()
        };
        assert!(doc.update(cx, |d, cx| d.replace(label, other.clone(), cx)));
        doc.read_with(cx, |d, _| {
            assert_eq!(d.asset(), &other);
            assert_eq!(d.link().revision, first + 1);
        });

        doc.update(cx, |d, cx| d.undo(cx));
        doc.update(cx, |d, cx| d.redo(cx));
        assert_eq!(doc.read_with(cx, |d, _| d.link().revision), first + 3);
        doc.update(cx, |d, cx| d.redo(cx));
        assert_eq!(
            doc.read_with(cx, |d, _| d.link().revision),
            first + 3,
            "nothing was left to redo"
        );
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

#[cfg(test)]
mod newer_format_tests {
    #[test]
    #[allow(clippy::disallowed_methods)]
    fn a_file_from_a_newer_version_is_not_written_over() {
        let path = std::env::temp_dir().join(format!("{}-newer-Ice.physmat", std::process::id()));
        let _ = std::fs::remove_file(&path);
        assert!(super::check_not_newer(&path, "version", 1).is_ok());
        std::fs::write(&path, r#"{"version":2}"#).unwrap();
        assert!(super::check_not_newer(&path, "version", 1).is_err());
        std::fs::write(&path, r#"{"version":1}"#).unwrap();
        assert!(super::check_not_newer(&path, "version", 1).is_ok());
        let _ = std::fs::remove_file(&path);
    }
}
