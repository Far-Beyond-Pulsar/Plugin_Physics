//! The Collision Layers editor (`.physlayers`).
//!
//! Layout: the layer list and presets on the left, the collision matrix and a
//! relationship graph in the middle, the selected layer's inspector on the
//! right, and the issues and the engine's masks along the bottom. All panels
//! share one [`Document`] (the file, undo history and dirty state) and one
//! selection.

mod graph;
mod inspector;
mod issues;
mod list;
mod matrix;
mod presets;
mod state;

use std::path::PathBuf;
use std::sync::Arc;

use gpui::*;
use plugin_editor_api::{Redo, Undo, UndoService};
use ui::confirm::ConfirmHost;
use ui::dock::{PanelEvent, PanelView};
use ui::tag::Tag;
use ui::workspace::Workspace;
use ui::{h_flex, ActiveTheme, Icon, IconName, Sizable, StyledExt};

use crate::assets::layers::{CollisionLayers, MAX_LAYERS};
use crate::assets::Severity;
use crate::editors::common::chrome::toolbar_divider;
use crate::editors::common::document::Document;
use crate::editors::common::panel::{build_workspace, Dock, Layout};
use crate::editors::common::toolbar::{document_controls, file_banners, status_tag};

use graph::LayerGraph;
use inspector::LayerInspector;
use issues::{IssuesPanel, MasksPanel};
use list::LayersList;
use matrix::CollisionMatrix;
use presets::LayerPresets;
use state::LayerSelection;

pub const EDITOR_ID: &str = "collision-layers-editor";

/// Dock channel: panels only move between docks of the same editor kind.
const DOCK_CHANNEL: u32 = 8;

fn as_panel<P: PanelView + 'static>(panel: P) -> Arc<dyn PanelView> {
    Arc::new(panel)
}

pub struct LayersEditor {
    pub(crate) doc: Entity<Document<CollisionLayers>>,
    workspace: Entity<Workspace>,
    focus_handle: FocusHandle,
    pub(crate) confirm: ConfirmHost,
    #[cfg(test)]
    inspector: Entity<LayerInspector>,
    _follow: Subscription,
}

fn layer_names(layers: &CollisionLayers) -> Vec<String> {
    layers.layers.iter().map(|l| l.name.clone()).collect()
}

impl LayersEditor {
    pub fn new(
        path: PathBuf,
        undo: Option<&UndoService>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        let doc = cx.new(|cx| {
            let mut doc = Document::<CollisionLayers>::open(Some(path), cx);
            if let Some(undo) = undo {
                doc.adopt_undo(undo);
            }
            plugin_editor_api::track_asset(cx);
            doc
        });
        doc.update(cx, |d, cx| d.share(window, cx));
        Document::redraw_with(&doc, cx);
        // Start with the first layer selected so the inspector isn't empty.
        let sel = cx.new(|_| LayerSelection::default());
        sel.update(cx, |s, cx| s.select(Some(0), cx));

        let list = cx.new(|cx| LayersList::new(doc.clone(), sel.clone(), window, cx));
        let presets = cx.new(|cx| LayerPresets::new(doc.clone(), sel.clone(), cx));
        let matrix = cx.new(|cx| CollisionMatrix::new(doc.clone(), sel.clone(), cx));
        let graph = cx.new(|cx| LayerGraph::new(doc.clone(), sel.clone(), cx));
        let inspector = cx.new(|cx| LayerInspector::new(doc.clone(), sel.clone(), window, cx));
        let issues = cx.new(|cx| IssuesPanel::new(doc.clone(), sel.clone(), cx));
        let masks = cx.new(|cx| MasksPanel::new(doc.clone(), cx));

        #[cfg(test)]
        let shown_inspector = inspector.clone();
        let layout = Layout {
            center: vec![as_panel(matrix), as_panel(graph)],
            left: Some(Dock::new(300.0, vec![as_panel(list), as_panel(presets)])),
            right: Some(Dock::new(340.0, vec![as_panel(inspector)])),
            bottom: Some(Dock::new(220.0, vec![as_panel(issues), as_panel(masks)])),
        };
        let workspace = build_workspace(
            "collision-layers-workspace",
            DOCK_CHANNEL,
            layout,
            window,
            cx,
        );

        // Others' edits, the asset file tools, undo and redo can add, remove
        // or move layers: keep the selection on the same layer.
        let mut seen = (0, layer_names(doc.read(cx).asset()));
        let selection = sel.clone();
        let follow = cx.observe(&doc, move |_, doc, cx| {
            let (revision, names) = {
                let doc = doc.read(cx);
                (doc.link().revision, layer_names(doc.asset()))
            };
            if revision != seen.0 {
                let moved = selection
                    .read(cx)
                    .current(seen.1.len())
                    .and_then(|i| names.iter().position(|n| *n == seen.1[i]));
                if let Some(i) = moved {
                    selection.update(cx, |s, cx| s.moved_to(i, cx));
                }
            }
            seen = (revision, names);
        });

        Self {
            doc,
            workspace,
            focus_handle: cx.focus_handle(),
            confirm: ConfirmHost::new(cx),
            #[cfg(test)]
            inspector: shown_inspector,
            _follow: follow,
        }
    }

    fn render_toolbar(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let theme = cx.theme().clone();
        let (name, layers, issues) = {
            let doc = self.doc.read(cx);
            (doc.file_name(), doc.asset().len(), doc.asset().validate())
        };
        let worst = issues.iter().map(|i| i.severity).max();

        h_flex()
            .w_full()
            .flex_shrink_0()
            .h(px(40.0))
            .px_2()
            .gap_2()
            .items_center()
            .bg(theme.secondary)
            .border_b_1()
            .border_color(theme.border)
            .child(document_controls("layers", &self.doc, &self.confirm, cx))
            .child(toolbar_divider(cx))
            .child(
                Icon::new(IconName::List)
                    .size(px(15.0))
                    .text_color(theme.info),
            )
            .child(
                div()
                    .text_sm()
                    .font_semibold()
                    .text_color(theme.foreground)
                    .child(name),
            )
            .child(if layers >= MAX_LAYERS {
                Tag::warning().small().child(
                    rust_i18n::t!(
                        "Physics.Issues.LayerCount",
                        count = layers,
                        max = MAX_LAYERS
                    )
                    .to_string(),
                )
            } else {
                Tag::secondary().small().child(
                    rust_i18n::t!(
                        "Physics.Issues.LayerCount",
                        count = layers,
                        max = MAX_LAYERS
                    )
                    .to_string(),
                )
            })
            .child(div().flex_1())
            .children(worst.map(|w| {
                match w {
                    Severity::Error => Tag::danger()
                        .small()
                        .child(
                            rust_i18n::t!("Physics.Count.Issues", count = issues.len()).to_string(),
                        )
                        .into_any_element(),
                    Severity::Warning => Tag::warning()
                        .small()
                        .child(
                            rust_i18n::t!("Physics.Count.Issues", count = issues.len()).to_string(),
                        )
                        .into_any_element(),
                    Severity::Info => Tag::info()
                        .small()
                        .child(
                            rust_i18n::t!("Physics.Count.Notes", count = issues.len()).to_string(),
                        )
                        .into_any_element(),
                }
            }))
            .child(status_tag(&self.doc, cx))
    }
}

impl EventEmitter<PanelEvent> for LayersEditor {}

impl Focusable for LayersEditor {
    fn focus_handle(&self, cx: &App) -> FocusHandle {
        self.confirm
            .focus_handle(cx)
            .unwrap_or_else(|| self.focus_handle.clone())
    }
}

impl ui::dock::Panel for LayersEditor {
    fn panel_name(&self) -> &'static str {
        EDITOR_ID
    }

    fn tab_name(&self, cx: &App) -> Option<SharedString> {
        Some(self.doc.read(cx).file_name().into())
    }

    fn tab_icon(&self, _cx: &App) -> Option<IconName> {
        Some(IconName::List)
    }

    fn tab_unsaved(&self, cx: &App) -> bool {
        self.doc.read(cx).is_dirty()
    }

    fn panel_file_path(&self, cx: &App) -> Option<PathBuf> {
        self.doc.read(cx).path().map(PathBuf::from)
    }

    fn title(&self, _window: &Window, cx: &App) -> AnyElement {
        SharedString::from(self.doc.read(cx).file_name()).into_any_element()
    }
}

impl Render for LayersEditor {
    fn render(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        if self.doc.read(cx).is_loading() {
            return ui_common::document_io::loading_view(cx);
        }
        let theme = cx.theme().clone();
        let toolbar = self.render_toolbar(cx);
        let banners = file_banners("layers", &self.doc, cx);

        let content = div()
            .id("collision-layers-editor")
            .key_context("CollisionLayersEditor")
            .track_focus(&self.focus_handle)
            .size_full()
            .flex()
            .flex_col()
            .bg(theme.background)
            // The host's shared Undo/Redo act on this file's history.
            .on_action(cx.listener(|this, _: &Undo, _, cx| this.doc.update(cx, |d, cx| d.undo(cx))))
            .on_action(cx.listener(|this, _: &Redo, _, cx| this.doc.update(cx, |d, cx| d.redo(cx))))
            .on_key_down(cx.listener(|this, event: &KeyDownEvent, _, cx| {
                if event.keystroke.modifiers.secondary() && event.keystroke.key == "s" {
                    this.doc.update(cx, |d, cx| d.save(cx));
                    cx.stop_propagation();
                }
            }))
            .child(toolbar)
            .children(banners)
            .child(div().flex_1().min_h_0().child(self.workspace.clone()));
        self.confirm.wrap(content).into_any_element()
    }
}

#[cfg(test)]
mod tests {
    // Not `super::*`: it brings in gpui's own `test` macro.
    use std::cell::RefCell;
    use std::collections::BTreeSet;
    use std::rc::Rc;

    use gpui::{AnyEntity, App, AppContext as _, Context, Entity, TestAppContext};

    use super::state::Doc;
    use super::{
        CollisionLayers, CollisionMatrix, Document, IssuesPanel, LayerGraph, LayerInspector,
        LayerSelection, LayersList, MasksPanel,
    };
    use crate::assets::Asset as _;

    type Layers = Document<CollisionLayers>;

    type Redrawn = Rc<RefCell<BTreeSet<&'static str>>>;

    /// Note `name` in `redrawn` each time `panel` is marked for redraw.
    fn watch<P: 'static>(
        name: &'static str,
        panel: &Entity<P>,
        redrawn: &Redrawn,
        cx: &mut App,
    ) -> AnyEntity {
        let redrawn = redrawn.clone();
        cx.observe(panel, move |_, _| {
            redrawn.borrow_mut().insert(name);
        })
        .detach();
        panel.clone().into_any()
    }

    /// A write of the asset file tools, an undo and a redo mark every panel
    /// that shows the layers.
    #[gpui::test]
    fn every_panel_redraws_when_the_document_changes(cx: &mut TestAppContext) {
        cx.update(ui::init);
        let cx = cx.add_empty_window();
        let redrawn = Redrawn::default();
        let (doc, _panels) = cx.update(|window, cx| {
            let doc: Doc = cx.new(|cx| Layers::open(None, cx));
            let sel = cx.new(|_| LayerSelection::default());
            let list = cx.new(|cx| LayersList::new(doc.clone(), sel.clone(), window, cx));
            let matrix = cx.new(|cx| CollisionMatrix::new(doc.clone(), sel.clone(), cx));
            let graph = cx.new(|cx| LayerGraph::new(doc.clone(), sel.clone(), cx));
            let inspector = cx.new(|cx| LayerInspector::new(doc.clone(), sel.clone(), window, cx));
            let issues = cx.new(|cx| IssuesPanel::new(doc.clone(), sel.clone(), cx));
            let masks = cx.new(|cx| MasksPanel::new(doc.clone(), cx));
            let panels = [
                watch("list", &list, &redrawn, cx),
                watch("matrix", &matrix, &redrawn, cx),
                watch("graph", &graph, &redrawn, cx),
                watch("inspector", &inspector, &redrawn, cx),
                watch("issues", &issues, &redrawn, cx),
                watch("masks", &masks, &redrawn, cx),
            ];
            (doc, panels)
        });
        cx.run_until_parked();

        let all = ["graph", "inspector", "issues", "list", "masks", "matrix"];
        let mut check = |what: &str, change: fn(&mut Layers, &mut Context<Layers>)| {
            redrawn.borrow_mut().clear();
            doc.update(cx, change);
            cx.run_until_parked();
            let seen: Vec<_> = redrawn.borrow().iter().copied().collect();
            assert_eq!(seen, all, "after {what}");
        };
        check("a write", |d, cx| {
            let text = r##"{ "layers": [{ "name": "Ground", "color": "#102030" }] }"##;
            let (layers, _) = CollisionLayers::parse(text).unwrap();
            assert!(d.replace("Physics.Edit.ReplaceFile", layers, cx));
        });
        check("an undo", |d, cx| d.undo(cx));
        check("a redo", |d, cx| d.redo(cx));
    }
}
