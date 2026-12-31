//! Right dock panel of the layers editor: everything about the selected
//! layer, including exactly what the engine will see of it.

use gpui::*;
use ui::button::{Button, ButtonVariants};
use ui::checkbox::Checkbox;
use ui::input::{InputEvent, InputState, TextInput};
use ui::scroll::ScrollbarAxis;
use ui::tag::Tag;
use ui::{h_flex, v_flex, ActiveTheme, Disableable, Icon, IconName, Sizable, StyledExt};

use crate::assets::layers::{RowOp, MAX_LAYERS};
use crate::assets::{auto_color, hex_color, parse_hex_color};
use crate::editors::common::chrome::{
    caption, color_of, empty_message, panel_header, section, swatch, MONO,
};
use crate::editors::common::fields::show_text;
use crate::editors::common::panel::dock_panel;

use super::state::{duplicate_layer, move_layer, remove_layer, Doc, Document, Sel};

/// Quick color choices under the hex field.
const PALETTE_SIZE: usize = 10;

pub struct LayerInspector {
    doc: Doc,
    sel: Sel,
    name: Entity<InputState>,
    color: Entity<InputState>,
    description: Entity<InputState>,
    /// A translation key.
    name_error: Option<&'static str>,
    /// The document revision and the selected layer's texts last shown.
    shown: (u64, [String; 3]),
    /// [`LayerSelection::switches`](super::state::LayerSelection::switches)
    /// when they were shown.
    shown_switches: u64,
    focus_handle: FocusHandle,
    _subscriptions: Vec<Subscription>,
}

dock_panel!(
    LayerInspector,
    "physics-layers-inspector",
    rust_i18n::t!("Physics.Inspector.Title").to_string()
);

impl LayerInspector {
    pub fn new(doc: Doc, sel: Sel, window: &mut Window, cx: &mut Context<Self>) -> Self {
        Document::redraw_with(&doc, cx);
        let name = cx.new(|cx| {
            InputState::new(window, cx)
                .placeholder(rust_i18n::t!("Physics.Inspector.NamePlaceholder").to_string())
        });
        let color = cx.new(|cx| InputState::new(window, cx).placeholder("#rrggbb"));
        let description = cx.new(|cx| {
            InputState::new(window, cx)
                .placeholder(rust_i18n::t!("Physics.Inspector.DescriptionPlaceholder").to_string())
        });

        let mut subscriptions = vec![cx.observe(&sel, |_, _, cx| cx.notify())];

        let (d, s) = (doc.clone(), sel.clone());
        subscriptions.push(cx.subscribe_in(
            &name,
            window,
            move |this: &mut Self, input, event: &InputEvent, _w, cx| {
                if !matches!(event, InputEvent::Change) {
                    return;
                }
                let len = d.read(cx).asset().len();
                let Some(i) = s.read(cx).current(len) else {
                    return;
                };
                let text = input.read(cx).value().to_string();
                if d.read(cx).asset().layers[i].name == text {
                    this.name_error = None;
                    return;
                }
                let mut result = Ok(());
                d.update(cx, |d, cx| {
                    d.edit("Physics.Edit.RenameLayer", Some("rename"), cx, |set| {
                        result = set.rename(i, &text)
                    })
                });
                this.name_error = result.err().map(crate::editors::labels::rename_error_key);
                cx.notify();
            },
        ));

        let (d, s) = (doc.clone(), sel.clone());
        subscriptions.push(cx.subscribe_in(
            &color,
            window,
            move |_this: &mut Self, input, event: &InputEvent, _w, cx| {
                if !matches!(event, InputEvent::Change) {
                    return;
                }
                let len = d.read(cx).asset().len();
                let Some(i) = s.read(cx).current(len) else {
                    return;
                };
                let text = input.read(cx).value().trim().to_string();
                if let Some(rgb) = parse_hex_color(&text) {
                    let hex = hex_color(rgb);
                    d.update(cx, |d, cx| {
                        d.edit("Physics.Edit.ChangeLayerColor", Some("color"), cx, |set| {
                            set.layers[i].color = Some(hex)
                        })
                    });
                }
            },
        ));

        let (d, s) = (doc.clone(), sel.clone());
        subscriptions.push(cx.subscribe_in(
            &description,
            window,
            move |_this: &mut Self, input, event: &InputEvent, _w, cx| {
                if !matches!(event, InputEvent::Change) {
                    return;
                }
                let len = d.read(cx).asset().len();
                let Some(i) = s.read(cx).current(len) else {
                    return;
                };
                let text = input.read(cx).value().to_string();
                if d.read(cx).asset().layers[i].description != text {
                    d.update(cx, |d, cx| {
                        d.edit(
                            "Physics.Edit.EditLayerNotes",
                            Some("layer-notes"),
                            cx,
                            |set| set.layers[i].description = text,
                        )
                    });
                }
            },
        ));

        Self {
            doc,
            sel,
            name,
            color,
            description,
            name_error: None,
            shown: Default::default(),
            shown_switches: 0,
            focus_handle: cx.focus_handle(),
            _subscriptions: subscriptions,
        }
    }

    /// Show the selected layer's values in the text fields. One being typed in
    /// keeps its text, unless another layer was selected or something else
    /// than typing changed the value.
    fn sync_fields(&mut self, i: usize, window: &mut Window, cx: &mut Context<Self>) {
        let layer = self.doc.read(cx).asset().layers[i].clone();
        let link = self.doc.read(cx).link();
        let hex = layer.color.clone().unwrap_or_default();
        let texts = [layer.name, hex, layer.description];
        let changed_by_others = self.shown.0 != link.revision;
        let switches = self.sel.read(cx).switches();
        let switched = self.shown_switches != switches;
        for (n, (input, field)) in [
            (&self.name, "name"),
            (&self.color, "color"),
            (&self.description, "description"),
        ]
        .into_iter()
        .enumerate()
        {
            let text = &texts[n];
            let focused = input.read(cx).focus_handle(cx).contains_focused(window, cx);
            let forced = switched || (changed_by_others && self.shown.1[n] != *text);
            if (forced || !focused) && input.read(cx).value().as_ref() != text.as_str() {
                show_text(input, text.clone(), window, cx);
            }
            link.caret(input, &format!("layers/{i}/{field}"), window, cx);
        }
        self.shown = (link.revision, texts);
        self.shown_switches = switches;
        if switched
            || !self
                .name
                .read(cx)
                .focus_handle(cx)
                .contains_focused(window, cx)
        {
            self.name_error = None;
        }
    }

    fn render_identity(&self, i: usize, cx: &App) -> impl IntoElement {
        let theme = cx.theme();
        let set = self.doc.read(cx).asset();
        let current = set.color_of(i);
        let palette = (0..PALETTE_SIZE).map(|n| {
            let rgb = auto_color(n);
            let doc = self.doc.clone();
            div()
                .id(SharedString::from(format!("palette-{n}")))
                .size(px(18.0))
                .rounded(px(5.0))
                .cursor_pointer()
                .bg(color_of(rgb))
                .border_1()
                .border_color(if rgb == current {
                    theme.foreground
                } else {
                    theme.foreground.opacity(0.15)
                })
                .on_click(move |_, _, cx| {
                    let hex = hex_color(rgb);
                    doc.update(cx, |d, cx| {
                        d.edit("Physics.Edit.ChangeLayerColor", None, cx, |set| {
                            set.layers[i].color = Some(hex)
                        })
                    });
                })
        });
        let auto_doc = self.doc.clone();

        v_flex()
            .w_full()
            .p_3()
            .gap_2p5()
            .border_b_1()
            .border_color(theme.border.opacity(0.6))
            .child(
                v_flex()
                    .gap_1()
                    .child(caption(
                        rust_i18n::t!("Physics.Common.Name").to_string(),
                        cx,
                    ))
                    .child(TextInput::new(&self.name).small())
                    .children(self.name_error.map(|e| {
                        h_flex()
                            .gap_1()
                            .items_center()
                            .child(
                                Icon::new(IconName::TriangleAlert)
                                    .size(px(11.0))
                                    .text_color(theme.danger),
                            )
                            .child(
                                div()
                                    .text_xs()
                                    .text_color(theme.danger)
                                    .child(rust_i18n::t!(e).to_string()),
                            )
                    })),
            )
            .child(
                v_flex()
                    .gap_1()
                    .child(caption(
                        rust_i18n::t!("Physics.Inspector.Color").to_string(),
                        cx,
                    ))
                    .child(
                        h_flex()
                            .gap_2()
                            .items_center()
                            .child(swatch(color_of(current), 24.0, cx))
                            .child(div().flex_1().child(TextInput::new(&self.color).small()))
                            .child(
                                Button::new("layer-color-auto")
                                    .label(rust_i18n::t!("Physics.Inspector.Auto").to_string())
                                    .ghost()
                                    .small()
                                    .tooltip(
                                        rust_i18n::t!("Physics.Inspector.AutoColorTip").to_string(),
                                    )
                                    .on_click(move |_, _, cx| {
                                        auto_doc.update(cx, |d, cx| {
                                            d.edit(
                                                "Physics.Edit.ResetLayerColor",
                                                None,
                                                cx,
                                                |set| set.layers[i].color = None,
                                            )
                                        })
                                    }),
                            ),
                    )
                    .child(h_flex().gap_1().flex_wrap().children(palette)),
            )
            .child(
                v_flex()
                    .gap_1()
                    .child(caption(
                        rust_i18n::t!("Physics.Inspector.Notes").to_string(),
                        cx,
                    ))
                    .child(TextInput::new(&self.description).small()),
            )
    }

    fn render_engine_view(&self, i: usize, cx: &App) -> impl IntoElement {
        let theme = cx.theme();
        let set = self.doc.read(cx).asset();
        let (bit, mask) = (set.membership_bit(i), set.filter_mask(i));
        let binary = |value: u32| {
            (0..4)
                .rev()
                .map(|b| format!("{:08b}", (value >> (b * 8)) & 0xFF))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let row = |label: String, value: String| {
            h_flex()
                .gap_2()
                .items_baseline()
                .child(
                    div()
                        .w(px(76.0))
                        .text_xs()
                        .text_color(theme.muted_foreground)
                        .child(label),
                )
                .child(
                    div()
                        .text_xs()
                        .font_family(MONO)
                        .text_color(theme.foreground.opacity(0.92))
                        .child(value),
                )
        };
        section(
            rust_i18n::t!("Physics.Inspector.EngineView").to_string(),
            Some(
                rust_i18n::t!("Physics.Inspector.EngineViewHint")
                    .to_string()
                    .into(),
            ),
            v_flex()
                .gap_1()
                .child(row(
                    rust_i18n::t!("Physics.Inspector.LayerBit").to_string(),
                    format!("{i}  (1 << {i})"),
                ))
                .child(row(
                    rust_i18n::t!("Physics.Inspector.Group").to_string(),
                    format!("0x{bit:08X}"),
                ))
                .child(row(
                    rust_i18n::t!("Physics.Inspector.Collides").to_string(),
                    format!("0x{mask:08X}"),
                ))
                .child(row(String::new(), binary(mask))),
            cx,
        )
    }

    fn render_partners(&self, i: usize, cx: &App) -> impl IntoElement {
        let theme = cx.theme();
        let set = self.doc.read(cx).asset();
        let n = set.len();

        let op_button = |id: &'static str, label: String, tip: String, op: RowOp| {
            let doc = self.doc.clone();
            Button::new(id)
                .label(label)
                .ghost()
                .xsmall()
                .tooltip(tip)
                .on_click(move |_, _, cx| {
                    doc.update(cx, |d, cx| {
                        d.edit("Physics.Edit.ChangeCollisions", None, cx, |s| {
                            s.apply_row(i, op)
                        })
                    })
                })
        };

        let rows = (0..n).map(|j| {
            let doc = self.doc.clone();
            let colliding = set.collides(i, j);
            let one_sided = set.is_one_sided(i, j);
            h_flex()
                .id(SharedString::from(format!("partner-{j}")))
                .w_full()
                .h(px(28.0))
                .px_1()
                .gap_2()
                .items_center()
                .rounded(px(5.0))
                .hover(|s| s.bg(theme.list_hover))
                .child(
                    Checkbox::new(SharedString::from(format!("partner-check-{j}")))
                        .checked(colliding)
                        .on_click(move |checked, _, cx| {
                            let on = *checked;
                            doc.update(cx, |d, cx| {
                                d.edit("Physics.Edit.ToggleCollision", None, cx, |s| {
                                    s.set_pair(i, j, on)
                                })
                            })
                        }),
                )
                .child(swatch(color_of(set.color_of(j)), 12.0, cx))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .truncate()
                        .text_sm()
                        .text_color(theme.foreground)
                        .child(if j == i {
                            rust_i18n::t!("Physics.Inspector.Itself", name = set.layers[j].name)
                                .to_string()
                        } else {
                            set.layers[j].name.clone()
                        }),
                )
                .children(one_sided.then(|| {
                    Tag::warning()
                        .small()
                        .child(rust_i18n::t!("Physics.Inspector.OneSided").to_string())
                }))
        });

        section(
            rust_i18n::t!("Physics.Inspector.CollidesWith").to_string(),
            Some(
                rust_i18n::t!(
                    "Physics.Inspector.CollidesCount",
                    count = set.collision_count(i),
                    total = n
                )
                .to_string()
                .into(),
            ),
            v_flex()
                .gap_1p5()
                .child(
                    h_flex()
                        .gap_1()
                        .child(op_button(
                            "partners-all",
                            rust_i18n::t!("Physics.Inspector.All").to_string(),
                            rust_i18n::t!("Physics.Inspector.AllTip").to_string(),
                            RowOp::CollideWithAll,
                        ))
                        .child(op_button(
                            "partners-none",
                            rust_i18n::t!("Physics.Inspector.None").to_string(),
                            rust_i18n::t!("Physics.Inspector.NoneTip").to_string(),
                            RowOp::CollideWithNone,
                        ))
                        .child(op_button(
                            "partners-invert",
                            rust_i18n::t!("Physics.Inspector.Invert").to_string(),
                            rust_i18n::t!("Physics.Inspector.InvertTip").to_string(),
                            RowOp::Invert,
                        )),
                )
                .child(v_flex().children(rows)),
            cx,
        )
    }

    fn render_actions(&self, i: usize, cx: &App) -> impl IntoElement {
        let set = self.doc.read(cx).asset();
        let (n, theme) = (set.len(), cx.theme());
        let (up_d, up_s, down_d, down_s, dup_d, dup_s, del_d, del_s) = (
            self.doc.clone(),
            self.sel.clone(),
            self.doc.clone(),
            self.sel.clone(),
            self.doc.clone(),
            self.sel.clone(),
            self.doc.clone(),
            self.sel.clone(),
        );
        h_flex()
            .w_full()
            .p_3()
            .gap_1()
            .flex_wrap()
            .border_t_1()
            .border_color(theme.border.opacity(0.6))
            .child(
                Button::new("inspector-up")
                    .icon(IconName::ArrowUp)
                    .label(rust_i18n::t!("Physics.Inspector.Up").to_string())
                    .ghost()
                    .small()
                    .disabled(i == 0)
                    .on_click(move |_, _, cx| move_layer(&up_d, &up_s, i, -1, cx)),
            )
            .child(
                Button::new("inspector-down")
                    .icon(IconName::ArrowDown)
                    .label(rust_i18n::t!("Physics.Inspector.Down").to_string())
                    .ghost()
                    .small()
                    .disabled(i + 1 >= n)
                    .on_click(move |_, _, cx| move_layer(&down_d, &down_s, i, 1, cx)),
            )
            .child(
                Button::new("inspector-duplicate")
                    .icon(IconName::Copy)
                    .label(rust_i18n::t!("Physics.Common.Duplicate").to_string())
                    .ghost()
                    .small()
                    .disabled(n >= MAX_LAYERS)
                    .on_click(move |_, _, cx| duplicate_layer(&dup_d, &dup_s, i, cx)),
            )
            .child(
                Button::new("inspector-delete")
                    .icon(IconName::Trash)
                    .label(rust_i18n::t!("Physics.Common.Delete").to_string())
                    .ghost()
                    .small()
                    .on_click(move |_, _, cx| remove_layer(&del_d, &del_s, i, cx)),
            )
    }
}

impl Render for LayerInspector {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let theme = cx.theme().clone();
        let len = self.doc.read(cx).asset().len();
        let selected = self.sel.read(cx).current(len);

        let (title, badge, body): (String, Option<AnyElement>, AnyElement) = match selected {
            None => (
                rust_i18n::t!("Physics.Inspector.Title").to_string(),
                None,
                div()
                    .flex_1()
                    .min_h_0()
                    .child(empty_message(
                        IconName::List,
                        rust_i18n::t!("Physics.Inspector.NoSelection").to_string(),
                        rust_i18n::t!("Physics.Inspector.NoSelectionHint").to_string(),
                        cx,
                    ))
                    .into_any_element(),
            ),
            Some(i) => {
                self.sync_fields(i, window, cx);
                let name = self.doc.read(cx).asset().layers[i].name.clone();
                (
                    name,
                    Some(
                        Tag::secondary()
                            .small()
                            .child(rust_i18n::t!("Physics.Inspector.Bit", bit = i).to_string())
                            .into_any_element(),
                    ),
                    v_flex()
                        .id("layer-inspector-scroll")
                        .flex_1()
                        .min_h_0()
                        .scrollable(ScrollbarAxis::Vertical)
                        .child(self.render_identity(i, cx))
                        .child(self.render_engine_view(i, cx))
                        .child(self.render_partners(i, cx))
                        .child(self.render_actions(i, cx))
                        .into_any_element(),
                )
            }
        };

        v_flex()
            .size_full()
            .bg(theme.sidebar)
            .child(panel_header(IconName::Settings, title, badge, cx))
            .child(body)
    }
}

#[cfg(test)]
mod tests {
    // Not `super::*`: it brings in gpui's own `test` macro.
    use gpui::{AppContext as _, Entity, Focusable as _, TestAppContext, VisualTestContext};
    use ui::input::InputState;

    use crate::editors::layers::state::{move_layer, remove_layer, Doc, Sel};
    use crate::editors::layers::LayersEditor;

    /// The editor in a window, under the root view that a text box with focus
    /// needs.
    fn open_editor(
        path: std::path::PathBuf,
        cx: &mut TestAppContext,
    ) -> (Entity<LayersEditor>, &mut VisualTestContext) {
        let mut editor = None;
        let (_, cx) = cx.add_window_view(|window, cx| {
            let view = cx.new(|cx| LayersEditor::new(path, None, window, cx));
            editor = Some(view.clone());
            ui::Root::new(view.into(), window, cx)
        });
        (editor.expect("the window was built"), cx)
    }

    fn draw(cx: &mut VisualTestContext) {
        for _ in 0..3 {
            cx.run_until_parked();
            cx.update(|window, cx| window.draw(cx).clear());
            cx.executor()
                .advance_clock(std::time::Duration::from_secs(1));
        }
        cx.run_until_parked();
    }

    /// The asset file tools put a layer before the selected one while its name
    /// is being typed in: the next key goes to the same layer.
    #[gpui::test]
    fn typing_goes_on_in_the_same_layer_after_a_write_moved_it(cx: &mut TestAppContext) {
        cx.update(ui::init);
        let dir = std::env::temp_dir().join(format!("physics_layer_write_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("moved.physlayers");
        std::fs::write(
            &path,
            r#"{ "layers": [{ "name": "Default" }, { "name": "Player", "description": "old" }] }"#,
        )
        .unwrap();
        let [_, layers, _] = crate::asset_formats::formats("test").map(|it| it.editor.unwrap());

        let (editor, cx) = open_editor(path.clone(), cx);
        draw(cx);
        let (doc, inspector) = editor.read_with(cx, |e, _| (e.doc.clone(), e.inspector.clone()));
        let (sel, name, description) = inspector.read_with(cx, |i, _| {
            (i.sel.clone(), i.name.clone(), i.description.clone())
        });
        sel.update(cx, |s, cx| s.select(Some(1), cx));
        draw(cx);
        cx.update(|window, cx| window.focus(&name.focus_handle(cx), cx));
        draw(cx);
        assert_eq!(name.read_with(cx, |i, _| i.value()).as_ref(), "Player");

        let written = r#"{ "layers": [{ "name": "Default" }, { "name": "Enemy" },
            { "name": "Player", "description": "new" }] }"#;
        cx.update(|_, cx| (layers.replace)(&path, written, cx))
            .unwrap();
        ui_common::document_io::wait_for_writes();
        draw(cx);
        assert_eq!(sel.read_with(cx, |s, _| s.current(3)), Some(2));
        assert_eq!(name.read_with(cx, |i, _| i.value()).as_ref(), "Player");
        assert_eq!(description.read_with(cx, |i, _| i.value()).as_ref(), "new");

        cx.simulate_input("2");
        draw(cx);
        let names = doc.read_with(cx, |d, _| {
            let layers = &d.asset().layers;
            layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>()
        });
        assert_eq!(names[..2], ["Default", "Enemy"]);
        assert_ne!(names[2], "Player", "the key was typed");
        assert_eq!(names[2].replace('2', ""), "Player");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// The box being typed in shows what the asset file tools wrote, so the
    /// next key does not put the old text back.
    #[gpui::test]
    fn a_box_being_typed_in_shows_what_was_written(cx: &mut TestAppContext) {
        cx.update(ui::init);
        let dir = std::env::temp_dir().join(format!("physics_layer_text_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("text.physlayers");
        std::fs::write(
            &path,
            r#"{ "layers": [{ "name": "Default", "description": "old" }] }"#,
        )
        .unwrap();
        let [_, layers, _] = crate::asset_formats::formats("test").map(|it| it.editor.unwrap());

        let (editor, cx) = open_editor(path.clone(), cx);
        draw(cx);
        let (doc, inspector) = editor.read_with(cx, |e, _| (e.doc.clone(), e.inspector.clone()));
        let description = inspector.read_with(cx, |i, _| i.description.clone());
        cx.update(|window, cx| window.focus(&description.focus_handle(cx), cx));
        draw(cx);
        assert_eq!(description.read_with(cx, |i, _| i.value()).as_ref(), "old");

        let written = r#"{ "layers": [{ "name": "Default", "description": "new" }] }"#;
        cx.update(|_, cx| (layers.replace)(&path, written, cx))
            .unwrap();
        ui_common::document_io::wait_for_writes();
        draw(cx);
        cx.simulate_input("2");
        draw(cx);
        let text = doc.read_with(cx, |d, _| d.asset().layers[0].description.clone());
        assert_ne!(text, "new", "the key was typed");
        assert_eq!(text.replace('2', ""), "new");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// A layers editor on a file with `Default`, `Player` and `Enemy`, in a
    /// window with the host's undo keys. `Player` is selected and its name
    /// has focus.
    struct Naming<'a> {
        editor: Entity<LayersEditor>,
        cx: &'a mut VisualTestContext,
        dir: std::path::PathBuf,
    }

    impl<'a> Naming<'a> {
        fn open(name: &str, cx: &'a mut TestAppContext) -> Self {
            cx.update(|cx| {
                ui::init(cx);
                plugin_editor_api::bind_undo_keys(cx);
            });
            let dir = std::env::temp_dir().join(format!("physics_{name}_{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            let path = dir.join("names.physlayers");
            std::fs::write(
                &path,
                r#"{ "layers": [{ "name": "Default" }, { "name": "Player" }, { "name": "Enemy" }] }"#,
            )
            .unwrap();
            let (editor, cx) = open_editor(path, cx);
            draw(cx);
            let mut naming = Self { editor, cx, dir };
            naming
                .sel()
                .update(naming.cx, |s, cx| s.select(Some(1), cx));
            draw(naming.cx);
            let name = naming.name_box();
            naming
                .cx
                .update(|window, cx| window.focus(&name.focus_handle(cx), cx));
            draw(naming.cx);
            naming.expect(&["Default", "Player", "Enemy"], "Player");
            naming
        }

        fn doc(&mut self) -> Doc {
            self.editor.read_with(self.cx, |e, _| e.doc.clone())
        }

        fn sel(&mut self) -> Sel {
            let inspector = self.editor.read_with(self.cx, |e, _| e.inspector.clone());
            inspector.read_with(self.cx, |i, _| i.sel.clone())
        }

        fn name_box(&mut self) -> Entity<InputState> {
            let inspector = self.editor.read_with(self.cx, |e, _| e.inspector.clone());
            inspector.read_with(self.cx, |i, _| i.name.clone())
        }

        /// Move layer `i`, as the arrows in the list do.
        fn reorder(&mut self, i: usize, delta: isize) {
            let (doc, sel) = (self.doc(), self.sel());
            self.cx.update(|_, cx| move_layer(&doc, &sel, i, delta, cx));
            draw(self.cx);
        }

        fn undo(&mut self) {
            self.doc().update(self.cx, |d, cx| d.undo(cx));
            draw(self.cx);
        }

        fn redo(&mut self) {
            self.doc().update(self.cx, |d, cx| d.redo(cx));
            draw(self.cx);
        }

        fn keys(&mut self, keys: &str) {
            self.cx.simulate_keystrokes(keys);
            draw(self.cx);
        }

        fn typed(&mut self, text: &str) {
            self.cx.simulate_input(text);
            draw(self.cx);
        }

        /// The layers are `names`, `selected` is the selected one, and its
        /// name is in the box, which still has focus.
        #[track_caller]
        fn expect(&mut self, names: &[&str], selected: &str) {
            let (doc, sel, name) = (self.doc(), self.sel(), self.name_box());
            let found = doc.read_with(self.cx, |d, _| {
                let layers = &d.asset().layers;
                layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>()
            });
            assert_eq!(found, names);
            let index = sel.read_with(self.cx, |s, _| s.current(found.len()));
            assert_eq!(index.map(|i| found[i].as_str()), Some(selected));
            let shown = name.read_with(self.cx, |i, _| i.value().to_string());
            assert_eq!(shown, selected);
            assert!(self
                .cx
                .update(|window, cx| name.focus_handle(cx).is_focused(window)));
        }
    }

    impl Drop for Naming<'_> {
        fn drop(&mut self) {
            std::fs::remove_dir_all(&self.dir).ok();
        }
    }

    #[gpui::test]
    fn undo_and_redo_of_a_reorder_keep_the_layer_being_named(cx: &mut TestAppContext) {
        let mut it = Naming::open("undo_reorder", cx);
        it.reorder(1, 1);
        it.expect(&["Default", "Enemy", "Player"], "Player");

        it.undo();
        it.expect(&["Default", "Player", "Enemy"], "Player");
        it.redo();
        it.expect(&["Default", "Enemy", "Player"], "Player");
        it.typed("2");
        it.expect(&["Default", "Enemy", "Player2"], "Player2");

        // The typing is undone first, then the reorder.
        it.undo();
        it.expect(&["Default", "Enemy", "Player"], "Player");
        it.undo();
        it.expect(&["Default", "Player", "Enemy"], "Player");
        it.typed("3");
        it.expect(&["Default", "Player3", "Enemy"], "Player3");
    }

    #[gpui::test]
    fn reordering_keeps_the_layer_being_named(cx: &mut TestAppContext) {
        let mut it = Naming::open("reorder", cx);
        it.reorder(1, -1);
        it.expect(&["Player", "Default", "Enemy"], "Player");
        it.typed("2");
        it.expect(&["Player2", "Default", "Enemy"], "Player2");

        // The arrows of another row, past the selected layer.
        it.reorder(2, -2);
        it.expect(&["Enemy", "Player2", "Default"], "Player2");
        it.typed("3");
        it.expect(&["Enemy", "Player23", "Default"], "Player23");
    }

    /// The box keeps focus when a layer is selected or deleted with the mouse.
    #[gpui::test]
    fn the_name_box_follows_to_another_layer(cx: &mut TestAppContext) {
        let mut it = Naming::open("other_layer", cx);
        it.sel().update(it.cx, |s, cx| s.select(Some(0), cx));
        draw(it.cx);
        it.expect(&["Default", "Player", "Enemy"], "Default");

        it.sel().update(it.cx, |s, cx| s.select(Some(1), cx));
        draw(it.cx);
        let (doc, sel) = (it.doc(), it.sel());
        it.cx.update(|_, cx| remove_layer(&doc, &sel, 1, cx));
        draw(it.cx);
        it.expect(&["Default", "Enemy"], "Enemy");
        it.typed("2");
        it.expect(&["Default", "Enemy2"], "Enemy2");
    }

    /// The undo keys, pressed in the box: the text goes back, stays back, and
    /// the cursor stays where the change was.
    #[gpui::test]
    fn undo_in_the_name_box_takes_back_what_was_typed(cx: &mut TestAppContext) {
        let mut it = Naming::open("undo_typing", cx);
        it.name_box()
            .update(it.cx, |input, cx| input.set_cursor_offset(2, cx));
        draw(it.cx);
        it.typed("x");
        it.expect(&["Default", "Plxayer", "Enemy"], "Plxayer");

        it.keys("secondary-z");
        it.expect(&["Default", "Player", "Enemy"], "Player");
        it.typed("y");
        it.expect(&["Default", "Plyayer", "Enemy"], "Plyayer");

        it.keys("secondary-z");
        it.expect(&["Default", "Player", "Enemy"], "Player");
        it.keys("secondary-shift-z");
        it.expect(&["Default", "Plyayer", "Enemy"], "Plyayer");
    }
}
