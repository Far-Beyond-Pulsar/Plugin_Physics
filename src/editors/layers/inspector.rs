//! Right dock panel of the layers editor: everything about the selected
//! layer, including exactly what the engine will see of it.

use gpui::*;
use ui::button::{Button, ButtonVariants};
use ui::checkbox::Checkbox;
use ui::input::{InputEvent, InputState, TextInput};
use ui::scroll::ScrollbarAxis;
use ui::tag::Tag;
use ui::{h_flex, v_flex, ActiveTheme, Disableable, Icon, IconName, Sizable, StyledExt};
use ui_common::{chrome, tokens};

use crate::assets::layers::{RowOp, MAX_LAYERS};
use crate::assets::{auto_color, hex_color, parse_hex_color};
use crate::editors::common::panel::dock_panel;
use crate::editors::common::parts::{caption, color_of, section, swatch};

use super::state::{duplicate_layer, move_layer, remove_layer, Doc, Sel};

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
            focus_handle: cx.focus_handle(),
            _subscriptions: subscriptions,
        }
    }

    /// Show the selected layer's values in the text fields, unless one is
    /// being typed in.
    fn sync_fields(&mut self, i: usize, window: &mut Window, cx: &mut Context<Self>) {
        let layer = self.doc.read(cx).asset().layers[i].clone();
        let link = self.doc.read(cx).link();
        let hex = layer.color.clone().unwrap_or_default();
        let texts = [layer.name, hex, layer.description];
        let changed_by_others = self.shown.0 != link.revision;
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
            let forced = changed_by_others && self.shown.1[n] != *text;
            if (forced || !focused) && input.read(cx).value().as_ref() != text.as_str() {
                let text = text.clone();
                input.update(cx, |input, cx| input.set_value_silent(text, window, cx));
            }
            link.caret(input, &format!("layers/{i}/{field}"), window, cx);
        }
        self.shown = (link.revision, texts);
        if !self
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
                .rounded(theme.radius)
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
                                    .size(tokens::ICON_ROW)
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
                        .font_family(tokens::MONO)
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
                .rounded(theme.radius)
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
                    .child(chrome::empty_state(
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
            .child(chrome::titled_header(IconName::Settings, title, cx).children(badge))
            .child(body)
    }
}
