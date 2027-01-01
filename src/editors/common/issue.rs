//! The rows of the Issues panels: what the validators found, with its repairs.

use gpui::*;
use ui::button::{Button, ButtonVariants};
use ui::{v_flex, ActiveTheme, Sizable, StyledExt};
use ui_common::chrome;

use crate::assets::{Issue, Severity};

impl From<Severity> for chrome::Severity {
    fn from(severity: Severity) -> Self {
        match severity {
            Severity::Info => Self::Info,
            Severity::Warning => Self::Warning,
            Severity::Error => Self::Error,
        }
    }
}

/// One validation finding, with a button for each way to repair it.
/// `on_fix` is called with the chosen repair.
pub fn issue_row<F: Clone + 'static>(
    id: impl Into<SharedString>,
    issue: &Issue<F>,
    fixes: Vec<(String, F)>,
    on_fix: impl Fn(F, &mut Window, &mut App) + 'static,
    cx: &App,
) -> impl IntoElement {
    let theme = cx.theme();
    let id: SharedString = id.into();
    let on_fix = std::rc::Rc::new(on_fix);
    chrome::finding(issue.severity.into(), cx)
        .child(
            v_flex()
                .flex_1()
                .min_w_0()
                .gap_0p5()
                .child(
                    div()
                        .font_semibold()
                        .text_color(theme.foreground)
                        .child(issue.subject.clone()),
                )
                .child(
                    div()
                        .text_color(theme.muted_foreground)
                        .child(crate::editors::labels::said(&issue.text)),
                ),
        )
        .children(fixes.into_iter().enumerate().map(|(n, (label, fix))| {
            let on_fix = on_fix.clone();
            Button::new(SharedString::from(format!("{id}-{n}")))
                .label(label)
                .ghost()
                .xsmall()
                .on_click(move |_, window, cx| on_fix(fix.clone(), window, cx))
        }))
}
