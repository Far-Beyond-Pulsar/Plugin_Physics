//! The rows of the Issues panels: what the validators found, with its repairs,
//! as [`ui_asset_editor::issue`] draws them.

use gpui::*;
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
    ui_asset_editor::issue::issue_row(
        id,
        issue.severity.into(),
        issue.subject.clone(),
        crate::editors::labels::said(&issue.text),
        fixes,
        on_fix,
        cx,
    )
}
