//! What is wrong with how a running level uses the project's layers and
//! materials, for the Problems panel (`pulsar_findings`) and the log.
//!
//! One simulation reports at a time, so the list is of the last level played:
//! it stays after play ends, when it is read, and empties when the next
//! simulation starts.

use std::collections::BTreeMap;

use pulsar_findings::{Action, Category, Finding, Message, SettingsWindow, Severity};

const SOURCE: &str = "Physics";

#[derive(Default)]
pub struct Problems {
    found: BTreeMap<String, Finding>,
    changed: bool,
}

impl Problems {
    /// The project's table, `path`, cannot be used.
    pub fn table(&mut self, path: &str, error: &str) {
        self.add(
            "layers".to_owned(),
            Message::new(
                "Physics.Problem.TableTitle",
                "The collision layers `%{path}` cannot be read",
            )
            .with("path", path),
            Message::new(
                "Physics.Problem.TableDetail",
                "Everything collides with everything until they can: %{error}.",
            )
            .with("error", error),
            true,
        );
    }

    /// An object names layer `name`, which means nothing.
    pub fn layer(&mut self, name: &str, table: bool) {
        let detail = if table {
            Message::new("Physics.Problem.LayerDetail", "The project's collision layers have no such layer, so what names it is treated as `Default`. Correct the name, or add the layer to the table.")
        } else {
            Message::new("Physics.Problem.LayerDetailNoTable", "The project has no collision layers, so everything collides with everything. Make a .physlayers file and choose it as Collision Layers in the project's physics settings.")
        };
        self.add(
            format!("layer/{name}"),
            Message::new(
                "Physics.Problem.LayerTitle",
                "The collision layer `%{name}` does not exist",
            )
            .with("name", name),
            detail,
            true,
        );
    }

    /// The physics material `path` cannot be used.
    pub fn material(&mut self, path: &str, error: &str) {
        self.add(
            format!("material/{path}"),
            Message::new(
                "Physics.Problem.MaterialTitle",
                "The physics material `%{path}` cannot be read",
            )
            .with("path", path),
            Message::new(
                "Physics.Problem.MaterialDetail",
                "Colliders made of it have the engine's defaults: %{error}.",
            )
            .with("error", error),
            false,
        );
    }

    fn add(&mut self, key: String, title: Message, detail: Message, settings: bool) {
        if self.found.contains_key(&key) {
            return;
        }
        tracing::warn!("{}. {}", title.english(), detail.english());
        let mut finding = Finding::said(key.clone(), Category::Project, Severity::Warning, title)
            .detail_said(detail);
        if settings {
            finding = finding.action_said(
                Message::new("Physics.Problem.OpenSettings", "Open Physics settings"),
                Action::OpenSettings {
                    window: SettingsWindow::Project,
                    page: Some("Collision".into()),
                },
            );
        }
        self.found.insert(key, finding);
        self.changed = true;
    }

    /// Start over: what is still wrong is reported again.
    pub fn clear(&mut self) {
        self.changed = true;
        self.found.clear();
    }

    /// Show what changed since the last call.
    pub fn publish(&mut self) {
        if std::mem::take(&mut self.changed) {
            pulsar_findings::publish(SOURCE, self.found.values().cloned().collect());
        }
    }

    #[cfg(test)]
    pub fn findings(&self) -> impl Iterator<Item = &Finding> {
        self.found.values()
    }

    #[cfg(test)]
    pub fn keys(&self) -> Vec<&str> {
        self.found.keys().map(String::as_str).collect()
    }
}
