//! The open files of the asset editors, as the editor's asset file tools
//! (`plugin_editor_api::AssetFormat`) see and replace them.

use std::path::Path;

use gpui::{App, Context};
use plugin_editor_api::{EditsAsset, OpenAssetState};

use super::common::document::{Document, Status};
use crate::assets::Asset;

impl<A: Asset> EditsAsset for Document<A> {
    fn asset_path(&self) -> Option<&Path> {
        self.path()
    }

    fn asset_state(&self, _cx: &App) -> OpenAssetState {
        if self.is_loading() {
            return OpenAssetState::Reading;
        }
        if let Some(error) = self.unreadable() {
            return OpenAssetState::Unreadable(error.to_owned());
        }
        OpenAssetState::Ready {
            text: self.asset().to_text(),
            // The file does not hold a repair until it is saved. Called saved,
            // the difference would be taken for another program's change.
            saved: !self.is_dirty() && !self.is_repaired(),
            save_failed: match self.status() {
                Some(Status::SaveFailed(error)) => Some(error.clone()),
                _ => None,
            },
        }
    }

    fn replace_asset(&mut self, text: &str, cx: &mut Context<Self>) -> Result<(), String> {
        if !self.can_save() {
            return Err("its editor is still reading the file, or could not read it".to_owned());
        }
        let (asset, _) = A::parse(text)?;
        self.replace("Physics.Edit.ReplaceFile", asset, cx);
        self.save(cx);
        Ok(())
    }
}
