//! Reading the project's physics files on the simulation's thread, and
//! knowing when one changed.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use pulsar_scenedb::World;

use crate::file_types::{COLLISION_LAYERS_EXT, PHYSICS_MATERIAL_EXT};

/// Counts the changes to the project's physics materials and layer tables.
static CHANGES: AtomicU64 = AtomicU64::new(0);

pub fn changes() -> u64 {
    CHANGES.load(Ordering::Acquire)
}

/// The file at `path` changed ([`AssetChangedRegistration`]): a running
/// simulation reads its materials and layers again on its next run.
///
/// [`AssetChangedRegistration`]: engine_backend::scene::game_hooks::AssetChangedRegistration
pub fn asset_changed(_world: &mut World, path: &Path) -> usize {
    let ours = path.extension().is_some_and(|extension| {
        [PHYSICS_MATERIAL_EXT, COLLISION_LAYERS_EXT]
            .iter()
            .any(|ours| extension.eq_ignore_ascii_case(ours))
    });
    if ours {
        CHANGES.fetch_add(1, Ordering::AcqRel);
    }
    usize::from(ours)
}

/// The text of the project file an authored reference names: relative to the
/// project or to its `assets` folder, as the packager resolves it.
pub fn read_text(reference: &str) -> Result<String, String> {
    let reference = Path::new(reference.trim());
    let root = engine_state::get_project_path().map(PathBuf::from);
    let candidates = match root {
        Some(root) if !reference.is_absolute() => {
            vec![root.join(reference), root.join("assets").join(reference)]
        }
        _ => vec![reference.to_path_buf()],
    };
    let path = candidates
        .iter()
        .find(|path| engine_fs::virtual_fs::is_file(path))
        .ok_or("there is no such file in the project")?;
    let bytes = engine_fs::virtual_fs::read_file(path).map_err(|error| error.to_string())?;
    String::from_utf8(bytes).map_err(|_| "it is not a text file".to_owned())
}
