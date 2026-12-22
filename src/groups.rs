//! The project's collision layers as the simulation uses them: which Rapier
//! groups a layer's name stands for.
//!
//! The project chooses its `.physlayers` table in its physics settings
//! ([`crate::settings`]). Without one, layers are off: everything collides
//! with everything. With one, a name the table lacks falls back to
//! `Default`, and is reported ([`crate::problems`]).

use std::collections::HashMap;

use physics_api::world::LayerMask;
use rapier3d::prelude::{Group, InteractionGroups, InteractionTestMode};

use crate::assets::layers::{CollisionLayers, MAX_LAYERS};
use crate::assets::Asset;

/// The layer of an object that names none.
pub const DEFAULT_LAYER: &str = "Default";

/// A layer table, resolved. The default is no table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layers {
    /// Each layer's membership and filter bits; `None`: layers are off.
    groups: Option<HashMap<String, (u32, u32)>>,
}

impl From<&CollisionLayers> for Layers {
    fn from(table: &CollisionLayers) -> Self {
        let layers = table.layers.iter().enumerate().take(MAX_LAYERS);
        let mut groups = HashMap::new();
        for (index, layer) in layers {
            // A repeated name means the first, as the table's own lookup does.
            groups
                .entry(layer.name.clone())
                .or_insert((table.membership_bit(index), table.filter_mask(index)));
        }
        Self {
            groups: Some(groups),
        }
    }
}

fn named(name: &str) -> &str {
    match name.trim() {
        "" => DEFAULT_LAYER,
        name => name,
    }
}

impl Layers {
    /// The table in the project file `path`.
    pub fn load(path: &str) -> Result<Self, String> {
        let text = super::project_files::read_text(path)?;
        CollisionLayers::parse(&text).map(|(table, _)| Self::from(&table))
    }

    /// Whether the project has a table.
    pub fn on(&self) -> bool {
        self.groups.is_some()
    }

    /// Whether `name` means something: it is in the table, or, without one,
    /// it is the layer every object is on.
    pub fn knows(&self, name: &str) -> bool {
        let name = named(name);
        match &self.groups {
            Some(groups) => groups.contains_key(name),
            None => name == DEFAULT_LAYER,
        }
    }

    /// The groups of a collider on layer `name`.
    pub fn groups(&self, name: &str) -> InteractionGroups {
        let found = self.groups.as_ref().and_then(|groups| {
            groups
                .get(named(name))
                .or_else(|| groups.get(DEFAULT_LAYER))
        });
        match found {
            Some(&(memberships, filter)) => InteractionGroups::new(
                Group::from_bits_retain(memberships),
                Group::from_bits_retain(filter),
                InteractionTestMode::And,
            ),
            None => InteractionGroups::all(),
        }
    }

    /// The layers in the comma-separated `names`; empty: all of them.
    /// `unknown` hears each name the table lacks, which selects nothing.
    /// Without a table, every layer.
    pub fn mask(&self, names: &str, mut unknown: impl FnMut(&str)) -> LayerMask {
        let mut names = names
            .split(',')
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .peekable();
        if names.peek().is_none() {
            return LayerMask::ALL;
        }
        let Some(groups) = &self.groups else {
            names.for_each(|name| {
                if !self.knows(name) {
                    unknown(name);
                }
            });
            return LayerMask::ALL;
        };
        LayerMask(names.fold(0, |mask, name| match groups.get(name) {
            Some((bit, _)) => mask | bit,
            None => {
                unknown(name);
                mask
            }
        }))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::assets::layers::Layer;

    /// `World` meets everything; `Player` and `Enemy` meet only it.
    pub(crate) fn table() -> CollisionLayers {
        let mut table = CollisionLayers::default();
        table.layers = ["Default", "World", "Player", "Enemy"]
            .map(Layer::new)
            .into();
        for layer in 0..4 {
            table.set_pair(1, layer, true);
        }
        table.set_pair(0, 0, true);
        table
    }

    #[test]
    fn a_layers_groups_are_its_row_of_the_table() {
        let layers = Layers::from(&table());
        let meets = |a: &str, b: &str| layers.groups(a).test(layers.groups(b));
        assert!(meets("Player", "World") && meets("World", "Enemy"));
        assert!(!meets("Player", "Enemy") && !meets("Player", "Player"));
        // An unknown name and none at all are the default layer.
        assert!(!layers.knows("Enemies") && layers.knows(""));
        assert!(meets("Enemies", "World") && !meets("Enemies", "Player"));
    }

    #[test]
    fn without_a_table_everything_meets_and_every_query_sees_all() {
        let layers = Layers::default();
        assert_eq!(layers.groups("Player"), InteractionGroups::all());
        let mut unknown = Vec::new();
        assert_eq!(
            layers.mask("Player, Default", |n| unknown.push(n.to_owned())),
            LayerMask::ALL
        );
        assert_eq!(unknown, ["Player"]);
    }

    #[test]
    fn a_list_of_names_is_their_bits() {
        let layers = Layers::from(&table());
        let mut unknown = Vec::new();
        let mut mask = |names: &str| layers.mask(names, |n| unknown.push(n.to_owned())).0;
        assert_eq!(mask("World, Enemy"), 0b1010);
        assert_eq!(mask(" "), u32::MAX);
        assert_eq!(mask("Wrold"), 0);
        assert_eq!(unknown, ["Wrold"]);
    }
}
