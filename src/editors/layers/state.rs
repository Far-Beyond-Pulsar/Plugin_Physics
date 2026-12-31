//! State the layers editor's panels share beyond the document: which layer
//! is selected, and the operations that change the layer list while keeping
//! that selection pointing at the right layer.

use gpui::*;

use crate::assets::layers::CollisionLayers;
pub use crate::editors::common::document::Document;

pub type Doc = Entity<Document<CollisionLayers>>;
pub type Sel = Entity<LayerSelection>;

/// Which layer the panels are looking at.
#[derive(Default)]
pub struct LayerSelection {
    selected: Option<usize>,
    /// See [`Self::switches`].
    switches: u64,
}

impl LayerSelection {
    /// The selected layer, if it still exists in a list of `len` layers.
    pub fn current(&self, len: usize) -> Option<usize> {
        self.selected.filter(|i| *i < len)
    }

    pub fn select(&mut self, index: Option<usize>, cx: &mut Context<Self>) {
        if self.selected != index {
            self.switch(index, cx);
        }
    }

    /// Select another layer, even if it now has the place of the last one.
    fn switch(&mut self, index: Option<usize>, cx: &mut Context<Self>) {
        self.selected = index;
        self.switches += 1;
        cx.notify();
    }

    /// The selected layer is now at `index`.
    pub fn moved_to(&mut self, index: usize, cx: &mut Context<Self>) {
        if self.selected != Some(index) {
            self.selected = Some(index);
            cx.notify();
        }
    }

    /// Counts the times another layer was selected. It stays the same while
    /// the selected layer only changes places.
    pub fn switches(&self) -> u64 {
        self.switches
    }
}

/// Add a layer and select it. Does nothing at the 32-layer limit.
pub fn add_layer(doc: &Doc, sel: &Sel, cx: &mut App) {
    let mut added = None;
    doc.update(cx, |d, cx| {
        d.edit("Physics.Edit.AddLayer", None, cx, |set| {
            added = set.add(None)
        })
    });
    if let Some(i) = added {
        sel.update(cx, |s, cx| s.select(Some(i), cx));
    }
}

/// Remove layer `i`, selecting its neighbour.
pub fn remove_layer(doc: &Doc, sel: &Sel, i: usize, cx: &mut App) {
    let mut left = 0;
    doc.update(cx, |d, cx| {
        d.edit("Physics.Edit.DeleteLayer", None, cx, |set| {
            set.remove(i);
            left = set.len();
        })
    });
    let next = if left == 0 {
        None
    } else {
        Some(i.min(left - 1))
    };
    sel.update(cx, |s, cx| s.switch(next, cx));
}

/// Duplicate layer `i` and select the copy.
pub fn duplicate_layer(doc: &Doc, sel: &Sel, i: usize, cx: &mut App) {
    let mut copy = None;
    doc.update(cx, |d, cx| {
        d.edit("Physics.Edit.DuplicateLayer", None, cx, |set| {
            copy = set.duplicate(i)
        })
    });
    if let Some(c) = copy {
        sel.update(cx, |s, cx| s.select(Some(c), cx));
    }
}

/// Move layer `i` by `delta` places. The selected layer stays the same one,
/// whether it is the one that moves or not; with none selected, `i` becomes it.
pub fn move_layer(doc: &Doc, sel: &Sel, i: usize, delta: isize, cx: &mut App) {
    let len = doc.read(cx).asset().len() as isize;
    let target = (i as isize + delta).clamp(0, len - 1) as usize;
    if target == i {
        return;
    }
    doc.update(cx, |d, cx| {
        d.edit("Physics.Edit.ReorderLayers", None, cx, |set| {
            set.move_layer(i, target)
        })
    });
    let selected = sel.read(cx).current(len as usize);
    sel.update(cx, |s, cx| match selected {
        Some(selected) => s.moved_to(place_after_move(selected, i, target), cx),
        None => s.select(Some(target), cx),
    });
}

/// Where the layer at `at` is after the one at `from` moved to `to`.
fn place_after_move(at: usize, from: usize, to: usize) -> usize {
    if at == from {
        to
    } else if from < at && at <= to {
        at - 1
    } else if to <= at && at < from {
        at + 1
    } else {
        at
    }
}

#[cfg(test)]
mod tests {
    use super::place_after_move;

    #[test]
    fn a_place_follows_its_layer() {
        for from in 0..5 {
            for to in 0..5 {
                let mut layers: Vec<usize> = (0..5).collect();
                let moved = layers.remove(from);
                layers.insert(to, moved);
                for at in 0..5 {
                    assert_eq!(layers[place_after_move(at, from, to)], at, "{from} to {to}");
                }
            }
        }
    }
}
