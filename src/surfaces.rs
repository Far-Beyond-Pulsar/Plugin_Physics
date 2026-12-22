//! Physics materials as the simulation uses them: what a collider's
//! `.physmat` file says about friction, bounce, density and the surface's
//! name.

use std::collections::HashMap;

use rapier3d::prelude::{CoefficientCombineRule, Collider, ColliderBuilder};

use crate::assets::material::{CombineRule, PhysicsMaterial, SurfaceType};
use crate::assets::Asset;

/// What a collider is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    friction: f32,
    restitution: f32,
    friction_rule: CoefficientCombineRule,
    restitution_rule: CoefficientCombineRule,
    /// kg/m³.
    density: f32,
    pub kind: SurfaceType,
}

impl Default for Surface {
    /// A collider without a material: the solver's own defaults.
    fn default() -> Self {
        let collider = ColliderBuilder::ball(1.0).build();
        Self {
            friction: collider.friction(),
            restitution: collider.restitution(),
            friction_rule: collider.friction_combine_rule(),
            restitution_rule: collider.restitution_combine_rule(),
            density: ColliderBuilder::default_density(),
            kind: SurfaceType::Default,
        }
    }
}

fn rule(rule: CombineRule) -> CoefficientCombineRule {
    match rule {
        CombineRule::Average => CoefficientCombineRule::Average,
        CombineRule::Min => CoefficientCombineRule::Min,
        CombineRule::Multiply => CoefficientCombineRule::Multiply,
        CombineRule::Max => CoefficientCombineRule::Max,
    }
}

impl From<&PhysicsMaterial> for Surface {
    fn from(material: &PhysicsMaterial) -> Self {
        let positive = |v: f32| if v.is_finite() { v.max(0.0) } else { 0.0 };
        Self {
            friction: positive(material.friction),
            restitution: positive(material.restitution),
            friction_rule: rule(material.friction_combine),
            restitution_rule: rule(material.restitution_combine),
            density: positive(material.density),
            kind: material.surface,
        }
    }
}

impl Surface {
    /// Make `collider` of this.
    pub fn apply(&self, collider: &mut Collider) {
        collider.set_friction(self.friction);
        collider.set_restitution(self.restitution);
        collider.set_friction_combine_rule(self.friction_rule);
        collider.set_restitution_combine_rule(self.restitution_rule);
        collider.set_density(self.density);
    }
}

/// The materials read so far, by the reference that names them. One that
/// cannot be read is remembered as such.
#[derive(Default)]
pub struct Surfaces(HashMap<String, Result<Surface, String>>);

impl Surfaces {
    /// The material `reference` names, read on first use. Empty: none.
    pub fn get(&mut self, reference: &str) -> Result<Surface, String> {
        if reference.trim().is_empty() {
            return Ok(Surface::default());
        }
        if let Some(known) = self.0.get(reference) {
            return known.clone();
        }
        let read = super::project_files::read_text(reference)
            .and_then(|text| PhysicsMaterial::parse(&text))
            .map(|(material, _)| Surface::from(&material));
        self.0.insert(reference.to_owned(), read.clone());
        read
    }

    /// Read every material again when it is next used.
    pub fn forget(&mut self) {
        self.0.clear();
    }
}
