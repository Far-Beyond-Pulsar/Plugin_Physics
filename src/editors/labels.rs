//! The shown names of the asset models' enums and built-in presets. The asset
//! modules are also compiled into games, without the editor, so their own
//! names stay English and the editor translates them here.

use crate::assets::layers::{LayerFix, LayerPreset, RenameError, MAX_LAYERS};
use crate::assets::material::{CombineRule, MaterialFix, SurfaceType};

pub fn surface(surface: SurfaceType) -> String {
    let key = match surface {
        SurfaceType::Default => "Physics.Surface.Default",
        SurfaceType::Concrete => "Physics.Surface.Concrete",
        SurfaceType::Stone => "Physics.Surface.Stone",
        SurfaceType::Dirt => "Physics.Surface.Dirt",
        SurfaceType::Sand => "Physics.Surface.Sand",
        SurfaceType::Grass => "Physics.Surface.Grass",
        SurfaceType::Wood => "Physics.Surface.Wood",
        SurfaceType::Metal => "Physics.Surface.Metal",
        SurfaceType::Glass => "Physics.Surface.Glass",
        SurfaceType::Plastic => "Physics.Surface.Plastic",
        SurfaceType::Rubber => "Physics.Surface.Rubber",
        SurfaceType::Ice => "Physics.Surface.Ice",
        SurfaceType::Cloth => "Physics.Surface.Cloth",
        SurfaceType::Flesh => "Physics.Surface.Flesh",
        SurfaceType::Asphalt => "Physics.Surface.Asphalt",
        SurfaceType::Gravel => "Physics.Surface.Gravel",
        SurfaceType::Mud => "Physics.Surface.Mud",
        SurfaceType::Snow => "Physics.Surface.Snow",
    };
    rust_i18n::t!(key).to_string()
}

pub fn rule(rule: CombineRule) -> String {
    let key = match rule {
        CombineRule::Average => "Physics.Combine.Average",
        CombineRule::Min => "Physics.Combine.Min",
        CombineRule::Multiply => "Physics.Combine.Multiply",
        CombineRule::Max => "Physics.Combine.Max",
    };
    rust_i18n::t!(key).to_string()
}

pub fn rule_hint(rule: CombineRule) -> String {
    let key = match rule {
        CombineRule::Average => "Physics.Combine.AverageHint",
        CombineRule::Min => "Physics.Combine.MinHint",
        CombineRule::Multiply => "Physics.Combine.MultiplyHint",
        CombineRule::Max => "Physics.Combine.MaxHint",
    };
    rust_i18n::t!(key).to_string()
}

pub fn material_fix(fix: MaterialFix) -> String {
    let key = match fix {
        MaterialFix::ClampFriction => "Physics.Fix.ClampFriction",
        MaterialFix::ClampRestitution => "Physics.Fix.ClampRestitution",
        MaterialFix::ResetDensity => "Physics.Fix.ResetDensity",
    };
    rust_i18n::t!(key).to_string()
}

pub fn layer_fix(fix: &LayerFix) -> String {
    let key = match fix {
        LayerFix::SymmetrizePair { collide: true, .. } => "Physics.Fix.BothCollide",
        LayerFix::SymmetrizePair { collide: false, .. } => "Physics.Fix.NeitherCollide",
        LayerFix::RemoveDanglingReference { .. } => "Physics.Fix.RemoveReference",
        LayerFix::Rename { .. } => "Physics.Fix.Rename",
        LayerFix::Deduplicate { .. } => "Physics.Fix.RemoveRepeats",
        LayerFix::AddDefaultLayer => "Physics.Fix.AddDefault",
        LayerFix::TrimToLimit => {
            return rust_i18n::t!("Physics.Fix.TrimLayers", count = MAX_LAYERS).to_string()
        }
    };
    rust_i18n::t!(key).to_string()
}

/// A sentence of the asset models (an issue's), in the current language.
pub fn said(message: &pulsar_findings::Message) -> String {
    message.shown(&|key| rust_i18n::t!(key).into_owned())
}

/// A translation key: the inspector keeps it and translates while drawing.
pub fn rename_error_key(error: RenameError) -> &'static str {
    match error {
        RenameError::Empty => "Physics.Rename.Empty",
        RenameError::Duplicate => "Physics.Rename.Duplicate",
    }
}

/// The heading of a material preset category (`Preset::category`).
pub fn preset_category(category: &str) -> String {
    let key = match category {
        "Engine" => "Physics.PresetCategory.Engine",
        "Natural" => "Physics.PresetCategory.Natural",
        "Man-made" => "Physics.PresetCategory.ManMade",
        "Special" => "Physics.PresetCategory.Special",
        other => return other.to_string(),
    };
    rust_i18n::t!(key).to_string()
}

/// The name and description of a built-in collision layer preset.
pub fn layer_preset(preset: &LayerPreset) -> (String, String) {
    let (name, description) = match preset.name {
        "Single layer" => (
            "Physics.LayerPreset.SingleName",
            "Physics.LayerPreset.SingleDescription",
        ),
        "Shooter" => (
            "Physics.LayerPreset.ShooterName",
            "Physics.LayerPreset.ShooterDescription",
        ),
        "Platformer" => (
            "Physics.LayerPreset.PlatformerName",
            "Physics.LayerPreset.PlatformerDescription",
        ),
        "Vehicles" => (
            "Physics.LayerPreset.VehiclesName",
            "Physics.LayerPreset.VehiclesDescription",
        ),
        "Top-down RPG" => (
            "Physics.LayerPreset.RpgName",
            "Physics.LayerPreset.RpgDescription",
        ),
        _ => return (preset.name.to_string(), preset.description.to_string()),
    };
    (
        rust_i18n::t!(name).to_string(),
        rust_i18n::t!(description).to_string(),
    )
}

/// The tab name of a file that has none yet (`Asset::KIND`).
pub fn new_document(kind: &str) -> String {
    let key = match kind {
        "collision layers" => "Physics.Document.NewLayers",
        "physics material" => "Physics.Document.NewMaterial",
        "skeletal physics asset" => "Physics.Document.NewRig",
        other => return format!("New {other}"),
    };
    rust_i18n::t!(key).to_string()
}

#[cfg(test)]
mod said_tests {
    use crate::assets::layers::{CollisionLayers, Layer};
    use crate::assets::material::PhysicsMaterial;
    use crate::assets::Issue;
    use pulsar_findings::Message;

    /// The English file holds the text the code has, and the other
    /// languages translate it.
    fn check(message: &Message) {
        assert_eq!(rust_i18n::t!(message.key, locale = "en"), message.template);
        assert_ne!(rust_i18n::t!(message.key, locale = "ja"), message.template);
    }

    #[test]
    fn the_issues_of_broken_assets_are_translated() {
        let mut layers = CollisionLayers::default();
        layers.layers.push(Layer::new("A"));
        layers.layers.push(Layer::new("A"));
        layers.layers.push(Layer::new(""));
        layers.layers[0].collides_with.push("Ghost".into());
        let mut material = PhysicsMaterial::default();
        material.friction = -1.0;
        material.density = 0.0;
        fn texts<F>(issues: Vec<Issue<F>>) -> Vec<Message> {
            issues.into_iter().map(|issue| issue.text).collect()
        }
        let mut all = texts(layers.validate());
        all.extend(texts(material.validate()));
        assert!(all.len() > 3);
        all.iter().for_each(check);
    }

    #[test]
    fn the_findings_of_a_running_level_are_translated() {
        let mut problems = crate::problems::Problems::default();
        problems.table("a.physlayers", "bad");
        problems.layer("Water", true);
        problems.layer("Fire", false);
        problems.material("a.physmat", "bad");
        for finding in problems.findings() {
            check(finding.title_message.as_ref().unwrap());
            check(finding.detail_message.as_ref().unwrap());
            for button in &finding.actions {
                check(button.label_message.as_ref().unwrap());
            }
        }
    }
}
