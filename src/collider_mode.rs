//! Drag handles that resize the selected object's `ColliderComponent`s, in
//! Level Edit. A drag shows as it goes and is one undo step on
//! release; Escape puts the old size back. Away from a handle the pointer does
//! what it does in Level Edit.
//!
//! Boxes, spheres, capsules, cylinders and cones have handles. A collider made
//! from a mesh takes its size from the mesh.

use engine_backend::scene::SceneWorldExt;
use glam::{DQuat, DVec3, Vec3};
use physics_api::collider::{ColliderShape as Placed, Description};
use physics_api::world::Shape;
use pulsar_world_registry::pulsar_scene_model::attachments;
use ui_level_editor::extend::handles::{
    self, AxisDrag, BoxShape, Dot, Face, HandleTarget, HandleValue, PropertyDrag, View, Writes,
};
use ui_level_editor::scene_edit::objects;
use ui_level_editor::tool_modes::EditorCommand;
use ui_level_editor::{
    LevelEditorState, PointerKind, StatusReadout, ToolMode, ToolModeContext, ToolModeId,
    ToolOverlay, ToolPointerEvent, ToolPointerResult,
};

use crate::components::*;
use crate::outline::Frame;

pub(crate) const COLLIDER_MODE: ToolModeId = ToolModeId("physics.colliders");

const HANDLE_COLOR: [f32; 4] = [1.0, 0.72, 0.16, 1.0];
/// The smallest size a drag leaves, in metres.
const LEAST: f32 = 0.01;

/// What a handle changes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Grip {
    Face(Face),
    Radius,
    Height,
}

/// How many times larger a collider is than its properties say, along each of
/// them: the object's scale, when the collider follows it.
#[derive(Clone, Copy)]
struct Factors {
    center: Vec3,
    half_extents: Vec3,
    radius: f32,
    height: f32,
}

impl Factors {
    /// Read off a collider of size one.
    fn of(description: &Description, scale: [f32; 3]) -> Option<Self> {
        let unit = Description {
            center: [1.0; 3],
            half_extents: [1.0; 3],
            radius: 1.0,
            height: 1.0,
            ..description.clone()
        };
        let placed = unit.placed(scale)?;
        let Placed::Is(shape) = placed.shape else {
            return None;
        };
        let mut factors = Self {
            center: placed.position,
            half_extents: Vec3::ONE,
            radius: 1.0,
            height: 1.0,
        };
        match shape {
            Shape::Box { half_extents } => factors.half_extents = half_extents,
            Shape::Sphere { radius } => factors.radius = radius,
            // A capsule grows by its length from tip to tip: 3 for this one.
            Shape::Capsule { radius, height } => {
                factors.radius = radius;
                factors.height = (height + 2.0 * radius) / 3.0;
            }
            Shape::Cylinder { radius, height } | Shape::Cone { radius, height } => {
                factors.radius = radius;
                factors.height = height;
            }
        }
        Some(factors)
    }
}

/// A collider of the selection, as it lies in the world.
#[derive(Clone)]
struct Collider {
    target: HandleTarget,
    description: Description,
    factors: Factors,
    shape: Shape,
    center: DVec3,
    rotation: DQuat,
    /// The object's turn, which its `center` property is in.
    object: DQuat,
}

impl Collider {
    fn dots(&self) -> Vec<Dot<Grip>> {
        let at = |local: DVec3, out: DVec3, grip| Dot {
            id: grip,
            position: self.center + self.rotation * local,
            axis: self.rotation * out,
            color: HANDLE_COLOR,
            size: 9.0,
        };
        let around = [DVec3::X, DVec3::NEG_X, DVec3::Z, DVec3::NEG_Z];
        let ends = [DVec3::Y, DVec3::NEG_Y];
        match self.shape {
            Shape::Box { half_extents } => BoxShape {
                center: self.center,
                rotation: self.rotation,
                half: half_extents.as_dvec3(),
            }
            .dots(HANDLE_COLOR)
            .map(|dot| Dot {
                id: Grip::Face(dot.id),
                position: dot.position,
                axis: dot.axis,
                color: dot.color,
                size: dot.size,
            })
            .to_vec(),
            Shape::Sphere { radius } => around
                .into_iter()
                .chain(ends)
                .map(|out| at(out * f64::from(radius), out, Grip::Radius))
                .collect(),
            Shape::Capsule { radius, height } => {
                let (radius, half) = (f64::from(radius), f64::from(height) * 0.5);
                let sides = around.map(|out| at(out * radius, out, Grip::Radius));
                let tips = ends.map(|out| at(out * (half + radius), out, Grip::Height));
                sides.into_iter().chain(tips).collect()
            }
            Shape::Cylinder { radius, height } | Shape::Cone { radius, height } => {
                let (radius, half) = (f64::from(radius), f64::from(height) * 0.5);
                // A cone is widest at its foot.
                let foot = match self.shape {
                    Shape::Cone { .. } => DVec3::NEG_Y * half,
                    _ => DVec3::ZERO,
                };
                let sides = around.map(|out| at(foot + out * radius, out, Grip::Radius));
                let caps = ends.map(|out| at(out * half, out, Grip::Height));
                sides.into_iter().chain(caps).collect()
            }
        }
    }

    /// The properties a drag of `grip` writes, as they are now.
    fn before(&self, grip: Grip) -> Writes {
        let d = &self.description;
        match grip {
            Grip::Face(_) => vec![
                ("half_extents", HandleValue::Triple(d.half_extents)),
                ("center", HandleValue::Triple(d.center)),
            ],
            Grip::Radius => vec![("radius", HandleValue::Number(d.radius))],
            Grip::Height => vec![("height", HandleValue::Number(d.height))],
        }
    }

    /// The properties after `grip` was dragged `travel` metres outward.
    fn after(&self, grip: Grip, travel: f64) -> Option<Writes> {
        let factors = self.factors;
        let d = &self.description;
        let travel_f = travel as f32;
        let grown = |value: f32, factor: f32| (factor.abs() > 1e-4).then(|| value / factor);
        Some(match grip {
            Grip::Face(face) => {
                let Shape::Box { half_extents } = self.shape else {
                    return None;
                };
                let shape = BoxShape {
                    center: self.center,
                    rotation: self.rotation,
                    half: half_extents.as_dvec3(),
                };
                let moved = shape.moved(face, travel, f64::from(LEAST) * 2.0);
                let mut half = d.half_extents;
                half[face.axis] = grown(
                    moved.half[face.axis] as f32,
                    factors.half_extents[face.axis],
                )?;
                // The opposite face stays, so the centre goes half the way.
                let shift = (self.object.inverse() * (moved.center - shape.center)).as_vec3();
                let mut center = d.center;
                for axis in 0..3 {
                    center[axis] += grown(shift[axis], factors.center[axis]).unwrap_or(0.0);
                }
                vec![
                    ("half_extents", HandleValue::Triple(half)),
                    ("center", HandleValue::Triple(center)),
                ]
            }
            Grip::Radius => {
                let now = match self.shape {
                    Shape::Sphere { radius }
                    | Shape::Capsule { radius, .. }
                    | Shape::Cylinder { radius, .. }
                    | Shape::Cone { radius, .. } => radius,
                    Shape::Box { .. } => return None,
                };
                let radius = grown((now + travel_f).max(LEAST), factors.radius)?;
                vec![("radius", HandleValue::Number(radius))]
            }
            // Both ends move, so the centre stays.
            Grip::Height => {
                let height = match self.shape {
                    Shape::Capsule { radius, height } => {
                        let tips = height + 2.0 * radius + 2.0 * travel_f;
                        (grown(tips, factors.height)? - 2.0 * d.radius).max(0.0)
                    }
                    Shape::Cylinder { height, .. } | Shape::Cone { height, .. } => {
                        grown((height + 2.0 * travel_f).max(LEAST), factors.height)?
                    }
                    _ => return None,
                };
                vec![("height", HandleValue::Number(height))]
            }
        })
    }
}

/// The colliders of the selected object; none while it is locked or hidden.
fn selected(state: &LevelEditorState) -> Vec<Collider> {
    let Some(object_id) = state.scene.selected_object() else {
        return Vec::new();
    };
    let world = state.scene.world();
    let Some(owner) = world.entity_for(&object_id) else {
        return Vec::new();
    };
    if objects::get_object_visibility(&world, &object_id)
        .is_some_and(|(visible, locked)| !visible || locked)
    {
        return Vec::new();
    }
    let Some(frame) = Frame::of(&world, owner) else {
        return Vec::new();
    };
    let scale = world
        .get::<pulsar_world_registry::pulsar_scene_model::Transform>(owner)
        .map_or([1.0; 3], |transform| transform.load().scale);
    let object = frame.rotation.as_dquat();
    attachments::instances(&world, owner)
        .iter()
        .enumerate()
        .filter_map(|(index, &instance)| {
            let description = world.get::<ColliderComponent>(instance)?.description();
            let placed = description.placed(scale)?;
            let Placed::Is(shape) = placed.shape else {
                return None;
            };
            Some(Collider {
                target: HandleTarget {
                    object_id: object_id.clone(),
                    index,
                    class: COLLIDER_CLASS_NAME,
                },
                factors: Factors::of(&description, scale)?,
                shape,
                center: frame.point(placed.position),
                rotation: object * placed.rotation.as_dquat(),
                object,
                description,
            })
        })
        .collect()
}

/// A drag under way: the collider as it was found, so each move is worked out
/// afresh.
#[derive(Clone)]
struct Drag {
    collider: Collider,
    grip: Grip,
    line: AxisDrag,
    writes: PropertyDrag,
}

#[derive(Clone, Default)]
struct ColliderTool {
    drag: Option<Drag>,
}

ui_level_editor::plugin_state!(ColliderTool);

fn take(state: &mut LevelEditorState) -> Option<Drag> {
    state.editor.plugins.get_mut::<ColliderTool>().drag.take()
}

fn finish(state: &mut LevelEditorState) -> bool {
    let Some(drag) = take(state) else {
        return false;
    };
    let label = rust_i18n::t!("Physics.Colliders.Edit").into_owned();
    drag.writes.finish(state, label);
    true
}

fn cancel(state: &mut LevelEditorState) -> bool {
    let Some(drag) = take(state) else {
        return false;
    };
    drag.writes.cancel(state);
    true
}

fn press(event: &ToolPointerEvent, ctx: &mut ToolModeContext) -> ToolPointerResult {
    // A release that never came.
    finish(ctx.state);
    let mods = event.holding_mods;
    if ctx.state.play.pie.active || mods.alt || mods.shift {
        return ToolPointerResult::PassThrough;
    }
    let Some(view) = View::of(ctx) else {
        return ToolPointerResult::PassThrough;
    };
    for collider in selected(ctx.state) {
        let dots = collider.dots();
        let Some(dot) = handles::pick(&view, &dots, event.norm_x, event.norm_y) else {
            continue;
        };
        // Seen end on, a handle cannot be dragged.
        let Some(line) = AxisDrag::begin(&view, dot.position, dot.axis, event.norm_x, event.norm_y)
        else {
            continue;
        };
        let grip = dot.id;
        let writes = PropertyDrag::new(collider.target.clone(), collider.before(grip));
        ctx.state.editor.plugins.get_mut::<ColliderTool>().drag = Some(Drag {
            collider,
            grip,
            line,
            writes,
        });
        return ToolPointerResult::Consumed;
    }
    ToolPointerResult::PassThrough
}

fn follow(event: &ToolPointerEvent, ctx: &mut ToolModeContext) -> ToolPointerResult {
    let view = View::of(ctx);
    let Some(mut drag) = take(ctx.state) else {
        return ToolPointerResult::PassThrough;
    };
    let after = view
        .and_then(|view| drag.line.travel(&view, event.norm_x, event.norm_y))
        .and_then(|travel| drag.collider.after(drag.grip, travel));
    if let Some(after) = after {
        drag.writes.show(ctx.state, after);
    }
    ctx.state.editor.plugins.get_mut::<ColliderTool>().drag = Some(drag);
    ToolPointerResult::Consumed
}

#[derive(Clone, Copy, Default)]
pub(crate) struct ColliderMode;

impl ToolMode for ColliderMode {
    fn id(&self) -> ToolModeId {
        COLLIDER_MODE
    }

    // Not in the picker: it works on the selection in Level Edit.
    fn listed(&self) -> bool {
        false
    }

    fn applies_to_selection(&self, state: &LevelEditorState) -> bool {
        !selected(state).is_empty()
    }

    fn label(&self) -> String {
        rust_i18n::t!("Physics.Colliders.Mode").to_string()
    }

    fn icon(&self) -> ui::IconName {
        ui::IconName::FrameSelect
    }

    fn description(&self) -> String {
        rust_i18n::t!("Physics.Colliders.Description").to_string()
    }

    fn on_mode_entered(&mut self, _: &mut ToolModeContext) {}

    fn on_mode_exited(&mut self, ctx: &mut ToolModeContext) {
        cancel(ctx.state);
    }

    fn status(&self, _: &ToolModeContext) -> Option<StatusReadout> {
        Some(StatusReadout {
            text: rust_i18n::t!("Physics.Colliders.Hint").to_string(),
            tooltip: None,
        })
    }

    fn overlay(&self, state: &LevelEditorState) -> ToolOverlay {
        let mut overlay = ToolOverlay::default();
        for collider in selected(state) {
            handles::draw(&mut overlay, &collider.dots());
        }
        overlay
    }

    fn on_pointer(
        &mut self,
        event: &ToolPointerEvent,
        ctx: &mut ToolModeContext,
    ) -> ToolPointerResult {
        let left = event.button == Some(gpui::MouseButton::Left);
        match event.kind {
            PointerKind::Down if left => press(event, ctx),
            PointerKind::Drag => follow(event, ctx),
            PointerKind::Up if left && finish(ctx.state) => ToolPointerResult::Consumed,
            _ => ToolPointerResult::PassThrough,
        }
    }

    fn on_command(&mut self, command: EditorCommand, ctx: &mut ToolModeContext) -> bool {
        command == EditorCommand::Cancel && cancel(ctx.state)
    }

    fn clone_box(&self) -> Box<dyn ToolMode> {
        Box::new(*self)
    }
}
