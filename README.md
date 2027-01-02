# Physics

Make objects fall, collide and rest. Physics adds rigid bodies, colliders, joints and character controllers, with editors for friction, bounce and which layers touch.

## Get started

1. Select an object and add a **ColliderComponent**, which gives it a solid shape.
2. To make it move under gravity, also add a **RigidBodyComponent**. A floor needs only the collider.
3. Press **Play in Editor**.

The guide [Physics and collisions](https://github.com/Far-Beyond-Pulsar/docs/blob/main/public/docs/guides/game-dev/physics-and-collisions.md) walks through one example.

The plugin comes with Pulsar and is on by default, so there is nothing to add to your project. To turn it off for a project, add this to the project's `Pulsar.toml`:

```toml
[plugins]
"pulsar.physics" = false
```

## What you need

- The Pulsar editor.

The [current limits](#current-limits) are listed further down.

## For developers

Physics for the Pulsar editor and engine: asset types, five physics
components, and a [Rapier](https://rapier.rs) simulation that runs on its own
thread and stays in step with SceneDB.

This repository is vendored into [Pulsar-Native](https://github.com/Far-Beyond-Pulsar/Pulsar-Native)
as a git submodule at `plugins/vendor/physics_plugin`.

- [What it provides](#what-it-provides)
- [Components](#components)
- [Asset types](#asset-types)
- [The editors](#the-editors)
- [Events](#events)
- [Asking and pushing the scene](#asking-and-pushing-the-scene)
- [Driving bodies step by step](#driving-bodies-step-by-step)
- [How it works](#how-it-works)
- [Adding or changing a component](#adding-or-changing-a-component)
- [Threading, profiling and timing](#threading-profiling-and-timing)
- [Building and testing](#building-and-testing)
- [Current limits](#current-limits)
- [Source layout](#source-layout)

### What it provides

| | |
|---|---|
| Components | `RigidBodyComponent`, `ColliderComponent`, `JointComponent`, `CharacterControllerComponent`, `ForceFieldComponent`, `PhysicsGridComponent`, `RagdollComponent` |
| Asset types | Physics Material (`.physmat`), Collision Layers (`.physlayers`) |
| Editors | A Physics Material editor and a Collision Layers editor, one per asset type |
| Simulation | Rapier 3D on a dedicated `Pulsar-Physics` thread per world |
| Events | Eleven events in Gamma's `physics` namespace, hookable from scripts |
| Solid ground | The still colliders in play answer the engine's `pulsar_solids` query (`physics.colliders`), so a fluid or anything else that asks where the ground is stands on them, also in columns out of a planet's middle. The ones on a body that moves (a door, a lift) it gives apart, as boxes, while someone asks. Still ones that are upright and thin (a pane, a plank fence, a wall of a mesh with its doorways) it also gives as flat panels with their thickness. Each says the surface type its material names |
| Queries and pushes | Rays, sweeps, overlaps, impulses, forces and blasts, for Rust, scripts and Blueprints |
| Profiler | `Physics::*` scopes in the editor's flamegraph |

The crate (`physics_plugin`) is the plugin's root crate: `src/registrations.rs`
is the one place it submits what it contributes (the component classes, the
simulation's component tick, its still colliders as solid
ground, the events offered to scripts and, with the `editor` feature, the editor
provider). Beside it,
`api/` (`physics_api`) is the plugin's contract other plugins read: asking and
pushing the simulated scene (`physics_api::world`), driving bodies inside its
steps (`physics_api::drive`), the character controllers and rigid bodies of a
level (`physics_api::character`, `physics_api::body`: typed, and with no names
looked up in a frame), the shape and place of a collider component without a
simulation (`physics_api::collider`), and the `.physasset`
skeletal physics schema (the animation plugin's editor draws rigs and checks
bone edits against it).

`src/components/legacy` holds the first physics model, `PhysicsComponent` and
`RigidbodyComponent` (moved from Pulsar-Native's `pulsar_physics`,
Pulsar-Native#1605). Levels still carry them, but the simulation reads the
five components above; they go once `level_migrate` moves levels to them. Every `ColliderComponent`
also derives a collision source row, the frame's contract for colliders as
effects see them (`helio_frame_api::collision`: shape, centre, which effects
may use it, and the body's velocity while it moves). Its **Effects** flags say
which effects may use it: with **Affects Fluids** (saved before as
`fog_obstacle`), fluids and participating media flow around it. Physics names no consumer; each places the rows
meant for it in its own join. A game links
it without `editor`, so it builds the components, the simulation and the
asset models but no editor; the editor links it with `editor` and `builtin`.
A DLL build (`editor` without `builtin`) is loaded by the editor's plugin
manager through `export_plugin!`.

### Components

All five appear in the property panel's *Add component* list under
**Physics**. Components are ordinary SceneDB components: they live on
component-instance entities attached to an object, and the object's
`Transform` is what the simulation moves.

What the simulation cannot use is not taken into it, and the log names the
object and says why, once. That is:

- a `Transform`, of the object or of something above it, that is not finite;
- an object under one that has a scale of 0 on any axis;
- a collider whose center, rotation or the sizes its shape uses are not finite;
- a character controller whose `radius` or `height` is not finite.

The object keeps what the simulation already had of it, and is taken in once
the value is corrected. A velocity that is not finite is replaced by the last
one.

#### RigidBodyComponent

Makes an object move under the simulation.

| Property | Meaning |
|---|---|
| `body_type` | `Dynamic` (forces, gravity, collisions), `Kinematic` (follows the object's `Transform`, pushes dynamic bodies) or `Static` (stays where its object is) |
| `mass` | Total mass in kg, whatever the colliders are made of; `0` derives it from the colliders' density (their material's, else 1 kg/m³) |
| `center_of_mass` | Where the body balances, in metres from the object's origin along its axes; used while `custom_center_of_mass` is on, else the colliders decide |
| `inertia` | How hard it is to turn about each of the object's axes, in kg m²; `0` on an axis takes the colliders', scaled to `mass` |
| `gravity_scale`, `linear_damping`, `angular_damping` | Per-body tuning |
| `can_sleep`, `continuous_collision` | Resting and anti-tunnelling |
| `smooth_motion` | Shows a dynamic body between its steps, so it moves evenly at any frame rate. Its `Transform` is then up to one step behind the body. Off by default |
| `lock_position_*`, `lock_rotation_*` | Per-axis constraints |
| `linear_velocity`, `angular_velocity` | The starting velocity; the simulation keeps them current while the body moves, and writing one sets the body's ([A value both sides write](#how-it-works)) |

One body per object: the first body component wins.

##### Bodies under other objects

A body starts where its object is in the world, under any number of parents, and
its colliders are as large. What it does when something above it moves depends
on its type:

- a **dynamic** body stays where physics has it, awake or asleep. Its
  `Transform` is written again for where its parent is now (`src/apart.rs`), so
  writing it still puts the body there, relative to the parent;
- a **kinematic** body goes along at the speed that takes it there, whether a
  script or physics moves what it is under, and takes along what stands on it;
- a **static** body goes along in the same way.

A kinematic or static body does not touch the bodies and characters it is under
(`src/borne.rs`), which it would push away and then follow. Dynamic bodies do.
Giving a body another parent puts it where its `Transform` then says. Under a
physics grid's object the grid decides ([below](#physicsgridcomponent)).

#### ColliderComponent

A collision shape: box, sphere, capsule, cylinder or cone, with `center`,
`rotation` (degrees, about its centre) and `axis`. It attaches to the body on
the same object, or stands as a static fixture when there is none. `is_trigger` makes it a sensor that reports
overlaps instead of blocking. Colliders and bodies find each other in either
order, and when a body is added or removed the collider re-attaches or stays
where it was.

While `scale_with_object` is off, which is the default, the sizes and `center`
are metres and the object's scale does not count. While it is on they are in
the object's own units and grow with its scale, as its mesh does: the built-in
cube is 200 m at scale 1, so a box around it has `half_extents` of 100 at every
scale. A shape stays the kind it is, so on an uneven scale

- a box is exact, unless `rotation` turns it by other than right angles: then
  each edge grows by what the object grows in its direction;
- a sphere takes the largest of the three;
- a capsule, cylinder or cone takes the scale along it for its length (a
  capsule's from tip to tip) and the larger one across it for its radius.

A negative scale mirrors the shape. `physics_api::collider::Placed::scaled` is
the one place that works this out for the simulation, the navmesh and the
viewport; the GPU's placement of the collision source rows
(`helio_frame_api::collision`) does the same. Levels saved before the setting
have it off and play as they did.

`layer` names a layer of the project's collision layers and `physics_material`
a `.physmat` file ([Asset types](#asset-types)); both may change while the
level runs.

Its **Effects** category says which effects may use it as a collision
source (`helio_frame_api::collision`). `affects_fluids` (levels saved before
it carry `fog_obstacle`, read as this): fluids and participating media flow
around it and are pushed by it. `affects_particles` (on by default): particles
whose emitter collides bounce off it. A trigger or a disabled collider is no
source.
Primitive shapes only: a mesh or convex hull collider publishes no source. Its
row carries the body's velocity at the shape's centre and its angular velocity
while the body is awake; static colliders and sleeping bodies write nothing per
frame.

A `ConvexHull` or `TriangleMesh` collider is made from the geometry its object
shows, with everything under it, or from the `.mesh` file it names, placed by
`center` and `rotation` and as large as the object's scale makes it. Colliders
that name the same file at the same scale share one shape in memory
(`src/components/collider_asset.rs`).

##### Under other objects

A collider is where its object is in the world, under any number of parents, and
as large (`src/hierarchy.rs`). What takes it along is the nearest of these:

- a `RigidBodyComponent` or character controller on its own object, or on one
  above it: the collider is then a part of that body, adds to its mass unless
  the body sets one, and never collides with the body's other colliders;
- an object above it, without a body, that a script or the scene moves: the
  collider hangs on a kinematic body that the simulation makes for that object
  (`src/carriers.rs`), so what stands on it is taken along. It goes with ground
  that moves in the same way, such as a house on a planet;
- a physics grid's object above it: it is part of the grid's interior.

One that is under nothing that moves is fixed scenery.

#### JointComponent

Constrains this object's body to another object's (`connected_object`, by
name) or to the world when empty. Kinds: `Fixed`, `Hinge`, `Slider`,
`BallSocket`, `Spring`; with anchors, an axis, optional limits (degrees for
hinges), spring stiffness/damping/rest length and `collide_connected`.
`break_force` removes the joint when its load exceeds it. A joint waits
until both bodies exist and connects as soon as they do.

A hinge or slider has a motor (`motor`: off, velocity or position) with a
target and a `motor_strength`, the most it pushes with. Scripts and
Blueprints use `drive_motor`, `move_motor`, `stop_motor`, `break_joint`,
`reconnect_joint` and `is_broken`. Whether a joint is broken is its `broken`
property, which is saved with the game: a broken joint stays broken after a
load, and after its component is disabled and enabled. `reconnect_joint`,
unsetting `broken` or editing the joint joins it again.

#### CharacterControllerComponent

A kinematic capsule mover built on Rapier's `KinematicCharacterController`:
step height, slope limit, snap-to-ground and skin width. Scripts drive it:

| Property | Direction | Meaning |
|---|---|---|
| `desired_velocity` | in | Walking velocity in m/s, written each frame |
| `vertical_velocity` | in/out | Gravity changes it; set it positive to jump, or to any speed at any time (a launch pad). Set every frame, it holds the character at that speed, gravity or not |
| `grounded` | out | Whether it stood on ground after its last move |
| `height`, `radius` | in | The capsule asked for; both may change while it runs |
| `layer` | in | The collision layer it is on: what stops it, and what queries find it as |
| `capsule_height` | out | The capsule's height now: `height`, or less while there is no room for it |
| `smooth_motion` | in | Shows the character between its moves, so it and its camera move evenly at any frame rate. The `Transform` position is then up to one step behind. Off by default |

A change of size keeps the feet and the object's origin where they are, so
nothing the object carries (a mesh, a camera) jumps: a shorter capsule loses
its top. A taller one takes the new size once it fits, asked again every run,
so a crouched character stays low under a ceiling and stands up past it.

While its object has `pulsar_scene_model::piloted::Piloted` (a character that a
player controls over a network), it moves by the steps it is given there and by
nothing else, each 1/60 s long, and says how it stood after each. Asked to go
back, it starts from that stand and plays the steps again; what is shown runs
there over a fraction of a second. While it has
`pulsar_scene_model::motion::Mirrored` (another machine moves it) it stays where
it is put, and only its size and `grounded` are its own.

It stands along the up of where it is (below). Where that is not the level's,
its object has `pulsar_scene_model::motion::Stance`, the turn from standing
level; `desired_velocity` stays a velocity in the world. Ground that moves takes
it along and turns it, in the air too while that ground's pull holds it.

Its object may be under another one. It starts where that puts it, and then
stays where it stands, facing as it does, when what it is under moves
(`apart.rs`); only what it stands on takes it along. A scale does not change its
capsule.

A controller owns its object's body; do not add a `RigidBodyComponent` to the
same object.

It says where its feet come down (`pulsar_treads`): one tread for each step, by
the distance walked over the ground it stands on, and both feet when it lands.
Footstep sounds and ground that keeps footprints read them. The stride is that
of a person 1.8 m tall; an object with a `pulsar_treads::strides::Build` walks
as that says. While nothing in the level reads treads, none are made.

It goes slower where its feet sink in snow, mud or sand (`pulsar_treads::soft`),
as a person does who puts in the same effort: two thirds of its speed where they
sink 20 cm, all of it on a trodden path. `slowed_by_soft_ground` is how much of
that it feels; 0 is not at all. A piloted controller has the depth in its
`Stand`, so the machine of the player and the server slow it down alike.

On ice, such as a frozen puddle, it can only speed up, turn and stop as hard as
shoes hold there, about 1 m/s each second: from a walk of 4 m/s it slides 8 m.
`slides_on_ice` is how much of that it does; 0 has it walk as anywhere else.
A roof keeps rain and ice from the ground, which is looked for with one ray
from its feet, and only where something is wet.

#### ForceFieldComponent

A region that pushes dynamic bodies: `Directional`, `Radial`, `Vortex` or
`Drag`, with `strength`, `radius` and `falloff` (`Constant`, `Linear`,
`Quadratic`). `affected_layer` limits it to bodies with a collider on the layers
it names (separated by commas); empty is every body.

It is centred on its object, wherever that is in the world, and goes along with
it and with what that is under, also when physics moves those. `direction` and
the axis of a `Vortex` are in the object's axes. `radius` is in metres, whatever
the scale.

#### RagdollComponent

Turns the ragdoll of the object's skeletal mesh on and off. The bodies and
joints are the mesh's `.physasset`. A mesh a `.physasset` names is otherwise
simulated whenever the level has physics, as the file authors it.

| Property | Default | What it does |
|---|---|---|
| `ragdoll` | off | On, the mesh has bodies. Off, it has none and shows its animation |
| `blend_weight` | 1 | How much of the drawn pose the simulation replaces. The bodies are simulated at every weight |
| `full_body` | on | Also simulate the bodies the asset marks `kinematic`, so the whole character falls |
| `get_up_seconds` | 0.4 | How long the mesh takes to blend from where it lay back to its animation. 0 snaps |

Scripts and Blueprints read and write each property (`set_ragdoll`,
`set_blend_weight`, `get_ragdoll`, ...) and have `ragdoll_position`. A ragdoll turned on starts from the pose shown then, and each
bone keeps the speed the animation was moving it at. Because the object does not
follow its ragdoll, move it to `ragdoll_position` before turning the ragdoll off
to get up where it fell: the blend starts where the bones lay, wherever the
object is by then. While off, the mesh has no bone colliders. The bones never
collide with the other colliders of their own object, so a character's capsule
does not push its ragdoll away, and its controller walks through it.

A knockdown with a get-up, as a script on the character:

1. `set_ragdoll(true)`, then `physics::radial_impulse` to throw it.
2. After a delay, `set_position(ragdoll_position)` on the object, at its own
   height.
3. `set_ragdoll(false)` and play a get-up Montage (`anim_play_montage`). The
   mesh blends into it over `get_up_seconds`.

#### PhysicsGridComponent

A moving interior: a ship, a train, a lift. What is in the box it names
(`center`, `half_extents`, in the object's axes) is simulated as if the object
stood still, and goes with it however it moves.

- **Volume**: with `points` (four or more corners that enclose space, at most
  64) it is their convex hull instead of the box. For more than one box or
  shape, add more than one `PhysicsGridComponent` to the object: the volumes
  are joined, and `gravity` and the ship forces are those of the first.

- **Interior** is what is under the grid's object in the hierarchy: its
  colliders, and its rigid bodies wherever the box ends, so doors and lifts
  work. A kinematic one goes where its `Transform` (relative to its parent)
  says. The object's own colliders and body are the hull and stay outside.
- **Contents** are dynamic bodies that are not under it in the hierarchy, and
  characters. They enter at the box and leave `margin` metres outside it.
  Characters driven or mirrored over a network are contents like any other.
- `gravity` is `Own` (`gravity_vector`, in the object's axes), `Outer` (what
  pulls where the object is) or `Weightless`.
- `linear_velocity`, `angular_velocity` and `desired_velocity` of what is
  aboard are relative to the grid, in world axes.
- A body driver asks `StepScene::frame_gravity` for the pull on a body aboard;
  `Step::gravity` stays the level's.
- Its events are `entered` and `left`, with the body's object as `other`.
- **Joints and ragdolls**: joined bodies cross as one, by their common centre of
  mass, and go into a grid when one of them is under its object. A joint from
  inside to the grid's own body (a hinged door) holds on to the grid. Bodies
  joined to an object that stands outside (a bollard on the dock) stay outside
  with it, also when they are under the grid's object; the fixed end of a joint
  to the world goes along instead. The joined contents of two grids are all in
  one place, always the same: in one of the grids, or outside when their centre
  is in neither. The deck of a grid they are not in does not hold them.
  Such a body stays under its object in the hierarchy, and its `Transform` is
  written in every frame, so that it does not go along with that object.
- **A grid's object that is joined to something outside** (a rover to its
  wheels, a ship to what it tows) crosses with it, as one. It is pulled into no
  grid by a joint alone: their common centre has to be inside.
- **Grids in grids** (a rover in a hangar in a carrier): what something is in is
  the smallest volume that holds it, and a grid's object goes only into a grid
  with a larger volume than its own that is not inside it.
- **Between servers**: a grid's object and all that is in it change zone
  together, whatever its size, and who boards one of another zone goes to that
  zone. `src/grids/aboard.rs` tells the game what is in a grid
  (`pulsar_scene_model::aboard`).
- **Ship forces**, off by default: `feel_motion` (0 to 1) makes the object's
  speeding up and turning felt inside, up to `feel_limit` m/s²; `push_back`
  puts the weight and blows of the dynamic bodies aboard on the object's
  dynamic body. Characters' weight is not passed on, and the cargo's inertia is
  passed on up to half the ship's own mass.

Not yet: water, moving ground, interiors seen by other plugins as solid ground,
a joint between two grids that leaves each end on its own deck, and editing
volumes in the viewport.

### In the editor viewport

The selected objects show their colliders (a character's capsule too) and their
joints as lines: colliders in orange, a joint's anchors and axis in magenta and
the travel its limits leave the object in yellow. **Show All Colliders**
(Project Settings, Physics, Viewport) draws those of every object, solid ones in
green and triggers in blue. A mesh collider of more than 20 000 triangles is
drawn as its bounds (`src/outline.rs`).

### Asset types

| Asset | Extension | Contents |
|---|---|---|
| Physics Material | `.physmat` | friction, restitution, their combine modes, density |
| Collision Layers | `.physlayers` | named layers and their collision matrix |

**Physics materials** apply to the colliders that name them: friction and bounce
in every contact, density in the body's mass, and the surface's name in what a
query answers. A collider that names none has the solver's defaults (friction
0.5, no bounce).

**Collision layers** are on once the project chooses a `.physlayers` file:
Project Settings > Physics > Collision > *Collision Layers*, a project-relative
path. Then two colliders, or a character and a collider, touch only when their
layers collide. A name the table lacks counts as `Default`. Without a chosen
file everything collides with everything. A packaged game ships the chosen file.
A name or a file that means nothing is listed in the Problems panel under
*Physics*. An edit to either kind of file reaches a level that is being played.

Both are plain JSON and creatable from the file manager under **physics/**.
Double-clicking one opens its editor. Files keep any field this version
doesn't know, so a file written by a newer plugin survives a save here.

The editors add a few optional fields, all ignored by older readers:

| Asset | Field | Meaning |
|---|---|---|
| `.physmat` | `surface` | What the material is made of (`concrete`, `wood`, `ice`, `asphalt`, `gravel`, `mud`, `snow`...), for the systems that react to surfaces |
| `.physmat` | `description` | Free-form notes |
| `.physlayers` | `layers[].color` | `#rrggbb` swatch for the editor and debug draw |
| `.physlayers` | `layers[].description` | Free-form notes |

### The editors

Each asset type has its own editor, a docked workspace of panels (drag them
around, tab them together) over one shared document. Both give you:

- **Undo and redo** (Ctrl+Z / Ctrl+Shift+Z) through the engine's shared undo
  service, so every view of a file shares one history; consecutive tweaks of one
  control are a single step.
- **Save** (Ctrl+S), **Revert**, and an unsaved marker on the tab.
- **Safe loading**: bad values are repaired and reported in a banner; a file
  that can't be read at all is left untouched until you choose *Start over*.
- **Validation** with one-click repairs.

#### Physics Material editor (`.physmat`)

| Panel | What it does |
|---|---|
| Presets | 19 real-world starting points (concrete, wood, steel, rubber, ice...) with search |
| Preview | A ball dropped onto the surface (every bounce, rest time) and a block on an incline (when it starts to slide, how fast), against itself or another material |
| Properties | Friction and restitution (slider + number), how each combines, density with a mass hint, surface type, notes, validation |
| Interactions | The material against every preset with Rapier's combine rules applied, sortable |
| Mass | Box and sphere mass, compared with other materials and with water |

The previews are closed-form, so they follow the sliders instantly, and the
combine rules are Rapier's (the rule with the higher priority wins when the two
materials ask for different ones).

#### Collision Layers editor (`.physlayers`)

| Panel | What it does |
|---|---|
| Layers | The list, with each layer's bit; add, duplicate, delete, reorder |
| Presets | Shooter, platformer, vehicles, top-down RPG and single-layer setups |
| Matrix | The collision grid; click a cell to flip a pair; one-sided pairs show in amber |
| Graph | The same relation as a ring of nodes and lines |
| Inspector | Name, color, notes, what the engine sees of the layer (its bit and 32-bit masks), a "collides with" checklist |
| Issues | Problems with one-click repairs, including *Fix all* in one undo step |
| Masks | Every layer's group and mask as the engine reads them; copy as Rust constants |

A pair collides only when **both** layers list each other (Rapier's group
filter test). A one-sided entry silently does nothing, so the editor reports it
and offers to make both collide or neither. The engine's masks are 32 bits wide,
so there are at most 32 layers; a layer's position is its bit.

### Events

Every component can raise events that scripts and Rust code hook like any
other engine event. They live in Gamma's `physics` namespace, so scripts name
them `physics::<Class>.<event>` (the unqualified name never resolves).
Events are published on the owning object's entity channel, and delivered at
the engine's *after physics* flush, before the script phase.

Each carries three entities, in this order:

| Field | Meaning |
|---|---|
| `entity` | The object the component is on |
| `component` | The component instance that raised it |
| `other` | The other party (the thing hit, entered, connected to), or `0` |

| Event | Raised when |
|---|---|
| `physics::ColliderComponent.collision_enter` / `collision_exit` | A collider starts or stops touching `other` |
| `physics::ColliderComponent.trigger_enter` / `trigger_exit` | `other` enters or leaves a trigger collider |
| `physics::RigidBodyComponent.sleep` / `wake` | A body comes to rest or starts moving |
| `physics::JointComponent.joint_broken` | A joint exceeded `break_force` |
| `physics::CharacterControllerComponent.grounded` / `airborne` | A controller lands or leaves the ground |
| `physics::ForceFieldComponent.body_entered` / `body_exited` | A body enters or leaves a field's radius |

There is no "stay" event. `physics::in_trigger(object)` says which objects are in
an object's triggers now. A trigger is filtered by its `layer` as a solid
collider is: an object on a layer that does not collide with it is never in it.

Subscribing from Rust:

```rust
let id = hub
    .descriptor_by_name("physics::ColliderComponent.collision_enter")
    .unwrap()
    .id;
let _sub = hub.bus().subscribe_dyn(
    id,
    SubscribeOptions::channel(Channel::Entity(object.bits())),
    |event| { /* event.fields = [entity, component, other] as U64 entity bits */ },
);
```

### Asking and pushing the scene

From Rust, `physics_api::world` (in a game's own `src/`: `crate::plugins::physics`):

```rust
let Some(physics) = physics_api::world::of(world) else { return };
let ray = Ray::new(eye, forward, 50.0);
let filter = Filter { ignore: &[shooter], ..Filter::on(physics.layers("Enemies, World")) };
if let Some(hit) = physics.raycast(&ray, &filter) {
    if let Some(object) = hit.object {
        physics.push(Push::on(object, PushKind::Impulse(forward * 5.0)).at(hit.point));
    }
}
```

`physics.bulk(object)` says how large an object's solid colliders are together, and
how low they reach.

Scripts and Blueprints have the same under **Physics**:

| Function | Answers or does |
|---|---|
| `physics::raycast(start, end, layers, ignore)` | hit, object, point, normal, distance, surface |
| `physics::raycast_all(start, end, layers, ignore)` | every hit, nearest first: lists of objects, points, normals, distances |
| `physics::raycast_through_openings(start, end, layers, ignore)` | as `raycast`, for a line that goes on through portals |
| `physics::sweep_sphere(start, end, radius, layers, ignore)` | as `raycast`, for a moving sphere |
| `physics::overlap_sphere(center, radius, layers, ignore)`, `overlap_box(center, size, ..)` | the objects in it |
| `physics::in_trigger(object)` | the objects now in a trigger collider of `object`; Rust: `Physics::inside` |
| `physics::radial_impulse(center, radius, impulse, layers, ignore)` | a blast: pushes dynamic bodies away |
| `physics::grid_of(object)`, `grid_at(point)` | the object of the physics grid something is in |
| `physics::to_grid(grid, point)`, `from_grid(grid, point)` | a point in the axes of a grid's object, and back |
| `physics::to_grid_direction(grid, point)`, `from_grid_direction` | the same for a direction |
| `RigidBodyComponent` `add_impulse`, `add_impulse_at`, `add_torque_impulse` | change the velocity at once, by the impulse divided by the mass |
| `RigidBodyComponent` `add_force`, `add_force_at`, `add_torque` | push for this frame; call every frame to keep pushing |

`linear_velocity` and `angular_velocity` are properties of the body: read them,
or write them to set the velocity.

- **Queries** see the colliders as the last finished run left them, which is
  what the objects' `Transform`s show. They wait for nothing and give the same
  answer all frame. A collider made this frame is found a frame or two later.
  Triggers are passed through unless `Filter::triggers` asks for them.
- **Pushes** are applied by the next run, in order, before it steps. A force
  lasts as long as the frame it was asked in, so it does not depend on the frame
  rate. Only dynamic bodies move, and a push wakes them.

`queries.rs` answers from a snapshot of the colliders with a tree of its own.
The simulation keeps three and brings the one nobody reads up to date with the
colliders the last runs touched, so the cost follows what moved and not the size
of the level, and a level at rest makes none.

### Driving bodies step by step

A push from the game thread is a frame old and the same for all of a frame's
steps: too late for a stiff spring, a tire or a hull in water. A plugin that
needs more implements `physics_api::drive::BodyDriver` and places it in the
scene with `BodyDriverHere`, on an entity of its own. The simulation then asks
it before every fixed step, on its own thread:

- `members`, once a frame: the bodies it drives and how far around each it looks
  for ground (at most 100 m), so that ground is solid there.
- `place`, once a step, before `step`: bodies that have to be elsewhere than the
  simulation has them, because another machine says so (`Place`: where, and how
  fast). A driver that predicts what a player drives corrects it with this. What
  joints or a physics grid hold cannot be told that way: `StepScene::is_free`.
- `step`, once a step: it reads bodies and casts rays and shapes in the scene as
  the last step left it (`StepScene`), and answers with impulses (`StepPush`).
  They are applied together when every driver has answered, after the force
  fields, in the order of the drivers' names.
  A driven body gets the step's gravity at once, with them: what a driver holds
  up stands still. (`Step::gravity` is the level's; a planet's pull is not in it.)
- A cylinder swept onto a face it lies along says the middle of what it touches,
  and an end only once it tips.

An impulse with `wake: false` lets a body that is only held up come to rest, and
does nothing to one that rests. A body that follows its object (`Kinematic`, a
character) reports the velocity of the coming step. A driver that panics restarts
the simulation, as anything in a step does. `drivers.rs` does all this; without a
driver a step does none of it. With one, the colliders the last step moved are
brought up to date for its rays before each step rather than once a run.

### How it works

SceneDB is the source of truth. Components are never copied into a second
world; the simulation follows them through SceneDB's change journals.

```
 game thread                                     Pulsar-Physics thread
 -----------                                     ---------------------
 tick (component runtime, once per frame)
   1. Moves   Transform journal: which objects
              did something other than physics
              move?
   2. Apply   write finished results into
              SceneDB; publish events
   3. Read    per-component journals -> Rows
              messages of just what changed  --> apply rows to Rapier
              + elapsed time                     fixed 60 Hz steps
                                                 before/after-step behavior hooks
              (next frame) <-------------------- results + events
```

- **Changes, not scans.** Each component type has a journal cursor; a frame
  in which nothing changed costs a few atomic loads. A component edited by the
  inspector, a script or a level load reaches its Rapier counterpart on the
  next run. Only the first read (and a journal overflow) re-sends everything.
- **Results come back one frame late**, and nothing on the game thread waits
  for the simulation. A result for an object that was moved by someone else
  since the run began is dropped; the move is already on its way to the
  simulation.
- **A value both sides write** (a character's `vertical_velocity`, a body's
  velocities) belongs to whoever wrote it last (`asked.rs`). What the game sets
  gets a number and is sent once; until a result comes from a run that had heard
  that number, no result is written over it. So a jump is not lost in a frame
  that also brings a step's result, however late results are.
- **What the simulation thread keeps** is Rapier's own state, the numbers it
  heard, and the working copy of rows it must step without the `World`
  (force fields, character controllers, joints). SceneDB stays authoritative
  and every edit replaces those copies. Deleting the whole simulation loses
  nothing: one full re-read rebuilds it.

**Ground of other plugins.** What else is solid in the scene (a voxel terrain)
comes through the engine's `pulsar_solids` contract, so physics names no kind of
ground (`ground.rs`). A source cuts its surface into blocks of triangles; only
the blocks around dynamic bodies and characters are colliders. A block
that changes (a dig) keeps its collider until the new surface is known, then the
bodies near it wake. When a body is about to touch a block that is still
loading, or comes where a source says that something solid is still to come
(`SolidSource::all_coming`: a planet that is being made, a level's cell that is
being read), it stays where it is, so nothing falls through. For a block it waits
30 s at most, and elsewhere for as long as the source says so. The places are read
with the rest of a frame, so a simulation that is behind does not let go of a body
before it has the colliders that came. What it touches or is joined to stays with
it, everything else goes on, and it goes on as fast as it was (`holds.rs`).
What hits it is told whose it is and what it is made of where it was hit (`Hit`,
and what a ray or a sweep finds): the terrain's object, and "wood" on planks.

A body has the blocks along the next half second of its way, asked for in parts of a
few meters: at 300 m/s that is a thin line of 150 m, where one box around it would be
mostly ground the body never comes near. It asks for more while a quarter of a second
is left, so they have that long to load, and asks for those it reaches first before the
others, 256 at a time, in every run until it has them. A source that takes time should make
them in that order.
A collider stays for a second after the last body left it, for one that turns about or bounces.

Blocks are in their source's own frame, and hang on a few bodies that are where
the source is (`SolidSource::frame`), so a planet moves without asking for a block again. It
goes toward where the scene last had it at a steady speed (`motion.rs`), which
rubs along what lies on it. Results for what is on moving ground say where on it
(`Ride`), and the driver puts it there in every frame: the simulation is a little
behind the scene, and the two must not part on screen. Ground put too far away to
go there takes what is on it with it.

**Bodies of other plugins.** What moves but is no object (the rocks of an
asteroid field, what broke off a terrain) comes through `pulsar_solids::loose` (`loose.rs`). A body enters
the simulation when something that moves comes near it, with a voxel collider
made from its cells and shared by every body of its shape and size, and leaves a
second after nothing is near. One that only turns moves nothing, so a field of
thousands costs what is near a player or a rock that was hit. What falls by itself is in
until it lies still, in a level with no physics component too, and waits for the
ground it broke off to be read again. The collision library has no contact of
voxels with a mesh, so `voxels.rs` adds it: each triangle near a body is met by
its voxels, held to the side on which the mesh is solid. After each run its
source hears where it is; a query finds only those in the simulation.

**Gravity and space.** Which way is down is the engine's `pulsar_gravity`: the
level's one direction, and what pulls toward its own centre. Rapier counts in
`f32`, so what is more than 8 km from the level's origin is simulated in groups,
each near the simulation's own origin and apart from the others (`space.rs`).
Bodies less than a kilometre apart are in one group. A level around its origin has
one group and pays nothing.

**Water.** Where water is comes from the engine's `pulsar_liquids`; physics names
no kind of water. `floating.rs` cuts a shape into at most 64 cells, once. Those
under the surface push up with the weight of the water they take the place of,
each where it is, so a crate rights itself and a raft lists under a load. The
water also slows what moves through it, along each of the body's own axes. Both
are taken as they will be at the end of the step, so foam of a thousandth of the
water's weight floats still too. Nothing far from water costs more than a look.
What sleeps in water wakes when the water rises, falls or starts to flow.
Each frame simulated water is told of the bodies in it, by the same cells, and makes
room for them.

A character controller goes along with whatever moves under it, a raft or a crate as
much as a lift, and keeps that speed when it jumps off. On a dynamic body it weighs
its `mass`, where it stands, and does not press on it otherwise: a body that moves by
position presses as hard as it takes (`space::Hooks`).

A character controller with `swims` on swims where 0.7 of its height is under,
and rests with its head out. `water_depth` says how deep its feet are, `swimming`
that it swims, and going up against something that is no more than 0.8 m over the
water it climbs out onto it. The waves do not lift anything yet.

Two character controllers that both have `in_crowd` set do not stop each other. It is
for characters that something else keeps apart, as the NPC plugin does its agents:
capsules that block each other jam in a doorway. Everything else still stops them, and
they still stop everything else.

**Lifecycle owns existence, journals own mutation.** The five simulated
components (body, collider, joint, character controller, force field)
implement `WorldActor` (`lifecycle.rs`) and register their table through
`ClassSpec::actor` in `registrations.rs`. `begin_play` adds the instance to the
session's physics resource (a `PhysicsSession` in the session scope);
`end_play` removes it. The level's World Settings are read when the first one
begins: `gravity` is the simulation's gravity (`Sim::gravity`, also the
character controller's) and `physics_enabled = false` registers nothing.

The step itself stays one world-wide `System` (`pulsar.physics.step`): a
per-instance tick could not see the other rows that colliders, joints and
force fields relate to. `runtime.rs` has that single driver and knows no
component by name; it does nothing while the session has no simulation.

### Adding or changing a component

Behavior lives in the component's own file. A component registers a
`PhysicsBehavior` next to its definition:

```rust
inventory::submit! {
    PhysicsBehavior {
        name: "my_component",
        order: 15,                       // bodies 0, colliders 10, joints 20
        component: component_id::<MyComponent>,
        read,                            // game thread: journals -> message
        apply,                           // sim thread: message -> Rapier
        settle: None,                    // after all messages (re-attach etc.)
        before_step: None,               // every fixed step
        after_steps: Some(after_steps),  // collect results and events
        write_back: Some(write_back),    // game thread: batch -> SceneDB
    }
}
```

- `read` usually calls `read_rows::<MyComponent>(world, touched, |c| c.enabled)`.
- `apply` runs on the simulation thread with `&mut Sim`: Rapier's sets, the
  owner-to-body map and typed per-behavior state (`sim.with_state::<T, _>`).
- Declare events in the same file with `declare_events!`; they are registered
  on the hub automatically. Add each to `component_events!` in
  `src/registrations.rs` to offer it to scripts (a test checks every declared
  event is offered).
- A new component class is a `#[world_component]`; add it to
  `submit_world_component!` in `src/registrations.rs`.
- A value that the game sets and results write too has an `Asked` beside it:
  `note` it in `read`, `show` results through it in `write_back`.
- Push at most one result batch per run to `Output`, and apply it in
  `write_back` with `ctx.write_transform(...)`, which skips stale results.

`order` decides application order within a run: bodies before the colliders
that attach to them, colliders before the joints that connect bodies.

### Threading, profiling and timing

- One simulation thread per session (not per address: two sessions in a
  process never share one), named `Pulsar-Physics`, a service of the engine's
  thread registry. It starts at the session's first physics `begin_play`, stops
  and is joined when the last physics component ends (or the session ends, which
  runs every `end_play` before the editor restores its snapshot), and starts
  again at the next `begin_play`. A panic in a step restarts the simulation
  from the scene.
- Fixed 60 Hz steps with an accumulator (at most five per run), so results do
  not depend on the frame rate.
- The `Physics::*` scopes appear in the editor's flamegraph (a DLL build's
  `export_plugin!` shares the editor's profiler with this library): `Tick`, `Moves`, `Apply`,
  `Read` on the game thread; `Frame`, `Reconcile`, `Step`, `Drive`, `Collect`,
  `Publish` on the simulation thread. Plugins built before profiler sharing
  keep a private (never read) profiler.

### Building and testing

This crate depends on workspace dependencies, so it builds as a member of the
Pulsar-Native workspace:

```bash
cargo check -p physics_plugin                      # the game build (no editor)
cargo check -p physics_plugin --features editor    # the editor build
cargo test  -p physics_plugin --features editor
```

Tests run the real component runtime against a SceneDB `World`: bodies fall
and rest on colliders, edits and teleports reach Rapier, collisions and
triggers arrive as `physics::` events, joints hold, characters walk and land,
an idle scene sends nothing to the simulation, the level's gravity and
`physics_enabled` apply, sessions do not share a simulation, and the thread
stops with the last component and with the session.

### Current limits

- A convex hull or triangle mesh collider that names a mesh file reads it on the
  physics thread the first time, which holds up that step.
- The bodies of a skeletal rig are on the `Default` layer, have no material,
  and are not pushed by `add_impulse` on their object (a blast does push them).
- The colliders' layers are not in their collision source rows
  (`helio_frame_api::collision`), which no effect filters by.
- Script vectors are 32-bit, so a script's query is exact to about a millimetre
  ten kilometres from the origin; Rust's are 64-bit, but the simulation is not.
- Rays meet other plugins' ground and loose bodies at any distance, asking them
  (`pulsar_solids::SolidSource::raycast`) where they have no collider. Sweeps and
  overlaps meet them only where a body or a character is near, since only there
  they are colliders.
- A dynamic body is not part of a planet that moves, but a kinematic or static
  one under it is, and so is a collider without a body.
- Each kinematic or static body under a parent that moves is told to the
  simulation in every frame, and each dynamic one has its `Transform` written.
  Scenery that moves in large numbers is cheaper without bodies.
- A parent that moves is one message, however many colliders without a body are under it. The simulation
  still takes every collider under it along, so its thread's cost grows with
  how many there are.
- A collider with `scale_with_object` keeps its object in the world of a level
  that streams: how far it reaches is asked without the object, so its scale is
  not known.
- A new scale makes a collider again, so scaling one every frame costs more
  than moving it.
- On ground that goes at hundreds of metres a second, or turns once in a few
  minutes, bodies creep by up to a few centimetres a second and never sleep.
- `break_force` compares a joint's impulse per second, a rough measure.

### Source layout

| File | Role |
|---|---|
| `src/lib.rs` | Plugin entry point; the DLL editor plugin (`editor`) |
| `src/registrations.rs` | Everything the plugin registers with the engine |
| `src/builtin_provider.rs` | The editor provider (`editor`) |
| `src/components/*.rs` | Each component, its behavior and its events |
| `src/behavior.rs` | The `PhysicsBehavior` contract and `read_rows` |
| `src/asked.rs` | What the game set of a value that the simulation also writes |
| `src/sim.rs` | The shared Rapier world and fixed-step loop |
| `src/outline.rs` | Colliders and joints as the editor viewport draws them |
| `src/hierarchy.rs`, `src/carriers.rs` | What each collider's object is under, and the bodies of those objects that something moves |
| `src/apart.rs`, `src/borne.rs` | Bodies under other objects: where the dynamic ones are, and which do not touch what they are under |
| `src/ground.rs` | Other plugins' solid ground as colliders around the bodies |
| `src/loose.rs` | Other plugins' bodies that are no objects, near what moves |
| `src/voxels.rs` | Contacts of a body of voxels with a mesh, which the collision library lacks |
| `src/motion.rs` | How ground that moves goes through a run |
| `src/grids.rs`, `grids/volume.rs` | Physics grids: their frames, their volumes, and what crosses into and out of them |
| `src/grids/aboard.rs` | What is in a grid, for who sends a ship to another server with all that is in it |
| `src/space.rs` | Where in the simulation each part of the world is |
| `src/runtime.rs` | The driver: journals in, thread, results out |
| `src/solids.rs` | The still colliders as solid ground for the rest of the engine, the moving ones as boxes and the thin ones as panels (`pulsar_solids`) |
| `src/physics_events.rs` | The `physics` event namespace |
| `src/queries.rs` | Rays, sweeps and overlaps, and the snapshots they are answered from |
| `src/pushes.rs` | Impulses, forces and blasts, applied at the start of a run |
| `src/drivers.rs` | Other plugins' drivers (`physics_api::drive`), asked before each step |
| `src/step_bench.rs` | Ignored benchmarks: a step with thousands of bodies, and what drivers add |
| `src/handle.rs` | `physics_api::world::Physics` for a session: the last snapshot, the queue of pushes |
| `src/natives.rs` | The `physics::` functions of scripts and Blueprints |
| `src/groups.rs`, `src/surfaces.rs` | The project's layers and materials as the simulation uses them |
| `src/colliders.rs` | The collider set, which remembers what was touched |
| `src/project_files.rs`, `src/problems.rs` | Reading those files and hearing of edits; what is wrong with them, for the Problems panel |
| `src/math.rs` | `Transform` to Rapier conversions |
| `src/file_types.rs` | `.physmat`, `.physlayers` and `.physasset`: ids, templates, the editor's file types (`editor`) |
| `src/assets/` | The asset formats as typed models: parsing, validation, repairs, presets and the physics the editors preview. Plain data, fully unit-tested |
| `src/editors/common/` | The shared document (file, undo history, dirty state), panel chrome and fields. The dock layout is the engine's `ui_asset_editor::panel` |
| `src/editors/material/` | The Physics Material editor's panels |
| `src/editors/layers/` | The Collision Layers editor's panels |

### License

MPL-2.0, as the rest of Pulsar (`LICENSE`).
