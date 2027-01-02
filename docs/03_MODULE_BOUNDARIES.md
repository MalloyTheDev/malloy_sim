# 03 - Module Boundaries

> All modules below are implemented (M2-M41). These boundaries are in force
> in the shipped code; keep them when extending the project.

> New physics domains follow the same shape: one library, one concrete world
> type per dimension (one alone for cars, which move along a line, and for
> pipes, which know only heights), its own settings type, one test executable. A domain
> depends on `malloy_math`, `malloy_sim_core` and `malloy_time`, plus a support
> library such as `malloy_collide` where it needs geometry. No domain depends on
> another and none derives from a shared base
> (`docs/decisions/0006-multi-domain-dispatch.md`). `malloy_layering_tests`
> enforces this from the build files and the sources (`docs/05`). A library includes
> `<malloy/...>` and standard headers.

The module graph (an arrow means "links"):

```text
malloy_nbody_terminal (app)
  -> malloy_scene, malloy_scenario, malloy_ascii, malloy_nbody, malloy_charges
malloy_viewer (app, built only with MALLOY_BUILD_VIEWER)
  -> malloy_script, malloy_nodes, malloy_formula, malloy_scene, malloy_scenario, malloy_view3d,
     raylib, Dear ImGui, rlImGui and imgui-node-editor (#81)
malloy_script (built only with MALLOY_BUILD_SCRIPT or the viewer)
  -> malloy_nodes, malloy_scene, malloy_scenario, malloy_math, and Lua, compiled in
malloy_nodes
  -> malloy_scene, malloy_scenario, malloy_formula, malloy_nbody, malloy_particles,
     malloy_math
malloy_scene
  -> malloy_scenario, every domain, malloy_sim_core, malloy_math
malloy_gltf (built only with MALLOY_BUILD_GLTF or the viewer)
  -> malloy_model, malloy_rigid, malloy_math, and tinygltf and Wuffs, compiled in
malloy_scenario
  -> every domain, malloy_collide, malloy_sim_core, malloy_math
malloy_view3d
  -> every domain, malloy_collide, malloy_math
malloy_model
  -> malloy_rigid, malloy_math
malloy_particles, malloy_rigid
  -> malloy_collide, malloy_sim_core, malloy_time, malloy_math
malloy_nbody, malloy_springs, malloy_charges, malloy_cars, malloy_pipes
  -> malloy_sim_core, malloy_time, malloy_math
malloy_collide, malloy_ascii, malloy_formula, malloy_time, malloy_sim_core
  -> malloy_math
```

"Every domain" is seven: the five with a scenario type of their own, cars, and pipes.
`malloy_view3d` links all of them.

`malloy_model` is over `malloy_rigid` for its mass properties (ADR 0028). One library links it:
`malloy_gltf`, which reads models from other programs and is the one library that has tinygltf and
Wuffs (ADR 0030). Nothing links `malloy_gltf` yet, neither a library nor an app.

`malloy_scene` is over every domain (ADR 0022). It may link every library under it. Two
libraries may link it: `malloy_nodes`, which builds things from a graph (ADR 0027), and over
that `malloy_script`, which is the one library that has Lua (ADR 0025). Solver
libraries such as rates will sit with the domains, under the same rules (ADR
0021). `malloy_layering_tests` gets each layer in the commit that adds the library.

Eleven of these libraries are also the CMake package `malloy`, for use in other
projects (#82, ADR 0019): all but `malloy_scenario`, `malloy_scene`, `malloy_formula`,
`malloy_nodes`, `malloy_script`, `malloy_ascii` and `malloy_view3d`, which serve the apps,
`malloy_model` and `malloy_gltf`. The graph is the same there, and
`tests/package` checks it on the installed copy.

Each of the twelve worlds can be changed between two steps by calls of its own: add,
remove and replace an object, replace the settings (the spring worlds: the
network), and push an object with an impulse (pipes: pour a bucket of water). They share
rules (ADR 0020) and no code. A world keeps no record of its changes.

## `malloy_math`

Responsible for `Real`, `Vec2`, `Vec3` (M19), `Quat` (M20), `Mat3` with a
symmetric eigensolver (`eigen_symmetric`), the conversions `to_quat` and
`to_mat3`, `outer` and `trace` (M25 to M27), scalar/vector helpers, approximate
equality, and finite and squarable checks (`is_squarable`, which rejects a
vector whose square would overflow).

Not responsible for mass, force, velocity semantics, acceleration semantics, time, gravity, collision, rendering, or random numbers (the one generator lives in `malloy_particles` until a second domain needs randomness; ADR 0010).

## `malloy_time`

Responsible for fixed timestep representation, tick count, elapsed simulation time, and positive dt validation.

Used by every world: all twelve (`NBodyWorld`, `NBody3DWorld`, `ParticleWorld`, `ParticleWorld3D`, `RigidWorld`, `Rigid3DWorld`, `SpringWorld`, `SpringWorld3D`, `ChargeWorld`, `Charge3DWorld`, `CarWorld`, `PipeWorld`) hold a `FixedStep` for tick counting and elapsed time rather than reimplementing a counter per domain. `SimulationSettings` remains the public place `dt` is configured; `FixedStep` is the runtime counter built from it.

Not responsible for wall-clock time, frame pacing, sleeping, render interpolation, or physics formulas.

## `malloy_sim_core`

Responsible for tiny shared simulation vocabulary: `SimulationSettings`, `StepResult`, and `StepStatus`. It depends on `malloy_math` and nothing else, and `malloy_layering_tests` fails if that changes.

Not responsible for polymorphic simulation interfaces, generic world base classes, entity systems, schedulers, event buses, service locators, plugin systems, scene graphs, or engine kernels.

## `malloy_nbody`

Responsible for `Body2D`, `NBodySettings`, `NBodyWorld`, pairwise gravity, softening, a second-order symmetric step (docs/04), deterministic update order, N-body-specific validation, the speed of a round path, the exact motion of two bodies, and orbits as people write them down, turned into a place and a velocity and back (`orbit.hpp`), the masses and distances of the Sun, its planets and the Moon with their sources (`real_bodies.hpp`), and the system diagnostics (energy, momentum, angular momentum). Since M19 it also owns `Body3D` and `NBody3DWorld`, the same physics in three dimensions with the same `NBodySettings`: the dimension is not a domain (ADR 0009).

Not responsible for printing, rendering, app loop policy, config files, input, or GUI.

## `malloy_scenario`

Responsible for parsing a scenario/config text file into a `Scenario` for whichever domain its `type` key names (ten types), and for reporting syntax errors with a line number. It also returns the line that made each object (`SourceLines`), so that what a world refuses can be found in the file. It knows every domain's key set, which is the price of a plain dispatch switch and is cheaper than the abstraction it replaces. Since M38 one key pair, `lattice`/`lattice3`, turns a single line into many particles: it is capped against the entity limit before anything is allocated, and expanded only after the whole file is read, so the result does not depend on whether `bounds` comes first. Since M39 it also reads `wall_temperature` and `seed` for both particle types.

It also bounds what a file may ask for, because the scenario file is the one untrusted input: steps, entities, ground planes, total work (steps and reports times a step's work, each pair test weighted by its measured worst-case cost under the M40 solver, issues #46 and #84), potential contact points (at most 2000000, which bounds the solver's memory), reports, and line length are all capped, each refusal naming the line where it can (the limits are listed in `scenario.hpp`). A `type rigid` file that declares both a box and a disc that collides is refused, because box against disc is not implemented ([#48](https://github.com/MalloyTheDev/malloy_sim/issues/48)). Its error messages are printable ASCII, with any token it repeats escaped (issue #28); a UTF-8 byte-order mark is skipped and UTF-16 is refused (issue #32). `entity_count` tells the app whether a parsed file defines anything to simulate. It never throws.

Since ADR 0031 a 3D body can be a shape (`rigid_shape3d`, `ObjectKind::Shape3`): typed principal moments and the half-widths of the one box that it touches with. A body in memory with half-widths and moments that are not that box's comes out of `make_draft()` as one.

Not responsible for semantic validation (that stays in each domain's own `World::validate()`; `problems.hpp` only finds the words for a refusal), physics, printing, rendering, or CLI argument handling. Lines beginning `# check` are comments to the parser; only the scenario tests evaluate them (`docs/05`).

Since M41 it also holds the RUN LAYER (`include/malloy/scenario/run.hpp`): a `make_<type>_world(const Scenario&)` per scenario type, a plain readout struct and `readout()` per world, and `report_line()`, the exact line the terminal app prints. Since issue #90 it also words the warning about fast pairs (`missed_pairs_warning()`), which the terminal app prints and which is never part of a report line. Since ADR 0029 `rounding.hpp` adds up what rounding can have taken from the moves of each thing in any of the eleven worlds, and marks those too far out to be calculated well; it reads a world and changes nothing in it. Both front ends call the run layer, each with its own switch over the type (ADR 0006, ADR 0012); there is no base class, variant or registry.

Since ADR 0024 there is an eleventh `ScenarioType`, `Cars`, that no scenario file can name: a science that comes after the scene gets a place in the scene file and no `.scn` type (ADR 0022). Its world, readouts, rows, settings, problems and the fields of its objects are in the run layer with the others, so that a scene handles every science in one way. The parser does not know the word, and `write_draft()` has no text for it. A draft of cars is checked without going through text. `fits_a_scene()` is the question that a scene asks, and `is_3d()` is false for cars. `place_on_road()` says where a distance along a road is for a picture: the road starts at the origin, runs along x and climbs along z.

A twelfth, `Pipes` (ADR 0026), is in the same place. Its tanks, junctions and lakes are in the list of bodies and its pipes in the list of springs. Where a tank stands on the ground is no part of its world, so the scenario keeps that beside it (`vessel_places`), and the scene carries it along. An end in the open air is -1 in a draft, where objects are counted from 0, and 0 in a scene, where no Id is 0. The rows of a pipe come from `reading()`, which solves the next step, so the run layer asks for it once for each look.

Since the GUI milestone ([#81](https://github.com/MalloyTheDev/malloy_sim/issues/81)) the run layer also has what a front end that stays open needs, as plain functions and values with no window and no toolkit:

- `load.hpp`: `load_scenario_file()` parses a file, refuses an empty one, and builds and validates the world it declares before any caller replaces a run with it; when the world refuses it, the reasons with their lines; the names of the types and domains.
- `templates.hpp`: finds the `*.scn` files in a folder and describes each from its opening comment, which the parser skips; and turns a file name into a title a person reads (`title()`).
- `quantity.hpp`: readouts as labelled rows, with the one place a unit is spelled (`unit_label()`, in base units or in SI, ADR 0016), the number format for reading and the exact one for copying.
- `settings.hpp`: the settings of a whole 3D scenario as text, and a checked copy of the scenario with changed ones (`with_settings()`). It reads numbers by the parser's rules and asks the parser's own `limit_error()` and then the world; it writes no file.
- `problems.hpp` (ADR 0018, [#71](https://github.com/MalloyTheDev/malloy_sim/issues/71)): why a scenario's world refuses it, naming the object and the reason (`problems()`), and starts that a 3D world accepts but that are probably mistakes (`warnings()`). It holds no limit of its own: it asks each domain's `is_valid()` about one value at a time.
- `draft.hpp` (ADR 0018): making a scenario. A `Draft` is the values of a scenario file as plain data, with functions to start, change and check one, and the writer of scenario files (`write_draft()`, `write_scenario()`). A draft runs only by being written and read back by the parser. `save_text()` is the one function of the libraries that writes a file. No front end uses a draft yet.
- `inspect.hpp`: the rows of one object of a 3D world, named by kind and index, never by a pointer, since a step swaps the world's buffers; and `summary()`, the few words that tell one object from the next in a list.
- `history.hpp`: a run's readouts over time for a plot, at most 4096 samples, and all of them as a table for another program (`table_text()`). It is handed values and never sees a world.

Not responsible for layout, colour, input, or which object is selected.

## `malloy_scene`

Responsible for what somebody made and for the run of it (ADR 0022): a `Scene` as plain data, with one science so far (one of the five 3D types, cars on a road, or water in pipes), objects with lasting numbers and names, recipes that say how objects were built, models from files that bodies are drawn as, and units (ADR 0016); the eight changes a run can take; and a run that records them, goes back to any earlier step, and undoes them. In these files:

- `scene.hpp`: `Scene`, `Science`, `Thing`, `Recipe`, `ModelFile`, the lasting number (`Id`), where an object came from (`Origin`), what it is drawn as (`Shown`), where a scene starts (blank, or from a draft), why it cannot run (`problems()`) and what is probably a mistake (`warnings()`), and the constants of nature. `to_draft()` is how a scene is checked and how it is saved as a `.scn` file.
- `change.hpp`: add, remove, set a field, set a name, set a setting, push, build. Plain values that can be listed, compared and saved.
- `worlds.hpp`: `Worlds`, a struct of concrete worlds of which one is there. It keeps which object sits at which index, steps by a function written by hand, and `apply()` is the one function that alters a run.
- `timeline.hpp`: `Timeline`, the record of a run. Every change of a run goes through it: `change()`, `add()`, `remove()`, `undo()`, `redo()`, and `go_to()` to rewind. Recipes are edited through it as well, with the same undo: `set_recipe()` and `remove_recipe()`, which alter no run. `keep_model()` adds a model from a file, which is no change and has no undo.
- `ready.hpp`: ready-made things, each as the changes that put it into a run: what there is for a science, how large and heavy it is, and where it goes. A new body in space gets the speed of a round path.
- `starts.hpp`: what a new scene can begin with, in SI: the Sun with its real planets, a tower and a ball, a gas, a car on a road, or next to nothing. Each is an ordinary scene.
- `answers.hpp`: what theory says about a run that was left alone, beside what it has: energies and momenta that stay, the exact path of two bodies, the pressure and the speeds of a gas. It uses the formulas of the domains.
- `sizes.hpp`: how large a box or a ball is, and the changes that pull one side of it, or make all of it larger, while the rest stays where it was.
- `file.hpp`: the scene file (`docs/14_SCENE_FILE.md`), read with limits and written so that every number comes back, and the checks a file can hold.
- `model_files.hpp` (ADR 0031): the files of the models in the folder `models` beside the scene file: a name for one, its SHA-256, saving and opening, and nothing outside that folder. Also `make_body()`, from the mass and the points of a model to a body and what it is drawn as.
- `try_many.hpp` (ADR 0032): one scene run many times with one number changed each time, and what came of each run. It works on copies and starts no thread.

A front end keeps an `Id` and asks for the rest. It never holds an index, and never changes what `Timeline::worlds()` shows it.

Not responsible for physics, a second set of limits (the parser and the worlds judge, ADR 0018), what the text of a recipe means, what is in the file of a model (`malloy_gltf`, which it does not know: whoever has both hands over the mass and the points), drawing, windows, input, or what is selected.

## `malloy_formula`

Responsible for one typed line, such as `-k * (distance - rest)` (ADR 0027): checking it against the names it may use and the unit it should give, one sentence and a place in the text for what is wrong, its value, and how fast that changes with each name (its slopes). Also for units as text. A formula has no loops, no memory and no randomness, and its length, depth and operations have limits. Nothing in it throws or depends on the locale, and its messages are printable ASCII.

A good value can come with a slope that is infinite or not a number, as `sqrt(y)` has at 0. Whoever uses a slope checks it.

Not responsible for where the numbers come from, physics, objects or scenes. It knows no domain, and a formula is not used in a step yet: a typed force is step 8 (`docs/07`).

## `malloy_nodes`

Responsible for graphs that make things for a scene (ADR 0027): reading and writing the text of one, saying what is wrong with it, working out the objects it gives, and the nodes that people make themselves. Building again compares what the last text gave with what the text gives now, and hands the scene the difference as one group of changes. The guide for people is `docs/17_NODES.md`.

Not responsible for keeping a graph or undoing an edit of it (`malloy_scene` does both, and does not look into the text), running a script (`malloy_script`, which is above it), judging an object (the parser and the world), physics in a step, or drawing a node. It links `malloy_nbody` for the orbit formula and the real bodies, and `malloy_particles` for its random numbers alone.

## `malloy_view3d`

The 3D render model (M41), the sibling of `malloy_ascii`. Responsible for turning a 3D world's state
into final world-space primitives (spheres, oriented boxes with their corners, plane patches,
segments, points, arrows) and triangle meshes, and cars on their road into a box for each and a
strip for each stretch (`road.hpp`, which also says which lane a car is drawn in), and tanks and
pipes into round bars (`water.hpp`, which is given where each tank stands on the ground, since its
world does not know), fitting a camera to a frame (grow-only, with context such as walls and ground
never enlarging the fit), projecting points for tests, and pacing fixed steps against a wall clock.
Since #81 it also answers which object of a frame is under the pointer (`pick()`), gives the outline
that marks a selected one (`outline()`) and the directions of a corner axis marker (`view_axes()`),
all in `pick.hpp`. `handles.hpp` has the handles a thing is moved, turned, thrown and sized with:
where they are on screen, which one is under the pointer, and how far a drag goes in the world. Not
responsible for any graphics library, window, input or drawing, and it never changes a world (a
lock-step test pins that).

## `malloy_viewer`

The real-time 3D viewer (M41, ADR 0012), an executable and the only target that uses a graphics
library (raylib, in `window.cpp`, `world_look.cpp`, `road_look.cpp` and `gl_parts` of `apps/viewer`
alone). Draws the five 3D types, cars on a road and water in tanks and pipes, refuses 2D types, and
runs a file as a scene (`malloy_scene`) that can go back to any step and be saved. `--headless` runs
the scenario's own world instead, so that its lines stay the terminal app's. Not responsible for
physics, geometry (that is `malloy_view3d`) or world building (the run layer).

Since #81 it has a GUI, in parts that each know as little as they can:

- **The run** (`playback.hpp`). `viewer::Playback` owns one `scene::Timeline`, the pacer, the trails and the plot samples, and offers play, pause, one step, going to a step, speed, changing the run, undo and redo. It keeps the runs whose later changes were dropped. It reads the worlds and changes them only through the timeline.
- **Hands** (`hands.hpp`). What a drag on a handle comes to: shown in a copy of the worlds while it is held, and one group of changes, undone together, when it is let go. The way ahead is `scene::Forecast`, which steps a copy.
- **The shelf** (`shelf.hpp`, `stills.hpp`). What can be added to the open scene, from `scene/ready.hpp`, and a picture of each, drawn by the window before a frame (`make_still()`).
- **Pictures of scenes** (`gallery.hpp`, `stills.hpp`). How a file, or a new scene, looks as it begins, made one in a frame when it is first asked for.
- **Sessions** (`session.hpp`, `program.cpp`). A `Session` runs one scene in the window. The interface keeps the selection, as an Id and never an index.
- **The script** (`script_desk.hpp`). The text in the Script tab, the numbers it offers and what came of running it, which happens on another thread with a copy of the scene. Only the viewer and its interface's tests have `malloy_script`, and only a session adds what it made.
- **The nodes** (`node_desk.hpp`, without the toolkit, and `gui_nodes.cpp`). The graph that is open in the Nodes tab. The run keeps its text as a recipe and has the one undo. The desk reads the text, makes each edit with `nodes/change.hpp`, and tries the graph with `nodes::build()`, so that what is wrong shows before anything is built. A session builds it into the run with `nodes::rebuild()`. `gui_own_nodes.cpp` makes the nodes that people make themselves, with the card and the inside of one; `node_map.hpp` is what those two files share of the map. `own_nodes.hpp`, without the toolkit, keeps My nodes in a file on the computer and reads a node from a file.
- **Without a window** (`headless.hpp`). The scenario's own world, built by the switch over the type in `program.cpp`.
- **The interface** (`gui*.cpp`), with Dear ImGui. It reads the run and returns what the user asked for. It is handed nothing that it could change.
- **Icons and letters** (`icons`, `fonts`). Our own icons as lines, the Inter font, which the build compiles in (ADR 0023), and the toolkit's own font for scripts.
- **Without window or toolkit:** the two kinds of file as one thing to start from (`scenes`), where things go (`layout`), choosing and loading a scene (`picker`), plot arithmetic (`plot`), the camera (`stage`), and colors (`palette.hpp`). `malloy_viewer_tests` builds these and the run in every build.
- **The looks** (`docs/12`, section 11). `world_picture` turns a frame into a sky, a light, floors, balls, blocks and lines as plain data, and `picture` into plain triangles. `land` makes the land round a road, its trees, and the shape of a car. None of them sees a graphics type.
- **The platform:** `window.cpp` (raylib, GLFW, rlImGui), `world_look.cpp` (raylib; draws a `WorldPicture` with the shaders of `world_shaders.hpp`, for `window.cpp` alone), `road_look.cpp` (the same for a road, with `road_shaders.hpp`), `gl_parts` (what both share) and `file_dialog.cpp` (the Windows dialogs for opening and saving). Everything else reaches the window through `window.hpp`, which is plain data, so `malloy_viewer_gui_tests` runs the whole program over a window of its own.

The toolkit is confined to this executable and that test, like raylib (ADR 0017); `malloy_layering_tests` refuses its headers in every library.

## `malloy_ascii`

Responsible for turning 2D points into a character grid: viewport fitting (`fit_viewport`) and framed grid rendering (`render`).

Not responsible for physics, body types, simulation state, terminal control sequences, color, animation, or any graphics API. It never sees a third dimension: the app flattens 3D positions onto the xy plane before calling it.

## `malloy_collide`

Responsible for 2D collision primitives (`Circle`, `Aabb`, since M16 the `Halfplane`, and since M36 the oriented `Obb2`, whose separating-axis contact with another `Obb2` is the 2D sibling of the `Box3` pair, with `contacts(Obb2, Obb2)` giving the clipped manifold of up to two points and, since M37, `contacts(Obb2, Halfplane)` the corners of a box inside a ground plane), overlap tests, contact data (normal, penetration depth, contact point) with a documented deterministic answer wherever the contact normal is geometrically undefined, and the area properties of a shape: area, centroid, and polar second moment of area about the centroid. Since M22 it also carries the 3D primitives `Sphere` and `Plane3`, since M30 the oriented `Box3`, whose contact with a plane is the manifold of its penetrating corners (a list, not a single point), since M32 the axis-aligned `Aabb3` (the walls a 3D particle box confines to), since M33 the separating-axis contact between two oriented boxes (`overlaps`/`contact(Box3, Box3)`), plus `contacts(Box3, Box3)`, the clipped contact manifold (the incident face clipped to the reference face, up to eight points; a single point for edge against edge), and since M34 the box-against-sphere contact (`contact(Box3, Sphere)` and its reverse), by the box's nearest point to the sphere centre. There is no box-against-circle contact in 2D ([#48](https://github.com/MalloyTheDev/malloy_sim/issues/48)).

Since issue #90 it also answers whether one shape, moving in a straight line, passes through another without ending in a contact that pushes it back (`passes_through`, `sweep.hpp`), for the pairs that have a contact. It is a yes or no for a diagnostic, not continuous collision: there is no time of impact.

Not responsible for density, mass, inertia, bodies, velocity, contact response, integration, broadphase acceleration, or scenario loading. The area properties stop at geometry: turning them into mass properties belongs to whichever domain owns bodies (ADR 0007). Like `malloy_ascii` it works on shapes, not on simulation types, so it never sees a `Body2D`.

## `malloy_particles`

Responsible for `Particle2D`, `ParticleSettings`, `ParticleWorld`, non-rotational contact response (positional correction, an impulse along the contact normal and, since M35, a Coulomb friction impulse along the tangent, clamped to the normal one, on both particle and wall contacts; a particle has no orientation, so it imparts no spin), wall containment, uniform gravity (M12, ballistics), and its own validation and diagnostics including potential and total energy and angular momentum. Since M32 it also has the 3D siblings `Particle3D`, `ParticleSettings3D` and `ParticleWorld3D`: spheres colliding (the M22/M24 geometry) and confined to a 3D `collide::Aabb3` box. It is the last of the five domains to gain a 3D form.

Since M38 it also reads a box of particles as a gas (`thermo.hpp`): each world keeps a per-wall tally of the normal impulse its walls have delivered (`wall_impulse()`, bookkeeping that changes no trajectory and is rolled back with a rolled-back step), and pure functions turn the state and that tally into a temperature, a wall pressure and two relaxation statistics, plus `lattice_gas`/`lattice_gas3d`, a deterministic grid start with no random numbers.

Since M39 its walls can be THERMAL (`wall_temperature` in the settings): a thermal wall re-emits a particle from its temperature's distribution (`emission_normal_speed`, `emission_tangent`), drawing from the world's own seeded `SplitMix64` (`splitmix64.hpp`, ADR 0010), and a per-wall heat tally (`wall_heat()`) records the kinetic energy each thermal wall gave the gas; a specular wall's entry is 0 by definition. The generator is rolled back with a rolled-back step, and a box without a thermal wall never draws.

Since issue #90 each world counts the pairs that passed through each other inside one step without colliding (`missed_pairs()`, a plain `MissedPairs`), bookkeeping like the wall tallies: it changes no trajectory and is rolled back with a rolled-back step (`docs/04`, Fast pairs and the timestep).

Not responsible for collision geometry (that is `malloy_collide`), orientation, angular velocity, torque, any random numbers but its own seeded generator (no `<random>` engines or distributions, no global or time-seeded generator; ADR 0010), broadphase acceleration (every pair is visited; a uniform grid is a milestone candidate, [#79](https://github.com/MalloyTheDev/malloy_sim/issues/79)), or scenario loading. It carries its own body type rather than widening `nbody::Body2D`, because each domain owns its concrete state.

## `malloy_rigid`

Responsible for `RigidBody2D` (pose plus mass distribution), mass-property construction from a shape and a density, the parallel-axis theorem, world/local conversions, pose integration, impulse application at a point, and rigid-body diagnostics.

Also responsible for rigid contact response since M14: disc against disc contacts (and, since M36, box against box, when a `RigidBody2D` carries a `half_extents` box collider and collides through `collide::Obb2`, and since M37 box against a `Halfplane` ground; since M40 every manifold point is solved, ADR 0011), impulses that generate torque because they act away from the centre of mass, and immovable bodies represented as infinite mass and inertia. Infinity is per quantity: infinite mass alone is a body that can spin but not translate, infinite inertia alone one that can translate but not spin, and `is_static()` means both. Box against disc is not built: a 2D scenario that mixes a box with a disc that collides is refused at load ([#48](https://github.com/MalloyTheDev/malloy_sim/issues/48)).

Since M16 a world also owns immovable ground planes, carried in `RigidSettings`. They are `collide::Halfplane` values, so the geometry stays in `malloy_collide` and `malloy_rigid` only resolves against it.

Since M17 contacts also carry Coulomb friction: a tangential impulse clamped to the friction coefficient times the normal impulse. It is a contact impulse rather than a persistent force, so it needs no force accumulator and rule 5 is untouched. `malloy_particles` gained the same clamp in M35, on its particle and wall contacts, with no lever arm since a particle has no orientation. Since M40 friction is accumulated per contact point and clamped to that point's accumulated normal impulse, and contacts are solved before positions are integrated, so static friction holds (issue #44).

Since M15 it also owns a uniform gravity field, carried in `RigidSettings` and applied as an acceleration before the position update. Static bodies are skipped, and gravitational potential energy is reported alongside kinetic.

Since M40 each world owns a per-point iterative contact solver (ADR 0011): contacts detected at the start of the step with a speculative margin, an impact phase for restitution, a warm-started rest phase stopped at a tolerance with a fixed cap, and a nonlinear Gauss-Seidel position projection. Its contact points are plain structs local to the world's source file; there is no Constraint type and no solver interface, and the warm-start impulses are world state, rolled back with the bodies.

Since issue #90 each world counts the pairs of bodies that passed through each other inside one step without colliding (`missed_pairs()`), by the same rule as `malloy_particles` and with its own `MissedPairs`, since neither domain knows the other. It changes no body and is rolled back with them (`docs/04`, Fast pairs and the timestep).

Not responsible for shape geometry (that is `malloy_collide`), persistent forces, force or torque accumulators, or scenario loading. In `RigidBody2D` the inertia is a scalar and the orientation is a scalar angle; those are the 2D CASES of an inertia tensor and a quaternion, not alternatives to them (`docs/decisions/0009-three-dimensions-are-the-destination.md`).

### The 3D rigid world

Since M20 the module also owns `RigidBody3D` and `Rigid3DWorld`: rotation in three dimensions, with a quaternion orientation and three principal moments of inertia. It lives here rather than in a library of its own because rigid-body dynamics is one domain and the dimension is not a domain, the same reasoning M19 used for 3D gravity. `malloy_rigid` links `malloy_collide` for the sphere, plane and box primitives, the same as the 2D path. Milestone by milestone:

- **M20**: torque-free rotation (Euler's equations, so a body with three distinct moments tumbles).
- **M21**: a constant world-frame TORQUE as a setting (the M15 pattern, applied as one kick per step rather than through a force/torque accumulator; issue #88 split the kick from the free rotation that follows the contact solve), which makes a gyroscope precess.
- **M22**: gravity (an acceleration) and restitution contacts against immovable ground planes, resolved with a normal impulse.
- **M23**: Coulomb friction, a tangential impulse clamped to the normal one, which DOES have a lever arm and so spins a sliding sphere up until it rolls without slipping (at 5/7 of its sliding speed).
- **M24**: sphere-against-sphere collisions, two movable bodies exchanging momentum through the SAME impulse core the ground uses, with the plane expressed as a zero-inverse-mass participant so the formula is written once (ADR 0008).
- **M25**: 3D mass properties. `mass_properties_3d` computes a compound body's mass, centre of mass and principal moments from solid spheres and density, via the parallel-axis theorem and the diagonalization of the resulting inertia tensor. It is a construction layer, the 3D sibling of the 2D `mass_properties`, not a domain: no world, no template.
- **M26**: `SolidBox` as a second mass primitive (three distinct moments and a real orientation, so a single tilted box already has a non-diagonal lab-frame tensor) and `combine`, which assembles a compound body from mass-property sets of any kind by reconstructing each tensor (`math::to_mat3`), shifting it by parallel axis and diagonalizing the sum. `box_inertia` gives a box's moments in its own axis order (issue #21).
- **M27**: `SolidMesh`, the general primitive: the mass properties of a solid bounded by a closed, consistently wound triangle mesh (checked exactly, issue #34), computed as signed-tetrahedron volume integrals, so an axis-aligned box mesh reproduces the M26 box exactly. Its tetrahedra are spanned from the mean of the vertices, so a mesh far from the origin keeps full precision (issue #45).
- **M28**: a constant applied FORCE in `Rigid3DSettings`, the translational half of a wrench whose rotational half is M21's torque. It enters as the acceleration F/m before the position update and acts through the centre of mass, so it makes no torque; like the torque it is a single constant setting, not a force accumulator (rule 5). The `force` scenario key sets it (issue #47), and `applied_force.scn` demonstrates it.
- **M30**: a box collider (`half_extents`, zero meaning the sphere `radius` is used instead), resolved against a ground plane through the manifold of its penetrating corners (since M40 every corner is solved, so a tilted box comes to rest).
- **M33**: box against box, through the same impulse core (ADR 0008), through the clipped manifold (since M40 every point of it is solved, so boxes stack; before that, one contact at its centroid).
- **M34**: box against sphere through the same core (the box's nearest point to the sphere centre), so every 3D movable pair now collides.

`RigidBody3D` still stores three principal moments and an orientation, never a 3x3 tensor: M25 to M27 diagonalize the tensor at construction (ADR 0007). Every `RigidBody3D` is movable; the only fixed 3D geometry is a ground plane ([#74](https://github.com/MalloyTheDev/malloy_sim/issues/74)). Since M40 every manifold point is solved iteratively (ADR 0011), so a box comes to rest and short stacks stand; stacks taller than about five boxes may need more than the solver's sweep cap.

## `malloy_springs`

Responsible for `Spring`, `SpringNetwork`, `SpringBody2D`, the pure
`accumulate_spring_forces` kernel and `SpringWorld`, which integrates the
resulting forces. The 3D siblings `SpringBody3D` and `SpringWorld3D` use the
`Vec3` overload of the kernel. Both worlds share the scalar topology and a
private network timestep check covering stiffness and axial damping (#89,
[numeric conventions](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#spring-network-timesteps)).

Not responsible for rigid-body attachment points or torque, collision, gravity (a milestone candidate, [#78](https://github.com/MalloyTheDev/malloy_sim/issues/78)), or a generic engine-wide force-provider API. `accumulate_spring_forces` neither integrates nor mutates a body, so a later force producer can reuse the pipeline (ADR 0008).

## `malloy_charges`

Responsible for `ChargedParticle2D`, `ChargeSettings` and `ChargeWorld` (M18): charged particles under the pairwise Coulomb interaction (signed charges, with the same squared softening as gravity), a uniform electric field, and a uniform magnetic field, out of plane and so a scalar in 2D. Since M29 it also has `ChargedParticle3D`, `Charge3DSettings` and `Charge3DWorld`, where the magnetic field is a vector and a charge spirals along it. It owns its validation and diagnostics: momentum, kinetic energy, and the Coulomb and field potential energy (a magnetic field does no work, so it has none).

The step is half the move, half the electric kick, an exact rotation of each velocity by the magnetic field, the other half of the kick, then the other half of the move (`docs/04`, issues #42 and #19): in uniform fields the energy is kept to rounding, and in crossed fields the drift is exactly perpendicular to E.

Not responsible for collisions, induced or time-varying fields, radiation, or scenario loading. Like every domain it knows no other domain exists (ADR 0006).

## `malloy_cars`

Responsible for cars on one straight road of hills (ADR 0024): `Car`, `RoadSettings` with its `Stretch`es, and `CarWorld`. A car is one moving mass with a road load (A + B v + C v^2, as coast-down tests publish it), turning parts that resist a change of speed and weigh nothing, a push and a power limit, one grip for all four tires, a throttle and a brake. It moves along the road and nowhere else: its place and its speed are one number each, so the domain has neither a 2D nor a 3D form. The step is its own (`docs/04`, How a car steps).

Its public headers:

- `car.hpp`: `Car`, and `CarTally`, what each car has done since it joined: the distance, the work of the drive, and the heat lost to the road load and in the brakes. It is rolled back with a failed step.
- `road.hpp`: the stretches, and `RoadProfile`, which answers the height, the distance over the ground and the grade at a distance along the road.
- `car_world.hpp`: the world, its changes between steps (ADR 0020), and `forces()`, each force on a car at this moment.
- `measures.hpp`: what can be said without a run, as pure functions: coasting time and distance, stopping distance, top speed, the push that holds a speed, and the energies. An answer that is never reached is empty.
- `real_cars.hpp`: eight real cars with the numbers that the US EPA prints, and `make_car()`. What the list does not say is a guess, and each guess is a named constant.

Not responsible for steering, bends, tires that slip, weight on each wheel or a suspension (step 9 in `docs/07`); gears, an engine, fuel or a battery; anything that a car could hit, since cars pass through each other and through everything else; wind; where a road lies in space; or scene files. A scene runs it, and no scenario file names it. Like every domain it knows no other domain exists (ADR 0006).

## `malloy_pipes`

Responsible for everyday pressure (ADR 0026): open tanks, junctions, lakes and one kind of pipe between them, in `PipeWorld`. A hole, a tap, a nozzle, a valve, a check valve and a pump are values of a pipe. Pipes are always full, and the water in them has weight and has to be set moving. The domain knows heights and lengths and no places, so it has neither a 2D nor a 3D form. All flows and levels are solved together in one implicit step (`docs/04`, How pipes step).

Its public headers:

- `vessel.hpp`: `Vessel`, which is a tank, a junction or a lake, and `VesselTally`, the water and energy it has counted since it joined.
- `pipe.hpp`: `Pipe` with its two `End`s, either of which may be the open air (`kOutside`), and `PipeTally`, what passed and where the energy went. `hole()` and `drill()` make a hole, and `fit_pump()` gives a pipe a pump from one point of its curve or from three.
- `pipe_settings.hpp`: `PipeSettings`, one liquid at one temperature and the air over it.
- `pipe_world.hpp`: the world, its changes between steps (ADR 0020), `pour()`, `reading()` with heads, pressures, flows and losses over the next step, `steady()`, where it would settle with the levels held, and `trapped_junction()`, which says why a step failed.
- `measures.hpp`: what can be said without a run, as pure functions: water by its temperature, pressure at depth, the push on a wall and where it acts, stress in a pipe wall, how high suction can lift, friction, the lift and power of a pump, the loss of a valve, the speed and push of a jet, and the size of the bang that a slammed valve would make.

Three headers are private and sit in `include/malloy/pipes/detail`: `law.hpp`, what a pipe costs, `order.hpp`, the sparse matrix, and `solver.hpp`, one step for the whole network. They are not installed. The solver moves to a place of its own when a second science needs it.

Not responsible for pressure waves (`hammer_pressure()` is there to warn with), air in pipes, half-full pipes, sealed tanks, waves and splashes, things that float (step 9 in `docs/07`), heat in the water (step 6), two liquids at once, where a tank stands on the ground, or scene files. No app, scene or scenario file uses it yet. Like every domain it knows no other domain exists (ADR 0006).

## `malloy_model`

Responsible for a shape that a person makes by hand, and for what it weighs (ADR 0028, `docs/research/model/SCOPE.md`). It has no world, no step and no scenario, so it is not a domain. Only `malloy_gltf` uses it yet: the Model tab, the scene's part and the nodes are not built. Its public headers:

- `mesh.hpp`: `Mesh`, with faces of any number of corners, edges that know the face on each side, lasting numbers (`Id`), and a `Mark` on each edge. It refuses an edge with more than two faces. `bounds()`.
- `steps.hpp`: the hand tools as plain records. `apply()` does a `Step` or says in one sentence why not, and then nothing has changed. `replay()` does a list again from a start, and `check_new_size()` judges new numbers for an old step.
- `modifiers.hpp`: Mirror, Round edges, Hollow, Repeat and Smooth. `evaluate()` makes a new mesh from a base and a list of them, and a problem names the one that failed.
- `check.hpp`: `triangulate()`, by one fixed rule; `look_for_trouble()`, which finds open edges, faces that go through each other or are inside out, and pieces inside each other, and can give up after a number of steps; `weigh()`, which gives `rigid::MassProperties3D` or the reason why the mass is not known; and `wall_of()`, how thick a wall really is.
- `tidy.hpp`: loose faces, as a file has them, into a mesh, and flat triangles merged into faces.

Not responsible for an undo or a history (the scene has the one list of changes, ADR 0022), a table of materials (whoever weighs hands in the densities), files, windows, drawing, picking, what a body touches with (one ball or one box until step 12), or cutting one shape with another (step 14).

## `malloy_gltf`

Responsible for reading models that were made in another program, in the one-file form of glTF 2.0 (ADR 0030, `docs/research/gltf/SCOPE.md`). It has no world and no step, so it is not a domain. A scene can hold such a model (ADR 0031) without knowing this library, and no screen opens one yet. Its one public header is `gltf.hpp`:

- `read()`: from the bytes of a file to a `Model` in meters with z up, or a sentence or two that say why not. A `Model` has parts with triangles, normals and colors, looks, and pictures as they are in the file. Notes say what was left out. The limits are constants there.
- `ask_about_size()` and `resize()`: a question about a model that is unlikely in meters, and a new size.
- `loose()` and `solid()`: the faces of some parts for `malloy_model`, and those parts as a solid with the reason why it has no mass, if it has none.
- `spread_over_surface()`: the balance point and turning inertia of a mass that a person typed, as a guess.
- `unpack()`: a PNG to its pixels.

Not responsible for opening files (it gets bytes and opens nothing), other kinds of file, pictures other than PNG, movements, drawing, threads, what a look weighs (nothing), or how a scene keeps a model (`malloy_scene`). tinygltf and Wuffs show in no header, and `malloy_layering_tests` allows theirs in `src/gltf/` alone. What its sources share about the two is in headers beside them, which no other library may have.

## `malloy_script`

Responsible for scripts in Lua that make objects for a scene (ADR 0025): the words a script has, its parameters and its output, the limits that end it, and handing what it made to a run as one change, with the line of what is refused. `docs/16_SCRIPTS.md` is the guide.

Not responsible for the settings of a scene, physics, files (it gets text and gives text), or keeping a script with what it made. Lua shows in no header, and `malloy_layering_tests` allows its headers in `src/script/` alone.

## `malloy_nbody_terminal`

The development base: the app the simulation is built and verified through.
Since M41 the viewer (`malloy_viewer`) is a second front end; neither is the
final product, so nothing the GUI needs may live only here.

Responsible for hardcoded demo setup (the built-in scenarios it runs with no argument), reading a single positional scenario path from argv, refusing a file that fails to parse or defines nothing to simulate, dispatching with its own plain switch over the scenario type to the run layer, which builds each world and formats the report line, calling library APIs, fixed number of steps, terminal output (one diagnostics line per report, with the seed in the run header when a wall is thermal, and after the run a warning on stderr when fast pairs passed through each other, issue #90), view framing policy (which viewport each frame shows, and the orthographic flattening of 3D positions onto the xy plane, and cars seen from the side, along the road and up), naming on stderr what a world refuses in a file (`problems.hpp`, #71), and returning nonzero on a parse, validation or step failure. For a scene file it goes another way: it runs the record that `malloy_scene` opened, prints its changes, and evaluates its checks.

Not responsible for reusable physics logic, flags or a CLI parser, or evaluating the `# check` lines of a scenario file ([#64](https://github.com/MalloyTheDev/malloy_sim/issues/64)).

## Fuzz targets

`fuzz/` holds five libFuzzer harnesses, `malloy_parse_scenario_fuzzer`, `malloy_app_fuzzer`, `malloy_formula_fuzzer`, `malloy_nodes_fuzzer` and, with `MALLOY_BUILD_GLTF=ON`, `malloy_gltf_fuzzer`. They are not modules: they are built only with `MALLOY_BUILD_FUZZERS=ON` and clang, link what they test (the scenario loader; for the app fuzzer also the app's own `main.cpp`, `malloy_ascii` and `malloy_scene`; `malloy_formula`; `malloy_nodes`; `malloy_gltf`), and add nothing to any library (`docs/06`).
