# Changelog

All notable changes to MalloySim are recorded here. The format follows
`docs/10_CHANGELOG_TEMPLATE.md`; dates are ISO-8601.

## [Unreleased]

### Security

- Issue #46: the work budget charged every pair test one unit, but pair tests
  differ in cost by two orders of magnitude. A 3D box pair runs the
  separating-axis test and clips a contact manifold, allocating as it goes, so
  a 4828-byte file of 100 boxes sat inside the budget and ran for about 2.35
  hours in Release.
  - **Units.** The budget now counts work units of about 10 ns of Release
    time.
  - **Weights.** The rigid domains weight each pair and each ground-plane test
    by its kind. The weights come from worst-case measurements with every pair
    overlapping on every step:
    - in 3D: box-box 250, box-sphere 25, sphere pair 10, box-plane 40,
      sphere-plane 4;
    - in 2D: box-box 40, any other pair 5, box-ground 20, disc-ground 4.
  - **2D nbody.** It evaluates every ordered pair, so it is now counted as
    N(N-1), not N(N-1)/2, which had let it run twice its budget.
  - **Result.** 1e11 units is now at most about 20 minutes in Release (caged
    piles at the limit ran 5 to 17 minutes), and up to about three hours in
    Debug. The issue's file is refused.
  - **Templates.** Every template's output is unchanged, and each is at least
    3000 times inside the budget.
  - **Tests.** Both sides of the limit are checked for ten mixes of bodies.
  - **Still open.** The fuzzers' own copies of the formula still predate it
    (#84).

- Issue #37: the MSVC build now applies Control Flow Guard (`/guard:cf`, at
  compile and link) and CET shadow-stack compatibility (`/CETCOMPAT`) to every
  target in every configuration; the Release app went from
  `GuardCFFunctionCount: 0` to 63, with the `GUARD_CF` and `EX_CET_COMPAT` bits
  set. Warnings are now errors (`/WX`); the tree was already clean at `/W4`.
  Neither mitigation changes a result (all 28 templates give byte-identical
  output) or costs measurable time (578 against 577 ms on a compute-bound
  100-disk run). `_MSVC_STL_HARDENING=1` and `/sdl` were measured and left off:
  they cost 20 and 41 per cent on that run, Debug builds already make the
  standard library's checks through iterator debugging, and every warning
  `/sdl` promotes is already an error under `/W4 /WX`. docs/06 has the timings
  and the one-line way to turn each on.
- Issue #28: parse errors repeated the offending token raw and in full
  (`unknown key`, `unknown type`, `unexpected extra token`), so a scenario file
  could carry ESC and BEL sequences that retitle the terminal, clear it, or erase
  the error and print a fake success line, through the one channel that says the
  file is bad. A repeated token is now escaped: every byte outside printable
  ASCII, and the backslash and the quote, is written as `\xNN`, and only its
  first 64 bytes are shown, followed by its full length. Bytes from 0x80 up are
  escaped too: no key is non-ASCII, and those are the invisible and look-alike
  characters (a byte-order mark, a no-break space, a C1 control, a bidi
  override) that a raw echo hides. Every error from `parse_scenario` is now
  printable ASCII; the hostile-input battery asserts it for every input, and a
  sweep sends all 256 byte values through each of the three places a token is
  repeated (the error-text test #30 asked for).
- Issue #25: the caps bounded steps and entities separately, but a step of the
  pairwise domains costs O(N^2), so together they allowed about 5e17 pair
  tests, and M38's `lattice` made the largest N a one-line request: a 41-byte
  file ran for hours. The parser now bounds the WORK, steps times the pair tests
  a step does (plus a test per body per ground plane in the rigid domains, and
  linear work for springs), at 1e11: about a quarter of an hour at the measured
  7 ns per pair, against 3e7 for the largest shipped template. Output volume is
  bounded too, at 1e5 reports. The 41-byte file is now refused at once. The
  reports count toward the work as well as the steps, since each report's
  diagnostics cost about a step (an O(N^2) potential in nbody and charges):
  counted by steps alone, a `steps 0` file of 1e5 bodies was no work at all
  while its one report ran 5e9 pair tests (found while building the
  app-level fuzzer of issue #30).
- Issue #26: ground planes (`ground`, `plane3`) were counted by no cap. Three
  million planes (54 MB) parsed into 372 MB and ran at 0.21 s a step for one
  box. Planes now have their own cap of 1000, checked as each is read, and
  count toward the work budget; that file is refused at its line 1005 in 4 MB.
- Issue #29: the entity cap was checked only after the whole file had been
  parsed, so an oversized file was materialised in memory first (2 million
  entity lines, 318 MB) and the error named its last line. The cap is now
  checked as each line is read, so the error names the line that crossed it
  (100002) and memory stays bounded (24 MB). Lines are read through a reader
  that stops at 4096 characters, so one enormous line can no longer allocate
  without limit (a 20 MB line is refused at line 1 in 4 MB). The limits are
  documented together in `scenario.hpp`.
- Resource caps on the scenario file, the one untrusted input the project takes.
  A scenario may now request at most 100000000 steps and 100000 total bodies and
  springs; beyond either, parsing fails with a clear error instead of letting the
  app spin for billions of steps or allocate unbounded memory (a local denial of
  service). The parser already rejected non-finite and out-of-range values; this
  bounds sheer magnitude. The caps are far above every shipped template (a few
  thousand steps, a handful of bodies), so nothing real is affected. Follows the
  2026-09-13 repository security review, whose headline conclusion is that the
  attack surface is a single local scenario file with no network, process
  execution, filesystem writes, secrets, or dynamic loading anywhere in the code.
- A scenario-parser test now throws resource-cap boundaries and a battery of
  hostile inputs (control bytes, non-finite and overflowing numbers, enormous
  tokens, out-of-range indices, truncated directives) at `parse_scenario` and
  confirms it always returns a status rather than crashing or hanging.
- Added `fuzz/parse_scenario_fuzzer.cpp`, a libFuzzer entry point for the parser,
  behind an off-by-default `MALLOY_BUILD_FUZZERS` option (requires a
  fuzzer/sanitizer-capable toolchain such as clang; the MSVC presets never build
  it). A 112000-run pass under `-fsanitize=fuzzer,address,undefined`, seeded from
  the shipped scenarios, reported no crash, out-of-bounds access, or undefined
  behaviour.

### Changed

- Issue #19: gravity and charges take a second-order step, so orbits are far more
  accurate. The owner approved the change on 2027-01-01, before 0.1.0 is public.
  - **The fault.** Both moved with the new velocity for the whole step. That leaves
    the stored velocity half a step behind the position, so a given position and
    velocity never started the run they describe. On an orbit of eccentricity 0.5
    with 2000 steps a turn, the position after 1.3 turns was off by 1.2 per cent of
    the orbit's half-length, and halving the timestep only halved that.
  - **The new step.** Half the move, the whole kick from the middle of the step, and
    the other half of the move. The same orbit is off by 0.012 per cent, and halving
    the timestep divides that by four. It costs one evaluation of the forces a step,
    as before. The roadmap said a half-step start. That reaches 0.026 per cent, but
    leaves the stored velocity lagging, so energies and saved states stay wrong by
    half a step (docs/04, How gravity and charges step).
  - **Exact now.** The path under a steady force, and the energy of a charge in
    uniform electric and magnetic fields.
  - **Templates.** Five of the 33 move, and 28 print what they printed before, byte
    for byte. The largest distance of any body from its exact position, in the
    template's units, against a separate calculation in higher precision:

    | template | before | now |
    |---|---|---|
    | `two_body.scn` | 2.0e-3 | 3.5e-6 |
    | `three_body_triangle.scn` | 1.5e-3 | 1.3e-6 |
    | `inclined_orbits.scn` | 1.4e-3 | 4.1e-7 |
    | `cyclotron.scn` | 1.9e-2 | 3.9e-5 |
    | `magnetic_helix.scn` | 1.9e-2 | 2.0e-5 |

  - **Checks.** Three end energies are updated, and each is closer to the exact
    value: -4.99999540e-07 to -5.00000000e-07 (exact -5.00000000e-07),
    -8.66015093e-01 to -8.66015288e-01 (exact -8.66015288e-01), and -4.58606082e-04
    to -4.58610686e-04 (exact -4.58610683e-04). The energies now hold so well that
    they no longer notice a wrong timestep, so the three templates also check their
    kinetic energy at the end, which does.
  - **Tests.** The order of the step by hand, its second order against Kepler's
    exact orbit, that it is its own reverse, that a world built from a run's bodies
    goes on bit for bit, the closed form of a near-circular orbit to 1e-11, and the
    energy in crossed fields to rounding over 100000 steps. All 42 deliberate defects
    tried against the new step fail a test.
  - **Two limits.** In a magnetic field at a very coarse timestep the circle's size is
    a little further off than before (3.3 per cent at 10 steps a turn, was 1.7), while
    the particle on it is about ten times closer to its true place. And a body very far
    from the origin stops moving at half the distance it did (docs/04, Coordinate
    magnitude budget, whose advice of 1e12 still holds).
  - This is a deliberate integrator change.
- Commit 9522e23. Issue #72: 2D N-body now evaluates each pair once, with
  results bit-identical to before. Issue #46: the 2D N-body work budget now
  charges N(N-1)/2 pairs like 3D, so the over-budget limits for 2D N-body
  runs move. Some 2D N-body scenes that used to fail the work limit at load
  will now run, and this change is intended.

### Added

- **The Nodes tab** (#81, ADR 0027, `docs/11`, section 7.8, `docs/17`). Boxes with wires between
  them build things in the running scene, and nothing has to be written.
  - **Begin with an example** fits the science: a planet with moons, stones in a ring, a block of
    particles, charges in a ring or a chain of beads. Cars and water have no nodes yet.
  - **The map.** Numbers drag and type in the boxes as everywhere else. A wire that does not fit
    says why before it is let go, and one that is pulled to an empty place offers the nodes that
    fit. Tidy puts the boxes in columns. All but placing one box works by keyboard too.
  - **Every edit is a change of the scene** that Undo takes back, and the run goes on meanwhile.
    The line over the map says what is different and not built yet, or what is wrong and where.
  - **Build** brings the scene to what the nodes give, as one change. What was changed by hand stays.
  - **Nodes of one's own.** Choose boxes and press **Make my node**, or type a formula. A card has the
    name, and what can change in it with unit, start and range. A double click looks inside one.
    **Make this one different** parts one box from the others that use the same node.
  - **My nodes** keeps them for every scene on this computer, and a node can go to a file (`.mnode`)
    and come from one. Where two versions meet, both can be kept and neither changes by itself.
  - **Not yet:** saying yes to a script in a node.
  - **New third-party code:** imgui-node-editor (MIT), in the viewer alone, pinned by commit and
    SHA-256, and approved by the owner on 2027-01-02.
  - **Tests.** `tests/viewer/node_tests.cpp` is new, and the whole window is run with new
    scripts for all of this. `malloy_layering_tests` refuses the new header in every library.
- **One scene tried many times** (ADR 0032). This is the library part of the end of step 7 of the order of
  work, which the owner approved on 2027-01-02.
  - **Not finished.** No window asks for it or draws the results yet.
  - **One number is different in each run:** a value of an object, a setting, the angle or the speed of a
    throw, the timestep or the seed. Or each run has changes of its own, as when nodes build with another
    input.
  - **A run ends** after so many steps, or when a number comes to a value, found between two steps. What is
    read is a value at the end, or the largest or the smallest on the way.
  - **The run that is watched is not touched.** Every run is a copy. Its result is what its record gives when it
    is opened, to the last bit.
  - **A rule changed:** another thread may step other whole runs, made from copies. One thread still steps
    a run, and no library starts one.
- **Models in a scene** (ADR 0031, `docs/14`). This is the scene's part of importing models, in step 7
  of the order of work, which the owner approved on 2027-01-02.
  - **Not finished.** Nothing is drawn yet. No window picks a file or shows a model.
  - **A body of any shape,** `rigid_shape3d` in a file and "Model" for people: a mass, three principal
    moments of inertia, and the half-widths of the one box that it touches with, around its balance
    point. A new mass keeps the proportion of the moments. Scenario files have it too.
  - **A scene keeps which file a model is:** its name, its SHA-256, its size, a scale and a credit. The
    file itself goes into the folder `models` beside the scene file. A body says which model it is
    drawn as, which parts of it, and how they stand on it. No number of a run depends on that.
  - **Files from strangers.** The name of a file leads nowhere but into that folder. A file with other
    contents is not used and never written over.
  - **From a model to a body:** `make_body()` takes the mass and the points of a model, and the body
    stands as the model was drawn.
  - **Mended.** A body in memory with half-widths and moments that were not those of that box came out
    of `make_draft()` as a box and lost its moments.
  - No physics, report line or template result changes. Files from before read and write as they did.

- **Models from other programs: the library that reads them** (`malloy_gltf`, ADR 0030,
  `docs/research/gltf/SCOPE.md`). It belongs to step 7 in the order of work. The owner approved
  importing glTF, tinygltf (MIT) and Wuffs (Apache 2.0 or MIT) on 2027-01-02.
  - **Not finished.** The app cannot open such a model.
  - **What it reads.** glTF 2.0 in its one-file form, `.glb`: parts with their names and places, in
    meters with z up, normals, colors, looks and PNG pictures. A figure that bones hold is taken in
    the pose of the file, and shapes that the file mixes in count. What is left out is said in a sentence each. JPEG pictures are among it,
    since the stable version of Wuffs has none.
  - **Files from strangers.** Our own code checks the outside of a file before the outside reader sees
    it, and every number and range again afterwards. No other file is opened. There are limits for
    bytes, triangles, parts and pictures. A refusal is a sentence or two and leaves nothing.
  - **What a model weighs.** A part with a closed surface has the mass of its shape. An open one has a
    reason and no mass. A mass that a person types is spread over the surface, as a guess.
  - **Two more libraries by others,** each at one exact version, checked by SHA-256 and compiled inside
    `malloy_gltf` alone. `MALLOY_BUILD_GLTF` is OFF, so a plain build fetches nothing. The viewer's
    build has the library and does not link it yet.
  - **Tests.** `malloy_gltf_tests` is new, and CTest runs 69 tests with the viewer. A fifth fuzz target,
    `malloy_gltf_fuzzer`, is in CI and in the nightly run. `malloy_layering_tests` keeps the two
    libraries inside and lets only `malloy_gltf` link `malloy_model`.
  - The library is not in the package. No physics, report line, template result or file format
    changes.

- **Models made by hand: the library** (`malloy_model`, ADR 0028, `docs/research/model/SCOPE.md`). This
  is the first part of step 7b in the order of work. The owner approved the design on 2027-01-02.
  - **Not finished.** Nothing uses the library yet. The Model tab, the scene's part (shaping on the
    one list of changes, and Use in world) and the modifiers as nodes are not built.
  - **The mesh** has faces with any number of corners, edges that know the face on each side, and
    numbers that are never used again.
  - **Hand tools** are small records with typed numbers: start a box, a cylinder or a ball, pull out,
    inset, cut, round, join, fill and more. A refused one says why and changes nothing.
  - **Five modifiers:** Mirror, Round edges, Hollow, Repeat and Smooth.
  - **The mass** is worked out from the shape and the densities that the caller hands in. While a model
    is open, goes through itself, is inside out or overlaps, its mass is not known, and the library
    says why. A hollow shape can have a material for each face.
  - **Loose triangles,** as files have them, become faces that a hand can work with.
  - **Two rules change.** Going back in time does not drop changes to a model (a note in ADR 0022), and
    what the app may edit includes the models a scene holds (`CLAUDE.md`).
  - **Approved and not added:** Manifold (Apache 2.0), for cutting shapes at step 14.
  - **Tests.** `malloy_model_tests` is new, and CTest runs 68 tests with the viewer.
  - The library is not in the package. No physics, report line, template result or file format
    changes.

- **The mark for things too far out** (#109, #81, ADR 0029, `docs/11`, section 7.1). In the
  window a thing that is too far from the middle to be calculated well has an amber triangle at
  its name, in the world and in the list. Its numbers say what is wrong. Nothing comes up by
  itself, and the run goes on. `bodies_in_view()` in `malloy_view3d` is new.

- **Water in the window** (#81, ADR 0026). `malloy_viewer` opens the six water scenes and draws
  them.
  - **The world.** Clear tanks with the water as high as it stands, lakes, a town's main, pipes with
    arrowheads that go at the speed of the water, pumps, valves, and the jets of taps and holes, in
    both looks. Up to 60 of them have a live number after their name. The first line over the world
    says what it is not for.
  - **Changing it.** What a tank or a pipe was given can be set while it runs, widths in mm and
    flows in L/s, with undo. Pressures are shown in bar. **Put a pump in** makes a pipe a pump.
    Tanks can be moved over the ground and up, and nine things can be added from the shelf.
  - **`malloy_view3d`** links `malloy_pipes`. New: `water.hpp`, the `Tube` of a frame with its
    picking, outline and triangles, and `room_to_close_in()`.
  - **`malloy_pipes`** says which lake stands for the main of a town, and where the ground is:
    `is_main()`, `mouth_depth()`, `ground_height()`.
  - **The run layer and `malloy_scene`** have `main_numbers()`, `in_daily_units()`, `daily_unit()`
    and `with_pump()`. A pipe that is added to a town's main now starts at height 0, in the
    ground, and no longer 40 m up.
  - **The start screen** has the world Tanks, pipes and pumps, which begins with a tank and its
    tap, two tanks, a pump and a water tower, the pipes of a house, or only the ground
    (`begin_with()`).
  - **A bucket.** 10 L can be poured into a tank or taken out of it at any step, and the books of
    the run still add up. Where water is pushed in and cannot get out, the run stops and the
    window says where.
  - **The lab** can draw how deep each tank is and what flows in each pipe over time, and sets the
    depth of a tank that empties through a hole beside what Torricelli's law says. `malloy_scene`
    has `of_things()` and `channel_name()` for it, and an `Answer` its `whole`. Of more than 60
    tanks, or 60 pipes, the first 60 have a line.
  - **A tank that runs empty** no longer stops the run. In its last steps the level halved again
    and again, down to numbers without all their digits, and no step could be solved with those, or
    each took a second. Now less than 1e-30 of a tank's height is none.
  - **Not yet:** the pressure along a pipe and the curve of a pump as graphs, and scripts.

- **Tanks, pipes and pumps in a scene** (ADR 0026, ADR 0022, `docs/14`). This is the second part of
  step 5.
  - **Scene files** can hold them: `science 1 pipes "Water"`, with `tank`, `junction`, `lake` and
    `pipe` objects. An end that is 0 is the open air. Six are ready, `scenes/water_*.mscene`: a
    rain barrel, two tanks, a U-tube, a water tower, a house and a siphon, each with answers worked
    out apart from the library. The terminal app runs them, and prints the water in the tanks, what
    has left, the energy, the work of the pumps and the heat of friction.
  - **A seventh change,** `pour ID VOLUME`, a bucket of water into a tank or out of it.
  - **While it runs** every value of a tank and a pipe can be set, with undo. A tank that is taken
    out takes its pipes with it. `Worlds::lifting()` lists what moves when a tank is lifted, and a
    step that fails says which junction gets more water than can leave it.
  - **The inspector's rows** have level, pressure, push on a wall, flow, speed, Reynolds number,
    what is lost to the wall and to bends, the jet, the pump, and a warning where real water would
    tear or a pipe has too little. Nine ready-made things can be added.
  - **A run that would never end is stopped.** A small network with a hopeless liquid can cost seconds
    a step, which no count of its pipes tells. `PipeWorld::last_work()` is new and counts what a
    step has cost, and the terminal app stops a run by the sum.
  - **What is missing.** Scripts make nothing of it.
  - No number, report line or file of another science changes.
  - **Tests.** `tests/scene/pipe_tests.cpp` is new, and two more checks run the terminal app, so CTest
    runs 65 tests with the viewer.

- **Tanks, pipes and pumps: the library** (`malloy_pipes`, ADR 0026,
  `docs/research/everyday-pressure/SCOPE.md`). This is the first part of step 5 in the order of
  work, everyday pressure. The owner approved the design on 2027-01-02.
  - **Not finished.** No screen shows a pipe yet.
  - **What there is.** Open tanks, junctions, lakes (also a town's mains) and one kind of pipe.
    A hole, a tap, a nozzle, a valve, a check valve and a pump are values of a pipe. Water has
    weight and has to be set moving, so it swings and takes time to start.
  - **The step** solves all flows and levels together and has no largest dt (docs/04, How pipes
    step). It is second order while dt can follow the water. Water and energy add up to
    rounding at any dt, and what the step itself costs is counted on a line of its own.
  - **While it runs,** vessels and pipes are added, removed and replaced, a valve, a pump or a
    demand is turned, and a bucket of water is poured (ADR 0020). A vessel that a pipe holds
    is not removed. `reading()` gives heads, pressures, flows and losses.
  - **Without a run:** pressure at depth, the push on a wall and where it acts, stress in a
    pipe wall, how high suction can lift, friction, a pump's lift and power, and water's
    density, viscosity and boiling pressure by temperature.
  - **What it is not.** It has no pressure waves, no air in pipes, no waves in a tank and no
    heat. Valves, holes and a pump known from its nameplate alone are rough. Its runs are not
    promised to be the same on two computers. It is not for designing a real water supply, a
    dam or a pressure vessel.
  - **The package** has eleven libraries: `malloy::pipes` is new. Nothing in the other ten
    changed.
  - **Tests.** `malloy_pipes_tests` is new, the 21st executable, and CTest runs 63 tests with the
    viewer. The package test and the layering test know the library. What it is compared with
    is in docs/05.
  - No physics, report line, template result or file format of the other sciences changes.

- **A warning for things too far out to be calculated well** (#109, ADR 0029, `docs/04`).
  - **What was wrong.** At the distance of Neptune somebody who should walk 1 m walks
    1.95 m, and at 1e17 nothing moves. Every readout said that all was well.
  - **Now** each thing that moves has a sum of what rounding can have taken from its moves.
    When that is too much for its size or for the distance to what is near, it is marked.
    The run goes on with the same numbers.
  - **The terminal app** says it after the run, on stderr, for scenario and scene files. The
    results and the exit code are as they were.
  - **In a scene** (`Worlds::too_far_out()`) the sums follow every change, undo and going
    back. The inspector of each object has a new last row, "Lost to rounding", and the
    readouts have a row "Too far out" once there is a mark.
  - **Tests.** No shipped template gets a mark, from its start or from twenty moments of it.
    Scenes that go wrong do, in all eleven worlds.
- **Sizing and hiding things** (#81, `docs/11`, sections 7.1 and 7.3), both from the approved
  drawing of the Build tab.
  - **Size,** a fifth tool, pulls one side of a box or a ball while the opposite side stays
    where it is, or makes all of it larger with its lowest point as high as before. The mass
    stays. What is pulled is one step of Undo.
  - **Hiding.** The eye beside a thing in the list, Hide among its numbers, or H takes it out of
    the picture, so that what is behind it can be seen and clicked. The run goes on with it,
    and What is shown brings everything back.
  - **In the libraries:** `scene/sizes.hpp` (`size_of()`, `with_side()`, `scaled()`, `foot()`), and in
    `view3d/handles.hpp` `size_handles()`, `seen_farthest()` and `moved_along()`. A `Frame` says
    how far its most stretched spring is (`most_extended`). No world steps differently, and no
    report line or file format changes.
- **The Script tab** (#81, ADR 0025, `docs/11`, section 7.7, `docs/16`). A Lua script is
  written and run beside the world that it adds things to.
  - **The text** has the numbers of its lines, and begins with a short script that fits the
    scene. Examples has four more, and says which do not fit it.
  - **The numbers a script offers** stand in boxes over it, to drag or to type over.
  - **It runs beside the window,** whenever the typing stops, so nothing waits for it. What it
    would make, what it prints or why it stopped is said under the text, and a line with an
    error is marked.
  - **Add to the scene** puts all of it in as one change, which Undo takes out again. **Make
    it again** takes out what was added last and adds what the script makes now, at the same
    step.
  - **Files.** A script opens from a `.lua` file and is saved to one. The window asks before
    one that is in no file is lost.
  - **A run can be stopped.** `Limits::stop` ends a script whose answer nobody waits for any
    more, so closing the window or opening another script waits for none.
  - **Ctrl+Enter** adds from the keyboard. Ctrl+S saves the script while its text is being
    written, and the scene otherwise.
  - The letters of one width are Dear ImGui's own font, ProggyForever (MIT), so nothing new
    is fetched. No physics, report line, template result or file format changes.
- **Orbits as people write them down** (`malloy_nbody`, `nbody/orbit.hpp`, docs/04).
  - `on_orbit()` turns a size, an eccentricity, a tilt and three angles into a place and a
    velocity, and `orbit_shape()` turns them back. Paths that close and paths that do not.
    An open one is given by its nearest distance.
  - `true_anomaly()` turns the mean anomaly that many lists print into the true one, for every
    eccentricity below 1, and `orbit_period()` is the time once round.
  - A number that makes no path gives nothing, and never a NaN.
  - No world steps differently, and nothing that exists gives other numbers.
- **Recipes in a scene** (ADR 0022, addition of 2027-01-02; docs/14), the place for node graphs.
  - **A recipe** is a text that says how objects were built. A scene keeps it without looking
    into it, and an object says which recipe it came from and under what name.
  - **Editing one** is no part of the run: going back in time leaves it alone, and it has the
    same Undo as everything else. **A build** is a change of the run like any other.
  - **In the file** there are the new words `recipe`, `text` and `built`, the change `build`, and
    `from` after an object. The format is still 1. A file without them is written as before,
    to the letter, and an older version refuses a file that has one.
- **Typed formulas** (`malloy_formula`, ADR 0027, `docs/research/nodes/SCOPE.md`), the first
  library of the nodes that the owner approved on 2027-01-02.
  - **What it does.** One line such as `-k * (distance - rest)` is checked once and then
    worked out as often as needed. It has numbers, names, `+ - * / ^`, eleven functions, pi,
    and a choice, `if(a < b, this, that)`. It has no loops and no memory, and at most 500
    characters and 200 operations.
  - **Units.** Each name has one, and the unit of the whole is worked out. A mistake is
    answered with a sentence and its place in the text: "distance is in m and speed is in
    m/s, so they can't be added."
  - **Slopes.** It also says how fast its value changes with each name. A slope can be
    infinite or not a number where the value is a good one, and the header says so.
  - **Where it may stand.** In a recipe of a scene file (ADR 0027), and still not in a `.scn`
    file or a pack (ADR 0018, ADR 0021). Nothing uses one in a step.
  - **Tests.** `malloy_formula_tests` is new (docs/05 says what it is held against). All 66
    deliberate defects fail a test. Four passed at first and showed gaps that are closed: units
    after a plain 0, a name that is given twice in a row, a name kept twice, and the room for
    slopes when the deepest part comes first. A third fuzz target, `malloy_formula_fuzzer`,
    read 1.9 million texts in two minutes under ASan and UBSan without a finding. CI runs it
    for 60 seconds on every push, and for 30 minutes a night.
  - Not in the package `malloy`. No physics, report line, template result or file format
    changes.
- **Nodes that make things for a scene** (`malloy_nodes`, ADR 0027, `docs/17_NODES.md`),
  in the library. The Nodes tab, above, shows them.
  - **20 kinds of node:** numbers, sums and chance, the objects of the five sciences, orbits,
    springs, and rings, grids, lines and scattered copies of anything.
  - **Nodes of one's own,** from a group of nodes, from typed formulas, or from a script. They are
    data in the scene. One can be passed on with all that it uses, and a script in it does not
    run before it is allowed on that computer.
  - **Building again** changes only what the graph gives in another way. So a run goes on, and what
    somebody changed by hand stays, value by value.
  - **Names that last.** An object is called after the node that made it. Putting nodes into a
    group, or taking them out, makes no object another one.
  - **`scenes/satellites_from_nodes.mscene`** is made of nodes: three satellites that stand still in
    the sky, where a typed formula puts them.
  - **Tests.** `malloy_nodes_tests` is new (docs/05 says what it is held against), and
    `malloy_script_tests` has the nodes that run scripts. A fourth fuzz target,
    `malloy_nodes_fuzzer`, read 315,000 texts under ASan and UBSan without a finding. Of 99
    mistakes put in on purpose, 94 fail a test, and no test was found that could tell the other
    five apart. Three reviews by somebody who did not write it found faults in building again
    each time, and each fault has a test now.
  - `script::Result` also says how many instructions a run took, and how long.
- **Decisions on nodes** (ADR 0027): what a node may do, how a graph is kept and built again,
  how people make nodes of their own, and when a script from somebody else may run.
  `malloy_layering_tests` has a layer for `malloy_formula` and one for `malloy_nodes`.
- **Known answers in the lab** (#81): what a run has beside what theory says it must have
  (`docs/11`, section 6.8).
  - **A table** with the measured value, the known answer and how far apart they are: energies
    and momenta that have to stay, the distance between two bodies, the pressure of a gas,
    the energy balance of a car. Each says why it is known. Where energy can be lost the
    answer is a limit, and where theory has none there is no row.
  - **In the graph** the known value is a dashed green line, with a smaller graph of how far
    apart the two are.
  - **A graph of speeds** for a gas: how many balls have each speed, beside the curve of
    Maxwell and Boltzmann.
  - The answers begin again after each change, and go back in time with the run.
  - **Save numbers** writes everything that was recorded to a CSV file.
  - **In the libraries:** `scene/answers.hpp`; `two_body_motion()` in `malloy_nbody`, the exact
    path of two bodies at any time; `in_uniform_fields()` in `malloy_charges`; and in
    `malloy_particles` the pressure, the mean free time and the speeds of a settled gas
    (docs/04). `table_text()` gives a `History` as a table. No world steps differently.
- **Build** (#81, ADR 0016, ADR 0022), a tab for working on the running scene (`docs/11`,
  section 7.6).
  - The tools at the left, the list of things over the numbers of one of them at the right, and
    a tall timeline with the time at round marks, in years or days where a scene is that long
    (`clock_unit()`).
  - **What you changed** lists the changes of the run with their steps, and a click goes back to
    one. It is in the numbers of a thing over the world too.

- **A start screen** (#81, ADR 0016, ADR 0022), the last part of the fourth piece of the
  approved screens (`docs/11`, section 4).
  - **The kinds of world.** The window opens on Space, Workshop, Empty and Road, each with a
    picture of what it begins with, and eleven beginnings between them. What is planned says
    so and cannot be chosen. New scene, in the menu or with Ctrl+N, brings it up over a run.
  - **The real Sun and planets.** `malloy/nbody/real_bodies.hpp` has the masses and distances
    of the Sun, its eight planets and the Moon, from JPL's tables. Their years come out as the
    real ones in a test. In a scene with units the shelf adds these in place of made-up worlds.
  - **Time in words.** A scene with long steps runs at so many hours or days a second, and its
    clock reads "3 y 109 d" (`format_clock()`, `format_span()`).
  - **Pictures in the list of scenes**, and one kind of scene at a time in place of the switch
    for 2D scenes.
  - What a scene begins with is in `malloy_scene` (`starts.hpp`) and not in the window. No
    run of a file changes.

- **Adding things to the running scene** (#81, ADR 0020, ADR 0022), the second part of the
  fourth piece of the approved screens (`docs/11`, section 7.5).
  - **The shelf.** Add, the blue button in the bar, or Shift+A, shows what there is for the
    kind of scene that is open, with a picture of each: nine solid things, eight bodies for
    space, balls for a gas, balls on springs, charges, nine cars and four pieces of road. A
    click puts one where there is room, and a drag puts it where it is let go of. Each is one
    change, so Undo, scene files and the run treat it as any other.
  - **Where they go** is worked out in `malloy_scene` (`ready.hpp`) and not in the window.
    Solid things rest on the floor or on each other, particles go where no other one is, and a
    body in space starts on a round path, about a planet when it is near one.
  - **Guesses say so.** The real cars say what the EPA publishes and what is a guess.
  - `nbody::circular_velocity()` is new in `malloy_nbody`, and `place_between_walls()` in
    `malloy_scenario` was a part of `new_object()`. No run of a file changes.

- **Cars on a road in the window, and scene files that open and save** (#81, ADR 0022, ADR
  0024). It is the first half of the fourth piece of the approved screens (`docs/11`).
  - **Scene files.** The window opens an `.mscene` file with its names, its units and every
    change of its run, and stands where it was saved. The seven shipped ones are in the list
    of scenes.
  - **Save** writes the scene with everything that was changed on the way, into its own file
    or a new one. What is in no file says "Not saved", and the window asks before it closes
    then. A file that cannot be written leaves the old one whole.
  - **A road.** Cars drive on a road through green hills by day. The road is where the run
    has it and as steep as it is. The lanes, the land, the trees and the one shape of every
    car are for show, and a line over the world says so.
  - **Driving.** The view goes along with the first car, or the last one that was selected.
    The throttle and the brake come first among its numbers. Move takes a car along the road,
    and Throw sets how fast it goes.
  - **The libraries.** `malloy_view3d` has `road.hpp`, which makes a frame of cars on their
    road. `RoadProfile::position()` is the distance along the road of a distance over the
    ground. A forecast, a place and a throw (`scene/forecast.hpp`) work for cars, and a power
    has the unit W.
  - **`--headless` stays with scenario files.** It names the terminal app for a scene.
  - **Tests.** `tests/view3d/road_tests.cpp` and `tests/viewer/scene_tests.cpp` are new, the
    interface has five more scripts, and one more check makes 62 CTest tests.
  - No physics, report line, template result or file format changes.
- **Cars in a scene, with six scene files** (ADR 0024, ADR 0022). This is the second part of
  step 4, and with it the domain has the templates that `CLAUDE.md` rule 16 asks for.
  - **A scene can hold cars on a road** as its one science: `science ID cars`, objects of the
    kinds `car` and `stretch`, and the setting `gravity`. Every value can be changed while it
    runs, with undo. A push goes along the road, and one across it is refused.
  - **The terminal app runs them** and shows where the cars are, seen from the side.
  - **Six scenes:** coasting from 60 mph, braking from 80 km/h after a second's delay, over a
    hill and back to the same speed, full throttle, rolling back down a hill, and the eight
    real cars coasting side by side. Their 33 checks hold answers from formulas, from an
    integral worked out apart from the library, and from the printed coasting times.
  - **Readouts and rows.** The energies, the work of the drive and both heats, and their
    balance. For a car: its forces, height, grade, stopping distance and what it has done.
  - **No scenario file changes.** `.scn` files cannot name cars, and what they print is the
    same.
  - **Tests.** `tests/scene/car_tests.cpp` is new, the tests of scenes ask all six sciences,
    and one more app check makes 60 CTest tests.
- **A car on a straight road: the library** (`malloy_cars`, ADR 0024,
  `docs/research/car/SCOPE.md`). This is the first part of step 4 in the order of work, and the
  first new science since charged particles. The owner approved the design on 2027-01-01.
  - **The road** is a list of straight stretches, each a length and a grade.
  - **A car** is one moving mass with the road load that coast-down tests publish, turning
    parts, a push and a power limit, one grip for all tires, a speed limit, a throttle and a
    brake. It moves along the road and touches nothing. Cars pass through each other.
  - **The step** is an explicit midpoint, cut where the slope changes, where the car comes to
    rest and where it reaches its speed limit (docs/04, How a car steps). It is second order,
    and the energy adds up to rounding at any timestep.
  - **While it runs,** cars are added, removed, replaced and pushed, and the road is changed
    (ADR 0020). `forces()` gives each force on a car, and a tally for each car says what the
    drive did and how much heat went to the road load and the brakes.
  - **Without a run:** coasting time and distance, stopping distance, top speed and the push
    that holds a speed.
  - **Real cars.** `real_cars()` has eight, with the numbers that the US Environmental
    Protection Agency prints for them. What its list does not say, such as the grip and the
    power at the road, is a guess, the same for every car, and each guess has a name.
  - **What it is not.** It has no steering, gears, wheels that slip, wind or fuel. Times at
    full throttle and stopping distances of the real cars rest on the guesses.
  - **The package** has ten libraries: `malloy::cars` is new. Nothing in the other nine
    changed.
  - **Tests.** `malloy_cars_tests` is new, the 19th executable, and CTest runs 59 tests. The
    package test and the layering test know the library. What it is compared with is in
    docs/05.
  - No physics, report line, template result or file format changes.
- **Scripts** (`docs/16_SCRIPTS.md`, ADR 0025). A new library, `malloy_script`, runs a script
  in the language Lua that makes objects for a scene.
  - **What a script does.** It makes the objects of the scene's science, by themselves or in
    loops, and may offer some of its numbers to be changed in boxes. What it made is added
    to the run as one change, which one undo takes back. It sets nothing of the scene and
    computes no physics.
  - **Errors** have the line and plain words, with the word that was probably meant. What
    the world refuses about an object is said with its line, and then nothing is added.
  - **Limits.** A script is stopped after 50 million instructions, 5 seconds or 64 MB. The
    functions of Lua that could get round that, or give another result each time, are left
    out or written anew.
  - **Four scripts** in `scripts/`: a ring of dominoes, planets on circular orbits, a chain of
    beads and a gas.
  - **Lua 5.5.1** (MIT) is fetched at configure time, with the viewer or with
    `-DMALLOY_BUILD_SCRIPT=ON`, and checked against a pinned SHA-256. Nothing else in the
    repository has it, and a plain build does not fetch it.
  - **Tests.** `malloy_script_tests` is new, the 20th executable, and CTest runs 61 tests with
    the viewer. They try to get past each limit, in the ways that a review found as well:
    a call that handed Lua a number for a table, an address in formatted text, a list
    with holes that one call would have gone through for years, and a script that took a
    minute to read.
- **The scene file** (`docs/14_SCENE_FILE.md`, ADR 0022). This is the second part of step 2
  in the order of work.
  - **What it holds.** A scene with its names, notes and units, every change of its run
    with the step it was made at, where the run stood, and checks. It is text, one
    statement to a line, and every number comes back as it was.
  - **The terminal app runs one.** It makes the changes, prints what it prints of a
    scenario file, and evaluates the checks. It exits with 1 when one fails or a change is
    not taken. The budget of work of a scenario file holds for a scene, with what its
    changes add.
  - **Nothing unknown is skipped.** A science, a kind of object, a setting or a word that
    this version does not have is refused by its name and line. So an older version
    cannot drop what a newer one wrote.
  - **Prints.** A file holds up to 16 numbers worked out from where everything is and how it
    moves, at steps along the run. When another version or another computer computes a
    run differently, the program names the first of those steps where it shows.
  - **The first scene,** `scenes/orbit_transfer.mscene`: two pushes take a planet from one
    circular orbit to a wider one. Its checks hold the speeds and energies that follow
    from the energy of an ellipse.
  - **A file is checked before it replaces another one.** What could not be opened again is
    not saved.
  - **Tests.** More than 80 wrong files are each refused in the words that were written
    for them beforehand, and 2,000 damaged files are refused or opened. Five more app
    checks make 58 CTest tests. The app fuzzer runs scene files too. Before it went in, 60,000 damaged scenes went through it under
    AddressSanitizer and UndefinedBehaviorSanitizer without a finding.
  - `Timeline::refusal()` says why one change was not taken, and the label of an object
    that was undone names its kind.
  - Scenario files, their output and the physics are unchanged.
- **A scene with one science** (ADR 0022, ADR 0016, `docs/research/scene/SCOPE.md`).
  This is the first part of step 2 in the order of work. `malloy_scene` is a new library
  above every domain and the scenario layer. It is not in the package.
  - **A scene** is plain data: a name, notes, units, one of the five 3D sciences with its
    settings, and objects. Every object and the science has a name, if somebody gave it
    one, and a number that is never used again.
  - **Changes.** A run is changed in six ways: add, remove, set a field, set a name, set a
    setting, push. Each is checked as a line of a scenario file is, and a refused one
    leaves every bit as it was and says which object, which field and why.
  - **Going back.** `Timeline` records every change with its step. It goes to any step in
    either direction, and the same record gives the same run to the last bit.
  - **Undo and redo.** Changes made together are undone together, and so is a drag.
    Undoing one of the 16 newest changes takes no steps when their copies fit in 256 MB,
    and one of the newest four never does.
  - **Units** (ADR 0016). A new scene is in SI, with the measured gravitational and
    Coulomb constants of CODATA 2022. A scenario file opens without units. Nothing is
    converted. `unit_label()` gives SI names as well, and a torque has a unit of its own,
    N m, so that it does not read as an energy.
  - **Removed:** `DraftHistory`, the undo of drafts, which nothing used. The undo of a
    scene replaces it.
  - `read_object()` reads one object as the parser reads its line. A value that overflows
    once it is used, such as the radius of a ball of 1e200, is now explained in plain
    words when a draft is checked, and no longer in the parser's.
  - **Cost.** Measured in Release with GCC: adding 1,000 objects as one change takes
    about 8 ms, starting a run of 50,000 particles 0.13 s, and changing one of them 1 ms.
    20,000 steps of a small rigid scene take the same time with the record as without.
  - **Tests.** `malloy_scene_tests` is new, the 18th executable, and CTest runs 53 tests.
    Beside it, 30,617 random runs of up to 150 acts each were compared with a plain
    replay after every act, 2.8 million comparisons of the whole state, without a
    difference. The program that did it is not part of the repository.
  - **Mutations.** 854 deliberate defects that compile were put into the library one at a
    time. The tests caught 685 at first, and the gaps they showed were closed with new
    tests. Of the 53 that no test catches, each was looked at: they change nothing a
    caller can see, such as the first for the last of a list of one, a copy kept one tick
    earlier, or one of two guards against the same mistake.
  - No physics, report line, template result or file format changes.
- Issue #90: a warning when fast objects pass through each other. Contacts are
  looked for only at step boundaries, so a pair that moves too far in one step can
  miss its collision while the step still returns Ok. That is now stated, counted
  and reported. It is not prevented: no result, step status, template number or
  report line changed.
  - **The limit** (docs/04, Fast pairs and the timestep). Two round bodies with
    combined radius R whose paths pass at distance b are sure to collide while
    `|v_rel| dt <= sqrt(R^2 - b^2)`. The issue proposed twice that. In between, a
    pair can be seen overlapping only after its closest approach. It is then
    already separating, gets no impulse and is pushed out of the far side.
  - **The count.** `missed_pairs()` on `ParticleWorld`, `ParticleWorld3D`,
    `RigidWorld` and `Rigid3DWorld`: how many passes so far, and the step and the
    two indices of the first. It is rolled back with a failed step. The geometry is
    `collide::passes_through` (`sweep.hpp`). A pair of rigid bodies that had a contact
    in the step is never counted.
  - **When it stays silent.** A pair that moves less than half its combined
    half-thickness per step is never counted. Neither are shallow hits (b above
    0.87 R), which every gas has at any timestep, nor what a body does by turning
    within a step. So 0 is not proof that none was missed.
  - **Where it shows.** The terminal app prints one line on stderr after the run,
    with the same exit code as before. The viewer's readouts gain a "Missed
    collisions" row once there is one.
  - **Templates.** All 33 end with a count of 0, which the scenario tests now
    require, and print what they printed before, byte for byte.
  - **Tests.** CTest runs 52 tests: `malloy_app_warns_of_fast_pairs` is new, and
    `cmake/run_app_check.cmake` can now run several scenarios and match stderr on
    its own. 127 of 128 deliberate defects in the new code fail a test. The other
    one, no allowance for nearly parallel edges, changes no answer in any test.
- Issue #82: the libraries can be used in other projects, as one CMake package
  named `malloy` (ADR 0019). The owner approved it on 2027-01-01. No version is
  released yet.
  - **The package.** `cmake --install` puts nine libraries under a folder of your
    choice: math, time, sim_core, collide, nbody, particles, rigid, springs and
    charges, with their headers and the licence. A project calls
    `find_package(malloy 0.1)` and links, say, `malloy::nbody`, which brings no
    other domain. The folder can be moved. Debug and Release fit in one. Nothing is
    downloaded.
  - **Flags.** A project that uses a library gets its header folder and C++20.
    This build's warnings, warnings as errors and Windows hardening flags stay in
    this build. They are unchanged here.
  - **Documents.** `docs/13_USING_THE_LIBRARIES.md` is the guide, with what the
    version numbers mean. `examples/inclined_orbits` is a complete project to start
    from.
  - **Tests.** `malloy_package_consumers` installs the package, links each library
    alone from another project, reproduces the energies of `inclined_orbits.scn`,
    and does that again after moving the folder. CTest runs 51 tests. CI has a new
    GCC 15 job for Debug and Release.
  - A build with sanitizers or fuzzers refuses to install.
  - No result, file format or command changes.
- **A running world can be changed between steps** (ADR 0020,
  `docs/research/live-changes/SCOPE.md`). Each of the ten worlds has calls to `add`,
  `remove` and `replace` an object and to replace its settings, or the network of a
  spring world. A refused call changes nothing. The tick, the random stream, the
  wall tallies and the contact impulses of untouched bodies go on.
  - **Pushes.** `apply_impulse` on the point and spring worlds and
    `apply_impulse_at` on `Rigid3DWorld`, which `RigidWorld` already had. They keep
    the contact impulses. Replacing the boxes of a stack with faster ones in every
    step moved it by up to 0.16, where the same force as a setting moves it by about
    1e-3 or less.
  - `RigidWorld::apply_impulse_at` now refuses an impulse that would leave the body
    invalid, which it used to apply, and takes one that makes it valid. For every
    other call its result is the same.
  - **A moment** of a run (`moment()`) now has the objects and the settings its
    world has at that moment.
  - Results without changes are the same. No front end uses the calls yet.
- ADR 0018: the library part of making scenarios in the app. The owner approved
  the design on 2027-01-01. This part has no screen: the draft screen and the
  scripts that build a scenario come later, and changing a simulation while it
  runs, approved later that day, is not part of it.
  - **Writing scenario files** (`malloy/scenario/draft.hpp`). `write_scenario()`
    writes a scenario of any of the ten types, and `write_draft()` a draft. Every
    number is the shortest decimal that reads back as the same double, in every
    locale. All 33 templates come back with every value bit for bit, and writing
    them again gives the same text. The file format is unchanged. `save_text()`
    writes a file whole or not at all, and replaces one only when told to.
  - **Rotations.** A file holds an axis and an angle, a world a quaternion. The
    writer looks for the pair that gives the same quaternion. Over 1,000,000
    random orientations the largest change in a component was 4.44e-16.
  - **Drafts.** A `Draft` is the values of a scenario file: its settings, a name,
    notes, and the numbers of each object's line. Objects can be added, copied,
    changed and removed, and a box of gas added as a grid. It starts blank, from a
    scenario, or from a 3D run as it is now (`moment()`).
  - **Running one.** `check()` writes the draft, reads it back with the parser and
    asks its world to validate, as loading a file does. What can run is exactly
    what the text it returns holds.
  - **From a run.** Time and tallies start again at 0. The random stream carries
    on. What the contact solver remembers is not in a scenario, so bodies resting
    on each other continue very nearly, not exactly: in `box_stack.scn` no value
    differed by more than 1.7e-6 over 2,500 steps. The other 14 3D templates, and a
    gas with thermal walls, continued bit for bit.
  - **Warnings** (`malloy/scenario/problems.hpp`). `warnings()` lists starts that a
    3D world accepts but that are probably mistakes: bodies inside each other,
    below a ground plane or outside the walls, and masses, charges or joined
    nodes at the same point. No shipped template gives one.
  - **Limits.** A `lattice` line is written as its particles. Comments other than
    the name and the notes at the top of a file are not kept, and neither are
    `# check` lines. Writing 100,000 bodies took about 0.14 s and parsing them
    about 0.23 s (12.9 MB).
  - **Tests.** Every template and 2,000 random scenarios of all ten types are
    written and read back, number for number; each value that a world refuses is
    named on the right object and field; and a draft made from a running gas
    leaves its later states bit for bit the same. 76 of 83 deliberate defects in
    the new code fail a test. Three of the others change only speed, one only
    matters on Windows, one repeats a check made before it, and two are the
    cleanup after a failed save, which no portable test can cause.
- Issue #71: a file that its world refuses is explained by line, object and
  reason, such as `line 12: Body 2: mass must be above 0`. Objects are counted from
  0, as in the viewer's list.
  - The terminal app prints up to ten reasons under its "invalid configuration"
    line, which it used to print alone. The exit code is unchanged.
  - `problems()` returns every reason, up to 100, for all ten types. It holds no
    limit of its own: it asks each domain's `is_valid()` about one value at a time.
  - `load_scenario_file()` returns them as `reasons`, and the first in `error`,
    which used to say only "invalid settings" or "invalid state". The viewer does
    not show them yet.
  - The parser's result now has the line that made each object (`lines`) and the
    line an error names (`error_line`).
  - A new app check runs the terminal app on such a file. CTest runs 50 tests.
  - A step that fails during a run still reports only the category.
- Issue #81, part three, third piece: things are moved, turned and thrown with the mouse.
  - **Tools** in the middle of the bar, or keys 5 to 8: Select, Move, Turn and Throw. They
    put handles on the selected thing: arrows along the axes, rings about them, and an arrow
    that says how fast and which way.
  - **Time holds** while a handle is held. The thing is shown where the hand has it, and
    letting go makes one change, which one Undo takes back. Esc puts it back. Numbers come
    out round, and with Shift in steps.
  - **The way ahead.** While time stands still a dashed line shows where a thrown thing will
    go. It is a copy of the scene stepped ahead, and the run then does the same to the last
    bit.
  - **Quick clicks and keys count.** A press that began and ended between two frames was
    lost, which on a slow computer is most of them.
  - **In the libraries:** `malloy/view3d/handles.hpp`, `malloy/scene/forecast.hpp`, and
    `turned_further()` for a turn after a turn.
  - **Not in yet:** adding things, the start screen, saving, and cars in the window.
  - Tests: drags are checked against points of the world that were projected, forecasts
    against the runs they are of, and the interface's scripts use every tool. Checked with
    software OpenGL on Linux, not on a Windows display.
- Issue #81, part three, second piece: a running scene can be changed in the viewer.
  - **Numbers** of a thing, and the settings that a running scene can take, are dragged or
    typed where they stand. The run goes on. A typed value that is refused stays in its field
    with the reason, and the run is as it was. Things can be named and deleted.
  - **Undo and Redo** (Ctrl+Z, Ctrl+Y) go back to just before a change, and to just after it.
    They are the scene's own (ADR 0022), and a run that was playing plays on.
  - **Marks** on the timeline and the graph show where something was changed, and the
    timeline says what. **Copy run details** lists every change in full.
  - **Kept copies.** A change made after going back drops the later ones. The run as it was
    is kept, with the settings it was started with, and can be opened again. The last five
    stay until another scene is opened.
  - **Start again with these** is for the step size, the steps, the report interval and the
    seed only, and now makes the changes of the run again, at the same times.
  - **Looks stay.** A body keeps its size on the screen and its surface when another one is
    changed or taken away. A star is one whenever nothing is heavier.
  - **In the libraries:** `readable_axis()` and `degrees_of()` give a turn as a person reads
    it, `Timeline::head_for()` says where a screen is on its way to,
    `History::forget_after()` drops the samples after a step, and
    `Timeline::describe()` can give exact numbers, and says a turn in degrees.
  - **Not in yet:** adding and throwing things, moving and turning them with the mouse, the
    start screen, saving.
  - Tests: changed runs are compared with plain loops, and the interface's scripts drag,
    type, undo and reopen. CTest still runs 59 tests. Checked with software OpenGL on
    Linux, not on a Windows display.
- Issue #81, part three, first piece: the viewer has a new frame. The owner approved the
  new screens on 2027-01-01. The world fills the window, and everything else lies over it.
  - **The run is a scene** (ADR 0022). The window runs `scene::Timeline` and keeps Ids, not
    indices. `--headless` still runs the scenario's own world, and its step lines are the
    terminal app's for all 15 3D templates.
  - **A timeline that goes back.** Press or drag on it, or use the arrow keys, to go to any
    step. The state is the one that was there, bit for bit. Ahead of what was reached the
    steps are worked out on the way.
  - **The end of a scene is not a wall.** A run still stops at `steps`, and Play goes on.
  - **Scenes, things, lab.** The list of scenes, the things in the scene and the numbers of
    a thing are drawers beside the world. The **Lab** tab shows the world beside a graph
    and the readouts, at the same step. Names stand over the world.
  - **One bar** at the bottom, with our own icons. The settings of a scene, the look and the
    camera are cards that open over the world.
  - **The Inter font,** compiled in (ADR 0023), with Greek and Cyrillic letters and digits
    of one width.
  - **Gone:** the boundaries that could be dragged, the status bar, and the report lines
    that the window printed while it ran. `--headless` prints them.
  - **Not in yet:** changing things in the running scene, Undo, the start screen, saving.
  - Tests: the run, the layout and the interface's tests are rewritten for it. CTest still
    runs 58 tests. Checked with software OpenGL on Linux, not on a Windows display.
- Issue #81: the viewer draws the world in a full look: a sky, a light with soft
  shadows, a floor, surfaces, trails that fade, and glow. Bodies under gravity are
  in space and lit by their star. No step, report line or readout changes.
  - **One frame, two looks.** The full look and the simple one of before are made
    from the same frame and the same camera. **What is shown** chooses. On Automatic the
    viewer draws less when a picture takes longer than 45 ms on average, says so,
    and uses the simple look where OpenGL refuses the full one.
  - **The floor is the ground there is**, and ends where another plane rises above
    it. Without a plane there are only faint lines below the scene.
  - **Points have a size to be seen by.** `view3d::point_sizes()` gives it by mass,
    at most a third of the way to its nearest neighbor; picking and the outline follow it. The view
    says it is for show, and **Points at true size** turns it off.
  - **Axes.** In the full look only the selected body shows its axes.
  - **Tests.** The pixel self-test draws the full look too, with and without the
    objects, and checks that each is where the render model has it.
  - Checked with software OpenGL on Linux. Its speed on a graphics card and its
    look on a Windows display are not checked.

- Issue #81: the viewer's screens are redesigned, to one set of rules
  (`docs/12_GUI_DESIGN_RULES.md`, new). What the viewer computes is unchanged.
  - **The run bar** (since replaced, part three). Two rows: the scenario by its name ("Box stack", with its file
    beside it) and the program's own buttons, then the run. One button plays and
    pauses. The time, a bar, "Step 2 of 5000" and the state stand beside it. When
    a run ends or fails, Reset is the button that stands out.
  - **Numbers.** Readouts and plot are side by side in a window at least 1200
    pixels wide. Each readout says how far it is from its start. X, Y and Z are on
    one line, in columns that do not move.
  - **The 3D view.** **Look from** shows the scene from the top, the front, the side
    or at an angle (keys 1 to 4). **Follow** keeps the camera on an object.
  - **Settings.** The parts of a vector are side by side, and what a value replaces
    or why it is refused stands under it.
  - **Choosing a scenario.** The list shows names, one is chosen from the start, and
    Enter in the search field loads it. The 15 3D templates say in plain words
    what happens and what to watch; nothing but their comments changed.
  - **Words.** The screens say "step" for a tick, buttons name their key, and the
    help begins with how to start. The **Checks** tab is gone until #64 gives it
    something to show.
  - **Keyboard.** Tab works after the first list is closed without a choice and
    after a run has ended, every row of numbers can be scrolled to, and the help
    scrolls.
  - **Small windows.** An inspector too narrow for three numbers on a line puts them
    under each other, and a window too low for the bottom panel gives its room to
    the 3D view.
  - **Libraries.** The run layer has `title()` for a file's name, `changes()` for how
    far readouts are from their start, a `digits` argument for `format_number()`,
    and the simulated length of a run in `TemplateInfo`. The render model has
    `body_center()`.
  - **Tests.** The interface's test also fails when the toolkit reports misuse.
    Terminal and headless output is byte for byte what it was for all 33
    templates.
- Issue #81: the settings of a scenario can be changed in the viewer. The owner
  decided this on 2027-01-01; the first version showed them read-only.
  - **The form.** The **Scenario** tab has a field for every setting of the whole
    scenario: the timestep, the steps, the report interval, and the uniform
    settings of its type, such as gravity, restitution, fields, the seed, the box
    and the wall temperatures. **Apply and restart** starts the same bodies again
    at tick 0, paused. **Revert to file** brings the file's values back into the
    form. Bodies, springs and ground planes are still edited in the file, and no
    file is written.
  - **What is checked.** A changed scenario has to meet the parser's limits and
    the world's own rules before anything is built. Every refused setting is named
    with what it must be, and the current run goes on untouched.
  - **Saying so.** A changed run reads "Modified from file" in the top bar. **Copy run details** lists each change with the file's value, and
    the changes are printed above the report lines. Loading another scenario asks
    before changed settings are lost.
  - **Run layer.** `settings.hpp` is new: `settings()`, `with_settings()` and
    `changed_settings()`. `limit_error()` is the parser's check of its limits,
    now public; its messages are the same. `parameters()` is gone, since
    `settings()` has the same rows, and `run_details()` takes the file's scenario
    as well.
  - **Tests.** For each 3D type a run with every setting changed prints the report
    lines of a file with those values. Headless output is unchanged. 38 of 39
    deliberate defects in the new code fail a test; the other one removes a check
    that the worlds make as well.
- Issue #81, part two of the GUI: the toolkit and the window. The viewer now has
  a graphical interface. The milestone is not complete: its checks on a Windows
  display are still to do (Still to check, below).
  - **The window.** A scenario picker; a run bar with play, pause, step, reset
    and speed; a list of the objects, filtered by index; an inspector; the
    scenario's description and parameters, read-only; live readouts; a plot of
    any readout; a status bar with tick, time, timestep, seed and units; and a
    help dialog with the keys. A click in the 3D view selects an object, which
    gets an outline and its name.
  - **Opening files.** The picker, the Windows open dialog (a path field on
    Linux), or a file dropped on the window. A file is loaded before the current
    run is touched, and a run that is under way is discarded only after a
    question, which pauses it.
  - **Keyboard, size and contrast.** Every control works from the keyboard,
    with a visible focus mark. The interface follows the display's scale, with
    its own setting from 100 to 200 per cent. Text contrast is at least 4.5 to 1,
    computed by a test.
  - **What behaves differently from before:**
    - With no argument the viewer opens on the picker. It was a usage error, and
      still is with `--headless` or `--self-test`.
    - A file that fails to load opens the picker with the reason. It ends the
      program only with `--headless` or `--self-test`.
    - Esc closes a dialog or clears the selection, and no longer quits. Ctrl+Q
      or the close button quits.
    - R leaves the run paused at tick 0, and keeps the camera and the selection.
      It used to play on and to restore the default view.
    - The window opens at the display's scale and inside its usable area, where
      it used to open at 1280 x 720 real pixels.
    - The one-line text over the scene is gone; the panels replace it.
    - A file on the command line still plays at once, unless `--paused` is given.
      Headless output is unchanged.
  - **Dependencies.** Dear ImGui 1.92.7 (MIT) and rlImGui (zlib) at commit
    `3bc5731c4216bb8caa67fbea24aa85ce80d57ccb`, fetched only with
    `MALLOY_BUILD_VIEWER` and checked against a SHA-256 (ADR 0017). Both compile
    unchanged with GCC 13 and clang 18 on Linux.
  - **Templates beside the program.** Every build copies `scenarios/` to a
    `scenarios` folder beside the viewer, which the picker lists.
  - **Run layer.** `summary()` in `inspect.hpp`: the few words beside an object's
    name in a list, such as its collision shape.
  - **Limits.** The built-in font has Latin letters only, so other characters in
    a file name show as a replacement mark; the file still opens. Screen readers
    are not supported. Contacts (#101), check results (#64) and editing
    parameters are not in it.
  - **Tests.** CTest runs 49 tests.
    - `malloy_viewer_tests` now also covers the layout at about 2,000
      combinations of window size and scale, contrast, plot arithmetic, the
      picker, the camera and how often values are read.
    - `malloy_viewer_gui_tests` is new, the 17th executable, built only with the
      viewer. It runs the whole program but its window with a scripted keyboard
      and mouse, without raylib, a display or OpenGL. One script presses 120
      random things during a run, whose report lines stay those of an untouched
      one.
    - `malloy_viewer_ships_templates` is new: the templates beside the viewer are
      the repository's, byte for byte.
    - The pixel self-test also draws the interface and checks the panels and the
      selection outline.
    - `malloy_layering_tests` refuses the toolkit's headers in every library.
  - **Mutation checks.** 134 deliberate defects went into the new sources, 25 in
    the panels and the program around them and 109 in the layout, plots, picker,
    camera and refresh rule. 127 fail a test. The other seven change nothing
    that can be seen (a tie, or a value the callers never pass).
  - **Checked by hand** on Linux only, on a virtual display with software
    OpenGL. For Windows the viewer was cross-compiled and linked with MinGW-w64
    GCC 13, and never run.
  - **Still to check,** on a Windows display: scaling at 100, 150 and 200 per
    cent, moving between displays, the open dialog, keyboard-only use, the
    clipboard, and contrast on a real screen.

- Issue #81, part one of the GUI: everything that needs no toolkit. This part
  adds no toolkit code, and gives the viewer's window no new panel or control.
  - **Loading** (`malloy/scenario/load.hpp`). `load_scenario_file()` parses a
    file, refuses an empty one, and builds and validates the world it declares,
    so a front end can keep its current run until the new one is known to
    start. The viewer now loads through it.
  - **Templates** (`templates.hpp`). `list_templates()` finds the scenario
    files in a folder, grouped by domain, each described by its own opening
    comment. At most 64 KiB is read for a description, and control characters
    in it become spaces. A file that does not parse stays in the list with its
    error.
  - **Quantities** (`quantity.hpp`). Readouts, scenario parameters and wall
    impulses as labelled rows. One function spells every unit, in normalized
    base units such as `M L^2 / T^2`. One format is for reading (six
    significant digits) and one for copying (reads back as the same double).
  - **Inspector values** (`inspect.hpp`). The rows of one body, particle,
    charge, node, spring or ground plane, named by kind and index.
  - **Plot history** (`history.hpp`). Every readout from tick 0, at most 4096
    samples. The viewer records it since part two.
  - **Picking** (`malloy/view3d/pick.hpp`). Which object is under the pointer,
    the outline that marks a selected one, and the directions for an axis
    marker. The window uses them since part two.
  - **Run controls** (`apps/viewer/run.hpp`). Play, pause, step, reset and
    speed moved out of the viewer's `main.cpp` into a class with no window.
  - **What changes on screen.** The viewer's text line shows time in the new
    number format, speed as `4x` and not `x4`, and the state as "Ready",
    "Running", "Paused", "Finished" or "Failed". Keys, exit codes and printed
    output are as they were.
  - **Tests.** A new executable, `malloy_viewer_tests`, builds the run controls
    without raylib; CTest runs 47 tests. The tests pin that:
    - for one template of each 3D type, a run that is stepped, played, paused,
      sped up, slowed down and reset matches a plain loop bit for bit wherever
      the two are compared, its last state included, and prints the same lines;
    - a reset restores the thermal walls' generator and the rigid warm start;
    - a failed step holds the last good state, and an index still reads the
      right body after it;
    - a pick agrees with `project()` and with triangles tested in screen space,
      at the right depth, whatever the order of the frame's lists;
    - clicking the centre of any object in any 3D template finds it or
      something nearer;
    - numbers format correctly on both sides of each boundary, and the same
      under a locale with a decimal comma; the largest 64-bit seed is shown in
      full;
    - each way a file can fail to load has its own status, and all ten types
      are validated by their own world;
    - thinning a plot keeps the first and latest samples, and every sample
      keeps its own tick.
  - **Mutation testing.** 150 defects were applied. In `pick.cpp`, 71: 70 were
    caught, and one was equivalent (without the check that the pointer's y is
    finite, every later comparison refuses a NaN anyway). In the run layer's new
    sources and `run.hpp`, 79: all were caught, after earlier rounds left
    gaps that new checks closed, among them swapped wall heats, copied
    text rounded for reading, and a single step that no plot recorded.

- Issue #47: M28's constant applied force could not be set from a scenario.
  - **The key.** `force <fx> <fy> <fz>` for `type rigid3d` sets it, read
    exactly as `torque` is: one world-frame force on every body, and a later
    line replacing an earlier one.
  - **Energy.** The app's `rigid3d` E column, and the `total_energy` and
    `potential` check quantities, now include the force potential -(F . r). E
    is then the quantity a free body conserves under the force. An app check
    pins that column.
  - **New template `applied_force.scn`:** a cube and a ball four times as
    heavy, pushed by the same force. Its checks cover:
    - p = F t for each body;
    - the semi-implicit position law x = a dt^2 n (n + 1) / 2;
    - a spin the force leaves exactly alone;
    - the energy, conserved but for the integrator's derived drift.
  - Thirty-one templates now.
- Issue #66: continuous integration (`.github/workflows/ci.yml`).
  - **Windows:** MSVC Debug and Release with every CTest test, on
    `windows-2025-vs2026`, using the existing presets.
  - **Fuzzing:** a 30-second libFuzzer run of each fuzz target under ASan and
    UBSan, with clang 21 on `ubuntu-26.04`.
  - **Safety:** read-only permissions, actions pinned to commit SHAs, and no
    secrets.
  - **Stricter checks:** the parse fuzzer now asserts every documented resource
    cap, and GCC and Clang builds treat warnings as errors. Two ground lists in
    the rigid settings are value-initialized so the rigid tests build clean
    under that.
- Issue #65: every app check now runs through `cmake/run_app_check.cmake`.
  - It requires both the exit code and the output, so a refusal printed with
    exit 0 now fails.
  - Ten new checks run one shipped template per scenario type through the app
    and require exit 0 and the final step report.
  - CTest runs 30 tests.
- Issue #68: tests now pin the box contact reduction (contact point, lever arm
  and correction depth) with tilted, unequal-depth landings and box-box
  contacts in 2D and 3D, so it cannot regress silently.
- Issue #30: fuzzing stopped at `parse_scenario`, so nothing exercised what the
  app does with a parsed file, where the empty-charges crash (#24) lived. A
  second target, `malloy_app_fuzzer` (`fuzz/app_fuzzer.cpp`), runs the terminal
  app itself on every input: `apps/nbody_terminal/main.cpp` is compiled into it
  unchanged except that its file read is answered from the input in memory, so
  the refusals, the dispatch, building and validating each of the ten worlds,
  stepping, and every diagnostic and ASCII frame the app prints all run. Each
  run is cut to its first steps (1e4 pair tests, 32 reports) and scenarios over
  64 entities are skipped, so every input finishes in milliseconds. It checks
  that the app returns 0 or 1, refuses what the parser refuses and a scenario
  with nothing in it, never fails without a message, and writes only printable
  ASCII to stderr. A 10-minute run (157,323 inputs, cov 2806, against 996 for
  the parser alone) found nothing; with the #24 bug put back in a scratch copy
  it found the crash in 19 seconds.

### Documentation

- Issue #109, research only. `docs/research/issue-109/` proposes that a run
  refuses a position that is too far out for its motion to be held exactly. It has the two
  probes, their results, and what main has changed since they were run. Its `SCOPE.md`
  (2027-01-02) proposes another rule, and a warning in place of a stop, for worlds that are
  changed while they run. That is what was built (ADR 0029).
- The README is new: what MalloySim is, pictures of the real viewer, steps to run it on
  Windows and Linux, what each science is checked against, and what is planned, kept apart
  from what runs.
  - **Moved.** Running the two programs, scenario files, the templates, the known limits
    and the software by others are in `docs/15_USER_GUIDE.md`. The list of milestones is
    in docs/02 and docs/07, the list of modules in docs/03 and the definition of a
    finished domain in docs/07, where they already were.
  - **Corrected.** A constant force has a `force` key and is not only in the library. The
    terminal app runs scene files too. The window counts objects from 1, the terminal app
    from 0. **Put back** fills in the form and does not change the run.
  - **Checked.** `malloy_scenario_tests` reads the number of scenario types, which the
    README had to call domains before.
- ADR 0021: the aim is every science, not only physics, by the owner's decisions of
  2027-01-01. Documents only. Nothing in it is built.
  - **Packs.** A science whose math is already here is a folder of text files, with no
    code, that a shared solver library runs. Life, medical and social sciences will live
    in this repository that way. ADR 0013 had put them in sibling projects.
  - **Order of work.** A rates library is step 6b, right after heat. Steps 19 to 24
    follow as a direction only: life, bodies and climate as packs, then chance, agents,
    queues and events, best choice and control, and symbols and logic. No other step
    changes its number, and each new one still needs its own scope report. Quantum is
    the last of the physics steps.
  - **Trust labels.** Every scene will show its error and one of four labels. Medical
    and forensic scenes always say that they are for learning only.
  - **What stays out.** Weapons, germs and poisons, and any judgment of a real person.
    These limits only keep things out, and were not one of the owner's four choices.
  - **Unchanged.** No base class, no plugins, no scripting framework.
- ADR 0013 is accepted, with changes, by the owner's decision of 2027-01-01. No code,
  result or file format changes.
  - **One rule is reversed.** Links between domains may live in this repository, in one
    library above every domain, `malloy_scene`. ADR 0013 had rejected any runtime that
    couples domains. A general engine, a simulation base class and plugins stay
    rejected, and no domain may know another.
  - **The order of work** is in docs/07, 18 steps at first (ADR 0021 adds to it). The
    scene is next. A car on a straight road and everyday pressure come before heat, and
    quantum is the last of the physics, as a library here.
  - **Also decided:** units are triggered (ADR 0016, still to be written). Joints and
    motors follow imported shapes that collide. Gravity and charges get a half-step
    start before 0.1.0 is public. Water is several small libraries. 0.1.0 does not
    promise the same numbers on every computer.
  - **Rules that take effect when the scene is built:** ADR 0012 (the screen reads
    finished copies, and the run may have its own thread), ADR 0018 (a scene has its
    own file, and a `.scn` file stays the start of one science) and ADR 0006 (a scene
    file may hold several domains).
  - **Kept:** no per-body forces in `malloy_rigid` until their milestone, which is
    now a step of that order.
  - CLAUDE.md, the README and docs/00, 03, 04, 07, 08 and 09 say the same, and say that
    the scene is not built.
- ADR 0018 records how scenarios are made in the app: as drafts that run only by
  being written and read back. Its scope report is
  `docs/research/scenario-making/SCOPE.md`. README, CLAUDE.md, docs/08, docs/09
  and docs/11 have the wording the owner approved: plugins, a general-purpose
  editor and scripts that compute physics stay rejected, and making scenarios in
  fields or with a script is part of the simulator. They say what is not built
  yet. docs/00 and docs/08 now say ADRs 0001-0018. docs/03, 04, 05 and 07 cover
  the library part.
- Issue #81. ADR 0017 records the GUI toolkit, Dear ImGui through rlImGui,
  chosen by the owner on 2027-01-01. Numbers 0014 to 0016 stay reserved by
  open issues, and docs/00 and docs/08 now say ADRs 0001-0017. The scope
  report is `docs/research/issue-81/SCOPE.md`. docs/11 is brought in line with
  what was built: plots keep every readout from tick 0, an object around the
  eye is not picked, and switching scenarios is described. CLAUDE.md, the
  README and docs/00, 03, 05, 07, 08 and 09 say the GUI is under way and not
  finished.
- Issue #81, part two. docs/11 now describes the GUI as it is built, with what is
  not built marked as such, and SCOPE.md lists where it departs from the first
  design. ADR 0017 has the toolkit's exact commits, and the right name of
  rlImGui's branch, `RL60ImGui19207`; it had said `Raylib_6_0`. The README says
  how to start the GUI and lists the third-party software in the viewer. docs/03,
  05 and 06 cover the viewer's parts, its tests and its three downloads.

- Milestones are planned by the project lead without per-milestone owner
  approval. CLAUDE.md, docs/07, docs/08 and ADR 0013 no longer require the
  owner's explicit go before a milestone starts. The owner still decides
  spending or paid compute, licensing, public releases and tags, force-push
  or history rewrites, disabling security controls, branch-protection
  changes, and hard-to-reverse decisions about public APIs, file formats or
  architecture. Proposed ADRs still need the owner's decision before they
  are accepted. ADR 0013 stays Proposed.

- docs/08 now states the same units rule as docs/04 and the same plugin,
  scripting and editor rule as docs/09. The ADR range line stays ADRs
  0001-0013, which matches the files on disk.

- docs/05 no longer lists #67 as a known limitation. That issue is closed,
  and the templates it named now carry the checks that detect the behaviour
  they document. docs/04 now says there are ten worlds and names them.

- Issue #97. Plugins and scripting stay permanently rejected, and docs/09 no
  longer lists them as waiting for a milestone. A general-purpose game or
  level editor is rejected. A data-driven custom-universe builder is planned
  under #107 and is not shipped. The README and docs/09 record that, and
  docs/08 states the same rule.

- Issue #96. docs/04 now says normalized units are the default, and that a
  template may use SI-like magnitudes once it declares its units. That
  declaration is planned under #107 and ADR 0016 and is not implemented
  yet. The eight SI-gravity templates are named and left unchanged. ADR
  0005's dated note records that it covers the first N-body demo only and
  that the decision is unchanged.

- ADR 0001's rationale now calls MalloySim a simulator rather than a
  "simulation/engine". A dated note records that the wording was corrected
  on 2026-12-30 and that the decision is unchanged.

- docs/04 now states the same determinism rule as the README: the same
  binary, platform, initial state, fixed timestep, update order and seed
  repeat a run exactly. It had said the result matched within expected
  tolerance. Cross-platform bitwise determinism is still not claimed.

- The README known-limitations list now includes open issues #90 and #92.
  Fast pairs can pass through each other because contacts are sampled at
  step boundaries, and 3D rigid multi-point impacts can stop at the
  100-sweep cap. Both remain open.

- Issue #99: every world's `bodies()`, `particles()`, and the rigid
  `warm_contacts()` accessors now state that the returned reference stays
  valid for the world's lifetime, while pointers, iterators and `.data()`
  taken from it do not survive `step()`. A failed step swaps the live
  buffer with the snapshot, so callers re-read through the accessor. The
  spring worlds use the same swap and are covered too. Tests pin that the
  accessor still reports the rolled-back pre-step state.

- `README.md` brought up to M39. Its status section, module table and milestone
  table had stopped at M32. It now:
  - says the app runs all ten scenario types;
  - lists the 30 templates by `type`;
  - adds a Known limitations section linking the open defects a run can hit;
  - separates what is planned, what waits for a need, and what is rejected,
    which removes the package-manager contradiction (issue #59).
- Every document under `docs/` updated to M39:
  - the module boundaries of every domain, including the 3D worlds, box
    contacts, thermo and thermal walls, and the missing `malloy_charges`
    section;
  - the integrators and contact conventions, with the open defects that
    qualify them;
  - mutation testing, `# check` lines and the M39 calibration;
  - an accurate account of the fuzz targets and of the absence of CI;
  - the milestone candidates (issues #73-#79, #48, #64) as what is next.
  The ADRs gained dated notes only; no decision text was rewritten.
- Issue #53: the thermal-wall energy identity now states all three conditions
  (restitution 1, no friction, no gravity), and a specular wall's heat entry is
  described as 0 by definition, since it records only thermal re-emission. The
  fix covers the headers, docs/04, this changelog's M39 entry,
  `heat_conduction.scn` and the app.
- Issue #58: stale or false header comments corrected:
  - `eigen_symmetric` reads both triangles;
  - `rigid3d_world.hpp` no longer says friction and box contacts are still to
    come;
  - `rigid_world.hpp` mentions boxes and the missing box-against-disc pair;
  - both rigid worlds list everything `validate()` checks.
- Issue #59: `bouncing_sphere.scn` no longer calls friction a later milestone,
  and the `lattice` key reference says the net momentum is zero only for an
  even count.
- Smaller fixes:
  - the charge worlds' magnetic rotation preserves speed to rounding error,
    not "to the last bit";
  - stale module comments in `CMakeLists.txt` and the app's header comment are
    corrected.
- The GitHub repository description no longer calls the project an engine.
- The project's direction is stated where it was understated:
  - Where: `CLAUDE.md`, the README, docs/00, 01, 07 and 08, a dated note on ADR
    0002, and the repository description.
  - MalloySim is meant to be rendered in 3D, with a GUI, UI and UX built over
    it, each its own milestone.
  - Terminal-first is the build order (the system is built and proven before
    the interface), not the destination.
  - The domain libraries are meant to be the foundation of other science
    projects.
- Post-M41 documentation reconciliation (after the merge of pull request #87):
  - **Rendering presented as future work removed:** the README, `CLAUDE.md`,
    docs/00, 03, 05, 06, 07, 08 and 09 no longer present 3D rendering as
    future work or a candidate; the GUI (#81) and packaging (#82) are
    described as planned, not next.
  - **docs/03:** its module graph is at M41, with `malloy_view3d` and
    `malloy_viewer`.
  - **docs/05:** it lists fifteen test executables and the layering test's
    M41 rules.
  - **docs/06:** it gives the CMake 3.28 minimum for the viewer, describes
    the Linux CI job, and drops a stale note on issue #84.
  - **ADR 0013,** the roadmap after M41, is added as Proposed (not accepted).
    It covers publication, correctness and library gates, the foundation,
    scientific domain and application classification, and #82's acceptance
    criteria. docs/07 carries its order, marked proposed.
  - **The M41 entry** gains "Verified after merge" (CI and manual checks).

### Fixed

- A 3D ball could bounce off a box in a wrong direction. It happened when a step left
  a fast ball's centre on a face of the box, or a hair in front of it, as positions in
  round numbers easily do. Every step still returned Ok.
  - **The fault.** `contact(Box3, Sphere)` took its normal from the difference between
    the ball's centre and the box's nearest point, which it rebuilt from the box's
    centre. When the two nearly coincide, that difference is mostly rounding. The
    normal pointed anywhere, or was NaN.
  - **The fix.** The distance past each face is taken in the box's own frame, and the
    normal is built from the box's axes. In front of a face it is now that face's own
    axis, however small the gap. Two places too far apart for the gap to be a number
    give no contact, where they gave a NaN one.
  - **2D does not have it.** `contact(Circle, Aabb)` clamps the centre's own
    coordinates, and a turned 2D box against a disc is not built. A test now holds the
    2D query to it.
  - **Templates.** All 33 print the same, byte for byte.
  - **Tests.** Written first, and failing on the old code: of 1000 centres placed 0 to
    1e-4 in front of a face, 250 had a normal off by more than 1 per cent or NaN, and of
    400 balls thrown so that a step ends on a face, 158 bounced wrong. Both are now 0.
    Edges, corners, boxes that are not turned and exact touches are covered too.

- Issue #106. A free 3D rigid body at rest skips the rotational flow.
  Principal moments all below sqrt(DBL_MIN) use a temporary common power-of-two
  scaling for free rotation, so reciprocal overflow or the underflowed
  physical momentum cannot freeze an otherwise representable turn.
  Non-finite free turns fail before quaternion normalization can turn
  them into an identity, and rollback restores the state. Contact
  inverse inertias are unchanged; this is not a general numerical-range
  extension. Where one of them is infinite, a step with that body in reach of a
  contact is refused, because its impulse would be lost.

- Issue #108. The 2D and 3D charge settings now reject negative Coulomb
  constants in the existing real-physics worlds. Validation keeps the
  single semantic boundary in the world. Zero still disables the pairwise
  interaction, and positive and negative particle charges remain valid.
  A future custom-universe mode is separate (#107).
  - **Everywhere a setting is given.** The reason is named for a scenario file, a
    scene file, the settings of the viewer and a change to a running world: the
    constant must be 0 or more.
  - **What stops working.** A file or a program that set a negative constant now
    gets that refusal. No shipped template or scene does.

- Issue #95. On some standard libraries, real scenario fields silently
  accepted hexadecimal floating-point values such as `dt 0x10`, which other
  libraries refused. The parser now refuses a real field containing `x` or `X`
  before converting it, with an error that gives the line and the token.
  Decimal numbers and decimal exponents are unchanged.

- Issue #93. bouncing_sphere.scn gave its solid sphere of mass 1 and radius
  0.5 principal moments of 0.4, four times (2/5) m R^2. The moments are now
  0.1 each, and its documented energy and angular momentum are updated from a
  run, since the sphere starts with an initial spin. Its radius and linear
  momentum are unchanged.

- Issue #86. A 3D rigid body with impossible principal moments now fails
  validation before a step. The check allows equality for a flat plate
  and a relative rounding allowance of 16 binary64 epsilons (docs/04).
  The gyroscope's transverse moments rose from 1 to 1.5 to satisfy the
  inequalities while keeping its axial moment, initial energy and initial
  momentum. Its energy at time 12 changes from 49.60813138 to 49.60876613.
  The template also checks axial spin against a separate rotation of the
  symmetry axis. The integration method and timestep are unchanged.

- Issue #105. Box and compound mass calculations now normalize accepted
  orientations before rotating inertia tensors. A small error in quaternion
  length could otherwise change the principal moments of a thin box.
  Combining two positive masses with an invalid frame returns zero mass.
  Check that result before adding more parts, since a zero-mass operand
  still returns the other part unchanged.

- Issue #94. The free-precession regression now uses a physical symmetric
  top with principal moments (2, 2, 3). At axial spin 2 the transverse
  spin turns 3 radians in the body frame over 3 time units. The test
  measures that turn and checks world angular momentum. The tumbling and
  overflow tests also use realizable moments so they can still exercise
  their original checks when inertia validation is tightened (#86).
  This changes no simulation or template.

- Issue #89. Both spring worlds now refuse a fixed timestep that fails
  the combined stiffness and damping bound for the network. The light
  center of a three-body chain could previously send energy from 5e-9
  to 1.72e198 in 200 successful steps. At dt 0.17 validation now returns
  `InvalidSettings` before any step. At 0.14 the same chain passes.
  - The conservative bound can refuse stable networks and values just
    below the cutoff. Scaled arithmetic also handles extreme exponents
    where the old pair calculation overflowed. See the proof and limits
    in [docs/04](docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#spring-network-timesteps).
  - Construction copies the bodies to protect the cached result from
    aliases into an input vector. Rebuild callers for the changed class
    layout. A moved-from world reports `InvalidSettings` until reassigned.
    The force pass, integration order and shipped timesteps are unchanged.

- Issue #98. The roadmap and proposed ADR 0013 now distinguish completed
  correctness checks, including 3D rotation (#88), from remaining work.

- Issue #67: four templates documented a result in prose that no `# check` line
  could detect, so each would still have passed with its headline behaviour
  broken. Twelve check lines were added, and every figure is measured rather
  than quoted.
  - **`tumbling_impact.scn`** checked only step 0, which holds for a run with
    no wall at all. Its post-impact energy and angular momentum at step 2000
    are now checked, and repeated at step 9000, which is its "then holds flat"
    claim. Removing the wall, or setting restitution to 1, fails them.
  - **`projectile_arc.scn`** checked only step 0. Its fall to 1.29616818e+01 by
    step 3000, that it then holds flat at step 12000, and the horizontal
    momentum that persists because there is no friction, are now checked.
  - **`two_body.scn` and `three_body_triangle.scn`** checked energy only at
    step 0 and angular momentum at the end. Angular momentum is exact under
    this integrator for ANY central pairwise force, so weakening the force law
    to 1/r passed every check in both. Their final energies are now checked.
    `three_body_triangle` is the robust guard (the mutation moves it by 0.135,
    about 1.4e8 tolerances); `two_body` catches it by 271 tolerances, because
    its orbit stays within 5e-4 of r = 1 where the two laws nearly agree.
  - **`box_drop.scn`** now checks where the box ends up and that it is at rest
    there, `position_z` 0.5 and `kinetic` 0, which say directly what its energy
    line said only through a potential. **`box_drop2d.scn`** gains the kinetic
    half; the 2D rigid domain has no position quantity.
  - **Tolerances are derived, not fitted.** Every figure is identical on MSVC
    Release and clang 21 Release to all nine printed digits, so the printing
    binds rather than the arithmetic, and each tolerance is twice half an ulp
    of the last printed digit. `box_drop`'s position tolerance is the
    projection slop the template already derives, 1e-6 x 0.5.
  - **Acceptance: 13 mutations, 0 undetected.** No wall; restitution 1 in two
    templates and 0.59 in one; no floor in 3D and no ground in 2D; dt times 4,
    1.01 and 0.99 in both nbody templates; and the force law. Each fails at
    least one line, and the unmutated templates pass.
  - The issue's first bullet was stale: `box_drop` and `box_drop2d` gained
    step-2000 checks in M40, and a box falling through the floor already failed
    them. Its `tumbling_impact` figures also predate M40.
  - No template output changes: all 33 are byte-identical.

- Issue #63: the template check harness read a quantity that did not mean what
  the app printed, and silently ignored three kinds of line that claimed to be
  a check. Both let a template quietly stop checking, which is the failure
  `# check` lines exist to prevent.
  - **rigid3d `energy` is the total mechanical energy**, kinetic plus the
    potentials of gravity and of the applied force. It was the kinetic energy
    alone, so it disagreed with the app's E column, with `Rigid3DReadout` and
    with the same name in every other domain. **`kinetic` now exists in
    rigid3d** as well, as it does everywhere else. `total_energy` is kept as an
    alias of `energy`, which it now equals.
    - The defect was invisible because every rigid3d template that checked
      `energy` had no potential at all (`box_collision`, `box_sphere_collision`,
      `gyroscope`, `intermediate_axis`), and the two that did have one used
      `total_energy` to get the app's figure.
    - `box_stack.scn` and `box_drop.scn` now check `energy` and `kinetic` the
      way their 2D siblings `box_stack2d.scn` and `box_drop2d.scn` always have.
      No documented value changed: the lines were renamed to the quantity each
      one already meant.
  - **A line that claims to be a check now runs or fails.** `#check` with no
    space, any other case of `check`, a negative step, and tokens after the
    tolerance were all read as prose. They are reported as a malformed check
    line. The accepted spelling is exactly `# check`, and a line that claims
    nothing stays prose, so `# checked against the closed form` and a typo such
    as `# chekc` are still comments.
  - **A negative step is named rather than inferred.** It was reported only
    when it was a template's only check, and then as "malformed" with no
    reason, because the harness recognised a malformed result by its negative
    step. The sentinel now carries a name.
  - **Documents corrected:** `CLAUDE.md`'s quantity list, which claimed
    `kinetic` existed everywhere and omitted `momentum_z`, `angular_x/y/z` and
    rigid3d's `spin_*`, `rotational`, `position_*`, `velocity_*`, `potential`
    and `total_energy`; and `docs/05`, whose known-limits list carried this
    issue.
  - **Tests.** `parse_checks` is now tested directly on 18 strings, needing no
    run: 2 accepted (the canonical form, and two checks on one template),
    10 reported malformed (each of the four near misses, a negative step beside
    a good check, the forms that were already malformed, and a malformed line
    beside a good one), and 6 left as prose. Mutations: 6 of 6 caught
    (reverting the `energy` mapping, removing `kinetic`, and removing each of
    the four parser rejections).
  - No template output changes: all 33 are byte-identical.

- Issue #57: with a sphere's centre inside an oriented box,
  `contact(Box3, Sphere)` took the centre as the box's surface point. So the
  reported point was not midway between the two surfaces, as it is in every
  other case: it fell short by half the depth of the nearest face. The normal
  and the penetration were right, so the normal impulse's torque was not
  affected, but the 3D rigid world uses this point as the friction lever arm,
  which was wrong for a sphere that had sunk into a box.
  - **The point.** The box's surface is now the nearest face point, the centre
    plus the normal times that face's depth, so the point is midway, as in the
    2D circle/box pair. On a unit cube with radius 0.3, a centre at 0 gives 0.1
    (was -0.15), and a centre at 0.45 gives 0.325 (was 0.30).
  - **`overlaps`.** It measured the distance to the nearest point rebuilt from
    the box frame, which misses a centre inside a rotated box by rounding. For
    a zero or tiny radius that exceeded the radius squared, so `overlaps` said
    no where `contact` said yes (729 of 1000 zero-radius centres in the issue).
    It is now `contact(...).has_value()`, so the two agree exactly. Nothing in
    the libraries calls it.
  - **Templates.** All 33 give byte-identical output (MSVC Release, against
    `main`).
  - **Tests.**
    - The inside cases pin the exact point, in both orders.
    - A seeded sweep of 2000 rotated boxes, half of them near 1e6, checks the
      midway point, normal and penetration for centres well inside. It also
      checks that such a centre overlaps at radii 0, 1e-300 and 1e-12, and
      that `overlaps` agrees with `contact` in both orders.
    - Restoring the old point fails the pinned point. Restoring the old
      `overlaps` gives 2575 disagreements in the sweep.

- Issue #88: a 3D rigid body's rotation gained angular momentum and energy every
  step, without bound. The angular velocity advanced by forward Euler on
  Euler's equations, which grows |L|^2 by exactly dt^2 |L x omega|^2 a step: a
  tumbling body sped up, and a long enough run overflowed.
  - **The new step.** The applied torque is one kick before the contact solve.
    After the solve, each body rotates freely by a symmetric splitting of its
    energy about the median principal moment, A_j(dt/2) A_k(dt) C(dt) A_j(dt/2),
    every piece an exact rotation.
  - **What it keeps.** The world angular momentum and |L|, exactly, for any
    inertia; under a torque the world momentum is L(0) + torque t at every
    step. The rotation is exact for every sphere and axisymmetric body and
    second order otherwise. The energy of three distinct moments carries a
    second-order error that stayed bounded in every measured case, which is
    not a general guarantee. Under a torque the orientation is first order
    from the synchronous state.
  - **Unchanged runs.** Turns of angle zero are skipped, a turn never touches
    the component along its own axis, and only changed components become
    angular velocity again, so a sphere, a principal-axis spin, an eigenspace
    spin and a body at rest keep their angular velocity bit for bit. Seven of
    the ten rigid3d templates give byte-identical output.
  - **Contacts.** The impact phase's prediction is now the forcing and the
    kick, body b's change minus body a's, with no gyroscopic term (ADR 0011,
    dated note). Every M40 acceptance criterion still holds. AC-4 now compares
    exact pre-solve and solved states, and two AC-6 regressions are new: the
    prediction for a fast anisotropic box under a torque, and that box's
    bounces at e 0.5.
  - **Not every impact meets the impact tolerance.** An impact at several
    points can stop at the solver's 100-sweep cap (ADR 0011) short of it.
    - **The bounce test.** It holds every impact to the mid-step law except one
      it infers was capped: a point left approaching faster than its target
      breaks the solver's stopping rule, so that solve can only have ended at
      the cap. That is an inference from the residual rule; the one impact
      excused here was also observed stopping at the cap in an instrumented
      build. Only a frictional multi-point impact may be excused that way.
      Coverage is pinned to the measured counts (MSVC Debug and Release,
      clang 21):
      - at most 1 impact inferred capped and 26 unchecked steps;
      - at least 146 impacts meeting the law, 4 of them frictional
        multi-point.
    - **Not the new step's doing.** In instrumented builds over 2000 seeded
      random drops at friction 0.5, the cap was observed to stop 28.4% of the
      multi-point impacts before the change and 28.1% after (8.8% and 9.2% at
      friction 0.3), with the same spread of errors. Without friction it capped
      once in 2000 drops after the change, 4.9e-11 m/s off, and never before.
    - **Effects.** No capped impact raised the kinetic energy. What the cap
      leaves unconverged was small in every measurement, before and after the
      change: normal complementarity violations at most 6.0e-3 m/s (about
      0.2% of the target) and friction residuals at most 1.3e-2 m/s. The cap
      itself is tracked in issue #92.
  - **Changed numbers.**
    - `gyroscope.scn`: the energy at 12 s is 49.6081314, from 49.6086482, which
      carried forward Euler's spurious gain; the new value is within 3e-9 of
      its dt -> 0 limit. The world momentum is now 4.8 and 15 to rounding, so
      those checks tighten from 1e-4 to 3e-9.
    - `intermediate_axis.scn`: E and |L| no longer jump at the flip (E stayed
      at 10.0005010, where it went to 10.0098; |L| at 7.21110283, where it went
      to 7.2146). The first body's checked spins move to their second-order
      values, for example wy at step 20000 from -2.00058898 to -1.99825216, and
      new checks hold the world momentum and the energy through the flip.
    - `box_stack.scn`: only the |L| and |p| columns move, at the 1e-11 to
      2e-10 level of a resting stack's rounding. Every check is unchanged.
  - **Cost.** About 8 sine and cosine calls per tumbling body per step. A free
    asymmetric body's step went from 0.058 to 0.147 us in Release, so the
    parse-time work budget now charges a 3D body 25 units a step, not 15.
    Release, same machine, runs interleaved with the old step (median ns a
    step): `intermediate_axis.scn` 134 to 311 (two tumbling bodies and nothing
    else), `gyroscope.scn` 88 to 134; with contacts `box_stack.scn` 9322 to
    9659, `box_drop.scn` 2390 to 2405 and `bouncing_sphere.scn` 837 to 875
    (+1% to +5%).
  - **Tests.** The forward-Euler formulas are replaced by references written
    from the physics: closed forms for spheres, oblate and prolate tops and
    principal-axis spins, the Jacobi elliptic solution of the asymmetric top
    (order 2.0, an energy envelope and a no-drift statistic over 48 periods),
    the sphere-under-torque law that tells the kick-then-rotate order from its
    alternatives, and the step's own discrete linearization about each axis.
    All 17 deliberate defects tried against them were caught.
  - This is a deliberate integrator change.
- Issue #42: in crossed electric and magnetic fields, a charge's guiding centre
  crept against the electric force and its energy grew without bound, in 2D
  and 3D.
  - **The new step.** Both charge worlds now split it symmetrically: half the
    electric kick, the exact magnetic turn, then the other half. This is the
    Boris order, with the rotation exact.
  - **The drift.** The E x B drift is now exactly perpendicular to E and the
    same for either sign of charge.
  - **The energy.** For a charge released from rest, the energy error is
    exactly -m |a|^2 (dt/2)^2 cot(theta/2) sin(n theta): a bounded oscillation
    with no drift.
  - **Unchanged runs.** A particle the field does not turn still gets one
    whole kick, so runs with B = 0 or no electric force, including
    `cyclotron.scn` and `magnetic_helix.scn`, are bit-identical.
  - This is a deliberate integrator change.
- Issue #43: a pure spring damper (stiffness 0, damping above 0) skipped the
  timestep stability check, so a large dt diverged while every step reported Ok.
  - **The gate.** It now evaluates the same bound in rationalised form,
    `dt < 2 / (gamma + hypot(gamma, omega))`, and is skipped only when stiffness
    and damping are both zero. A pure damper is limited to dt < 2 mu / c.
  - **Numerics.** A tiny stiffness no longer cancels to a zero limit that
    refused stable worlds. A huge damping is refused by `validate()` instead of
    failing the first step.
- Issue #49: a switched-off pair interaction (G = 0, k = 0, or a neutral
  charge) still failed a step for two bodies closer than about 1.8e-103,
  because zero times an overflowed 1/r^3 is NaN.
  - The nbody and charge worlds now skip a pair whose coupling is exactly zero,
    in 2D and 3D.
  - Results are otherwise bit-identical.
- Issue #41 (partly): a box resting on the ground never settled and gained
  energy, even at restitution 0, in 2D and 3D.
  - **The cause.** Its contact manifold was reduced to the plain mean of its
    points, which on a tilted face sits toward the raised side. So the impulse
    tipped the box further, and the translation-only correction lifted it.
  - **The fix.** The contact now sits at the penetration-weighted centroid,
    for a box on the ground and against a box, in both dimensions. A manifold
    whose depths agree to within rounding (1e-9 of the box size) keeps the
    plain mean.
  - **The effect.**
    - The 2D nudged box now comes to rest (3e-10 J late, from 8.3e-4 J).
    - The 3D one peaks at 1.05 times its start instead of 2.5, with late
      kinetic energy 15 times lower.
  - **Still open.** A 3D rock at the scale of one step's gravity remains for
    the per-point solver (#73). Restitution 1 still pumps energy (#83), so the
    issue stays open.
  - Every template's output is unchanged.
- Issue #45: `SolidMesh` mass properties lost precision with distance from the
  origin, because the signed tetrahedra were spanned from the world origin.
  - **Before:** a 1 cm cube 1 km out was accepted with its centre of mass
    0.15 m off.
  - **Now:** the tetrahedra are spanned from the mean of the vertices, leaving
    only the rounding already in the vertices.
- Issue #51: a rigid body with a huge mass or inertia passed validation while
  every energy printed inf.
  - **2D:** a body's own kinetic energy must now be finite. Static and
    kinematic bodies stay legal.
  - **3D:** a body's momentum and spin must be squarable, since |p| and |L|
    are reported.
- Issue #50: a particle step whose wall impulse or heat tally overflowed
  reported Ok. It is now rolled back like any other non-finite state, in 2D and
  3D.
- Issue #48: in 2D, box against disc is not built yet, and a `rigid_box` and a
  colliding `rigid_body` or `rigid_static` in one file passed through each
  other without a word.
  - The parser now refuses such a file on the line where the second kind first
    appears, naming the first one's line.
  - Bodies of radius 0 collide with nothing and may still share a file with
    boxes.
  - The pair itself remains its own milestone.
- Issue #27: the `MALLOY_BUILD_FUZZERS` build instrumented only the fuzzer's
  entry point, so libFuzzer was blind to the parser it was meant to steer
  through (406 coverage counters), and on Windows it did not link at all. Every
  target is now built with coverage, ASan and UBSan
  (`-fsanitize=fuzzer-no-link,address,undefined` on `malloy_project_options`),
  and only the fuzzers link libFuzzer. On Windows every target uses the static
  release CRT, with the MSVC STL's ASan container annotations off, which is what
  libFuzzer's prebuilt runtime requires. UBSan no longer recovers, so undefined
  behaviour stops the run with a reproducer instead of scrolling past. The
  configuration refuses any compiler but clang++, and the recipe in
  `fuzz/parse_scenario_fuzzer.cpp` is the one that was run. On the same 2307
  inputs the parser fuzzer now reaches cov 952 (4357 counters) against 74
  before, exactly what a hand build of every source with the same flags
  reaches; a 10-minute run (1,144,606 inputs) found nothing. It also now
  requires every parse error to be non-empty printable ASCII (issue #28), which
  fails within a second against the code before #28.
- Issue #33: the terminal app now embeds an application manifest that makes
  UTF-8 its active code page (Windows 10 1903 and later), so a scenario path
  outside the system code page (Greek, CJK, emoji) opens instead of failing as
  `...\?_two_body.scn`. Under that code page the narrow `argv` and the narrow
  `std::ifstream` path both carry UTF-8, so no source changed; older Windows
  ignores the setting and behaves as before. A new app check,
  `malloy_app_opens_unicode_path`, runs the app on a scenario named with a Greek
  psi and an emoji, and fails without the manifest. CTest now runs 19 tests; the
  test-executable count is unchanged at 14.
- Issue #32: a UTF-8 byte-order mark, which Windows editors and PowerShell 5.1's
  `Set-Content -Encoding UTF8` write, became part of the first key, so a valid
  template failed with an invisible one. A mark at the very start of the input
  is now skipped and the file parses exactly as without it; a UTF-16 file
  (PowerShell 5.1's `>`) is refused with "scenario files must be UTF-8 or ASCII"
  instead of an unknown key full of NUL bytes. A mark anywhere else is ordinary
  text, shown escaped in the error. The mark's three bytes count toward line 1's
  4096-byte limit.
- Issues #38, #39 and #40: documentation that had drifted from the code.
  `scenario.hpp` now documents the 2D `rigid_box` key (parsed since M36 and
  used by two templates, but listed nowhere), what `output_every 0` does, and
  the rigid3d domain's friction and body-pair collisions, where two sentences
  still called them later milestones (the parser limits were documented with
  issue #25). The rigid and collide headers no longer describe box collisions
  and contact spin as unbuilt (M23, M30, M33, M34, M37 built them), and the 3D
  rigid step comment now gives the real contact order: body pairs first, then
  ground planes. Two errors of M38's own: `thermo.hpp` said point particles
  obey P A = N T "exactly" when its own tests derive a clamp-lag bound, and
  `hard_sphere_gas.scn` quoted half of each surface area (205.02 of 241.92,
  not 102.51 of 120.96; the ratio, and so the 0.246 and its check, stand).
- Issue #35: a 3D sphere-against-sphere contact applied its friction impulse
  at two different points. Each arm was its body's radius along the normal,
  which reach two points the depth of the overlap apart, so the equal and
  opposite tangential impulses formed a couple and changed the total angular
  momentum (by 0.0255 at a depth of 0.1). Both arms now reach the one contact
  point, midway between the surfaces, as the 2D pair and every box pair already
  did; a new test holds angular momentum through the impulse to rounding at
  every depth, and the glancing-collision spins are re-pinned from a real run.
  No shipped template has two spheres with friction.
- Issue #36: the springs stability check rejected valid worlds at extreme
  masses. The reduced mass, computed as (ma mb)/(ma + mb), overflowed near
  1e160 and underflowed near 1e-170. It is now 1/(1/ma + 1/mb), in 2D and 3D,
  tested at 1e160, 1e-170 and 1e300.
- Issue #34: an open triangle mesh passed validation, and its mass depended on
  where it sat (an open-top unit cube weighed 0.67, 0.83 or 1.67 depending on
  its height). The signed volume of an open mesh usually stays positive, so the
  volume check could not catch it. A mesh must now be closed and consistently
  wound, checked exactly on indices: every directed edge appears once and so
  does its reverse, and no triangle repeats a vertex.
- Issue #24: an empty `charges` or `charges3d` scenario crashed the app. The
  charge runners print the first particle's speed, read through `front()` of
  an empty list: undefined behaviour, a null dereference in Release, and the
  user saw no output at all. The runners now print a dash for an empty list.
- Issue #31: an empty, comment-only, truncated or wrong scenario file "ran"
  successfully. It parsed as a default nbody scenario with nothing in it, the
  app stepped 1000 empty frames and exited 0, so a broken input looked like a
  good one. The new `scenario::entity_count` counts what a scenario defines (the
  parser's cap now uses it too), and the app refuses a file where it is zero,
  with a clear message and exit 1. The parser still accepts a settings-only
  fragment, since it checks syntax and settings rather than whether there is
  anything to simulate; dozens of parser tests rely on that.
- Four app checks now run the real terminal app on generated empty inputs
  (empty, comment-only, empty charges, empty charges3d) and require the
  refusal message, so a crash or a silent "successful" run fails them. They
  run the app rather than adding a test executable, so the documented count of
  fourteen test executables is unchanged. This begins closing the test gap of
  issue #30, which the empty-charges crash came through.
- Issue #21: `rigid_box3d` gave a box the wrong inertia. The loader took the
  principal moments from `mass_properties_3d(SolidBox)`, which come back sorted
  ascending, and kept the box's own orientation and half-widths, so any box
  with hx < hz had its x and z moments swapped (half-widths 1, 2, 3 at mass 48
  gave 80, 160, 208 instead of 208, 160, 80). The only test used half-widths
  whose moments already ascend. The new `rigid::box_inertia` gives the moments
  in the box's own axis order; the loader and the `SolidBox` overload both use
  it, and tests now cover every permutation. Every shipped template uses cubes,
  so none changes.
- Issue #22: a 3D box landing flat with a twist about the shared normal could
  spin up. An edge of each box lies in the face plane, so their cross product
  is the face normal up to rounding and tied the face axis; when rounding let
  the edge win, the manifold collapsed to one edge point up to 0.9 from the
  centre of mass, leaving the box spinning at nearly 2 rad/s where 0 is right.
  An edge axis must now beat the best face by more than rounding. ODE and Bullet
  also apply a 5 per cent margin, which changed no outcome measured here and is
  aimed at resting stacks, which are not built, so it is not carried.
- Issue #23: a bare box-box touch could fall back to one corner. At a touch the
  clipped points sit within rounding of the reference face, and dropping the
  ones a hair in front left a lopsided manifold, or none, and the corner
  contact brought back the torque the M33/M36 review pass removed (rotated
  copies of `box_collision.scn` spun in 67 of 200 cases, and of
  `box_collision2d.scn` in 3 of 200). Points within a rounding-level tolerance
  are now kept, at penetration 0. Fixing that exposed a second cause in 3D:
  clipping an incident edge that lies along a side plane can add a vertex
  partway along the edge, and that vertex weights the centroid. Such vertices,
  and repeated ones, are now dropped. All of those scans now give 0, and
  regression tests run the rotated hits, every whole-degree twist, and a
  property over 20000 random box pairs.
- M33/M36 review pass: box-against-box contacts pushed at the wrong point. Both
  resolved a box pair at the single vertex `collide::contact` reports, which for
  a face resting on a face sits on a face CORNER. A head-on hit between two
  aligned boxes therefore had an invented lever arm: the impulse was computed
  with angular terms that do not exist, and energy leaked into spin. With masses
  2 and 1 closing at 2 and restitution 0.5, the correct outcome (the heavy box
  stops, the light one leaves at +1, kinetic energy 0.5, no spin, exactly what
  `box_sphere_collision.scn` gives) came out as 0.320 in 3D and 0.425 in 2D. The
  defect was described at the time as "a little spin (|L| ~ 1e-5)", which hid it:
  |L| is the TOTAL angular momentum, which an equal-and-opposite impulse
  conserves wherever it acts, so it never measured the spin of either box. Worse,
  `box_collision.scn` and `box_collision2d.scn` pinned the wrong energies as
  their expected results.

  Fixed with the contact manifold: new `collide::contacts(Obb2, Obb2)` and
  `collide::contacts(Box3, Box3)` clip the incident face to the reference face
  (a segment in 2D; Sutherland-Hodgman on a quad in 3D, up to eight points;
  edge against edge stays the single point it genuinely is), and the rigid
  worlds resolve that manifold as one contact at its centroid with the deepest
  penetration, exactly as M30 and M37 already treat a box on the ground.
  `collide::contact` is unchanged. The two templates now pin the correct 0.5 (to
  1e-9, tightened from 1e-6), and a regression test pins the exact
  one-dimensional outcome with zero spin in both dimensions, plus an offset hit
  that MUST spin, so neither the corner contact nor a contact forced onto the
  line of centres can pass. Still one contact per pair: a bounce, not a stack.

  Found by the stacking-solver research spike, which also found: the box-drop
  templates do not truly rest but micro-bounce at e*g*dt/(1+e) = 2.67e-3, since
  there is no restitution threshold (now stated in both templates; the threshold
  is deferred); `docs/05` still listed eleven test executables (fourteen exist);
  README listed electromagnetism as unbuilt (it shipped in M18); and `docs/03`
  said `malloy_rigid` was not responsible for oriented-box contacts (stale since
  M30). All corrected.

- M20 review pass. Four defects found reviewing the milestone after it shipped,
  all in the documentation and diagnostics rather than the integrator, and all
  corrected here.

  `rigid::total_angular_momentum3d` summed only the SPIN term `R (I omega)` and
  omitted the orbital `m (r x v)`, so a body flying past the world origin
  reported no angular momentum about it. The 2D `total_angular_momentum` has
  always summed both and warns against dropping either; the 3D one now matches.
  The per-body accessor is renamed `spin_angular_momentum` to say what it is, a
  mutation dropping the orbital term is caught, and the orbital term's exact
  constancy for a free body is asserted.

  The intermediate-axis growth rate in `scenarios/intermediate_axis.scn` was
  written `W sqrt((I2 - I1)(I2 - I3) / (I1 I3))`, whose second bracket is
  NEGATIVE for the intermediate axis. Corrected to `(I2 - I1)(I3 - I2)`, with
  both stable axes' rates spelled out too, since that leading sign is the whole
  theorem. The test comment carried the same slip and is fixed; the asserted
  numbers were already right.

  The renormalization comment in `rigid3d.cpp` still said normalizing perturbs
  world-frame angular momentum. It does not: a nonzero quaternion and any
  scaling of it represent the same rotation. Normalizing is required only
  because `rotate` uses the optimized unit-only form, which returns
  `p + k^2 (R p - p)` for a quaternion of norm k; that property is now its own
  test.

  The zero-drift condition was stated as "a principal axis, or a sphere". The
  exact condition is that `I omega` is parallel to `omega`, i.e. omega lies in
  an EIGENSPACE of the inertia, which for an axisymmetric body includes every
  direction in the degenerate plane and not only its two principal axes. That
  case is now tested directly, and the prose and the drift-law comment say
  eigenspace.

  Also: the angular-velocity step is named FORWARD Euler wherever it is
  described, since the exact O(dt^2) drift is that method's error and the word
  "semi-implicit" belongs to the velocity-before-orientation coupling; the
  finite-horizon nature of the stable-axis result is stated in the template
  (forward Euler amplifies even an oscillatory mode by sqrt(1 + (mu dt)^2) per
  step, so "stable" means at this dt over this run); and the quaternion tests
  are split out of `tests/math/vec2_tests.cpp` into `tests/math/quat_tests.cpp`,
  a fourteenth test executable.

- M19 shipped without scenario parse tests for `type nbody3d` or the `body3`
  key, while every other domain has them. Rule 16 requires malformed-input
  tests and the parser is where malformed input arrives, so the milestone was
  not finished.

  Now covered: all seven `body3` fields with distinct nonzero values, so a
  transposed or dropped one shows and the z components in particular are not
  hidden by zeros; six fields refused, since a 2D body line is not a 3D one
  with a component missing; `body` refused inside `nbody3d` so a scenario
  cannot half-convert; `body3` refused in every other domain; `g` and
  `softening` shown to reach the shared `NBodySettings` and not to leak into
  the charge domain; another domain's keys refused inside `nbody3d`; and a
  softening whose square overflows refused by the same bound the 2D world has.

  Four mutations, all caught: `body3` accepted anywhere, its y and z read in
  the wrong order, `g` no longer serving `nbody3d`, and `softening` routed to
  the wrong settings.

- docs/09's scope-creep watchlist still listed collision, rigid bodies and 3D
  among things not to add. All three have had their milestone, and unlike
  docs/02 that file is live guidance rather than a historical specification, so
  the list is now separated from what has shipped. The note added with it is
  the durable part: the rule is the "until a milestone calls for it" clause,
  not the list of names, because a list goes stale as milestones land and the
  discipline does not.


### Added

- Issue #20: `malloy_particles` gains `total_angular_momentum`, which it had no
  way to report. It runs the same position-only correction `malloy_rigid` does,
  so it carries the same `c x (v_b - v_a)` artefact, and the quantity that
  artefact perturbs was not measurable in that domain at all.

- The wall clamp's energy contribution is derived and asserted rather than
  merely observed.

  Clamping a particle back to a wall changes its position without changing its
  velocity, and against gravity that ADDS potential energy: `m |g| delta` once
  per event, with `delta` bounded by how far it overshot in one step, so
  `0 <= delta < |v| dt`.

  The project had characterized exactly one integrator error term, the
  `(1/2) m |g|^2 dt^2` free-flight loss. This one is comparable and opposite in
  sign: at dt = 4e-3 an elastic ball on a floor gains +0.94 from clamping
  against a free-flight loss of -1.6.

  The new test puts a whole step in closed form, with restitution 1 so the
  impulse changes no kinetic energy:

  ```text
  gravity    v1 = -6 - 1   = -7
  position   y1 = 1 - 0.7  =  0.3
  clamp      surface 0.5, so delta = 0.2

  E0 = 56,  E1 = 59,  change = +3
     = free flight -1  +  clamp +4
  ```

  Both terms are asserted, and so is the fact that the clamp dominates the
  characterized one by a factor of four here. It is not a rounding-level
  correction.

  The rigid domain's version of the same term is `m |g| pen` per event, by the
  same derivation, and the header for `ParticleWorld::step` now states the
  contract rather than leaving it implied.

  Three mutations, all caught.


### Fixed

- Issue #16: `is_valid` accepted state that every diagnostic then reported as
  `inf`.

  Everything which squares a vector reaches infinity above sqrt(DBL_MAX), about
  1.34e154, while the vector itself is still finite and every component is a
  normal number. Validation tested only `is_finite`, which accepts up to
  1.8e308, so a window covering the entire upper half of the exponent range
  reported a world as sound while every energy it printed was infinite.

  `math::is_squarable` is the exact predicate, and all five body types now
  require it on position and velocity, plus `local_center_of_mass` for a rigid
  body since `center_of_mass` squares that too. Five mutations, one per domain,
  all caught.

- Issue #19: `tests/nbody/nbody_world_tests.cpp` asserted a radial deviation at
  0.02 against a real 4.21e-04, and that 4.21e-04 is not physics.

  The stored velocity in semi-implicit Euler is half a step behind the
  position, so a tangential initial velocity is short of the discrete circular
  orbit by a radial component and seeds an epicycle of eccentricity
  `dt * Omega / 2`. For that world it is 5.0e-04 against a physical
  eccentricity of about 1e-6, so the wobble is roughly 500 times the physics.

  The run only reaches part of it, and the shortfall is part of the derivation
  rather than slack: the deviation grows as `R e sin(Omega t)`, and 1000 steps
  is `Omega t = 1.0` rad, about a sixth of an orbit. Predicted maximum
  `5.000002e-04 * sin(1.0000005) = 4.207358e-04`, measured 4.210280e-04, which
  is 0.07 per cent.

  Now bounded from BOTH sides. Correcting the initial conditions with a
  half-step kick would drop this into the 1e-6 range, and that changes what an
  initial velocity MEANS across the whole N-body domain and every template
  figure with it, so it should fail here and be updated deliberately rather
  than pass unnoticed. That remains a milestone rather than a patch.

- Issue #18: the angle accumulates by repeated addition, and how far it drifts
  is now written down and pinned.

  `malloy_time` computes elapsed time as `tick_count * dt` specifically so it
  cannot drift that way. The angle is the same pattern and cannot get the same
  treatment, because angular velocity is changed by contacts and there is no
  constant increment to multiply.

  Summing N terms accumulates at most `u * theta * N / 2` with `u = 2^-53`. A
  test now compares 100000 steps of constant spin against the exactly computed
  `N * omega * dt` and holds inside that bound. ADR 0007 is amended with the
  measurement and with why the two alternatives, a per-body tick count and
  compensated summation, are not taken: both add state to `RigidBody2D` for a
  quantity nothing reads at that precision.

### Added

- A coordinate magnitude budget in docs/04, which had no such convention. Two
  limits, and the smaller is the one that matters: `position += velocity * dt`
  stops advancing once the increment falls below half an ulp, so at
  `|x| ~ 1e13` with metre-scale motion at millisecond steps a body travels
  1.95x too far and at 1e14 it freezes, while every diagnostic reads perfectly
  conserved because they are all computed from velocity. Budget: keep `|x|`
  below about 1e12, scaled by `v * dt`.

- The half-step velocity stagger is documented in docs/04, and
  `scenarios/two_body.scn` says which part of its wobble is numerical.


### Added

- Issue #13: a layering test, `malloy_layering_tests`, which checks the module
  graph against the build files and the sources.

  The graph was enforced at LINK time and nowhere else. Every module declares
  `target_include_directories(<mod> PUBLIC include)`, so the whole include tree
  is on every consumer's search path, and a module can include another's header
  without linking it. The build succeeds, and the rule it breaks is the one the
  architecture rests on: domains share only `malloy::math` and the sim_core
  vocabulary, and no domain knows that any other exists (ADR 0006).

  Three things are checked. Every `#include <malloy/X/...>` must be covered by
  a declared link, which is the check the link step cannot make. No physics
  domain may link or include another, stated directly rather than inferred, so
  adding the link would not make it legal. And `malloy_sim_core` may depend on
  `malloy::math` and nothing else, which is CLAUDE.md rule 13 written down as a
  test.

  The declared graph is parsed out of CMakeLists.txt rather than kept in a
  table here, so the two cannot drift. Both spellings of
  `target_link_libraries` are handled, since INTERFACE targets put it on one
  line and STATIC ones spread it over several.

  Verified by mutation: a domain including another domain's header, a domain
  declaring a link on another domain, and `sim_core` growing a dependency are
  all caught, each with a message naming the file and the rule.

### Fixed

- `malloy_scenario` used `collide::Halfplane` and `collide::Aabb` without
  declaring `malloy::collide`, found by the test above on its first run. It
  linked only because collide arrives transitively through particles and rigid,
  so the day either of those stopped depending on it, scenario would have
  broken with an error pointing somewhere else entirely.


### Added

- Issue #14: scenario templates now carry machine-checkable assertions, and the
  scenario tests evaluate them against a real run.

  A template's documented figures are a deliverable, and until now nothing
  compared them against anything. The words `# Expected` were enforced; the
  numbers under them were not. That is how two figures shipped wrong in this
  repository and were corrected by hand, and how the `rolling_and_slipping`
  table had to be regenerated by hand after the lever-arm fix moved it.

  The form is one line, ignored by the parser like any other comment:

  ```text
  # check step <n> <quantity> <value> tol <t>
  ```

  `step 0` is the state before any step, matching the column the app prints.
  The tolerance is ABSOLUTE and required rather than defaulted, so a template
  states the precision it is claiming instead of inheriting one.

  Quantities available in every domain are `energy`, `kinetic`, `momentum_x`
  and `momentum_y`, plus `angular` in nbody and rigid, `elastic` in springs and
  `speed` in charges. Naming a quantity a domain does not have FAILS rather
  than being skipped, so a check cannot quietly stop checking.

  Every one of the eleven templates now carries at least one, and a template
  with none fails the suite. Evaluation is a function template over the world
  type rather than a base class, the same approach the app uses for `drive()`,
  since the five worlds share no ancestor (ADR 0006).

  Verified six ways, all caught: a documented value that drifts, a tolerance
  tighter than the value's own precision, a template that loses all its check
  lines, a malformed line, a check naming a step past the end of the run, and a
  quantity the domain does not have.

  Cost: the scenario suite goes from 0.22s to 0.28s, and the whole suite runs
  in 0.71s.

### Fixed

- The scenario format reference still listed four domain types after M18 added
  a fifth.


### Fixed

- Issue #17: a softening value large enough that its SQUARE overflows was
  accepted, and silently switched the pairwise interaction off.

  `softening` enters the denominator squared, so a finite value above
  sqrt(DBL_MAX), about 1.34e154, squares to infinity. Every separation then
  becomes infinite, every force is exactly zero and every potential is exactly
  zero. The failure is not merely undetected, it looks BETTER than a correct
  run, because a simulation in which nothing happens conserves everything
  perfectly.

  Both domains that have a softening now require its square to be finite, which
  is the exact condition and needs no magic constant.

  Worth recording how this was found. The issue was filed against `malloy_nbody`
  after an audit. Checking whether M18 had inherited it showed that it had: the
  `softening` added to `malloy_charges` one commit earlier had the identical
  gap, and two like charges that should have flown apart sat still for 2000
  steps while the energy column read `0.00000000e+00` against a correct 0.5. A
  filed issue caught a fresh instance of itself.

- Issue #15, both halves, in `malloy_springs`.

  A spring whose endpoints are more than about 1.34e154 apart has a separation
  whose square overflows, and the force kernel could not tell that from
  coincident endpoints: the guard documented for the coincident case swallowed
  it, so the spring silently ceased to exist while the bodies coasted apart
  forever and every step still returned Ok. Measured: kinetic energy of exactly
  `0.00000000e+00` for 2000 steps with a stiffness of 1.

  And nothing bounded the timestep against a spring's stiffness. Symplectic
  Euler on a spring pair diverges geometrically past a bounded dt, and until
  the separation reached the range above, nothing reported that either. Just
  under the limit the "conserved" energy of an undamped network climbed by a
  factor of 25000 while momentum still read exactly zero; just over it, the run
  printed `inf` for 6000 steps with every step Ok. The first defect is what
  made the second silent: once the separation overflowed, the spring was
  dropped, the bodies coasted, and an exponential blow-up became a permanently
  finite and permanently wrong state.

  `SpringWorld::validate()` now rejects both. The separation is checked every
  step rather than only at load, because one that starts representable can grow
  into that range during a run, which is exactly what a diverging network does.

  The stability bound is `dt < 2(sqrt(gamma^2 + omega^2) - gamma) / omega^2`
  with `omega^2 = k/mu` and `gamma = c/(2 mu)`, reducing to `dt < 2/omega` when
  undamped. Damping TIGHTENS it rather than helping, which the undamped formula
  would get wrong, so a case that is inside the undamped bound and outside the
  real one is asserted.

  The check is per spring, which is NECESSARY but not sufficient for a network:
  a network's stiffness matrix is a sum of positive-semidefinite per-spring
  terms, so its largest eigenvalue is at least that of any single spring, and a
  spring unstable alone is unstable in company. The converse does not hold, and
  the header says so rather than implying a guarantee it cannot make.

  The shipped `scenarios/spring_chain.scn` runs with a 321x margin, so no
  template is affected.

  Verified by mutation: removing the overflow check, removing the stability
  gate, and dropping damping from the bound are all caught.



### Fixed

- A statement-ordering bug in `apply_contact` made every contact lever arm
  `R + depth/2` instead of `R - depth/2`. The positional correction lifted the
  centre of mass by the full penetration, and only then was the arm measured
  against a `hit->point` still holding its pre-correction value, so the two
  quantities came from different frames. Of the three consistent answers, that
  is the one that errs outward, and nobody chose it.

  All contact arithmetic now takes one arm, fixed before the correction, in the
  frame the contact data actually describes. A new `velocity_at_arm` helper
  takes the arm directly, because `velocity_at` re-derives it from the body's
  CURRENT centre of mass and so silently measured two different arms depending
  on where it was called. The friction tangent was the third site and was still
  reading the post-correction frame after the first two were fixed.

  The normal impulse is provably unaffected: the arm changed purely along the
  normal, and `cross(k*n, n)` is zero, so `cross(arm, normal)` is identical
  either way. Confirmed by measurement, and it is why exactly one of the ten
  templates moved. `scenarios/rolling_and_slipping.scn` is the only one with
  friction, and its figures are updated.

  The correction lands on the derived value: with `a = R - depth/2` the closed
  form predicts a final momentum of 11.333309898 and a final energy of
  56.93001145, and the binary now prints `1.13333099e+01` and `5.69300114e+01`,
  which is exact at the nine significant figures it reports.

- Three explanations that were wrong while their numbers were right, all in
  work shipped in M16 and M17, and all found by independently re-deriving the
  physics rather than by re-reading the code:

  - The M17 lever arm above. The documented `R - depth/2` predicted a residual
    of the correct MAGNITUDE and the wrong SIGN, and the assertion guarding it
    was a magnitude bound, so nothing could catch the discrepancy. That
    assertion now derives a signed expectation from the run's own gravity and
    holds to 1e-9, and reverting the ordering fix is caught by it.
  - `scenarios/rolling_and_slipping.scn` claimed friction exerts no torque
    about the world origin and blamed the observed angular-momentum drift on
    gravity and the normal impulses "nearly" cancelling. Backwards on both
    counts. The contact point sits half a penetration off the origin line, so
    friction is the only net torque, and it accounts for the drift as
    `(depth/2) * (p - p0)`. Gravity, the push-out and the normal impulse cancel
    EXACTLY rather than nearly. The file's own table was the disproof all
    along: L goes bit-constant the moment friction switches off at step 3000,
    which a residue from gravity could not do.
  - `scenarios/flat_ground.scn` attributed its final energy change to the wall.
    It is the ramp: across that event the body accelerates at
    `(+4.7088, -3.5316)`, the frictionless-ramp signature the same file derives
    two points earlier, and its horizontal momentum RISES, which a wall normal
    of `(-1, 0)` cannot do.

- Two numbers offered as evidence in the M14 angular-momentum test were wrong.
  The short-run drift is `-1.20527e-09`, not "around 5e-9", and the two
  penetrations differ by 5.9 orders, not nine. The comment also contradicted
  itself: 5e-4 reduced by nine orders is 5e-13, and back-solving its own
  figures implied a penetration of 2.0 between discs of radius 0.5. Both
  measured values are now quoted, along with the reason the ratio is not the
  penetration ratio alone: the perturbation is `c x (v_b - v_a)`, so it scales
  with the relative velocity too.

- Two overstated precision claims. `flat_ground.scn` claimed agreement "to
  9e-16" from values printed to nine significant figures, which can only
  support about 1e-8; the true double-precision figure is 8.9e-15.
  `dropped_bodies.scn` presented `1.563837e-01 against a measured 1.563840e-01`
  as a discrepancy, when the print resolution on those values is about 5e-7 and
  the prediction sits inside it. There was nothing to explain.

- The scalloped-floor numbers described two different surfaces. The 0.0546
  ripple belongs to the floor's own surface and goes with a normal tilt of
  24.62 degrees; a radius-0.4 body rides a locus that ripples by 0.0318, and
  that is the one whose normal swings by 14.48 degrees. No body ever rides a
  0.0546 ripple. The judgement that the normal swing is the number that matters
  was right; the two figures quoted beside it were not a matched pair.

### Changed

- Two N-body assertions were far looser than the errors they measure, and one
  could not fail at all.

  Angular momentum is EXACT for this integrator, to all orders in dt: for
  pairwise central forces the (i,j) and (j,i) torque contributions cancel
  identically, and softening changes only the magnitude. The only possible
  error is rounding, measured at 1.8e-15 on a quantity of order 2.3, about
  8 ulp. It was asserted at 0.02, roughly 1e13 times too loose, which would
  have passed for an integrator that was not symplectic at all. Now 1e-12.

  Energy oscillates about the shadow Hamiltonian with bounded amplitude rather
  than drifting; measured at 7.42e-08 and asserted at 0.02. Now 1e-6.



### Added

- `docs/decisions/0009-three-dimensions-are-the-destination.md`. Every mention
  of 3D in the documentation was a prohibition, and it sat in the same list as
  plugins, an editor and a scripting layer, which are rejected rather than
  deferred. A reader had no way to tell the two apart, and the natural reading
  of README.md was that MalloySim will always be 2D. It will not: 3D is the
  destination.

  The ADR records what that means for the code as it stands, so a 2D decision
  can be checked against it instead of guessed at. The fixed timestep, the
  sim_core status and validation model, semi-implicit Euler, the multi-domain
  dispatch of ADR 0006, the determinism policy and the testing approach carry
  over. Vec2, the scalar angle, the scalar inertia, the scalar cross product and
  the impulse formulas SPECIALIZE, meaning the 2D form is the 3D one with a
  dimension removed, which is the justification ADR 0007 already relied on when
  it chose a scalar angle. `malloy_ascii` and the area-based collision
  properties do not carry over at all.

  It also records the part that is genuinely new, and is why 3D is a milestone
  rather than a widening: in 2D the inertia is a scalar and the angular velocity
  lies along a fixed axis, so a body's inertia never changes in world space and
  there is no gyroscopic term. In 3D the tensor rotates with the body and
  Euler's equations carry omega x (I omega), so a spinning body precesses and
  can tumble about its intermediate axis under no torque at all. That is physics
  the current code does not contain in any form.

  Three things are deliberately left undecided: whether 3D types are separate or
  the existing ones become templates, whether 3D domains sit beside the 2D ones
  or replace them, and whether 2D stays supported.

- An ADR-range guard in the scenario tests, since docs/00_START_HERE.md states
  which ADRs exist and that number went stale the moment 0009 was written. The
  highest number in `docs/decisions/` is now the truth, and a stale claim fails
  the suite. This is the fourth documented count derived rather than maintained,
  after the template count, the test-executable count and the milestone range.

### Changed

- README.md and CLAUDE.md now separate what is PLANNED and gated from what is
  REJECTED. 3D and quantum were listed among plugins, editors and scripting
  layers, which made a roadmap item look like a refusal. Nothing about the
  gates changed: 3D still arrives as its own milestone and nothing 3D is added
  before then (rules 6 and 7).
- docs/03, docs/07 and ADR 0007 no longer defer 3D work "to M19". That number
  was assigned before M14, M15 and M16 shipped into the sequence below it, and
  Track 4 is now unnumbered like Tracks 2 and 3.
- docs/08_AI_HANDOFF_PROMPT.md no longer instructs a reader not to add collision
  or rigid bodies, both of which shipped in M9 and M11.


### Added

- `docs/decisions/0007-rigid-bodies-own-their-state.md`: settles the M11
  ownership boundary before M11 starts. A dedicated `RigidBody2D` rather than a
  widened `Body2D`, following the M10 precedent that each domain owns the state
  its model requires. Also records the three-way split between shape geometry,
  mass-property construction, and integration; the angle-canonicalization
  position; and that 2D means scalar angle and scalar inertia, with quaternions
  and inertia tensors deferred to M19.
- `docs/decisions/0006-multi-domain-dispatch.md`: records how the all-in-one
  goal is reached without a simulation base class. Each domain is a concrete
  library selected by a scenario `type` key and a plain dispatch switch. The
  `type` key is introduced only once a second domain exists.
- `CLAUDE.md` sections for multi-domain architecture and the template library,
  plus rule 16 defining when a domain counts as finished (validation, a tested
  invariant, malformed-input tests, and a scenario template).
- `README.md` section describing domains and templates.

### Changed

- Project identity amended from "simulation-first C++20 engine project" to
  "all-in-one science physics simulation". Terminal-first still holds, the
  anti-framework rules are unchanged, and work stays gated one milestone at a
  time.
- `docs/07_POST_M5_ROADMAP.md` restructured into tracks. The committed next
  stretch is classical mechanics depth (collision, rigid bodies, ballistics,
  springs and oscillators); later tracks are direction rather than commitment.
- `docs/00_START_HERE.md`, `docs/01_V3_ARCHITECTURE_DECISION.md`,
  `docs/03_MODULE_BOUNDARIES.md` and `README.md` updated to match.
- `README.md` milestone table extended through M8 and retitled, since M6-M8
  were complete but only M1-M5 were listed.
- `NBodyWorld` and `ParticleWorld` hold a `time::FixedStep` instead of a private
  `tick_count_` each. `malloy_time` had been built and tested since M3 while
  linked by nothing but its own test, and the two worlds had begun duplicating
  what it already does. `SimulationSettings` remains where `dt` is configured;
  `FixedStep` is the runtime counter built from it.
- Both worlds gained `elapsed_time()`, computed as ticks * dt rather than
  accumulated, so it cannot drift.

- The terminal app drives every world through one `drive()` template instead of
  four copies of the same loop, and extracts positions through one
  `positions_of()` template instead of three. `rigid_points` stays separate
  because it emits two points per body and is genuinely a different function.
  414 lines down to 380, and output is byte-identical across the built-in demo
  and all six templates.
### Fixed

- `NBodyWorld::step()` now validates the state after the update as well as
  before it, and rolls back rather than reporting success when a step produced
  non-finite values (#3). Overflow from an extreme mass or dt reaches this point
  even when every input was finite and passed validation. The pre-step copy is
  held in a reused member so the common case does not allocate per step:
  measured on a 12-body, 200k-step run, a fresh vector each step cost about 24%
  and the reused buffer costs about 7%.
- The terminal app drives its step loop with an `int64` counter (#4). With
  `steps` at `INT_MAX` an `int` counter reached `INT_MAX`, passed the loop test,
  and overflowed on increment, which is undefined behavior and in practice never
  terminated.
- The scenario parser rejects a negative `steps` or `output_every` with a
  line-numbered error instead of accepting them (#4). Zero stays legal for both.
- The scenario parser rejects trailing tokens instead of silently discarding
  them (#6). The motivating case is a body line written with 3D fields, which
  used to be truncated to the first five and run as a different simulation than
  the file described. Comments and trailing whitespace, including CRLF, are
  still accepted.
- Scenario files are opened in binary mode, so a `0x1A` byte no longer silently
  truncates a file mid-parse under the MSVC CRT, and a stream that goes bad is
  reported as a parse failure rather than a success (#7).
- `render` skips a point whose normalized coordinates are not finite, and clamps
  the computed cell before indexing (#5). Every comparison against NaN is false,
  so a NaN escaped the clip test and reached `std::lround`, whose NaN result is
  unspecified: 0 on MSVC, `LONG_MIN` on GCC, which then cast to a huge index.
  `fit_viewport` no longer returns a non-finite rectangle, which was how a NaN
  arose from finite input.
- `CMakePresets.json` declares the CMake 4.2 it actually requires (#9). The
  `Visual Studio 18 2026` generator was added in 4.2, while the presets claimed
  3.21, so the documented build command failed on any CMake below 4.2. The
  project's own `CMakeLists.txt` still works at 3.21, and the docs now
  distinguish the two.
- `scenarios/three_body_triangle.scn` carries its velocities at full precision
  rather than rounded, so it reproduces the built-in three-body demo exactly
  (#12). Both templates now document their expected final report.
- The terminal demo prints the conserved quantities in scientific notation
  (#10). The two-body demo's energy is of order 1e-6, and under fixed(8) every
  step printed the identical `-0.00000050`, so the output would have looked
  perfectly conserved even if it were not. `E_total` now visibly oscillates
  within a bounded window, which is the symplectic signature; a monotone walk
  would indicate a broken integrator. Separation stays fixed-point. README
  sample output and both template expected-result comments were regenerated.
- Documentation corrected where it contradicted the code (#11). `docs/01` no
  longer gates graphics, the package manager, or the CMake layout on M5, which
  shipped. `malloy_time` is documented as currently linked by nothing but its
  own test, and removed from the dependency chain it was never part of;
  adopting `FixedStep` in `NBodyWorld` is left as a design change for its own
  milestone rather than papered over. ADRs 0002 and 0003 are restated against
  the milestone that owns them instead of expiring at M5. The `docs/00` read
  order includes `docs/09` and `docs/10`. The `docs/03` app boundary records
  that the app reads a scenario path from argv. The `type nbody` snippets in
  `CLAUDE.md` and ADR 0006 are labelled as planned and not parsed today.
- Removed every em dash (U+2014) from tracked content (#1). Nineteen were
  heading separators, where a hyphen reads correctly; one was prose in
  `sim_core.hpp`, where a colon does.
- Coincident bodies with `softening == 0` no longer produce NaN (#2). The
  inverse-cube law is undefined at zero separation: `1/sqrt(0)` is `+inf`, and
  `inf` times a delta that is exactly zero is NaN. `compute_accelerations` now
  skips such a pair, which is also the correct answer when `g == 0`. Both
  preconditions passed validation before, and `softening` defaults to 0 in the
  scenario format, so any scenario omitting that line was exposed.
- `total_potential_energy` carries the matching guard, so force and energy stay
  consistent as `docs/04` requires. Verified numerically: the central-difference
  gradient of the potential still matches the acceleration.
- `specific_orbital_energy` no longer evaluates 0/0 when `g == 0` and the bodies
  coincide. Its header now states that it is the unsoftened Kepler energy and is
  therefore not the quantity the softened integrator conserves.
- `-ffp-contract=off` is now set for GCC and Clang. The MSVC branch has always
  set `/fp:precise`, but the other branch set no floating-point flag at all, and
  both compilers default to `-ffp-contract=fast`, which fuses `a*b+c` into an
  FMA and silently changes results. `docs/04` forbids fast-math, so the policy
  was being enforced on one compiler only.
- `docs/05` and ADR 0006 claimed per-module test executables catch dependency
  leaks. They catch LINK-time leaks only: every module puts the whole `include/`
  tree on its consumers' include path, so using another module's header without
  linking it still compiles. Both documents now say so.
- The M10 changelog recorded the "resolve each pair twice" mutation as an
  equivalent mutant on the strength of reasoning. Measuring it disproved that,
  and the M10 entry has been corrected.

- Three stale milestone claims corrected: `README.md` and
  `docs/07_POST_M5_ROADMAP.md` both still said M1-M8 were the completed set, and
  `docs/08_AI_HANDOFF_PROMPT.md` said M1-M11 and omitted ballistics. A handoff
  prompt that understates what exists is worse than no prompt.
- `docs/07_POST_M5_ROADMAP.md` said M1-M12 were the completed set, two
  milestones stale. This is the second time that line has gone stale: it was
  corrected in the pre-M13 audit and drifted again through M13 and M14. It is a
  hand-maintained count with nothing guarding it.
- The `restitution` scenario key wrote to both `particle_settings.restitution`
  and `rigid_restitution` regardless of the declared type, so a rigid scenario
  silently carried a particle setting it never reads. It now writes only the
  field its own domain uses. Harmless before, but it read as a mistake to
  anyone inspecting a parsed scenario.
### Removed

### Tests

- Closed four gaps in `malloy_nbody_tests` where a plausible physics regression
  would have shipped undetected (#8):
  - an exact single-step assertion that distinguishes semi-implicit from
    explicit Euler, which the previous tolerance-based orbit tests could not;
  - exact acceleration magnitudes, pinning both the `G * m / r^3` law and that
    softening enters the denominator squared. The existing force-symmetry check
    survived a dropped `G`, a wrong inverse power, and a sign flip;
  - an angular-momentum case where `position.y * velocity.x` is nonzero. Every
    prior case left that term at zero, so half the formula was never exercised;
  - direct tests of `Body2D::is_valid` and `NBodySettings::is_valid` for
    infinite and NaN mass, G, and softening. Because `inf >= 0` is true, the
    `is_finite` clauses were dead.
- Regression tests for the coincident-body guard, including `g == 0`.
- Regression tests for every fix above: post-step validation and rollback,
  negative and zero run lengths, trailing tokens on each directive type, a
  stream that goes bad, an infinite viewport, and `fit_viewport` overflow.
- Every shipped scenario template is now parsed, validated, and stepped by
  `malloy_scenario_tests` (#12), and `parse_scenario_file` has coverage for the
  documented missing-file behavior. The templates were previously the
  least-tested files in the repository. Confirmed live by breaking a template
  and observing the test fail.
- Every new assertion was confirmed by mutation testing: eight broken
  implementations (explicit Euler, dropped G, inverse-square, unsquared
  softening, deleted angular-momentum term, both removed `is_finite` clauses,
  and a removed coincident guard) each make the suite fail.
- Closed the `malloy_math` and `malloy_time` coverage gaps found during the M8
  review and never filed: `distance` and `distance_squared` were only tested
  against the origin, where `a - b` and `a + b` are identical; `dot` was tested
  only as `dot(a, a)` and on a perpendicular pair; `approx_equal(Vec2)` never
  had x as the sole difference, so a y-only implementation passed everything;
  the `<=` boundary was untested in both overloads; `FixedStep::elapsed_time`'s
  no-drift guarantee was untested because `dt = 0.25` over four ticks is
  bit-identical either way; and negative infinity was untested in
  `FixedStep::create`.
- `elapsed_time()` on both worlds, including that an unusable `dt` leaves it at
  zero rather than reporting a bogus time.
- `docs/05` records the rule that produced both of the coverage gaps above:
  prefer asymmetric test configurations, because a symmetric setup cancels the
  very errors it is meant to catch.
- Verified by mutation testing: six broken implementations (a+b in distance,
  y-only vector equality, a sign-flipped dot term, a strict `<` boundary, and
  accumulated elapsed time in both `FixedStep` and the worlds) each fail.

- The `simulation_settings()`, `nbody_settings()` and `particle_settings()`
  accessors were public API with no test at all. Now covered on all three
  worlds, with every field a distinct value so a getter returning the wrong
  member shows, and confirmed by a mutation that makes one return a default.
- The scenario tests enumerate `scenarios/` with `std::filesystem` instead of a
  hardcoded list. The list happened to be in sync, but the structure was the
  risk: a template added without editing the test file would have been silently
  untested, quietly breaking rule 16. Verified by dropping a broken template
  into the directory and watching it fail with no test edit.
- Rule 16's other half is now enforced too. Every template must contain a
  documented expected result, checked by reading the file rather than trusted to
  review. Verified by adding a template with no `# Expected` block and watching
  it fail.
### Architecture Notes

- The all-in-one goal raises rather than retires the engine-kernel risk named
  in `docs/01`. ADR 0006 is the standing answer: adding a domain must leave
  `malloy_sim_core` unchanged.
- The charter amendment changed no code. `malloy_sim_core` still contains
  exactly three types and `NBodyWorld` is still concrete.
- The #2 fix chooses to skip a degenerate pair rather than fail the step. That
  keeps the simulation running and matches the documented role of softening,
  but it does mean a modelling mistake stays silent. Reporting non-finite state
  loudly is tracked separately (#3).

- Immovable bodies with a velocity are now documented and tested as KINEMATIC
  bodies: moving platforms that push everything and are pushed by nothing.
  Gravity does not accelerate one, no impulse can slow it, and it carries no
  momentum in the diagnostics, so it acts on the world without being part of
  it. Nothing specified this in either direction, so adding a static skip to
  the pose loop passed the suite just as well. Behaviour is unchanged; the
  contract is now written down in the step description and pinned by a test.

### Fixed

- `RigidBody2D::is_static()` was an OR over two independently inverted
  quantities, so a body with finite mass and infinite inertia reported itself
  static while `inverse_mass()` remained non-zero. Contacts moved it and the
  pose loop integrated it, while gravity and all four diagnostics skipped it
  entirely. The momentum handed to such a body vanished from the report, which
  silently falsified the exact linear-momentum conservation that
  `rigid_world.hpp` claims for every contact.

  Infinity is now per quantity throughout, which is what the M14 note already
  described: infinite mass alone is a body that can spin but not translate,
  infinite inertia alone one that can translate but not spin, and `is_static()`
  is an AND meaning immovable in both senses. `has_infinite_mass()` and
  `has_infinite_inertia()` are the questions the consumers now ask. Gravity
  tests the mass, so a body that merely cannot spin still falls. Angular
  momentum and kinetic energy guard their translational and rotational terms
  separately, so the real half of a half-infinite body is reported and only the
  infinite half is dropped.

  BREAKING for anyone relying on the old meaning: `is_static()` now returns
  false for a half-infinite body, and the M14 assertion that pinned the OR
  behaviour changed with it, deliberately and with the reason recorded beside
  it.

  Found by an audit for assertions that cannot fail, and confirmed the same way
  as the rest: BOTH directions of the inconsistency escaped the suite, so the
  tests specified neither semantics. Six mutations now cover it, including each
  diagnostic reverting to the blanket check, and all six are caught. One of them
  is caught by the NaN-rejecting macro fixed earlier in this entry, because
  reverting the momentum guard lets `inf * 0` reach the assertion.

  Also newly tested: two bodies of infinite mass and finite inertia are no
  longer short-circuited by the static early-out, so they reach the impulse
  code with an effective mass of exactly zero. The existing guard returns
  rather than dividing, but nothing had exercised that path.

- Scenario templates are now run for their FULL documented number of steps by
  the test suite, not one step. A single step cannot tell a template that runs
  from one that diverges on step 900, and `step()` reports `InvalidState` as
  soon as any body stops being finite, so running to the end is also the NaN
  check. Costs about 0.2 seconds across all eight in a Debug build.

  Verified by inverting the sign of the rigid positional correction, so contacts
  push bodies together instead of apart: the template run fails, where a
  single-step check passed. Comparing the documented FIGURES against a run is a
  separate and larger job, filed as issue #14.

### Fixed

- Documentation claims contradicted by the code, all confirmed against the
  source rather than by review:
  - README.md listed "rigid bodies" and "rigid-body contact response" under
    **Out of scope (gated)**, a section headed "never added speculatively",
    while the same file's milestone table marks both Done. They shipped in M11
    and M14. Replaced with what is genuinely still out of scope: oriented-box
    contacts and SAT, and friction, since every contact in the project is
    normal-only and bodies therefore slide forever.
  - docs/00_START_HERE.md said the app "runs all three domains" and named
    three, omitting springs. It contradicted its own line 44. There are four.
  - docs/07_POST_M5_ROADMAP.md still headed "M1-M14 are complete" while its own
    Complete block listed M15 as done.
  - docs/07 numbered its unscheduled candidates M14 through M18, colliding with
    the real M14 and M15. Those blocks are now unnumbered, because a number
    assigned before the work starts is a number that collides with whatever
    actually ships.
  - docs/03_MODULE_BOUNDARIES.md and the matching comment in scenario.hpp both
    said semantic validation "stays in NBodyWorld". Since M10 to M13 there are
    four domains, each with its own validate().
  - ADR 0007 said M11 "has not started" with no date on the claim, unlike ADR
    0002 which dates the identical kind of statement.
  - CMakeLists.txt still described the project as "a simulation-first C++20
    engine project" although the CHANGELOG records that identity being amended.
  - The parse error for a bare `type` key named two of the four accepted
    domains.

### Added

- A milestone-status guard in the scenario tests. The "M1-M<n> complete" line
  has gone stale three times: corrected once in the pre-M13 audit, again
  through M13 and M14, and again through M15. Correcting it a fourth time would
  only reset the clock, so it is now derived. CHANGELOG.md is the source of
  truth, since a milestone is complete exactly when it has an entry, and every
  such claim across CLAUDE.md, README.md and docs 00, 07 and 08 is checked
  against it. M1-M5 is exempt, being the locked original roadmap and a fixed
  historical range. A document that stops stating the range at all also fails,
  so the check cannot go vacuous.

  Verified three ways: a doc left at the old number fails, a doc that drops the
  claim fails, and adding a new milestone entry without updating the docs fails.

### Fixed

- Six coverage gaps found by auditing the test suite for assertions that cannot
  fail. Each was confirmed by applying the mutation and watching the whole suite
  stay green, then confirmed closed by watching the new assertion catch it.

  - The spring force kernel was only ever tested with a horizontal spring. Every
    assertion that depended on the value or direction of a spring force used
    endpoints like (0,0) and (3,0), so replacing `dot(delta, delta)` with
    `delta.x * delta.x` passed the entire suite. The two genuinely 2D tests
    could not see it: momentum conservation is structural, since the code writes
    `forces[a] += force; forces[b] -= force;`, and the determinism test compares
    two worlds carrying the same defect. Under that mistake every VERTICAL
    spring would hit the coincident-endpoint guard and produce exactly zero
    force forever. Now covered by an off-axis, off-origin spring with an exact
    3-4-5 separation, and by a purely vertical one.
  - Wall restitution was unpinned on the left and top walls. The four-wall table
    ran at restitution 1, where the multiplier is a no-op, so deleting
    `* restitution` from either branch changed nothing. Only the right wall was
    ever checked at a value other than 1. Now all four run at 0.4, each with a
    different tangential speed so a swapped component shows as well.
  - The softening term in the N-body POTENTIAL energy was never pinned, though
    the force side was. Every call used either softening 0 or a softening so
    much smaller than the separation that dropping it moved the result by about
    3e-7 under tolerances of 0.02. Now checked with softening comparable to the
    separation, where the answer is exactly 5 rather than 3.
  - Two of the four circle-in-box faces, left and top, were never reached with a
    distinguishing configuration, so their normals were unconstrained.
  - Box against box picks a sign from the relative centres, and every existing
    case put the second box to the +x or -y of the first, leaving two of the
    four sign branches unasserted.
  - `MALLOY_CHECK_TRUE(grid.size() > 0)` in the ASCII tests could not fail:
    `render` always emits a border. Replaced with the exact frame geometry.

- `fit_viewport`'s header contract omitted its overflow fallback. Points near
  the limits of double make the extent overflow to infinity even though every
  input is finite, and the function abandons the fit and returns the default
  box. The consequence was undocumented and untested: that box does NOT contain
  the points it was built from, so they are not drawn at all. Both are now
  stated in the header and pinned by the test, which previously asserted only
  that the viewport was finite.

## [M41] - 2026-10-12  (real-time 3D rendering)

### Added

- **`malloy_viewer`, a real-time 3D viewer** (issue #80, ADR 0012). It draws
  the five 3D scenario types in a window and refuses 2D ones, pointing to the
  terminal app.
  - **The run:** it stops at the scenario's `steps` and holds the last frame;
    R restarts by rebuilding the world from the parsed scenario.
  - **Controls:** pause, single step, speed, orbit, pan, zoom, refit and
    auto-fit, plus a one-line HUD.
  - **Flags:**
    - `--headless` runs the same loop on a synthetic clock and prints the
      terminal app's report lines;
    - `--self-test` draws and checks pixels;
    - `--frame-time`, `--stop-at`, `--frames` and `--paused`.
  - **Threading:** one thread. The world is touched only through `step()`,
    between frames.
- **raylib 6.0, the project's first third-party dependency.** It is used by the
  viewer only.
  - **Source:** fetched with `FetchContent` from its release archive and
    checked against the SHA-256
    `2b3ee1e2120c7a0796b33062c7e9a694dd8a8caa56a96319ac8c8ecf54a90d0b`.
  - **Verification:** that value was checked by hand against the independently
    published Conan and vcpkg values, and the archive holds the tag's commit
    `dbc56a87`.
  - **Isolation:** SYSTEM and EXCLUDE_FROM_ALL, so its warnings never reach
    `/W4 /WX`.
  - **Build settings:** static, no audio, Control Flow Guard added.
  - **The option:** `MALLOY_BUILD_VIEWER` is OFF in `CMakeLists.txt` and ON in
    the presets. A plain configure, the fuzz build and library consumers fetch
    nothing.
- **The run layer** in `malloy_scenario` (`include/malloy/scenario/run.hpp`).
  It holds, per scenario type:
  - `make_<type>_world(const Scenario&)`;
  - a plain readout struct and `readout()`;
  - `report_line()`, the exact line the terminal app prints.

  Both front ends use it, each with its own switch (ADR 0006): no base class,
  no variant, no registry. The terminal app now calls it, and its output is
  byte-identical for every template and edge case.
- **`malloy_view3d`, the pure 3D render model.** It turns a 3D world's state
  into final world-space primitives and triangle meshes, fits a camera
  (grow-only), and paces fixed steps against a wall clock. It has no graphics
  dependency and is tested by a new `malloy_view3d_tests`, which brings the
  test executables to 15.
- **CI:** a Linux job (ubuntu-26.04, clang 21) builds everything, tests
  included, with `-Werror`. It runs every CTest test, then the viewer's pixel
  self-test for one template of each 3D type under Xvfb and Mesa. The Windows
  jobs build the viewer and run its headless checks.

### Changed

- **The layering test.**
  - Libraries are read from `add_library`. A library may link only `malloy::`
    targets, and may include only `<malloy/...>` and standard headers.
  - No library includes a graphics header.
  - No domain links or includes the run layer or the render model.
  - Every library sits on a layer and links only lower ones.
- **The rigid tests** lost two unused lambdas, so clang `-Werror` builds them.
  The pushed baseline failed that build; CI never compiled the tests with
  clang.

### Invariants and checks

- **CTest runs 46 tests:** 15 executables, sixteen terminal-app checks, and
  fifteen viewer checks.
- **The viewer checks, all without a window:** refusals, flags, pacing, a path
  outside the ANSI code page, and the headless report lines for one template
  of each 3D type. Those lines equal the terminal app's byte for byte at 1/20,
  1/60 and 1/144 s frames.
- **Wider identity:** all 15 3D templates are identical to the terminal app at
  five frame times.
- **`malloy_view3d_tests`:**
  - exact box corners for a dyadic rotation;
  - rotation against an independent matrix;
  - outward counter-clockwise winding and closed meshes;
  - camera fit tightness to 1e-12 with every subject inside a derived NDC
    bound;
  - pacing over arbitrary frame partitions;
  - every 3D template framed at every step;
  - a lock-step twin that never builds frames staying bit-identical, which
    proves building frames never changes a world.
- **The pixel self-test passes on all 15 3D templates** on a real GPU, with
  the restart picture identical.

### Mutation testing

- **The render model:** 47 mutations, all caught.
- **The run layer:** 16 of 16 caught. One equivalent mutant (an addition
  reordered) is invisible at the printed precision.
- **The layering test:** 18 of 18 violations refused, against 1 for the old
  test.
- **The viewer's app checks:** 11 of 12 caught. The survivor, extra steps
  absorbed by the absolute-clock pacer, is equivalent.
- **The pixel self-test:** it catches radians passed for degrees, y up, rows
  read bottom-up, a mirrored x, an eye not relative to the target, and an
  inverted aspect. It cannot see a reversed sphere winding (the silhouette is
  unchanged), which the mesh tests catch.

### Not verified at release

- **The Linux CI job** (raylib with GLFW-X11 under clang 21, the apt list, an
  OpenGL 3.3 context under Xvfb and Mesa, and the self-test there) runs for
  the first time on push.
- **Interactive keyboard and mouse controls** were checked only through their
  headless equivalents and window snapshots.

### Verified after merge (2026-10-12)

- **CI.** The Linux job ran for the first time on pull request #87 and passed,
  and all four jobs passed again on `main` after the merge (`2910de8`):
  - Windows MSVC Debug and Release, 46/46 tests each;
  - Linux clang 21, building everything, raylib included, under `-Werror`
    with no warnings, 46/46 tests, and the pixel self-test passing for five
    templates under Xvfb and Mesa;
  - the fuzz smoke run, clean.
- **Hardware for the manual and pixel checks:** an NVIDIA GeForce RTX 5070,
  driver 617.14 (32.0.16.1714), on Windows 11 Home 10.0.26300, with two
  1920x1080 displays: one at 100% (240 Hz) and one at 150% (60 Hz).
- **Manual checks**, on box_stack, magnetic_helix, inclined_orbits and
  rolling_sphere:
  - at 100%: every key and mouse control, Alt-Tab pacing, stopping at
    `steps`, and exit by Esc or the close button with code 0;
  - at 150%: sharp rendering and correct proportions narrow, wide and
    maximized; moves between the two displays kept the state and framing;
    orbit and zoom behave as at 100%;
  - the owner confirmed pan, at 100% and at 150%, and held-key repeat on a
    physical mouse and keyboard.
- **Cosmetic limitations found:**
  - The viewer opens at 1280x720 actual pixels at any scale (raylib's HiDPI
    mode is off), so it looks small at 150%; it can be resized and maximized.
  - The HUD is drawn at a fixed 20 pixels and is cut off below about 820
    pixels of window width.
  - Seen from below, the ground's underside is very dark, and a resting box's
    bottom face shows through it with z-fighting stripes.
  - rolling_sphere ends small under grow-only auto-fit; F refits it.
- **Unexplained, not reproduced:** once, after the window moved to the 150%
  display, auto-fit was off and the camera had zoomed out with no camera input
  from the tester. Four later controlled moves did not repeat it. A wheel
  event reaching the window from outside is the likely cause, unconfirmed.
- **Binary distribution:** distributing a viewer binary requires a review of
  the licence notices for raylib and the components it bundles (no notices
  file exists yet). Building from source needs none, so this does not affect
  the source tree.

### Docs

- **ADR 0012:** the 3D viewer is a separate front end over shared, pure
  layers. ADR 0002 is superseded in part, with terminal-first kept as the
  build order.
- **CLAUDE.md:** rules 2, 6 and 14 and the identity and direction text now
  describe the viewer.
- **README, docs/00, 03, 05, 06, 07, 08 and 09:** updated to M41.

## [M40] - 2026-10-12  (a per-point iterative contact solver)

### Added

- **A per-point iterative contact solver in both rigid worlds** (issue #73,
  ADR 0011). Every manifold point is solved by sequential impulses: the normal
  impulse accumulated and kept at 0 or above, the friction impulse accumulated
  and kept within friction times that point's accumulated normal impulse.
  - **The step order changes.**
    - Contacts are detected at the start-of-step poses, with a speculative
      margin of 1e-4 of the smaller body's size.
    - An impact phase gives restitution, only to points approaching faster
      than 4 dt (|g| + |F| / m_min) at the middle of the step.
    - The forcing is unchanged.
    - A rest phase is warm-started from the last step's impulses.
    - Positions are integrated from the solved velocities.
    - A nonlinear Gauss-Seidel projection removes the remaining penetration
      without touching the velocities or the world angular momentum.
  - **Iteration** stops at a tolerance (1e-8 of the velocity scale at rest,
    1e-12 for an impact) or at 100 sweeps. The state decides the count, so a run
    repeats exactly.
  - **The warm-start impulses are world state:** read-only through
    `warm_contacts()`, snapshotted with the bodies, and restored by a
    rolled-back step.
  - **3D friction** is projected onto its disc in the tangent effective-mass
    metric, Coulomb's maximum-dissipation law, so a box sliding diagonally
    keeps its direction.
  - **Code shape:** every parameter is a named constant with its derivation, and
    no scenario key or settings field was added. The contact points are plain
    structs local to each world's source file: no Constraint type, no solver
    interface, and `malloy_sim_core` unchanged.
- **Margin-aware contact queries** in `malloy_collide`. Each query gains an
  overload that keeps points within a gap. The plain queries are bit-identical,
  tested on 4000 random cases.
- **The 3D box-box face preference.** The separating-axis test prefers a face
  axis over an edge axis within 5 per cent.
  - **Proof:** a randomized test of 100,000 configurations at scales from 1e-6
    to 1e6, half of them near-flat stacks, found every point inside both boxes
    to rounding. That proof is what removed an earlier version in issue #22.
  - **Effect:** a twisted five-box stack drifts 0.09 mm in 10 s with it, and
    4.5 mm without.
- **The `box_stack.scn` (rigid3d) and `box_stack2d.scn` (rigid) templates:**
  three staggered boxes of different sizes and masses that stand. Thirty-three
  templates now.
- **An acceptance block in the rigid tests** of 167 criteria (AC-1 to AC-17, 2D
  and 3D), each tolerance derived from the solver's documented constants. It
  covers:
  - rest after a tilted landing;
  - no energy gain at restitution 0 or 1;
  - per-step dissipation;
  - a complementarity certificate;
  - restitution per point;
  - symmetric drops;
  - near-flat landings;
  - stacks, and mass ratios;
  - slope holding and Coulomb sliding;
  - momentum;
  - determinism and the documented order;
  - rollback of the warm-start cache;
  - projection by positions alone.

### Fixed

- **Issue #41:** a box that lands tilted now comes to rest. Late kinetic energy
  falls from 5.6e-5 J to about 1e-20 J, in 2D and 3D.
- **Issue #83:** at restitution 1, a nudged box no longer gains energy without
  bound. It was 442 times its start in 3D; it now stays within the one-step lift
  bound and comes to rest.
- **Issue #44:** static friction holds. A box inside the friction cone on a 20
  degree slope moves at most 2.6e-11 m in 10 s, against 0.072 m before.
- **The micro-bounce is gone.** A resting box has zero velocity: box_drop's |p|
  was 2.67e-3 and is now 0.
- **Issue #84:** the fuzzers' copies of the work formula are replaced by
  `step_work`, which `malloy_scenario` now exports.

### Changed

- **The work budget** charges every rigid pair and plane test at its measured
  worst case under the solver: every point solved at the 100-sweep cap, in both
  phases when restitution is above 0.
  - In 3D: box-box 45860, box-plane 45600, box-sphere 5755, sphere pair and
    sphere-plane 2695. In 2D: box-box 2835, box-ground 5575, disc pair 1410,
    disc-ground 1395.
  - Each is halved, roughly, at restitution 0. A body costs 15 units a step in
    3D and 10 in 2D.
  - This makes the budget, not memory, the limit on large rigid scenes. A
    follow-up proposes a broadphase and a runtime contact-work budget (#85).
- **A new parser cap: at most 2000000 potential contact points.** It is derived
  from the solver's structures (1 KiB per point at its peak, against a 2 GiB
  ceiling), counted as each line is read, and refused on the line that crosses
  it.
- **Template checks that moved were re-pinned,** on exact laws where one exists:
  - `flat_ground` momentum_x is now exactly m g sin cos t, 4.7088;
  - `rolling_and_slipping` momentum_x is exactly 34/3 and its energy 56.93;
  - `dropped_bodies` pins derivable early checks instead of a chaotic late
    energy;
  - `box_drop` and `box_drop2d` pin exact rest.
  - Every contact-free template is bit-identical.

### Invariants

**Existing tests re-derived:**
- the rigid tests that pinned the single-contact reduction were re-derived from
  the per-point solution, never loosened without a derivation;
- the collide tests cover the margin queries (bit-identical at margin 0) and the
  face preference's containment.

**Templates:** all 33 run identically in Debug and Release, and each documented
expected output matches a real run.

### Mutation testing

The solver, its tests and the templates were mutation-tested from three sides.
- **The solver:** 9 mutations on its own, all caught by the rigid tests.
- **The acceptance block:** 25 against the real solver. 24 were caught; the one
  survivor, checking the residual after a sweep instead of before, only costs a
  sweep and changes no observable state.
- **The parser and fuzzers:** 39 parser mutations, all caught, and 5 of 6
  fuzzer mutations trapped on seeds (the sixth is caught by the budget tests).

Among the mutations caught:
- one sweep;
- impulses not accumulated, or not clamped;
- friction clamped to this sweep's change;
- restitution applied in the rest phase;
- the projection off, or writing velocity;
- no warm start;
- the cache not rolled back;
- radial friction;
- no margin;
- no threshold;
- the body-frame spin kept through a turn;
- every budget weight and the cap.

### Docs

- **ADR 0011:** contacts are solved per point, iteratively, inside each rigid
  world.
- **CLAUDE.md rules 4 to 6:** the per-point solver and the accumulated friction
  are recorded.
- **docs/04:** the contact conventions are rewritten (no more single pass and no
  micro-bounce).
- **docs/03, docs/07, docs/00 and docs/08, and the README:** updated to M40; the
  solver comes off the candidate lists.

## [M39] - 2026-10-10  (thermal walls: heat flow through a gas)

### Added

- **Thermal walls in both particle worlds.**
  - A wall at a temperature `T_w > 0` re-emits each particle it meets from the
    flux of a Maxwell-Boltzmann gas at `T_w` leaving it: a flux-weighted
    (Rayleigh) normal speed, and Gaussian tangential components of variance
    `T_w / m`. Restitution and friction do not apply there.
  - Settings: `WallTemperature2D` / `WallTemperature3D` in the particle
    settings. 0 is the ordinary specular wall.
- **The project's first random numbers.** `particles::SplitMix64`
  (`splitmix64.hpp`) is header-only and fully specified. Each world has one
  stream, seeded from a new `seed` setting, readable as `random_state()`, and
  restored by a rolled-back step. A thermal bounce takes exactly three draws, in
  a fixed order; nothing else draws. ADR 0010 records the rules.
- **The samplers.** `emission_normal_speed` and `emission_tangent` in
  `thermo.hpp`. Their uniform deviates are strictly inside (0, 1), so no
  logarithm is ever infinite.
- **A per-wall heat tally**, `WallHeat2D` / `WallHeat3D` (`wall_heat()`): the
  kinetic energy each thermal wall gives the gas, positive into it. At a thermal
  wall the impulse tally records the true normal momentum change,
  `m (|v_n,in| + v_n,out)`.
- **Scenario keys** for types particles and particles3d:
  - `wall_temperature <wall> <T>`: each wall may be named once, and an unknown
    name is echoed escaped.
  - `seed <n>`: plain decimal digits across the whole 64-bit range, parsed with
    `from_chars`, because `>>` reads "-1" as 2^64 - 1.
- **Check quantities and app output.**
  - Check quantities `heat_min_x` ... `heat_max_y`, with `heat_min_z` and
    `heat_max_z` in 3D.
  - App: a `Q <wall>` column for each thermal wall, and the seed in the run
    header when some wall is thermal.
- **The `thermal_relaxation` and `heat_conduction` templates.** Thirty templates
  now, across ten domains.
- ADR 0010: randomness is seeded and owned by its domain.

### Heat, and a gas that takes its walls' temperature

M38 read a box of particles as a gas. M39 lets its walls hold a temperature, so
heat can flow in and out. That needs randomness: a wall that emitted a fixed
pattern would impose the pattern, not a temperature.

**Measured before it was built.** The emission model, the sampling formulas and
the closed-form predictions came first, and every template tolerance was
measured with a prototype across 40 to 60 seeds before any code was written.
Once the code existed, every statistical check was run again on it across 1000
to 5000 seeds; that pass widened two heavy-tailed tolerances and recentred one
template check (below).

**No existing behaviour changed.** A box without a thermal wall never draws, and
all 28 earlier templates give byte-identical app output before and after M39,
exit codes included.

**Exact checks.**
- The generator matches known answers, which agree with an independent
  implementation (Java's `SplittableRandom`).
- With restitution 1, no friction and no gravity, the gas's kinetic energy
  changes by exactly the summed wall heat, to rounding.
- One bounce matches the public samplers drawn in the documented order, bit for
  bit, in 2D and 3D. Its impulse and heat are exactly `m (|v_in| + v_out)` and
  the change in kinetic energy.
- A rolled-back step (an emission whose `T/m` overflows) restores the stream,
  both tallies, the positions and the tick.

**Statistical checks**, each against a closed form or a measured ensemble:
- **Relaxation.** A gas relaxes to its walls' temperature, for any masses (the
  diffuse wall's stationary state is canonical at `T_w`).
- **Free-molecular heat flow.** Point particles between a hot and a cold wall
  carry heat at exactly the rate a renewal-reward argument gives:
  - 2.380990 per particle in 2D and 3.174654 in 3D, the fixed step's lag
    included;
  - the gas settles at `sqrt(T_h T_c)`.
- **Conduction.** The heat conducted through colliding disks matches an Enskog
  conductivity with diffuse-wall temperature jumps.
- **Tolerances** are derived (docs/05). They exclude the known wrong designs:
  - a half-Gaussian emitter, which leaves a colliding gas at `d/(d+1)` of
    `T_w` (and collisionless points in a 2D box at about half of it);
  - a wall that keeps the tangential velocity;
  - a sampler that forgot to divide by the mass.

### Invariants

The particle tests cover:
- **The generator:** known answers at compile time and at run time, deviates
  strictly inside (0, 1), and the draw-count identity.
- **The samplers' moments** over a million draws at `m != 1`.
- **Validation:** each wall's temperature checked on its own against NaN, an
  infinity and a negative; -0.0 is allowed as specular.
- **No draw and determinism:** no draw without a thermal wall, and different
  seeds then give bit-identical runs. The same seed repeats a run, a different
  one changes it, and the stream moves by a whole number of bounces.
- **The samplers' exact values** from a fixed seed, so a rewrite that keeps
  their distributions but changes their output (`log(1 - u)` for `log(u)`, the
  two deviates swapped) fails.
- **Single bounces:** the closed form in 2D (both signs, x and y walls) and 3D
  (an x wall and a z wall, tangents in ascending axis order). Restitution and
  friction leave a thermal bounce bit-identical.
- **Every wall at once:** one particle into each wall in the same step (four in
  2D, six in 3D, each wall at its own temperature), every velocity component,
  impulse and heat slot compared with the samplers drawn in particle order.
- **A corner:** a particle crossing a thermal x wall and a thermal y wall in one
  step meets the x wall first, and the y wall emits again only if the x wall's
  emission still points into it.
- **Rollback,** in 2D and 3D.
- **Conservation:** the energy identity in 2D and 3D, and the x-momentum
  balance against the x walls' impulse tallies.
- **Physics:** relaxation in 2D and 3D, and free-molecular heat flow in 2D and
  3D.

The parser tests cover:
- every wall name in 2D and 3D, and the seed at both ends of its range;
- the refusals: a sign, a fraction, an exponent, a hex prefix, an overflow, a
  trailing token, an unknown wall, a 3D wall in 2D, a duplicate wall, the
  wrong domain, and either key before a second `type` line;
- a negative temperature parsing and then being refused by `validate()`;
- the byte sweep from #28, extended to the two new places a token is echoed.

The templates pin the start exactly and the end within derived bands; the
conduction template's specular walls exchange exactly no heat.

### Calibration

Every statistical check was run on the real code across 1000 to 5000 seeds
other than its own. Each centre matched its derivation within statistics, and
the bookkeeping identities held to 2e-13 over 500 seeds. Three things changed:

- **Two time-averaged temperatures** (free-molecular flow, 2D and 3D) are
  heavy-tailed, so three standard deviations passed only 99.3 per cent of
  seeds. Their tolerances are now the measured 99.73 per cent quantiles, 0.19
  and 0.18, which still exclude the arithmetic and harmonic means.
- **The relaxation template's pressure** is centred on the measured ensemble
  mean, 2.56, instead of a model's 2.60: the cold start costs the time average
  6.6 per cent, more than the well-mixed heating model predicted. Started at the
  walls' temperature, the gas gives 2.744, which confirms the hard-disk value
  of 4 x 0.683 to 0.4 per cent.
- **The heavy-to-light energy ratios** in the relaxation tests are now a true
  three standard deviations of the 1000-seed spread (0.095 and 0.065).

Each template's own seed is typical: within 1.3 standard deviations of the
ensemble on every check.

### Mutation testing

Thirty-seven mutations, all caught, three of them at compile time by the
generator's `static_assert` known answers:
- **The generator:** a wrong shift in the mixer, 53 bits scaled as 52 (deviates
  up to 2), and no half-cell offset (a deviate of 0).
- **The samplers:** either one forgetting the mass, a half-circle angle, the two
  tangent deviates drawn in swapped order, cos and sin swapped, and `log(1 - u)`
  for `log(u)`. The last three keep every distribution exactly and change only
  the values, so only the golden-value test sees them.
- **The bounce:** the impulse missing the incoming speed (2D and 3D), the 2D
  tangent from the wrong deviate, the 3D second tangent repeating the first, the
  heat measured before the emission only, a 0 K wall treated as thermal (2D and
  3D), the 3D y-wall tangents in the wrong order, a heat landing in the wrong
  wall's slot (2D and 3D), and the y wall met before the x wall at a corner.
- **Validation, seeding and rollback:** a wall's temperature unchecked (2D and
  3D), an infinity let through, the seed ignored (2D and 3D), and a rolled-back
  step keeping the stream or the heat (2D and 3D).
- **The parser:** a partial seed token accepted, a 3D seed stored in the 2D
  settings, every wall sharing one duplicate bit, a wall parsed into the wrong
  slot, an unknown wall echoed unescaped, either key failing to commit the file
  to its domain, and the temperature read before the wall name is resolved.

### Docs

ADR 0010 records the randomness rules. docs/04 gains a thermal-walls section
(the emission law, the tallies, the generator, determinism, the two fixed-step
biases and how to choose `dt`); docs/05 adds that a random quantity's tolerance
comes from many seeds, never from the one a template ships with; docs/03 and
the scenario header document the new settings and keys; and the determinism
definition everywhere now includes the seed.

## [M38] - 2026-10-10  (a hard-disk gas: kinetic theory)

### Added

- A wall-impulse tally on both particle worlds: `WallImpulse2D` and
  `WallImpulse3D`, read through `wall_impulse()`. Each bounce adds its normal
  impulse, m (1 + e) times the incoming normal speed, to the wall it hit. Only
  the normal component counts (friction pushes along a wall, not into it), and a
  step rolled back for non-finite state rolls the tally back with it. Reading a
  bounce changes nothing, so every existing template runs bit-identically.
- `include/malloy/particles/thermo.hpp`: `temperature`, `speed_ratio`,
  `slow_fraction` and `pressure`, each with a 3D sibling, and `lattice_gas` /
  `lattice_gas3d`, a deterministic gas start with no random numbers (a grid,
  every speed equal, directions in exactly opposite pairs at successive golden
  angles, so the momentum is exactly zero).
- Scenario keys `lattice <nx> <ny> <mass> <radius> <speed>` (type particles) and
  `lattice3 <nx> <ny> <nz> ...` (type particles3d). The count is capped BEFORE
  anything is allocated, the grid is expanded only after the whole file is read
  (so `bounds` may come before or after it), at most one lattice is allowed, and
  a spacing below one diameter is refused.
- `# check` quantities `temperature`, `pressure`, `speed_ratio` and
  `slow_fraction` for particles and particles3d, and T and P columns on both
  particle runners in the app. A `step 0 pressure` check fails: no time has
  passed, so no pressure exists.
- The `hard_disk_gas` and `hard_sphere_gas` templates. Twenty-eight templates
  now, across ten domains.
- A distance early-out before a particle pair builds a contact. It is the same
  squared-distance test `collide::contact` makes first, so results are
  bit-identical (confirmed after 4000 chaotic steps), and it halves the Debug
  cost of a gas. Every pair is still visited: it is not a broadphase.

### A box of particles, read as a gas

M38 opens thermodynamics the way M12 added ballistics: as measurement on an
existing domain, not a new one. A `GasWorld` would have duplicated
`ParticleWorld`, and ADR 0008's trigger exists to catch exactly that; instead the
gas is `ParticleWorld`, its step is unchanged, and no `type` key, settings type
or test executable was added.

The numbers were fixed by a measurement spike before any template was written.
The pressure a gauge on the walls reads is the hard-gas equation of state at the
BULK density, and in a box of this size the walls matter as much as the
excluded area does: centres cannot come within r of a wall, the gas is denser
against the walls than in the bulk, and the walls feel force only where a
particle can touch them. With those corrections the 2D template is predicted at
0.683 (Henderson) and the 3D one at 0.246 (Carnahan-Starling); seven runs at
nearby timesteps gave 0.678 +- 0.003 and 0.248 +- 0.001. The ideal-gas values,
0.5 and 0.193, are far outside the derived tolerances, as is the naive
excluded-volume figure that ignores the walls. A denser 3D candidate was dropped
because the first-order wall correction underestimated it by 2 per cent.

Each template's tolerance is three standard deviations of the measured
run-to-run scatter plus a 2 per cent model budget, written beside the check.
docs/05 now states that policy: a statistical tolerance is derived, never fitted
to the run, and must exclude the obvious wrong answer. The end-of-run
`speed_ratio` turned out too noisy to check at these sizes (its scatter is heavy
tailed), so it is checked at step 0, where it is exactly 1, and relaxation is
checked through `slow_fraction` with a binomial tolerance.

### Invariants

The tests pin the statistics in closed form on hand-built lists with unequal
masses; pressure over the right perimeter or area with every wall distinct, and
empty at, before and at a non-finite time; each bounce tallied on its own wall
at restitution 0.5 with friction on, and a 3D corner hit tallied on three axes;
a point particle between two walls in closed form (dt = 1/64 makes every
position exact, so the max-x wall is hit at exactly steps 129 and 643, and the
clamp's lag gives the mean force m v^2 / (L + v dt)); exact momentum balance,
p(t) - p(0) equal to the wall tallies, in 2D and in 3D with gravity's M g t
added; the point-particle ideal-gas law P A = KE and P V = (2/3) KE inside a
bound the test computes from the run; equipartition from an all-x start
(KE_x / KE from 0.96 to 0.496, within a Beta 3-sigma of a half) and across a
mass 1 / mass 4 mixture (heavy to light from 4 to 1.003); pressure stable when
dt is halved; the tally restored by a rolled-back step; an empty world; and the
lattice builder's layout, exact opposite pairs, exact zero momentum, documented
directions and isotropy. The parser tests cover order independence, mixing with
explicit particles, every malformed form, the cap reported on the lattice line,
and spacing too tight on each axis alone.

### Mutation testing

Twenty-eight mutations, all caught: the tally on the wrong wall in 2D and 3D,
restitution dropped from the kick, the rollback not restoring the tally in
either world, the wrong dimension in temperature, the N factor dropped from
`speed_ratio`, ties counted as slow, a wall or half the perimeter dropped from
pressure, a pressure at time 0, the 3D wall area wrong, unpaired or per-particle
lattice directions, an off-centre grid, a skewed 3D height sequence, each
axis's spacing check skipped, the cap, the one-lattice rule, the domain gate and
the count floor disabled, radius used for diameter, and the early-out made
strict or given too short a reach. Three needed a second pass. One was skipped
by the harness (its search text matched twice). The 2D y-spacing check survived
because the crowded test was too tight on both axes at once, so the x check
alone refused it; the tests now use a single-axis case for every axis in both
dimensions. And the skewed 3D height sequence survived because the energy-share
test cannot see it: a mirrored pair makes any height sequence look isotropic,
so the documented directions are now pinned for the first pairs.

### Docs

docs/04 defines temperature, pressure, the ideal-gas limit and its error, the
wall corrections, and the two relaxation statistics; docs/05 adds the
statistical-check policy; ADR 0008 records why M38 added no integration path.
In passing: the scenario header now documents `friction` for both particle
types (accepted since M35, never listed), docs/03 no longer says the particle
domain is "not responsible for gravity" (it has had gravity since M12), and the
quoted app output in `particle_collision3d.scn` shows the new columns.

## [M37] - 2026-09-12  (a 2D box on a ground plane)

### Added

- `collide::overlaps(Obb2, Halfplane)` and `collide::contacts(Obb2, Halfplane)`
  (a manifold, plural), the 2D sibling of `Box3` against a plane (M30): the box
  corners that lie inside the solid, each a contact with the plane's own normal.
- Box-against-ground contact response in `RigidWorld`: a box body now rests on
  the `Halfplane` ground planes in `RigidSettings`. The corner manifold is
  reduced to a single contact at the centroid of the penetrating corners with
  the deepest penetration, exactly as M30 does in 3D, so a flat drop exerts no
  spurious torque.
- The `box_drop2d` template: a square dropped flat onto a floor, landing and
  staying flat. Twenty-six templates now, across ten domains.

### The box M36 built can now rest on the ground

M36 gave the 2D rigid domain a box collider and box-against-box collision, but a
box in a world with a ground plane fell straight through it: only the disc path
resolved against a `Halfplane`. This closes that gap the same way M30 did in 3D.
A box against a plane needs no separating-axis search, because the plane carries
its own normal; the four corners tested against it are the whole story, and the
up-to-two that touch at once form a manifold. Reducing that manifold to one
centroid contact is what keeps a flat, symmetric drop from spinning up out of
nothing: the centroid sits directly below the centre of mass, so the normal
impulse has no lever arm, while a corner or edge landing lands the centroid off
the centre of mass and tips as it should. A full per-corner manifold with an
iterative solver, which a resting stack needs, stays deferred (rule 12). Box
against a disc in 2D is still deferred, as box against sphere was after M33.

### Invariants

The geometry tests pin the manifold on a flat drop (two corners, each the right
depth, normal -plane.normal, and their x summing to zero so the centroid is under
the centre of mass), on a 45-degree corner landing (one contact), and on a sloped
plane whose normal has both components nonzero; `overlaps` agrees with a nonempty
manifold, and invalid inputs give an empty one. The dynamics tests hold the
headline: a flat drop keeps angular velocity and horizontal velocity at zero to
machine precision and settles at half a side height, a corner-first drop spins up
and comes to rest above the floor, a resting box stays put, and a body without a
box collider falls through while a box body is caught. The `box_drop2d` template
pins horizontal momentum and angular momentum at zero through the whole drop.

### Mutation testing

Six mutations, all caught: forcing a corner sign bit so the corners are wrong,
inverting the box/halfplane overlap test, keeping the free corners instead of the
penetrating ones, flipping the contact normal, giving the penetration the wrong
sign, and flipping the ground normal in the rigid box branch so the box would be
driven into the floor. No equivalents this time.

## [M36] - 2026-09-12  (2D oriented boxes)

### Added

- `collide::Obb2`, an oriented box in 2D (centre, half-widths, angle), and
  `collide::overlaps(Obb2, Obb2)` / `contact(Obb2, Obb2)`: the separating-axis
  test for two 2D boxes, the 2D sibling of the `Box3` pair. One shared min-axis
  predicate drives both, so they cannot disagree.
- A box collider on `RigidBody2D` (`half_extents`, the 2D sibling of
  `RigidBody3D`'s), and box-against-box contact response in `RigidWorld`: two box
  bodies resolve through the SAME impulse core the discs and ground planes use
  (ADR 0008).
- A `rigid_box` key for the `rigid` scenario type (mass, half-widths, pose,
  velocity, spin; the box inertia is computed, not typed), and the
  `box_collision2d` template: two squares colliding head-on and conserving
  momentum. Twenty-five templates now, across ten domains.

### The first non-disc collision in 2D

The 2D rigid domain has collided its bodies as discs since M11; every non-sphere
collision so far (M30, M33, M34) was in 3D. This gives 2D what 3D has. The SAT is
simpler in the plane: only four candidate axes, the two face normals of each box,
and no edge-edge case, because in 2D an edge's separating direction is already
one of those face normals (3D needs nine edge cross products on top of the six
faces). The axis of least overlap is the normal and its overlap the penetration;
the contact point sits on the deepest vertex of the other box. Two coincident
centres fall back to the least-combined-width axis with a fixed sign, the
analogue of the circle pair's +x.

Like the 3D box pair it reduces to a SINGLE contact point, so it is a bounce, not
a resting stack (rule 12 defers the manifold and iterative solver), and that
point sits on a face corner rather than the face centre, so even a head-on hit
imparts a little spin; total linear momentum stays exact and, at frictionless
restitution 1, so does total kinetic energy. A box against a disc, and a box
against a ground plane, are deferred, exactly as box against sphere was after
M33: they need their own closest-feature tests and are skipped for now.

### Invariants

The geometry tests pin the normal, penetration and contact point on a face of
each box (including the sign when the second box sits on the negative side), on
the exact touch, and on a tilted box placed along its own axis; `overlaps` and
`contact` are asserted to agree on every case. The dynamics tests hold total
linear momentum across a head-on collision at three restitutions, conserve total
kinetic energy at frictionless restitution 1 and lose it below, and confirm the
deferred box/disc mix and a non-touching pair both leave the bodies untouched.
The `box_collision2d` template pins momentum at +1 through the bounce and the
post-collision energy, so a regression to a fly-through would fail it.

### Mutation testing

Seven mutations, all caught: dropping a term from the 2D projected radius,
inverting the separating-axis guard, selecting the axis of greatest overlap,
disabling the a-to-b normal sign flip, taking the face contact on the wrong side,
adding the centre gap instead of subtracting it, and making `body_is_box2` always
false so the box wiring goes dead (caught by the dynamics tests, which then see
the boxes pass through). No equivalents this time.

## [M35] - 2026-09-12  (Coulomb friction for particles)

### Added

- A `friction` setting on `ParticleSettings` and `ParticleSettings3D`: Coulomb
  friction for every particle contact, both particle/particle and
  particle/wall. It is a tangential impulse clamped to `friction` times the
  normal impulse, the same clamp the rigid domain has used since M17, and it is
  consumed on the spot rather than stored, so no body type changes and no force
  accumulator is added (rule 5). It defaults to zero, and is the last field of
  each settings struct, so every scenario and test written before it existed
  behaves bit-for-bit as it did.
- A `friction` key for the `particles` and `particles3d` scenario types (it
  already existed for `rigid` and `rigid3d`).
- The `sliding_friction` template: a particle sliding across the floor under
  gravity, brought to rest by friction. Twenty-four templates now, across ten
  domains.

### The one gap the particle domain still had

Until now a particle contact only ever acted along the normal, so a particle
slid along a wall or across a pile of others forever: nothing removed its
tangential speed. Friction fills that. A particle carries no orientation, so
unlike the rigid domain (where the same tangential impulse has a lever arm and
spins a body up) this only damps the slide and imparts no spin. On a
particle/particle contact it is the tangential sibling of the normal impulse,
equal and opposite so momentum is still conserved; on a wall it damps the two
tangential axes of the immovable surface, clamped to `friction` times the normal
impulse the reflection implies, `(1 + restitution)` times the incoming normal
speed. The clamp is a floor at zero: friction removes the slide, it never
reverses it.

### Invariants

A particle/particle contact with friction still conserves total momentum
(friction is internal and equal-and-opposite), and strong friction drives the
tangential relative velocity to zero while a weak coefficient caps the tangential
impulse at the Coulomb cone and only reduces it. A wall contact keeps its normal
bounce untouched while the tangential speed is damped, fully removed when the
cone is slack and scaled toward zero (never past it) when the cone binds; in 3D
the two tangential axes are damped together. The shipped `sliding_friction`
template turns dry friction into a constant deceleration `friction * |gravity|`:
a particle pushed at 2 with friction 0.5 under gravity 10 loses horizontal
momentum linearly and stops in exactly 0.4 s, and its horizontal momentum, pinned
at the start and after it halts, is 2 then 0.

### Mutation testing

Six mutations, all caught: removing the particle/particle Coulomb clamp, flipping
the friction impulse's sign in 2D and in 3D, dropping the `min` in the wall damp
(2D and 3D) so a slack cone would overshoot and reverse the slide, and dropping
the friction bound from settings validation. Catching the two wall-damp mutants
needed a case whose cone exceeds the tangential speed, since below that threshold
the `min` and its removal agree; those cases were added.

## [M34] - 2026-09-12  (box against a sphere)

### Added

- `collide::overlaps(Box3, Sphere)` and `collide::contact(Box3, Sphere)`, plus
  the `Sphere`-first orderings, which negate the normal so both keep the
  a-toward-b convention. No separating axis is needed: the nearest point of the
  box to the sphere's centre is found by clamping that centre into the box's
  local frame, and the pair overlaps when it lies within `radius`.
- Box-against-sphere contact response in `rigid::Rigid3DWorld`: the mixed pair
  resolves through the SAME impulse core (ADR 0008) the sphere and box pairs use,
  with the branch flipping the contact normal when the box is body b.
- The `box_sphere_collision` template: a box and a sphere colliding head-on in
  free space and conserving momentum through the bounce. Twenty-three templates
  now, across ten domains.

### The last movable pair in 3D

M24 collided two spheres and M33 two boxes; a box against a sphere was the one
mix left, and this fills it, so any two 3D primitives now collide. It is the
simplest of the three geometrically: a plane needs no search because it carries
its own normal, two boxes need the fifteen-axis SAT, but a box and a sphere need
only the box's nearest point to the sphere centre (Ericson, Real-Time Collision
Detection, section 5.1.5). The normal runs from that point to the centre and the
penetration is `radius` minus their distance. The one degenerate case is a
sphere centre inside the box, where that direction vanishes: it falls back to
the least-penetrated face axis (its outward direction, ties broken by axis
order), the deterministic analogue of the sphere pair's fixed normal. Deciding
inside from outside is done by whether the centre lies within every slab, not by
a distance-to-zero test, so a grazing contact is never mistaken for the
degenerate one.

### Invariants

The geometry tests pin the normal, penetration and contact point on a box face,
edge and corner, on the exact touch, on a tilted box (placed along the box's own
axis, which would fail if the clamp used world axes), and on a sphere centre both
inside the box and at its exact centre; `overlaps` and `contact` agree on every
case, and the reversed order negates the normal. The dynamics tests hold total
linear momentum across a head-on collision at three restitutions, conserve total
kinetic energy at frictionless restitution 1 (the head-on contact makes no
torque, so no spin is imparted) and lose it below 1, and resolve the mix in both
argument orders with the exact post-collision velocities pinned.

### Mutation testing

Nine mutations, all caught: dropping the clamp that finds the nearest point,
inverting the overlap predicate, inverting the contact distance guard, flipping
the outside normal direction, pushing out the deepest face instead of the
shallowest, forcing the inside push sign positive, giving the outside
penetration the wrong sign, dropping the normal negation in the reversed order,
and dropping the box-is-b normal flip in the rigid branch (caught only after the
reversed-order dynamics test was tightened to pin the exact post-collision
velocities rather than merely that the body slowed, since a body that tunnels
through on a flipped normal still slows eventually).

## [M33] - 2026-09-12  (box against box)

### Added

- `collide::overlaps(Box3, Box3)` and `collide::contact(Box3, Box3)`: the
  separating-axis test (SAT) for two oriented boxes. Fifteen candidate axes are
  tested (the three face normals of each box and the nine pairwise edge cross
  products); the axis of least overlap is the contact normal and its overlap is
  the penetration. One shared predicate, `box_box_min_axis`, drives both the
  bool query and the contact, so they cannot disagree.
- Box-against-box contact response in `rigid::Rigid3DWorld`: two box bodies
  resolve through the SAME impulse core the spheres and the ground use
  (ADR 0008), with the SAT contact standing in for the sphere one.
- The `box_collision` template: two oriented boxes colliding head-on in free
  space and conserving total momentum through the bounce. Twenty-two templates
  now, across ten domains.

### The first box-against-box collision

Until now a box could rest and tumble on a ground plane (M30) but passed
straight through another box; the only movable-pair collision in 3D was sphere
against sphere (M24). A plane needs no axis search, because it supplies its own
normal; two oriented boxes do not, which is what the SAT provides. The contact
point is chosen from the winning axis: a face axis places it on the deepest
vertex of the opposing box, an edge-edge axis at the midpoint of the closest
approach of the two edges (Ericson, Real-Time Collision Detection, sections
4.4.1 and 5.1.9).

It is bounded on purpose. The pair reduces to a SINGLE contact point, not the
full manifold, so it is enough for a correct bounce but not for a resting stack:
that needs an iterative or manifold solver, which rule 12 keeps deferred (the
same boundary M30 drew for the box on the ground, and M17 for the 2D stack).
The single point sits on a face corner rather than the face centre, a documented
approximation, so even a head-on hit imparts a little spin; what stays exact is
total linear momentum (the impulse is equal and opposite) and, at frictionless
restitution 1, total kinetic energy. A box against a sphere is still deferred:
that mix needs its own closest-feature test and is skipped, as box against box
was before this milestone.

### Invariants

The geometry tests pin the normal and penetration on all three families of
winning axis (a face of each box and an edge-edge cross), against ground truth
computed independently over all fifteen axes; the edge case uses a normal that
is not a face normal of either box, so a faces-only test could not produce it.
`overlaps` and `contact` are asserted to agree on every case. The dynamics tests
hold total linear momentum exactly across a head-on collision at three
restitutions, conserve total kinetic energy at frictionless restitution 1 and
strictly lose it below 1, exercise the edge-edge contact through the solver, and
confirm the deferred box/sphere mix and a non-touching pair both leave the
bodies untouched.

### Mutation testing

Seven mutations, all caught: dropping a term from the projected radius,
inverting the separating-axis guard, selecting the axis of greatest overlap
instead of least, disabling the a-to-b normal sign flip, taking the face contact
on the wrong side, adding the centre gap instead of subtracting it, and making
the box-box branch never find a contact (a regression to the pre-M33 fly-through,
caught by both the dynamics tests and the `box_collision` template's pinned
post-collision energy). One mutant is documented rather than caught: removing the
near-parallel edge guard (`kParallelEpsSq`) survives, because an exactly-parallel
edge cross is the zero vector and normalising it yields NaN, which every `<`
comparison in the axis search rejects, so the degenerate axis is filtered out on
its own. The guard is a defensive measure for adversarial near-parallel inputs
the suite does not construct, not a correctness fork on well-conditioned ones.

## [M32] - 2026-09-12  (colliding particles in three dimensions)

### Added

- `particles::Particle3D`, `particles::ParticleSettings3D` and
  `particles::ParticleWorld3D`, the 3D sibling of the M10 particle domain:
  spheres that collide and are confined to a box, with the diagnostics
  `total_momentum3d`, `total_kinetic_energy3d`, `total_potential_energy3d`,
  `total_angular_momentum3d` and `total_energy3d`.
- `collide::Aabb3`, an axis-aligned 3D box, the walls the particles are confined
  to (the 3D sibling of `Aabb`).
- A `particles3d` scenario type (`particle3`, `bounds3`, and the shared
  `restitution` and `gravity3` keys) and the `particle_collision3d` template.
  Twenty-one templates now, across ten domains.

### The last domain to reach three dimensions

Every one of the five domains now has a 3D form; M32 lifts the last of them.
Particles collide as spheres, which is the geometry M22 and M24 already built,
so the contact response is the 2D one with a Vec3 normal: a positional
correction plus an equal-and-opposite impulse along the line of centres, which
imparts no spin (a particle has no orientation). Wall containment is a per-axis
clamp-and-reflect against an `Aabb3`, with a third axis added. Gravity and the
diagnostics lift the same way.

### Invariants

An elastic head-on collision conserves both total momentum (the impulse is equal
and opposite) and total kinetic energy (a perfect bounce loses none), and equal
masses swap velocities; an inelastic one keeps the momentum but sheds energy. A
particle confined to the box never escapes on any axis and, with elastic walls,
keeps its speed exactly. And a run confined to the z = 0 plane matches the 2D
`ParticleWorld` step for step, including gravity, walls and the divide-by-mass,
which ties the new world to the proven one. The shipped `particle_collision3d`
template sends two spheres head-on along the space diagonal and holds momentum
and energy through the bounce.

### Mutation testing

Twelve mutations, all caught: the collision impulse's equal-and-opposite split,
its restitution factor and closing-velocity guard, the wall clamp, the gravity
kick, the particle validation, the momentum, kinetic and potential diagnostics,
`Aabb3`'s min-less-than-max check, and the scenario loader's field order and
gravity routing.

## [M31] - 2026-09-11  (spring networks in three dimensions)

### Added

- `springs::SpringBody3D` and `springs::SpringWorld3D`, the 3D siblings of the
  M13 spring domain, with a Vec3 overload of `accumulate_spring_forces` and the
  diagnostics `total_momentum3d`, `total_kinetic_energy3d` and
  `total_elastic_energy3d`.
- A `springs3d` scenario type (`spring_body3` for a body; the existing `spring`
  key is reused) and the `spring_tetrahedron` template. Twenty templates now,
  across nine domains.

### The dimension is not a domain

`Spring` and `SpringNetwork` carry only body ids and the scalar rest length,
stiffness and damping, none of which has a dimension, so they are shared with
the 2D world UNCHANGED: M31 duplicates only the body and the force. Hooke's law
and the damper are the same in space as in the plane (the force acts along the
spring's axis, a Vec3 now), so the kernel, the symplectic integrator and the
per-spring stability bound are a direct Vec2-to-Vec3 lift. What it buys is
structures that deform in three dimensions: a chain, a cloth, a lattice.

### Invariants

Total momentum is conserved exactly, at any stiffness and any initial motion,
because every spring's endpoint forces are equal and opposite. Undamped, kinetic
plus elastic energy is conserved up to the symplectic drift; damping removes it
on purpose, which is testable. And a network confined to the z = 0 plane matches
the 2D `SpringWorld` step for step (including the damping term and the
divide-by-mass), which ties the new integrator to the proven one. The shipped
`spring_tetrahedron` template releases four masses on six stretched springs from
rest: it breathes in and out, its momentum stays exactly zero, and its energy
holds near the value the initial stretch stores.

### Mutation testing

Twelve mutations, all caught: the force's equal-and-opposite split, its
stiffness, extension, axis and damping terms, the divide-by-mass in the
integrator, the body validation (mass and squarable state), the momentum,
kinetic and elastic diagnostics, and the scenario loader routing a spring to the
wrong network.

## [M30] - 2026-09-11  (an oriented box on a ground plane)

### Added

- `collide::Box3`, an oriented box (centre, half-widths, orientation), with
  `overlaps(Box3, Plane3)` and `contacts(Box3, Plane3)`, the first contact query
  that returns a MANIFOLD (the list of the box's penetrating corners) rather
  than a single point.
- `rigid::RigidBody3D::half_extents`, a box collider: when set, the body
  collides as an oriented box against ground planes instead of as a sphere. Zero
  (the default) keeps the sphere behaviour, so every pre-M30 body is unchanged.
- A `rigid_box3d` scenario key, whose inertia is computed from the box and mass
  (M26) rather than typed in, and the `box_drop` template. Nineteen templates
  now, across eight domains.

### The first non-sphere 3D collision

Until now a 3D body only ever collided as a sphere, even though M25 to M27 could
compute the inertia of a box or an arbitrary mesh. M30 closes that loop for a box
against a plane. It needs no separating-axis search: a plane has one normal, so
the box is inside the solid exactly where its corners are, and the eight corners
tested against that normal are the whole story. Up to four touch at once (a flat
face), so the contact is a manifold.

That manifold is reduced to a SINGLE contact at the centroid of the penetrating
corners, resolved through the same impulse core the sphere uses. For a flat face
the centroid lies directly below the centre of mass, so the normal impulse
passes through it and makes no torque: a flat drop stays flat and its angular
momentum is conserved exactly, where a per-corner sequential solver would have
spun it up out of nothing. For a corner or edge landing the centroid is that
corner or edge, the correct lever arm, so the box tips and tumbles. A full
per-corner manifold with the iterative solver a stack needs is a later
milestone, the same boundary the 2D solver drew.

A box's inertia and its collision shape describe the one box, because
`rigid_box3d` computes the inertia from the geometry (M26). Box against box,
which needs a separating-axis test and an edge-edge case, is deferred; a box
collides with ground planes only.

### Invariants

A flat symmetric drop induces no spin and no horizontal drift, exactly, through
the whole bounce, and settles resting with the centre of mass at half a side
height. A corner-first landing does spin the box up and never sinks through the
floor. A box placed at rest stays put. The geometry is checked against closed
forms: an axis-aligned cube reports its four bottom corners at the right depth
(and their x*y products cancel, so all four sign combinations are present), and
a box tilted 45 degrees reports exactly the two corners that dip below, at
0.5*sqrt(2) - h.

### Mutation testing

Twelve mutations. Ten caught (one after tightening the corner test so a
collapsed corner set no longer passes): the corner enumeration, the penetration
depth and its sign, the contact normal in both the geometry and the resolution,
the deepest-penetration push-out, the box-collider validation, and the scenario
loader's density, half-extents and computed inertia. Two survive: reading a zero
half-extent as a box is a true equivalent (the resulting `Box3` is invalid and
yields no contact either way), and not averaging the manifold centroid is a
coverage gap, since it changes the lever arm only on an off-centre landing whose
exact spin the symmetric tests here do not pin.

## [M29] - 2026-09-11  (charged particles in three dimensions)

### Added

- `charges::ChargedParticle3D`, `charges::Charge3DSettings` and
  `charges::Charge3DWorld`, the 3D sibling of the M18 charges domain, with a full
  VECTOR magnetic field and helical motion, plus the diagnostics
  `total_momentum3d`, `total_kinetic_energy3d`, `total_potential_energy3d` and
  `total_energy3d`.
- A `charges3d` scenario type (keys `coulomb`, `efield3`, `bfield3`, `softening`,
  `charge3`) and the `magnetic_helix` template. Eighteen templates now ship
  across eight domains.

### The physics two dimensions could not express

M18's magnetic field was a scalar, out of the plane, and it turned a particle in
a flat circle. In three dimensions the field is a vector with a direction, and
q(v x B) turns only the velocity ACROSS the field, leaving the component ALONG
it untouched. So a particle circles across the field and drifts along it at
once: a helix. That combination has no 2D form, the same way M20's torque-free
tumbling did not.

The magnetic turn is still the exact rotation M18 insisted on, now about the
field DIRECTION rather than a fixed axis:
`rotate(from_axis_angle(B, -(q |B| / m) dt), v)`. A magnetic force does no work,
so this cannot change speed, and because it is a rotation about B it carries the
along-field component to the last bit. Applying it as a kick would inflate the
speed by sqrt(1 + (q |B| dt / m)^2) every step, exactly as in 2D. The electric
and Coulomb terms are the 2D ones with a third component.

### Invariants

The speed is preserved exactly under a magnetic field, even a tilted one and
even with a velocity component along it (a 3-4-5 velocity keeps |v| = 5 to every
digit); the energy is then purely kinetic and constant. The along-field velocity
is carried bit for bit (a rotation about z leaves z untouched), the drift half
of the helix. A full cyclotron period returns the velocity, and the turn's sense
and rate match the field. The electric field is a force per charge divided by
mass, so a heavier charge accelerates less and an opposite one the other way.
And a run confined to the z = 0 plane, with B along z, matches the 2D
`ChargeWorld` step for step, which ties the new integrator to the proven one.

### Mutation testing

Fourteen mutations, all caught: the magnetic angle's sign, its division by mass
and its factor of |B|, and the rotation axis; the pairwise force's
equal-and-opposite split, the electric field's division by mass, and the Coulomb
sign; the particle and settings validation; and the kinetic, momentum and
potential diagnostics.

## [M28] - 2026-09-11  (a constant applied force on a 3D body)

### Added

- A constant applied FORCE on `Rigid3DSettings`, in the world frame: the
  translational half of a wrench, where M21's torque is the rotational half.
- `rigid::total_force_potential3d`, the potential energy of that force,
  -(F . r) summed over bodies, so energy still balances when a force acts.

### The other half of the wrench

M21 put a torque on a 3D body; M28 puts a force. It enters the step as the
acceleration F/m it produces, in the same place gravity does (before the
position update, which keeps the world semi-implicit), but unlike gravity it
scales with 1/mass. That is the whole difference between a force and an
acceleration, and it is why the force reads the body's mass, now computed from
geometry (M25 to M27). It acts through the centre of mass, so on its own it
makes no torque: a centre-of-mass force has no lever arm.

Together the force and torque settings express any constant wrench at the centre
of mass, which is how an off-centre push is represented (a force plus the couple
r x F). So M28 needs no application point and no lever-arm machinery: the couple
is the torque that is already there.

It is a single constant SETTING applied as forcing, not the force accumulator
rule 5 defers. M28 is that rule's dedicated milestone for a translational force,
and it adds one force, not a pipeline that sums many; the rule now reads as a
ban on accumulators rather than on forces.

### Invariants

Newton's second law, discretely exact in momentum: a body from rest under a
constant force reaches velocity (F/m) t and momentum F t, because each step adds
the impulse F dt exactly. The force scales with mass, so two spheres of the same
size and different density gain the same momentum while the lighter goes faster,
in inverse proportion to mass, which reads the mass computed in M25 to M27. A
centre-of-mass force makes no torque: a tumbling body pushed by a force has
bit-for-bit the same angular velocity and orientation as the same body left
free, while its velocity differs. The complete wrench is orthogonal: with force
and torque both set, the angular state matches a torque-only run and the
velocity a force-only run, both exactly. And kinetic plus the force potential
sheds exactly (1/2) |F|^2 / m dt^2 per free-flight step, the force's analogue of
the gravity drift.

### Mutation testing

Six mutations, all caught: the force having no effect, the force not divided by
mass, its sign flipped, the force validation dropped, and the force potential's
sign flipped or wrongly mass-scaled.

## [M27] - 2026-09-11  (mesh mass properties)

### Added

- `rigid::SolidMesh` and `mass_properties_3d(const SolidMesh&)`, the general
  mass primitive: a solid uniform body bounded by a closed, outward-wound
  triangle mesh. Its mass, centre of mass and inertia are the volume integrals
  over the enclosed solid.
- `math::trace`, the diagonal sum, which turns a covariance tensor into an
  inertia tensor (I = trace(C) I - C).

### The general shape, not a third special case

M25 did spheres and M26 did boxes; both are shapes a mesh can also describe, so
M27 is the general one. A closed triangle mesh's volume integrals are computed
without meshing the interior, by the divergence theorem: each triangle spans a
signed tetrahedron with the origin, and summing the per-tetrahedron integrals
gives the integral over the enclosed solid wherever the origin sits relative to
the body, because the parts outside the solid cancel between overlapping signed
tetrahedra. The volume is the signed sum of det/6 (det = a . (b x c)); the
centre of mass is the signed sum of the tetrahedra centroids; and the second
moments come from the canonical-tetrahedron covariance mapped to each
tetrahedron, (det/120)(a a^T + b b^T + c c^T + (a+b+c)(a+b+c)^T). The covariance
about the origin becomes an inertia tensor (trace(C) I - C), is shifted to the
centre of mass by the parallel-axis theorem, and diagonalized by the same
`finalize` M25 and M26 use, so a mesh drops into a `RigidBody3D` exactly as they
do.

Winding carries the sign: a mesh wound outward has positive volume, one wound
inward has negative volume and is rejected, along with a degenerate or
non-closed mesh (non-positive volume) and the usual malformed input.

### Validated against closed forms, then run through the dynamics

The anchor is exact: an axis-aligned box mesh reproduces the M26 `SolidBox` down
to the full tensor, which ties the general integral to a known result. A cube
placed far from the origin pins the centre of mass and the large parallel-axis
cancellation; a tetrahedron with one vertex at the origin pins the volume and
centroid while exercising the degenerate (zero-signed-volume) faces; a tilted
box mesh matches the M26 box turned the same way; a mesh result composes with
`combine`; and a box mesh, having three distinct principal moments, is run
through M20's dynamics as an intermediate-axis object that flips. Like M25 and
M26 this is a construction layer, not a domain (rule 16 does not apply): no
world, no scenario key, no template.

### Mutation testing

Eighteen mutations. Sixteen caught: the signed-volume triple product, the
volume, centroid and covariance constants, the covariance's outer-of-sum term,
the covariance-to-inertia conversion, the parallel-axis shift, the density
factor on both mass and inertia, the density and volume-positivity gates, the
face-count minimum, the triangle-index bounds check (whose removal faults the
out-of-range mesh under the checked runtime instead of returning zero), and
`trace` reading the wrong entries. Two are documented equivalents: dropping the
vertex-count minimum and dropping the per-vertex finiteness check, because a
body of fewer than four vertices or one with a non-finite vertex has no
positive, finite volume, so the volume gate rejects it either way.

## [M26] - 2026-09-11  (box mass properties and combine)

### Added

- `rigid::SolidBox` and `mass_properties_3d(const SolidBox&)`, the second mass
  primitive: a solid uniform box with three distinct principal moments,
  (1/3) m (h_j^2 + h_k^2) about each of its own axes, carried into the lab frame
  by its orientation.
- `rigid::combine`, which merges two mass-property sets into one compound body,
  so a body can be assembled from primitives of any kind (spheres, boxes, and
  whatever comes next) one at a time.
- `math::to_mat3`, a unit quaternion as its rotation matrix, the inverse of
  M25's `to_quat`. It is what lets `combine` rebuild a part's inertia tensor
  from the orientation the part stores.

### A second primitive, and assembly from primitives

M25 computed mass properties for a body made of solid spheres. A sphere is the
easy case: it is isotropic, so its inertia is one number and it has no
orientation. A box is the first primitive that is neither, so it is what forces
the general machinery to be right. Its three moments differ, and a tilted box
already has an inertia tensor that is not diagonal in the lab frame, which is
exactly the case M25's diagonalization was built for but could not yet exercise
from a single part.

`combine` is the assembly step ADR 0007 always implied. Masses add, the centre
of mass is their mass-weighted mean, and each part's inertia tensor is
reconstructed from its stored principal moments and orientation
(R diag(moments) R^T, which is where `to_mat3` comes in), shifted to the shared
centre by the parallel-axis theorem, summed, and diagonalized again. It is
commutative and associative up to the ordering of the eigenvalues, so the order
parts are folded in does not matter, and a zero-mass body is its identity, so a
fold over parts can start from nothing.

### Validated against closed forms, then pinned against the list path

The box moments are checked against (1/3) m (h_j^2 + h_k^2) with the half-extents
chosen so the principal frame is the identity and each moment lands on a known
axis; a tilted box then checks that the full lab-frame tensor, reconstructed
from the result, equals the one built independently from the closed-form moments
and the tilt, so a builder that ignored the orientation is caught.

`combine` is pinned against M25's list path, which never calls it: two spheres
combined one at a time must equal the same two built together in one list, which
ties combine's reconstruction and its parallel-axis shift to an independent
route. Commutativity, associativity and the zero-mass identity are checked
directly. A box already has three distinct principal moments, so it is run
through M20's dynamics as an intermediate-axis object: spun about its middle
axis it flips, spun about an extreme one it holds.

Like M25, this is a construction layer rather than a domain (rule 16 does not
apply): no world, no scenario key, no template. The M20 integration is its
demonstration.

### Mutation testing

Twenty mutations. Nineteen caught: the box mass coefficient, the (1/3) factor,
the moment-to-axis pairing, the orientation dropped from the box tensor and its
transpose removed; in combine, the mass sum, the mass-weighted centre, the
per-part reconstruction, the parallel-axis shift and its d d^T term, and both
zero-mass identity branches; the box validation of each half-extent, of
finiteness, density and unit orientation; and `to_mat3`'s columns and its sense
of rotation. The twentieth is a documented equivalent: flipping the sign of the
offset in the parallel-axis shift changes nothing, because m (|d|^2 I - d d^T)
is even in d.

## [M25] - 2026-09-11  (3D mass properties: inertia from geometry)

### Added

- `math::Mat3`, a concrete 3x3 matrix stored by columns, with the operations
  mass properties needs: matrix-vector and matrix-matrix products, transpose,
  the outer product, a symmetric eigensolver (`eigen_symmetric`, cyclic Jacobi),
  and a rotation-matrix-to-quaternion conversion (`to_quat`, Shepperd's method).
- `rigid::mass_properties_3d`, which computes a compound body's mass, centre of
  mass and principal moments of inertia from a set of solid uniform spheres and
  their densities, plus `rigid::rigid_body_from` to build a `RigidBody3D` from
  the result.

### Physics from geometry, not typed in

M20 through M24 took a body's mass and inertia as given. M25 computes them from
what the body is made of: mass is density times volume, the centre of mass is
the mass-weighted mean of the parts, and the inertia tensor about that centre is
each sphere's own (2/5) m r^2 shifted to the common centre by the parallel-axis
theorem, m (|d|^2 I - d d^T). This is the 3D sibling of the 2D `mass_properties`
and ADR 0007's step 2 (geometry, then mass properties, then integration), and it
is the piece a future generated shape will lean on to carry real physics.

A compound body's inertia tensor is generally not diagonal in the frame its
parts were given in, so M25 diagonalizes it: the eigenvalues are the principal
moments and the eigenvectors are the principal axes. That is exactly what
`RigidBody3D` stores, three moments and an orientation, so the result drops
straight in and the body never has to carry a full tensor. The general tensor
ADR 0007 and 0009 deferred has arrived as a construction step, not as a change
to how a body stores its inertia.

### The math is a support library, tested against closed forms

`malloy_math` gained a `Mat3` and a symmetric eigensolver, which are new kinds
of code for this project (linear algebra, not just vectors), so they are tested
on their own before anything rests on them: the eigensolver reconstructs its
input (`V diag Vᵀ`), returns a right-handed frame with ascending eigenvalues,
handles a repeated eigenvalue, and round-trips through `to_quat`.

The mass properties are then validated against derived closed forms:

- a single solid sphere: mass = density (4/3) pi r^3, isotropic moment
  (2/5) m r^2;
- a dumbbell (two spheres on an axis): the axial moment is the two spheres' own
  with no shift, the transverse pair each gains m d^2;
- a diagonal dumbbell: the smallest-moment principal axis points along the
  dumbbell, which pins the orientation the diagonalization returns;
- different densities: the centre of mass sits nearer the denser part.

The strongest test runs the whole chain through M20's dynamics: a cross of
spheres with three distinct principal moments, built by `mass_properties_3d`,
tumbles about its intermediate principal axis and holds about the extreme two,
exactly the intermediate-axis theorem. The derived moments, their ordering, the
orientation and `rigid_body_from` all have to be right for the flip to land on
the middle axis.

Like M9's collision primitives, this is a construction layer rather than a
domain, so rule 16 does not apply: no world, no scenario key, no template. The
M20 integration test is its demonstration.

### Mutation testing

Fifteen mutations, all caught: the outer product transposed, a dropped matrix
column, the eigensolver's sort reversed, its right-handedness fix removed, its
eigenvector accumulation dropped, `to_quat`'s branch inverted (caught by a
180-degree rotation, where the other branch divides by zero); and in the mass
properties, the sphere's (2/5) coefficient, the volume constant, the
mass-weighting of the centre, the parallel-axis sign, its |d|^2 term, the own
inertia not summed, the radius and density validation, and `rigid_body_from`
dropping the orientation. Several needed sharper tests than the first pass had:
a 180-degree rotation for `to_quat`, a valid-plus-invalid part pair for the
per-part validation (a single bad part is caught by the positive-mass guard
instead), and a non-identity orientation for `rigid_body_from` (the cross's
frame is the identity).

## [M24] - 2026-09-11  (sphere-against-sphere collisions)

### Added

- `collide::Sphere` against `collide::Sphere`: `overlaps` and `contact`, the 3D
  sibling of circle against circle, with the same +x fallback for coincident
  centres.
- Two-body contact response in `Rigid3DWorld`: a body-body pass in `step()`
  over every pair in a fixed order, alongside the existing ground pass.
- `scenarios/sphere_collision.scn`.

### One impulse core, two contact types

The contact response is now a single two-body core, `resolve_pair`, that takes
two participants and exchanges an equal and opposite impulse between them. The
ground is expressed as a participant with zero inverse mass, so a sphere against
a plane and a sphere against a sphere run the same formula; it is never written
twice. This is the 3D echo of the 2D `resolve_ground` stand-in body (ADR 0008,
"the second copy that becomes a third"), and refactoring M22/M23's
`resolve_ground3d` onto it left every existing sphere-plane result bit for bit
unchanged, which the M22 and M23 tests confirm.

### The headline is momentum

An immovable plane is a momentum sink: it absorbs whatever it must, so
sphere-plane contacts say nothing about momentum. Two movable bodies do, and the
sharp invariant is that TOTAL linear momentum is conserved, because the impulse
is equal and opposite. It is asserted to hold to rounding across a general
collision (unequal masses and radii, off-axis velocities, spin, and friction),
over four hundred steps.

The velocity outcomes are exact where they have closed forms:

- equal masses, elastic, head-on: the velocities are exchanged;
- equal masses, one at rest: the mover stops and the target leaves with the
  whole velocity (a Newton's cradle of two);
- unequal masses, elastic: the exact 1D elastic result
  `va' = ((ma-mb) va + 2 mb vb) / (ma+mb)`, and likewise for b;
- the relative normal velocity reverses by -e, off-axis.

Energy is conserved across a single elastic impulse (the head-on cases, exact),
and across a frictionless elastic multi-body collision to the scheme's contact
drift (~1e-7, the same class as M14's positional-correction artefact). With
friction or e < 1 it strictly falls. The positional correction splits by inverse
mass, so the heavier body of an overlapping pair moves less (a 1 : 3 mass pair
moves 3 : 1).

### Mutation testing

Fourteen mutations. Thirteen caught: the sphere-sphere normal (unnormalized and
reversed), penetration sign, overlap test, and coincident-centre fallback; both
contact arms (b's sign and a's radius, pinned by a glancing unequal collision's
induced spins); the radius guard on the second body; the impulse not reaching b,
both bodies taking the same sign, friction not reaching b; the positional
correction not splitting by mass; and the body-body pass dropped.

One is EQUIVALENT and uncatchable: removing the "two immovable things never
resolve" guard. A RigidBody3D always has positive finite mass, and there is no
plane-against-plane path, so the inverse-mass sum is always positive and the
guard never fires. It stays as defensive intent.

## [M23] - 2026-09-11  (Coulomb friction for 3D contacts)

### Added

- `friction` on `Rigid3DSettings` (default 0, frictionless), and a tangential
  friction impulse in the sphere-plane contact, clamped to the Coulomb cone.
- `type rigid3d` gains a `friction` key (shared spelling with the 2D `rigid`
  key, writing the 3D settings).
- `scenarios/rolling_sphere.scn`.

### The first 3D contact that imparts spin

M22 was rotationally trivial on purpose: a normal impulse on a centred sphere
passes through the centre of mass, r x n = 0, so it could not turn the body.
Friction is tangential, r x t is not zero, and it is the first contact here that
does work through the rotational effective-mass term ADR 0009 named,
`n . (I^-1 (r x n)) x r`, now put to use for the tangent. A sliding sphere is
dragged at its contact, slows, and spins up until the contact point is no longer
sliding: it rolls without slipping.

The response mirrors the 2D friction of M17: recompute the relative velocity
after the normal impulse, take the tangent along the residual slide, size the
impulse to arrest it, and clamp it to `friction` times the normal impulse
(Coulomb's cone). No new dynamics infrastructure: the world-frame inverse
inertia is the same body-frame bridge Euler's equations use for the torque
(M21), R I^-1 R^T, now applied to a contact impulse.

### The headline is a derived constant

A solid sphere sliding at v0 rolls without slipping at

```text
v_roll = v0 / (1 + I/(m R^2)) = (5/7) v0,
```

independent of the friction coefficient and of gravity, which set only how
quickly the slide phase ends. It is the 3D echo of the 2D rolling ratio (a disc
rolls at 2/3 of its sliding speed). The tests assert it two ways:

- Exactly, in one step, with a large coefficient that arrests the slide fully:
  v_roll = 5/7 v0 and the contact point comes to rest, to rounding, on a
  DIAGONAL slide so the spin axis is not a coordinate axis.
- Asymptotically under gravity, and INDEPENDENT of the coefficient: two
  different coefficients settle at the same 5/7 v0 to a part in a million, while
  each is far from the starting speed.

Also asserted: the Coulomb clamp (a small coefficient drops the speed by exactly
mu (1+e) |vz|, not the full 2/7 v0 a complete arrest would give); friction does
nothing in mid-air, since no normal impulse means no tangential one; and with
friction off the world is M22 bit for bit.

### The world-frame inverse inertia is rotated, and a test proves it

For a sphere the inertia is isotropic and I^-1 commutes with the orientation, so
the rotation into and out of the body frame is a no-op and could be dropped
unnoticed. It is not a no-op for a body whose principal moments differ. A test
tilts such a body 90 degrees so its third principal axis lies on the roll axis
and checks that it rolls at v0 / (1 + I3/(m R^2)), the I3 value, not the
body-frame I2 that ignoring the rotation would give. The two are far apart, so
the rotation is pinned.

### Mutation testing

Twenty-two mutations. Twenty caught on the first pass; a further one after adding
the tilted non-isotropic test above (the escape was the dropped body-frame
rotation, invisible to a sphere). The catches span the friction early-out, the
rotational term in the tangent effective mass, the angular-velocity update
(dropped and sign-flipped), the friction velocity update sign, the Coulomb clamp
(removed and mis-signed), the contact arm sign, the contact velocity ignoring
spin, the inverse inertia's conjugate rotation and its division by the moments,
and the friction validation.

One mutation is EQUIVALENT and cannot be caught: removing the "not sliding,
invent no tangent" guard. When the slide is exactly zero the tangent is 0/0, and
the next guard (tangential effective mass not positive) returns for the NaN
anyway, so the two produce identical behaviour. The guard stays as the clean
place to handle it rather than relying on that backstop.

## [M22] - 2026-09-11  (a sphere bouncing on a 3D ground plane)

### Added

- `collide::Sphere` and `collide::Plane3`, the 3D siblings of `Circle` and
  `Halfplane`, in new headers inside `malloy_collide` (2D untouched). Plus
  `overlaps` and a `contact(Sphere, Plane3)` returning a `Contact3` (normal,
  penetration, point). Like circle against halfplane, this pair has no
  degenerate case: the normal is the plane's own.
- A collision `radius` on `RigidBody3D`. Zero (the default) means the body does
  not collide, so every pre-M22 body is unchanged.
- `restitution`, a `gravity` acceleration, and a list of ground `Plane3`s on
  `Rigid3DSettings`, all defaulting to the pre-M22 behaviour (elastic, no
  gravity, no ground).
- `Rigid3DWorld::step()` gains a gravity kick and a contact-resolution pass; a
  `total_potential_energy3d` diagnostic.
- `type rigid3d` gains a `radius` field on `rigid_body3d` (18 fields now), and
  the keys `gravity3`, `plane3` and `restitution`.
- `scenarios/bouncing_sphere.scn`.

### The first 3D contact, and why it is the M10 echo, not M14

M20 gave a rigid body free rotation and M21 gave it a torque, but nothing it
could hit. M22 gives it a radius, drops it under a gravity acceleration, and
bounces it off an immovable plane. It is the smallest slice that reaches a new
capability, chosen the way every 3D milestone has been: it needs no inertia
tensor, no translational force, no solver, and no sphere-sphere geometry, so
none of those were built.

It reaches new physics without new dynamics infrastructure because a contact
here is a specialization, not the genuinely-new tier ADR 0009 reserved for the
tumble. A uniform sphere's inertia is isotropic, and a CENTRED sphere's contact
point lies on the line from its centre straight to the plane, so the arm from
the centre of mass to the contact is parallel to the normal and r x n = 0. A
normal impulse therefore imparts no spin and never touches the inertia: the
effective mass is just 1/m against the immovable plane. That makes M22 the 3D
echo of M10's colliding particles, which were also translational, rather than
M14's rigid contacts, which needed the disc centred off the centre of mass to
get a moment arm. Spin from a contact needs a tangential (friction) component,
r x t != 0, and that is a later milestone.

The ground plane is stored as geometry in the settings, not as a body, so
`RigidBody3D` never has to represent an infinite mass and its validity still
rejects one. Gravity is an acceleration applied before the position update (the
M15 pattern, rule 5), not a force, and the contact is an impulse, so no
force or torque accumulator was added (rules 5, 6, 17).

### Derived, then measured

The tests assert derived constants, not loosened tolerances:

- Velocity restitution, EXACT: across the impulse the normal component of the
  velocity reverses to -e times itself, to rounding, on a tilted plane whose
  normal has all three components. The tangential component is untouched (no
  friction) and the spin is untouched (no lever arm), both asserted.
- Energy across a straight-down bounce: the kinetic energy scales by exactly
  e^2, since the speed scales by e.
- Rebound height e^2 h for a drop from rest, which follows from the velocity
  law and is shown in the template.
- Free-flight energy shed = (1/2)(sum m)|g|^2 dt^2 per step, the SAME derived
  constant as M12 and M15, now in 3D and with a non-axis-aligned g. An
  equality, asserted every step, matched to about 1e-13.
- The contact is rotationally INERT, which is the milestone's scope claim
  written as a test: a spinning body under a torque, dropped onto a floor, has
  bit-identical orientation and angular velocity to the same body with no floor.
  The bounce changes where it is, never how it spins.

### Mutation testing

Twenty-one mutations, all caught: the sphere-plane normal not negated, the
depth sign flipped, the overlap test inverted, the plane's unit-normal check
and the sphere's radius check dropped, the signed distance flipped; the contact
response's closing-speed sign, its restitution factor, its impulse direction,
its positional correction (dropped and reversed), its radius guard and its
separating guard; the gravity kick dropped and flipped; the whole contact pass
dropped; the settings validation weakened on restitution, gravity and ground
planes; the body validity ignoring the radius; and the potential energy sign.

One first appeared to escape: removing the "radius 0 does not collide" guard
changed no test, because no test dropped a zero-radius body onto a plane. That
is a real gap, now closed with a test that a zero-radius body falls straight
through a plane, bit-identical to the same body with no ground.

### Fixed

- A latent brace malformation in `tests/scenario/scenario_tests.cpp`, left by
  the M21 insertion: a stray `{` wrapped the whole torque section and was
  balanced only by the following block borrowing its close. It compiled, but
  the next inserted block would have unbalanced it. Removed while adding the
  M22 parse tests.

## [M21] - 2026-09-11  (a constant applied torque on a 3D body)

### Added

- `rigid::Rigid3DSettings`, a settings type for the 3D rigid world, holding a
  single constant `torque`. Valid when the torque is SQUARABLE, the same bound
  positions, velocities and M18's softening carry, because it enters |u|^2 in
  the drift law.
- `Rigid3DWorld` gains that settings argument (defaulted, so a world built
  without it is the torque-free M20 world bit for bit) and applies the torque
  each step through Euler's equations.
- `type rigid3d` gains a `torque <tx> <ty> <tz>` key: one world-frame torque for
  the whole world, the way the 2D rigid domain has one gravity.
- `scenarios/gyroscope.scn`, a fast top under a torque across its spin.

### What torque adds, and why it is the smallest next step

M20 was torque-free. A body spun and tumbled, but nothing acted on the
rotation, so a body on a principal axis stayed there forever. M21 makes
something act on it, and does so the way M15 made gravity act on a 2D body: a
constant field in the settings, applied as forcing, NOT a force/torque
accumulator (rule 5, rule 17). No contacts, no collision geometry, no
translational force and no solver had to be built to reach it.

The physics it reaches is the one a torque does that has no 2D analogue: it
moves the spin AXIS, not just the spin rate. Push a still body and it moves the
way you push; push a fast gyroscope and the axis travels at right angles to the
push. In two dimensions a torque can only speed a spin up or slow it down,
because there is only one rotation axis.

### The torque is world-frame, and that is what makes the invariant clean

The setting is a torque in the WORLD frame, an external couple fixed in the lab.
Euler's equations are diagonal only in the body frame, so it is rotated in by
the body's current orientation, T_body = R^-1 T_world, before the forward-Euler
angular step. A body-fixed torque (a thruster bolted to the body, constant in
the body frame) is a different thing and is deferred; it is not reachable from
this one without knowing the body.

World-frame is the choice that gives the headline invariant. The physical law
dL/dt = torque holds in the WORLD frame whatever the body does, so under a
constant torque the world-frame angular momentum grows along a straight line:

```text
L(t) = L(0) + T_world t
```

exactly in the continuum, and tracked to first order by the scheme. The
gyroscope template reads that off a single column: L starts at (0, 0, 15), the
torque is (0.4, 0, 0), and L_x grows as 0.4 t (1.2, 2.4, 3.6, 4.8 at the four
reports) while L_z holds at 15, so |L| climbs from 15 as the axis tilts.

### One case is exact, not merely first order

A body at rest, unrotated, with the torque along a principal axis, spins up
EXACTLY. The body only ever rotates about that axis, a rotation about an axis
fixes it, so the body-frame torque stays equal to the world torque bit for bit;
the gyroscopic term is zero because omega stays on the axis; and what remains is
I wx' = T, which forward Euler integrates without error because the right side
is constant. So

```text
wx(n) = n dt T / Ix,   wy = wz = 0,   L_world = (T t, 0, 0)
```

to rounding, with the transverse components not merely small but zero and the
axis not nearly fixed but fixed. That is the test's anchor: an exact invariant,
not a tolerance.

### The forced discrete laws, derived and asserted every step

With L = I omega and u = L x omega + T_body, the forward-Euler step
omega' = omega + dt I^-1 u gives, exactly,

```text
|L'|^2 = |L|^2 + 2 dt (L . T_body) + dt^2 |u|^2
T'     = T     +     dt (omega . T_body) + dt^2 (I^-1 u) . u / 2
```

The cross term is orthogonal to both L and omega, so it drops out of the
first-order part and only the torque survives there. With T_body = 0 these are
exactly the M20 laws, which is why the torque-free world is recovered bit for
bit. Both are checked every step in the tests against a torque and a tilted,
tumbling body, to about 1e-13. Note L . T_body = L_world . T_world and
omega . T_body = omega_world . T_world: the work a torque does is frame
independent.

### Mutation testing

Every torque path caught: the torque dropped from Euler's equations; applied in
the world frame without rotating to the body; rotated by the orientation
instead of its conjugate (backwards); its components swapped; negated; the
settings validation weakened to accept a non-squarable or a merely-finite
torque; the world's validate no longer checking the settings; the parser
reading two components or dropping the third; and two mutations of the
template's own `# check` values.

A methodology note: one header-only mutation (weakening the inline
`Rigid3DSettings::is_valid`) first appeared to escape, but that was a stale test
binary, not a gap. Changing an inline function in a header did not trigger a
rebuild of a test translation unit that only includes it, so the harness ran the
old binary. Rebuilding the test unit, the mutation is caught. The mutation
harness now touches the test units before building so a header-only change
propagates.

## [M20] - 2026-09-10  (quaternions and torque-free rotation in three dimensions)

### Added

- `math::Quat`, a quaternion, used only ever as a UNIT quaternion representing
  an orientation. Hamilton product, conjugate, norm, `normalize`, `rotate`,
  `from_axis_angle`, and an `is_unit` that is deliberately stricter than
  `is_finite`.
- `rigid::RigidBody3D`: position, velocity, a quaternion orientation, a
  BODY-frame angular velocity, mass, and three PRINCIPAL moments of inertia.
- `rigid::Rigid3DWorld`, torque-free rotation, inside `malloy_rigid` rather
  than a library of its own, on the same reasoning M19 used for 3D gravity:
  rigid-body dynamics is one domain and the dimension is not a domain.
- `rigid::angular_momentum` and `rigid::rotational_energy` for a single body,
  plus `total_linear_momentum3d`, `total_angular_momentum3d` and
  `total_kinetic_energy3d` for a world.
- `type rigid3d` in the scenario format, with a seventeen-field
  `rigid_body3d` line. The orientation is given as an axis and an angle rather
  than as four quaternion components, because a hand-written quaternion is
  almost never a unit one and `from_axis_angle` cannot produce anything else.
- `scenarios/intermediate_axis.scn`, and a seventh branch of the app's dispatch
  switch.

### What is actually new here

This is the first 3D milestone whose physics has no 2D form at all. M19 widened
gravity: the same equations with one more component. Rotation does not widen.

In two dimensions the inertia is a scalar and the angular velocity lies along a
fixed axis, so a body's inertia never changes in world space and the term
`omega x (I omega)` is identically zero. A free body spins at a constant rate
forever, and there is nothing else it could do. In three dimensions Euler's
equations carry that term:

```text
Ix wx' = (Iy - Iz) wy wz
Iy wy' = (Iz - Ix) wz wx
Iz wz' = (Ix - Iy) wx wy
```

Every right-hand side is a DIFFERENCE of principal moments, which is why a
sphere still cannot do anything but spin and a body with three distinct moments
can tumble under no torque at all.

The milestone is built around the intermediate axis theorem. With moments
(1, 2, 3) and an identical one-part-in-two-thousand nudge, a body spun about
the largest or the smallest moment holds that nudge to within a part in a
hundred over twenty thousand steps, and a body spun about the one in between
turns completely over. The same code, the same perturbation, the only
difference is the axis.

### Scope, and what was deliberately not built

M20 scoped the way M19 did, by choosing the slice that needs nothing else
first. Torque-free rotation has no contacts, no collision geometry, no forces
and no solver, so none of those had to be built ahead of their milestone.

`RigidBody3D` stores three principal moments and NOT a 3x3 matrix. That is a
choice of axes rather than a restriction: a symmetric tensor is always
diagonalizable, so every rigid body has such a frame. A general tensor is
needed once bodies are built from composed shapes and the parallel-axis step
moves inertia off the principal axes, which arrives with 3D mass properties and
3D contacts. Until then it would be three extra zeros (rule 11). ADR 0007's
scope boundary is amended with what came due and what was deferred again.

The angular velocity is stored in the BODY frame, which is what makes Euler's
equations diagonal. In the world frame the inertia rotates with the body and
the equations would need a full tensor at every step.

### What conserves, and what does not

Neither angular momentum nor energy is exactly conserved by the discrete
scheme, and the size of the difference is an equality rather than a bound.
Writing `u = L x omega`, so the update is `omega' = omega + dt I^-1 u`, both
`L . u` and `omega . u` vanish identically. The first-order terms cancel and
exactly the second-order ones survive:

```text
|L'|^2 = |L|^2 + dt^2 |u|^2
T'     = T     + dt^2 (I^-1 u) . u / 2
```

Both corrections are positive, so this is a slow gain and not a loss. Both are
checked every step in the tests, and they explain the cases that ARE exact:
`u` is zero exactly when `I omega` is parallel to `omega`, that is when omega
lies in an eigenspace of the inertia. For three distinct moments that means a
principal axis; for a sphere any direction; for an axisymmetric body any
direction in the degenerate plane. In those configurations the angular
velocity, the world-frame spin angular momentum and the rotational energy are
bit-identical after five thousand steps.

`total_angular_momentum3d` is the SPIN of each body plus its orbital
`m (r x v)`, matching the 2D diagnostic; the orbital term is exactly constant
since no force acts. Its magnitude is a vector sum and so does not itself
inherit the per-body `|L|^2` law, unlike the kinetic energy, which is a scalar
sum and does. The drift itself comes from the FORWARD-Euler angular velocity
step; "semi-implicit" here names only the velocity-before-orientation coupling,
as in every other world.

That also makes the template's diagnostics readable rather than mysterious. The
E and |L| columns sit still, jump, and sit still again, and the jump is exactly
where the flip is: the drift term is zero for a principal-axis spin and large
only while the body is turning over.

Linear momentum IS exact, since nothing here applies a force.

### Renormalization costs nothing

Integrating a unit quaternion does not keep it unit, and the growth is exact
rather than approximate, because the quaternion norm is multiplicative and the
update is a right multiplication:

```text
|q'| = |q| |(1, (dt/2) omega)| = |q| sqrt(1 + |omega|^2 dt^2 / 4)
```

Unlike the positional correction in the 2D contact code, which this was first
documented as resembling, renormalizing is not a projection that costs
anything. Scaling a quaternion does not change the rotation it represents, so
it moves no body and perturbs no conserved quantity. It restores the magnitude
`rotate` assumes, which would otherwise scale every rotated vector by |q|^2,
and it stops the factor above from compounding.

### Derived, then measured

Following the practice the rest of the project uses, the tests assert derived
constants rather than loosened tolerances:

- the discrete growth rate about the intermediate axis. The transverse map has
  eigenvalues `1 +/- (W/sqrt(3)) dt`, so from a nudge of `e` the growing
  component is exactly `(e/2)[(1 + r dt)^n + (1 - r dt)^n]`. Measured against
  that to fifteen significant figures.
- the bound the two stable axes respect. Explicit Euler on a rotation grows the
  amplitude by exactly `sqrt(1 + (mu dt)^2)` per step, the same polygon factor
  as M18's cyclotron, with `mu = W/sqrt(3)` about the smallest moment and
  `mu = W` about the largest. Two different numbers, so this checks the
  coefficients rather than repeating one case twice.
- the peak angular speed during the tumble. Starting on the separatrix fixes
  `|L|^2 = (I2 W)^2` and `2T = I2 W^2`; where the body passes through wy = 0
  those give `wz^2 = W^2/3` and `wx^2 = W^2`, so `|omega| = 2W/sqrt(3)`.
  Measured 2.3107 against 2.3094, the gap being the accumulated per-step drift
  above.
- the symmetric top's precession, which is the cyclotron polygon again: `wz` is
  bit-constant because `(Ix - Iy)` is exactly zero, and the transverse pair
  turns by exactly `atan(Omega dt)` per step, never by `Omega dt`.
- the orientation after a principal-axis spin, which is that polygon once more,
  a step at a time in the (w, axis) plane at half the angular rate.

Two properties are separated by measuring them at two step sizes. Under
torque-free rotation the WORLD-frame angular momentum is fixed while the
BODY-frame vector `I omega` tumbles with the body. The former is integration
error and falls with dt, the latter is the physics and does not: at dt = 1e-3
the world-frame deviation is 2.925e-3 and at dt = 1e-4 it is 2.923e-4, a ratio
of 10.006 that pins the scheme's first order, while the body-frame swing is
5.10 at both. That ratio is asserted, because "small" alone would also be
satisfied by an implementation that never rotated anything.

### Mutation testing

Twenty-two mutations, all caught: each Euler coefficient's sign, a difference
turned into a sum, a transposed component, a division by the wrong moment, the
renormalization removed, the quaternion multiplied on the wrong side, the
half-step factor dropped, angular momentum left in the body frame, the missing
half in the energy, the translation dropped, three validity checks weakened,
and six mutations of the quaternion algebra itself.

One escaped on the first pass: using the stale angular velocity for the
orientation, which makes the scheme fully explicit instead of semi-implicit.
The ordering was documented and untested, and it is otherwise invisible,
because swapping the two changes the result only at O(dt), the same order as
the scheme's own error, so no convergence test can see it. It is visible as a
DIRECTION: starting from the identity the quaternion increment points along
whichever omega was used, and the two differ by `rate * dt`. That is now
asserted, and the mutation is caught.

Eight further mutations cover the new scenario key and the template's own
`# check` lines.

### Fixed

- Three documentation claims that were stale before this milestone started, all
  of them now derived from the repository instead of restated.

  README.md still said 3D "has not started" and that everything shipped was 2D.
  That had been wrong since M19.

  README.md claimed the templates covered "five domains" when M19 had made it
  six. Only the template COUNT was guarded; the domain count was prose, so it
  drifted silently. The scenario tests now count distinct scenario types across
  the shipped templates and check that number too.

  docs/08_AI_HANDOFF_PROMPT.md claimed "ADRs 0001-0008" after ADR 0009 was
  written. The guard for exactly this claim existed but read only docs/00, so
  fixing the guarded copy let the unguarded one drift through two milestones.
  The guard now reads both.

- The M20 headers claimed, while it was being built, that angular momentum and
  energy were exactly conserved and that renormalization perturbed world-frame
  angular momentum. The tests disproved all three before the milestone shipped.
  The derivations above replace them.

## [M19] - 2026-09-10  (Vec3 and gravity in three dimensions)

### Added

- `math::Vec3`, a concrete 3D vector beside `Vec2`, with a `cross` that returns
  a VECTOR.
- `nbody::Body3D` and `nbody::NBody3DWorld`, Newtonian gravity in three
  dimensions, inside `malloy_nbody` rather than a library of its own.
- `nbody::total_angular_momentum(const std::vector<Body3D>&)`, which returns a
  Vec3 where the 2D world returns a scalar.
- `type nbody3d` in the scenario format, with `body3 <mass> <px> <py> <pz> <vx>
  <vy> <vz>`. The `g` and `softening` keys now serve both gravity worlds,
  because they mean the same thing in either dimension.
- `scenarios/inclined_orbits.scn`.
- An orthographic projection in the terminal app, so a 3D scenario still draws.

### The three questions ADR 0009 left open, answered

That ADR deliberately deferred three decisions until a concrete case existed.
Building M19 settled all three, and the amendment there records them.

**Separate types, not templates.** `Vec3` is its own type. The two are not one
algebra with a different component count: `cross` is a SCALAR in 2D and a
VECTOR in 3D, so a template would need specializing for the one operation that
matters most to rigid-body dynamics, and `perp` and rotation by a scalar angle
have no 3D form at all. A template would have unified the component-wise
arithmetic, which is the easy half.

**3D worlds sit inside their domain's library.** Gravity is one domain; the
dimension is not a domain. Splitting them would put the same equations in two
libraries and require keeping them in step by hand. The dispatch switch grew by
one branch, exactly what ADR 0006 says a new world should cost.

**2D stays supported**, which follows from the above rather than being a
separate decision. The 2D types are untouched and all twelve templates run.

### Architecture Notes

- This is the smallest honest step into 3D, and that was the point. N-body is
  the only domain with no contacts and no orientation, so it needed `Vec3` and
  nothing else. Quaternions and inertia tensors stay deferred rather than being
  built speculatively for a user that does not exist yet (rule 11).
- `malloy_ascii` does not carry over, as ADR 0009 said it would not. The app
  projects orthographically along z and nothing cleverer: motion along z is
  invisible, a tilted circular orbit reads as an ellipse, and two bodies at
  different depths can overlap. Making that a camera would turn this into a
  graphics project, which rule 2 prevents until rendering has its milestone.
  The template says so rather than leaving a reader to wonder.
- `malloy_sim_core` is unchanged, and the layering test confirms the new code
  adds no dependency: `malloy_nbody` still links math, sim_core and time.

### What conserves, and what does not

Momentum and angular momentum are both EXACT for pairwise central forces, to
all orders in dt, because the (i,j) and (j,i) torque contributions are
`x_i x x_j` and `x_j x x_i` and cancel identically. Softening changes only the
magnitude and does not break it. The only error possible is rounding.

Angular momentum being a vector is what lets three dimensions state something
two cannot: because its DIRECTION is fixed, every orbit is confined forever to
the plane it started in. Two orbits in different planes stay in different
planes. `scenarios/inclined_orbits.scn` is built around that, and the test
asserts it directly by checking an orbiting body's position stays perpendicular
to L at every step.

Energy is not conserved and is not meant to be. It oscillates about a nearby
quantity with bounded amplitude and no secular drift, which is what a symplectic
method gives, and the template's E column is left visibly wandering in the ninth
digit with a note saying so.

### Tests

- `Vec3` arithmetic with every component distinct, so a dropped or transposed
  one shows, and a 2-3-6 triple so lengths are exact rather than nearly so.
- The cross product: right-handed on all three axis pairs, anticommutative,
  zero on a parallel pair, perpendicular to both inputs, satisfying
  `|a x b|^2 + (a . b)^2 = |a|^2 |b|^2`, and one hand-computed value off every
  axis. The handedness assertions matter because a sign error there is
  invisible to every magnitude (docs/05).
- Every 3D configuration is deliberately NOT confined to a coordinate plane,
  and the angular momentum in the conservation test has all three components
  nonzero, checked before the conservation is. A planar configuration would
  conserve two components trivially by both being zero.
- The orbital-plane invariant, asserted at every step of a tilted orbit.
- The strongest check available: a 2D configuration embedded at z = 0 runs in
  both worlds and they agree BIT FOR BIT, with the third component staying
  exactly zero. That puts the new code against an implementation tested since
  M4 rather than against a fresh derivation that could share a mistake with it.
- The softening contract, pinned at the same number the 2D world uses because
  it is the same denominator.
- Verified by mutation testing. Nine mutations were applied and all nine were
  caught: two different wrong cross products, a dot product missing its z term,
  `is_squarable` weakened to `is_finite`, a pair force applied to one member
  only, an unsquared softening, the integrator turned into explicit Euler, the
  mass dropped from angular momentum, and the body validation weakened.

## [M18] - 2026-09-10  (charged particles)

### Added

- `malloy_charges`, a fifth domain: point charges in electric and magnetic
  fields.
- `ChargedParticle2D`, whose charge is SIGNED and may be zero. No other body
  model in this project has a quantity that decides whether an interaction
  attracts or repels.
- `ChargeSettings`: Coulomb constant, uniform electric field, uniform magnetic
  field, and softening in the same sense as the N-body domain.
- `ChargeWorld`, with `total_momentum`, `total_kinetic_energy`,
  `total_potential_energy` and `total_energy`.
- `type charges` in the scenario format, with `coulomb`, `efield`, `bfield`,
  `charge <mass> <q> <px> <py> <vx> <vy>`, and `softening`, which now serves
  two domains for the same reason: both have a 1/r^2 pair term that goes to
  infinity for a coincident pair.
- `scenarios/cyclotron.scn`.

### Architecture Notes

- This is the first domain in the project whose force depends on VELOCITY.
  Everything before it was position-dependent (gravity, Coulomb, Hooke) or an
  instantaneous impulse.
- The magnetic term is applied as a ROTATION, not as another kick, and that is
  a physical statement rather than an optimisation. A magnetic force is always
  perpendicular to the velocity, so it does no work and cannot change a
  particle's speed. Applying it the way every other force here is applied,
  `v += (q/m)(v x B) dt`, adds a vector at right angles to v, so the two are
  the legs of a right triangle and the speed becomes `|v| sqrt(1 + (q b dt/m)^2)`
  every step, without bound. A cyclotron orbit integrated that way spirals
  outward: at the template's parameters it grows 22 per cent in ten turns.

  In two dimensions the magnetic sub-problem has an exact solution, because a
  uniform out-of-plane field rotates the velocity at a constant rate and does
  nothing else. So it is integrated exactly and the speed is preserved to the
  last bit, which is stronger than the Boris push manages: Boris preserves the
  speed exactly but carries an O(dt^2) frequency error, and an exact rotation
  has neither.

  The cost is operator splitting. The electric and magnetic parts are applied
  in sequence rather than together, which is first order in dt in their
  interaction, exactly as the single kick in every other domain is.
- The magnetic field is a SCALAR, and that is a consequence of two dimensions
  rather than a simplification: only the out-of-plane component of B produces
  an in-plane force. In 3D it becomes a vector again and the force stops being
  expressible this way (ADR 0009).
- `malloy_sim_core` is unchanged, and the dispatch switch grew by exactly one
  branch, which is the whole cost ADR 0006 said a new domain should have.

### The rule-17 trigger fired, and the answer is still no

ADR 0008 said to reassess extracting a shared translational integrator once a
third domain independently needed the same path. There are now five. The
reassessment is recorded in that ADR, and M18 turned out to be evidence AGAINST
extraction rather than for it: `charges` puts a rotation between the kick and
the move, so it does not share the path at all. What all five have in common is
one line, `x += v * dt`, and extracting one line would create a coupling point
that four domains would use differently and the fifth would not fit.

### What conserves, and what does not

Under a magnetic field alone, the speed of every particle is constant and so is
the total energy. Not to some order in dt: exactly, up to the rounding of
`cos^2 + sin^2`, which is about 2 ulp per step. Over 10000 steps that bounds the
drift in `|v|^2` at 4.4e-12 relative, and the measured figure is -5.6e-13.

The pairwise Coulomb interaction conserves momentum exactly, because both
members of a pair are written in the same visit. A uniform field does not, and
should not: it is external.

Two discretisation results, both derived and then measured rather than bounded
by a tolerance:

- The discrete cyclotron orbit is a regular polygon, not a circle. Its
  circumradius exceeds the true radius `m|v|/(|q| b)` by `(theta/2)/sin(theta/2)`,
  about `1 + theta^2/24`. Measured by the separation of two vertices half a turn
  apart, which is exactly the diameter wherever the centre happens to be.
- The discrete E x B drift is the continuum drift `|E|/b` ROTATED by half a
  step's angle and inflated by the same polygon factor. Both corrections carry
  `theta = -q b dt/m`, so the continuum independence from charge and mass
  survives only to order dt^2. The two particles in the test gyrate at rates
  differing by a factor of three and their drifts differ in the seventh digit.

Worth noting what the continuum guiding centre is NOT: `position + (m/qb)(v.y, -v.x)`
is not the polygon's centre, it is off by about `|v| dt / 2`. Measuring the
radius from it gives 2.99994 rather than 3.0000049, which looks like a failing
radius and is really a wrong centre.

### Tests

- Validation, including that a charge of zero and a negative charge are both
  legal while a mass of zero is not.
- The speed is unchanged over 10000 steps, to a bound derived from the rounding
  of `cos^2 + sin^2` rather than picked.
- The orbit closes: after exactly one turn, chosen as a whole number of steps,
  both position and velocity return to their starting values.
- The period does not depend on speed: two particles with the same charge-to-
  mass ratio and a ninefold speed difference return together.
- The radius does depend on mass and charge, checked at three combinations
  against the derived polygon circumradius.
- Handedness: a positive charge in a positive field turns clockwise and a
  negative one turns the other way, mirror images to the last bit. Invisible to
  both speed and radius, so it needs its own assertion (docs/05).
- E x B drift, asserted per particle against the derived discrete value, with
  the continuum claim stated separately and correctly qualified.
- Coulomb is signed: like charges repel, unlike attract, a neutral particle
  does neither, and the potential energy of a like pair is POSITIVE, which
  gravity's never is.
- A uniform electric field is not gravity: three particles with different
  charge-to-mass ratios accelerate by different amounts and in different
  directions.
- Softening enters the denominator squared, pinned at the same number the
  N-body domain uses because it is the same contract.
- Verified by mutation testing. Ten mutations were applied and nine were caught
  at once: the turn applied as a kick, its sense flipped, the mass dropped from
  the rotation rate, Coulomb's sign removed, the pair force applied to one
  member only, the electric field treated as an acceleration, both potential
  signs, and validation dropped. The tenth, un-squaring the softening, escaped
  and exposed a real gap: the softening test asserted only that the result was
  finite, never what it was. Now pinned, and now caught.

## [M17] - 2026-09-10  (Coulomb friction)

### Added

- Coulomb friction for rigid contacts. After the normal impulse, a tangential
  impulse is applied along the slide, clamped to `friction` times the normal
  impulse.
- `RigidSettings::friction`, defaulting to 0. Validated as non-negative and
  finite, and deliberately NOT capped at 1: a coefficient above 1 is physically
  real, and clamping it would silently change a caller's model.
- `friction <mu>` in the scenario format, for `type rigid`.
- `scenarios/rolling_and_slipping.scn`.

### Architecture Notes

- Friction is a contact impulse, not a persistent force. It is computed and
  consumed inside a contact exactly as restitution is, so `malloy_rigid` still
  has no force or torque accumulators and rule 5 is untouched. It also adds no
  state to `RigidBody2D`.
- The clamp is a MINIMUM of two quantities: what it would take to stop the slide
  outright, and the cone limit. Taking the cone limit unconditionally is the
  classic way friction ends up adding energy, because it overshoots a slide that
  was about to stop and reverses it.
- Friction is gated on the normal impulse by construction, since the limit is a
  multiple of it. No normal impulse means no friction, automatically, so a body
  in mid-air cannot be dragged sideways however large the coefficient.
- There is no fallback direction for a zero tangent, and there must not be.
  Inventing one would push a body that is not sliding, which is how a resting
  arrangement drifts.
- This milestone depends on M16. The invariant below assumes a contact arm of
  constant length R, which a floor built from overlapping discs does not
  provide: its normal swings by up to 14.48 degrees, so there is no constant arm
  and the closed-form result does not hold.

### What conserves, and what does not

A tangential impulse at the contact point changes velocity and spin together in
a fixed ratio, so it leaves `I*omega - m*R*v` unchanged however large the
impulse is and whether or not the cone clamped it. That single fact gives every
result in the template in closed form.

For a uniform disc launched at `v0` with no spin, the constant is `-m*R*v0`, and
rolling without slipping means `omega = -v/R`, which makes it `-(3/2)*m*R*v`.
So:

    v_roll = (2/3) * v0

and exactly one third of the launch kinetic energy is gone. Neither figure
depends on the friction coefficient or on gravity: those decide only how long
the slipping phase lasts, never what it ends at. The test asserts it across
three different combinations of the two for that reason, because a result that
cannot be tuned is worth more than one that can.

Once rolling, friction switches itself off: there is no tangential relative
velocity left, so no impulse is applied, and rolling dissipates nothing. In the
template, E, L and momentum are identical to every printed digit from step 3000
to step 6000.

The result is not exact in the code, and the residual is derived rather than
tuned. The contact POINT is reported midway through the overlap, so the arm is
`R - depth/2` rather than `R` while the invariant assumes `R`. In steady contact
the penetration is `g*dt^2/(1 + restitution)`, which predicts a rolling residual
of `-v * (depth/2) / R`. For the headline test that is
`-2.0 * (9.81 * 0.0005^2 / 2) / 0.5 = -4.905e-6`.

NOTE, added later: as shipped in M17 the code did NOT do this. A statement
ordering bug made the effective arm `R + depth/2`, so the residual was
`+4.905e-6` and this paragraph described a behaviour the code did not have. The
magnitude was right, which is why nothing caught it: the assertion was a
magnitude bound. Both the code and the claim are corrected in the Unreleased
section above.

Kinetic energy is strictly non-increasing across every contact, at every
coefficient, which is asserted at every step of a long run rather than at the
end.

### Tests

- Validation: negative and non-finite coefficients refused, above 1 accepted.
- Zero friction reproduces the pre-M17 trajectory exactly.
- The 2/3 rolling ratio at three different (friction, gravity) pairs, with the
  rolling condition checked physically as "the contact point is not moving"
  rather than through a sign convention.
- Exactly one third of the launch energy gone.
- Backspin reversal: a disc launched forward with backspin rolls out, stops and
  comes back. Nothing in the project could do this before, since it needs spin
  converted into translation.
- Spin-down: a body dropped with spin and no translation loses the spin and
  gains motion from it.
- Static holding on a slope, using a body of infinite inertia so it slides
  rather than rolls: it holds when the coefficient reaches `tan(theta)` and
  otherwise accelerates at exactly `g(sin - mu cos)`. That body is only
  expressible because infinity is per quantity, so infinite inertia means
  "cannot spin" rather than "immovable".
- Friction cannot act in mid-air, however large the coefficient.
- Verified by mutation testing. Nine mutations were applied and seven were
  caught immediately: the impulse sign flipped, the cone removed, the cone
  applied unconditionally rather than as a minimum, the gating on the normal
  impulse removed, the rotational terms dropped from the tangential effective
  mass, the friction torque dropped, and validation dropped.

  One escaped and exposed a real gap. The step contract states that friction is
  computed from the velocity REMAINING after the normal impulse, and that this
  is observable, but nothing tested it: on a flat floor the normal impulse does
  not change the tangential velocity, so both orderings agree. The case that
  distinguishes them is a body whose centre of mass is offset from its disc,
  dropped straight down with no spin. Its tangential velocity before the normal
  impulse is exactly zero, and the impulse then spins it, which is what gives
  friction something to resist. Now tested, and now caught.

  The ninth is an equivalent mutant, and it was measured rather than argued.
  Removing the explicit zero-slide guard changes nothing, because a zero slide
  makes the tangent NaN, which makes the tangential effective mass NaN, which
  fails the negated `!(effective > 0)` check and returns. Confirmed by running
  all ten templates with the guard removed and diffing: byte-identical. The
  guard is kept because relying on NaN propagation reaching a negated
  comparison is fragile, not because the code needs it today.

### Not in this milestone

`malloy_particles` has no friction; particle contacts remain normal-only, and
`scenarios/projectile_arc.scn` still documents that correctly. The solver is a
single pass with no iteration, so a stack of bodies will not stand. That is
where sequential-impulse iteration and then a constraint solver start pulling,
and a constraint solver is where a `Constraint` base class grows, which rule 12
exists to prevent. Named here and deferred rather than left to drift in.

## [M16] - 2026-09-10  (halfplanes: true flat ground)

### Added

- `collide::Halfplane`: everything on one side of an infinite straight line,
  stored as a unit normal and an offset. The normal points OUT of the solid, so
  the signed distance `dot(normal, p) - offset` is positive in free space.
- `overlaps(Circle, Halfplane)` and `contact(Circle, Halfplane)`.
- Ground planes in `RigidSettings`, resolved after body-against-body contacts
  in ascending body then plane order.
- `ground <nx> <ny> <offset>` in the scenario format, for `type rigid`, and it
  may appear more than once.
- `scenarios/flat_ground.scn`: a ramp, a floor and a wall.

### Changed

- The rigid impulse formula moved into `apply_contact`, called by both
  `resolve_contact` (disc against disc) and the new `resolve_ground`. Writing
  it a second time for the plane path is exactly the second copy that becomes a
  third (ADR 0008). No behaviour changed: the existing suite passed unaltered
  across the extraction.

### Architecture Notes

- The reason this exists is the contact NORMAL, not the surface height. A floor
  built from overlapping discs has a normal that points at whichever disc centre
  is nearest, so it SWINGS as a body moves along it: up to 14.48 degrees for
  the radius-0.4 bodies in `scenarios/dropped_bodies.scn`, which documents its
  height ripple as about 0.05 and thereby understates the problem considerably.
  (That 0.05 is the FLOOR's own surface ripple. The locus a radius-0.4 body's
  centre actually rides ripples by 0.0318. The two were quoted together as
  though they described one surface, which is corrected in Unreleased above.) Getting that
  under one degree with discs needs roughly 160 of them. A plane has one normal
  everywhere.
- Circle against halfplane is the only pair in `malloy_collide` with NO
  degenerate case. Every other query has to infer a direction from two centres
  and falls back to +x when they coincide (`contact.hpp`). The plane supplies
  the direction itself, so even a circle whose centre lies exactly on the line
  gets the correct normal rather than a documented arbitrary one.
- The plane stands in as a body of infinite mass and inertia, which is what
  keeps one copy of the impulse formula. Its inverse mass and inverse inertia
  are exactly zero, so it absorbs the impulse without moving, takes no share of
  the positional correction, and its arm cannot matter because that term is
  multiplied by zero. No static early-out is needed: a body that cannot move
  leaves the effective mass at zero and the existing guard returns.
- Normalization happens once at the input boundary, in the scenario loader, so
  the geometry type keeps a strict unit-normal invariant instead of normalizing
  on every query. A direction that cannot be normalized is refused rather than
  silently turned into one, since `(0, 0)` and `(1e-300, 0)` would otherwise
  both look acceptable while meaning different things.
- There is deliberately no `area`, `centroid` or `second_moment_of_area` for a
  halfplane. All three are infinite, and returning 0 the way the invalid-shape
  path does would be indistinguishable from a real answer.
- Body against body is still disc against disc. Oriented boxes and SAT remain
  their own milestone; a halfplane is a signed-distance test, not a
  separating-axis loop.

### What conserves, and what does not

Nothing new. A ground plane is immovable and therefore external to the system,
exactly like a static body, so neither momentum nor energy is conserved in its
presence and neither is meant to be.

The property worth stating is the one that is now exact: a body sliding along a
plane keeps its tangential velocity to the last bit, and picks up no spin at
all, because the normal never turns. The test asserts that with a tolerance of
zero rather than a small number.

One rounding caveat, recorded rather than hidden. On a SLANTED plane the spin a
centred body picks up is about 7e-18 rather than exactly zero. The arm is
parallel to the impulse, so the true cross product vanishes, but `cross`
computes `arm.x * impulse.y - arm.y * impulse.x`, and on a slanted normal those
two products multiply the same pair of components in opposite orders and round
differently. On an axis-aligned plane it is exactly zero, because one factor in
each product is a literal zero.

### Tests

- Validation: a unit normal is required, and a zero, non-unit, infinite or NaN
  one is refused. Ground planes are validated with the rest of the settings, so
  a malformed one is refused before it can produce a NaN normal.
- Contact geometry off-origin and off-axis, including a 3-4-5 plane where both
  components matter, a ceiling that pushes the other way, exact touching
  reported with zero penetration, and the documented separation contract:
  moving the circle by `-normal * penetration` leaves it exactly touching.
- The case that would be degenerate for circle against circle: a centre lying
  exactly on the line still gets the plane's own normal, with no fallback.
- The milestone's point: a body sliding along a flat floor for 3000 steps keeps
  its horizontal velocity EXACTLY and its spin at exactly zero.
- A frictionless body on a 3-4-5 incline, derived in closed form for one step:
  gravity gives `(0, -0.1)`, the contact removes the normal component, and the
  result is `(0.048, -0.036)`, whose magnitude is `g dt sin(theta)` and whose
  direction is down the slope.
- An off-centre contact against a plane DOES generate spin, and mirroring the
  offset mirrors it, so the zero above is a property of the geometry rather
  than of planes being inert.
- A corner made of two planes, so a loop that resolved only the first would
  fail; a zero-radius body falling straight through; and an empty ground list
  reproducing the pre-M16 trajectory exactly.
- Verified by mutation testing. Seven mutations were applied and all seven were
  caught: a non-unit normal accepted, the offset dropped from the signed
  distance, the contact normal not negated, the penetration sign inverted, the
  half-depth dropped from the contact point, only the first ground plane
  resolved, and ground planes left unvalidated.

## [M15] - 2026-09-10  (gravity for rigid bodies)

### Added

- A uniform gravity field in `malloy_rigid`, carried in the new `RigidSettings`
  and applied to every non-static body before the position update, which keeps
  the integration semi-implicit (symplectic) Euler.
- `RigidSettings`, holding restitution and gravity with an `is_valid()` that
  rejects a restitution outside [0, 1] and a non-finite gravity.
- `total_potential_energy(bodies, gravity)` and `total_energy(bodies, gravity)`
  in `malloy::rigid`. The diagnostics line now reports kinetic plus potential,
  so it stays near flat during free fall instead of climbing.
- `gravity <gx> <gy>` is accepted for `type rigid`, alongside the `type
  particles` use it was written for in M12.
- `scenarios/dropped_bodies.scn`.
- `include/malloy/rigid/rigid_settings.hpp`, so a translation unit that needs
  only the settings does not have to include the whole world class. This follows
  the `malloy/particles/particle_settings.hpp` precedent, and `scenario.hpp`
  now includes the smaller header.
- Documentation count guards in the scenario tests. Counts stated in prose go
  stale, and this one had twice, so the numbers are now read back out of the
  documents and compared against reality: the template count in README.md
  against the `scenarios/` directory, and the test-executable count in both
  README.md and docs/00_START_HERE.md against the number CMake actually
  registered, which it passes in as `MALLOY_TEST_EXECUTABLE_COUNT`. A wrong
  number, or a missing one, fails the suite.

### Changed

- BREAKING, C++ API: `RigidWorld` takes a `RigidSettings` where it took a bare
  `math::Real restitution`. M14 added restitution positionally and M15 would
  have added gravity beside it, which is exactly where a transposed pair of
  reals stops being a compile error and starts being a wrong simulation. The
  default is unchanged, so `RigidWorld{sim, bodies}` still means restitution 1
  and no gravity. The `restitution()` accessor is replaced by `settings()`.
- The rigid diagnostics column is labelled `E` rather than `KE`, because it now
  reports kinetic plus potential energy. With no gravity the two are identical,
  so the figures documented in `scenarios/spinning_bodies.scn` and
  `scenarios/tumbling_impact.scn` are unchanged; the wording in the latter was
  updated to match the new label.
- `MALLOY_CHECK_NEAR` and `MALLOY_CHECK_VEC2_NEAR` now FAIL on a NaN. See below.

### Fixed

- `MALLOY_CHECK_NEAR` and `MALLOY_CHECK_VEC2_NEAR` silently passed any NaN.
  Both compared `std::abs(difference) > epsilon`, and every comparison involving
  a NaN is false, so a NaN difference took the passing branch. That affected
  every one of the roughly 370 near-equality assertions in the project at once:
  a test asserting that some quantity was 0 would pass just as happily if the
  code under test returned NaN.

  Both macros now use the negated form `!(difference <= epsilon)`, which is true
  for a NaN and therefore fails. Rebuilding and running all eleven suites with
  the stricter macro produced no new failures, so nothing in the project was
  passing only because of the hole; it was a latent hole rather than a live one.

  Two consequences worth knowing. A NaN tolerance is now rejected as well, so a
  bad epsilon cannot quietly accept every value. And two infinities are no
  longer "near", because infinity minus infinity is NaN: use `MALLOY_CHECK_EQ`
  for a value expected to be infinite.

  Found while mutation testing M15, when a mutation that made
  `total_potential_energy` return NaN for a static body was not caught by an
  assertion written specifically to catch it.

### Architecture Notes

- Gravity is an acceleration, not a force. It is added to a velocity directly
  and never divided by a mass, which is why bodies of different mass fall
  identically. A static body is skipped explicitly: infinity times zero is NaN,
  and without the skip an immovable wall would accelerate downwards forever
  while still refusing to be pushed by anything.
- Rotation under gravity is EMERGENT, not implemented. The field acts through
  the centre of mass and so generates no torque however long a body falls, but a
  contact away from the centre of mass does have a moment arm. Dropping a body
  whose centre of mass is offset from its collision disc makes it rock, and that
  is M14's contact arm driven by M15's field with no new machinery between them.
- `malloy_rigid` still has no force or torque accumulators. Gravity is a setting
  applied in one pass, not a registered force producer.
- Statics are excluded from potential energy, because infinite mass times a
  position is not a number.

### What conserves, and what does not

Total energy is NOT conserved under a constant field, and the amount lost is
exact rather than approximate. Semi-implicit Euler sheds
`(1/2) * (sum of m) * |g|^2 * dt^2` per free-flight step, the same constant
derived for the particle domain in M12 because it is the same integrator on the
same kind of field. `scenarios/dropped_bodies.scn` measures 1.563840e-01 over
its first 500 steps of free fall against a predicted 1.563837e-01.

Linear and angular momentum are not conserved either, and for a more ordinary
reason: gravity and an immovable floor are both external to the bodies.

### Tests

- Zero gravity reproduces the pre-M15 trajectory exactly, position and angle, so
  every scenario written before the setting existed is unaffected.
- The integrator is checked to be semi-implicit rather than explicit: with
  g = (0, -10) and dt = 0.5 one step gives velocity -5 and a centre-of-mass
  displacement of -2.5, not the 0 that explicit Euler would give.
- Gravity accelerates a 0.5 kg body and a 500 kg body identically, and moves an
  immovable one not at all.
- The free-fall energy loss matches the derived constant to 1e-10.
- Potential energy is measured at the centre of mass, not the body origin, and
  an offset centre of mass changes it accordingly.
- A body dropped on a floor lands, stops, and does not sink into it.
- The emergent case: a body with an offset centre of mass resting on a floor
  rocks, which it would not do if the centre of mass were at the disc centre.
- The claim `scenarios/dropped_bodies.scn` is built on is asserted directly:
  two bodies differing tenfold in mass hold the same height, angle and vertical
  velocity to 1e-12 across a fall and a bounce. A companion test breaks their
  shared inertia-to-mass ratio and confirms the agreement then stops, which is
  what shows the bounce depends on `I/m` rather than on mass.
- The check macros now have their own tests, in the smoke executable because it
  links no libraries: ordinary near-equality, NaN on either side, NaN in either
  Vec2 component, a NaN tolerance, infinities, that a failure is reported and
  that a pass is silent.
- Verified by mutation testing. Five mutations to the gravity work were applied
  and four were caught at once: gravity applied after the position update
  instead of before, gravity scaled by mass, the static skip removed, and the
  sign of the potential energy flipped. The fifth, dropping the static skip from
  `total_potential_energy`, escaped, and chasing it found the NaN hole in the
  check macros recorded above. With the macros fixed it is caught. The fixed
  macros were themselves mutated back to the old comparison, which the new
  smoke tests catch, and the README count guard was mutated to a wrong count,
  which the scenario tests catch.

## [M14] - 2026-09-10  (rigid-body contact response)

### Added

- Rigid contact response in `malloy_rigid`. Bodies with a nonzero radius collide
  as discs, and the impulse acts at the contact point rather than at the centre
  of mass, so it generates torque and the bodies tumble.
- `RigidBody2D::radius`, a collision disc centred on the BODY ORIGIN.
- Static bodies: infinite mass and inertia mean immovable, with
  `is_static()`, `inverse_mass()` and `inverse_inertia()`.
- `RigidWorld` restitution, validated to lie in [0, 1].
- `rigid_static <radius> <px> <py> <angle>` in the scenario format, and a
  `restitution` key now accepted for `type rigid` as well as `type particles`.
- `scenarios/tumbling_impact.scn`.

### Changed

- BREAKING, scenario format: `rigid_body` takes eleven fields rather than ten.
  The radius is third, after mass and inertia. `scenarios/spinning_bodies.scn`
  was updated with radius 0, meaning no collision, and its output is unchanged.
  Any scenario file outside this repository using `rigid_body` needs the extra
  field.
- `RigidBody2D::is_valid()` now ACCEPTS infinite mass and inertia. M11 rejected
  them on the grounds that nothing needed statics until contact response did
  (ADR 0007), and a test asserted that rejection. Contact response needs them,
  so the contract changed deliberately and the test changed with it. NaN is
  still rejected, because NaN > 0 is false.
- The diagnostics skip immovable bodies. Infinite mass times zero velocity is
  NaN, and an immovable body carries no momentum or kinetic energy to report.

### Architecture Notes

- The disc is centred on the body origin, not on the centre of mass, and that
  offset is the entire mechanism. A contact normal on a disc centred at the
  centre of mass passes straight through it, giving a zero moment arm, so such a
  body can never be spun by an impact. Offsetting them is what makes contacts
  rotational.
- Immovability is infinity rather than a flag, so `inverse_mass()` and
  `inverse_inertia()` come out as exactly zero and every impulse formula handles
  a static body with no branch: it contributes nothing to the effective mass and
  receives nothing from the impulse.
- Contacts are disc against disc. Oriented boxes need SAT, which
  `malloy_collide` does not have, and that is its own milestone.
- Still no persistent forces and no force or torque accumulators in
  `malloy_rigid`.

### What conserves, and what does not

The contact IMPULSE conserves both linear and angular momentum exactly. It is
equal and opposite and acts at one shared point, so the two angular
contributions are `-(p x J)` and `+(p x J)`.

The positional CORRECTION does not conserve angular momentum. It moves positions
without changing velocities, which shifts the orbital term `m (r x v)` by
`c x (v_b - v_a)` where `c` is the correction. This was found by a failing test
and then isolated by disabling the correction, which made angular momentum hold
to 1e-8. The perturbation is proportional to penetration depth: the long-run
test drifts by about 5e-4, while a single contact with penetration nine orders
smaller drifts by about 5e-9. Linear momentum is unaffected either way, because
the correction never touches a velocity.

This is the usual cost of resolving penetration by moving bodies. It is recorded
in the header and in the tests rather than hidden behind a loose tolerance.

### Tests

- Statics: infinite mass and inertia are valid, report `is_static()`, give
  exactly zero inverses, and cannot be moved by any impulse.
- A head-on contact between discs whose centres of mass are at their disc
  centres exchanges velocities and produces no spin at all, which is the
  control case.
- The milestone's point: an off-centre contact against an immovable body
  produces spin the body did not arrive with, and mirroring the offset mirrors
  the spin, so both torque signs occur.
- A zero radius means the body passes through others untouched.
- Momentum invariants at three restitutions, plus a zero-penetration case that
  isolates the impulse from the correction artefact.
- Restitution 1 conserves kinetic energy across a contact including its
  rotational term; below 1 strictly removes some.
- Verified by mutation testing. Nine mutations were applied and seven were
  caught immediately: rotational terms dropped from the effective mass, arms
  measured from the body origin, a flipped angular impulse sign, and inverse
  mass used where inverse inertia belongs. Two escaped and exposed real gaps,
  both since closed:
  - the relative velocity at a contact ignoring `omega x r`, which needed a
    spinning body with zero linear velocity whose surface is nonetheless closing;
  - a separating pair being impulsed again, which conserves momentum and so
    needed a direct velocity assertion.
  A tenth mutation, removing the infinity special case from `inverse_mass()`, is
  an equivalent mutant: `1.0 / inf` is exactly `0.0` in IEEE 754, verified rather
  than assumed, so the branch is readability and not correctness.

## [M13] - 2026-09-09  (spring networks and deterministic force accumulation)

- The app refactor was triggered by a measurement rather than by taste. The
  four driving loops differed only in a comment, and that comment was the
  rationale for the int64 loop counter: with `steps == INT_MAX` an int counter
  reaches INT_MAX, passes the loop test, and overflows on increment, which is
  the confirmed infinite loop from #4. The fix was replicated four times and
  explained once, so three copies carried a correctness-critical detail with
  nothing saying why it mattered. That is the real cost of the duplication, not
  the line count.
- `drive()` and `positions_of()` are function templates over duck-typed worlds
  and bodies, not base classes. The four worlds share nothing but a `step()`
  returning `StepResult`, and giving them a common base is exactly what rule 12
  forbids. At M10 a comment justified keeping two copies of the position
  extractor; at three copies the project's own threshold says evidence rather
  than coincidence (ADR 0008), and that comment has been replaced rather than
  left contradicting the code.
- The app still contains no physics: no timestep arithmetic, no velocity
  updates, no trigonometry, no division by mass. Rule 14 holds in substance.
### Added

- `malloy_springs` (STATIC, `malloy::springs`): `Spring`, `SpringNetwork`,
  `SpringBody2D`, the pure `accumulate_spring_forces` kernel, and `SpringWorld`,
  plus momentum, kinetic and elastic-energy diagnostics.
- `malloy_springs_tests`.
- `type springs` in the scenario format, with `spring_body` and `spring` keys.
- `scenarios/spring_chain.scn`.
- `docs/decisions/0008-spring-world-is-a-local-composition-boundary.md`.
- `CLAUDE.md` rule 17, so the ADR 0008 boundary is enforced by the rule list and
  not only by the ADR.

### Architecture Notes

- Springs got their own domain rather than going into `ParticleWorld`. Gravity
  was environmental configuration, one setting applying to everything, so M12
  folded it in. A spring network is interaction topology, which is new state.
  Admitting it into `ParticleWorld` would have admitted cloth, rods, distance
  constraints, cables and breakable joints by the same argument, until the
  particle domain became the general physics engine.
- This is the first many-to-one force pipeline here: a body may be an endpoint
  of several springs and must receive every contribution.
- `accumulate_spring_forces` is a pure kernel. It reads body state, adds into a
  force buffer, and neither integrates nor mutates a body, so a later force
  producer can reuse the pipeline. `SpringWorld` composes it with integration.
- The step contract is fixed and documented: clear the accumulator, evaluate
  springs in stable network order, accumulate equal and opposite endpoint
  forces, integrate bodies in stable index order. Both orders are observable
  rather than incidental, because floating-point addition is not associative
  (docs/04).
- `SpringWorld` is a LOCAL composition boundary, not the engine-wide force
  architecture (ADR 0008). Generalising it into a shared force-provider API is
  deferred until several genuinely different producers exist, because designing
  that interface from one example would be choosing between `step(dt, forces)`,
  `apply_forces`, `accumulator()`, `ForceGenerator` and similar on no evidence.
- The five lines of translational integration duplicated from `ParticleWorld`
  are intentional, with an explicit trigger: if a third domain independently
  needs the same path, reassess extracting a shared integrator. Two copies can
  be coincidence, three are evidence.
- `SpringBody2D` is its own type rather than a reused `Body2D` or `Particle2D`,
  so `malloy_springs` depends on no other domain.
- Rigid-body spring attachment points and the torque they generate stay
  deferred. They would add attachment transforms, torque accumulation and
  angular integration on top of spring topology and damping, which is too many
  concepts for one milestone.

### The spring-damper formulation

For a spring from body a to body b:

```text
d   = x_b - x_a
L   = |d|
n   = d / L                 unit vector, a toward b
e   = L - rest_length       positive when stretched
v_r = (v_b - v_a) . n       positive when separating

F   = (stiffness * e + damping * v_r) * n
F_a = +F
F_b = -F
```

Signs check on both cases. Stretched puts F along +n so the pair contracts;
compressed puts it along -n so they push apart; separating gives a force that
opposes the separation. `F_a + F_b` is exactly zero by construction, which is
why a spring network cannot change total momentum at any stiffness or damping.

Damping uses the AXIAL relative velocity, not the full relative speed. A damper
resists motion along its own axis, and the full magnitude would lose the sign
that makes it oppose rather than drive the motion.

A spring whose endpoints are coincident has no axis and contributes nothing; any
direction would be equally arbitrary.

### Tests

- Hooke's law with exact hand-computed values, in extension and in compression,
  and zero force at rest length with no relative motion.
- Damping opposing relative axial motion in both directions, and a case where
  the relative velocity has a perpendicular component that must not contribute:
  axial 3 of a relative (3,4), so a full-magnitude implementation gives 10
  instead of 6 and a perpendicular leak shows as a nonzero y.
- Many-to-one accumulation, with two springs of DIFFERENT stiffness on one body
  so neither contribution can be mistaken for the total, and the whole-network
  sum being zero whatever the topology.
- That the kernel adds rather than assigns, by pre-filling the buffer.
- Removing one spring changing only that spring's contribution.
- A self-spring, out-of-range endpoints, coincident endpoints, a mismatched
  force buffer, and non-finite values, each handled explicitly.
- End-to-end behaviour a force-only library could not test: a stretched spring
  actually contracts, an undamped network holds kinetic plus elastic within the
  integrator's drift, and a damped one loses more than half.
- Verified by mutation testing: eleven broken implementations each make the
  suite fail, including the four called for by name (accumulation replaced with
  assignment, only the first incident spring processed, the same sign applied to
  both endpoints, and damping using the full relative speed) plus a flipped
  axis, a flipped damping sign, an ignored rest length, an uncleared
  accumulator, and each of the three validation guards removed.

## [M12] - 2026-09-09  (ballistics)

### Added

- Uniform `gravity` in `ParticleSettings`, applied before the position update so
  the integration stays semi-implicit (symplectic) Euler, matching `NBodyWorld`.
- `total_potential_energy` and `total_energy` in `malloy_particles`.
- A `gravity` key for `type particles` scenarios.
- `scenarios/projectile_arc.scn`.

### Changed

- The terminal app reports total energy rather than kinetic energy for particle
  scenarios. With zero gravity the two are identical, so
  `bouncing_particles.scn` still reports 6.82500000e+00 and only the column
  label changed.

### Architecture Notes

- Ballistics shipped as gravity inside `malloy_particles`, not as a separate
  library. A 2D projectile is a colliding particle under gravity, and a
  dedicated domain would have duplicated almost all of `malloy_particles` to add
  one setting. ADR 0006's "duplication beats abstraction" was about a few small
  fields, not a whole world.
- Gravity is world configuration, not body state, so `Particle2D` is unchanged
  and ADR 0006 is untouched. It defaults to zero, which is asserted to reproduce
  the pre-gravity behaviour exactly rather than merely closely.
- No force or torque accumulators were introduced. A uniform field is applied
  directly, so the accumulation-order determinism surface flagged during M11
  still does not exist.

### The energy invariant is NOT conservation

Semi-implicit Euler under a constant field does not conserve energy. Deriving
the step:

```text
v' = v + g dt
x' = x + v' dt
E  = (1/2) m |v|^2 - m (g . x)
E' - E = -(1/2) m |g|^2 dt^2
```

so energy falls by exactly `(1/2) m |g|^2 dt^2` every free-flight step. This is
a constant secular drift, not the bounded oscillation a symplectic integrator
gives on a bounded orbit, because projectile motion is unbounded.

The tests therefore assert the exact per-step change rather than approximate
conservation, and the same for momentum: `dp = (sum m) g dt` exactly per step.
An exact statement of what the integrator does is a stronger test than a loose
statement of what it nearly does, and it does not require claiming something
false. `scenarios/projectile_arc.scn` documents the figure for its own values.

### Tests

- Zero gravity reproduces the pre-gravity behaviour to exact equality over 400
  steps, which is the backward-compatibility guard for every earlier scenario.
- A single hand-computable step pinning that gravity is applied before the
  position update: `g = (0,-10)`, `dt = 0.5` gives velocity -5 and position
  -2.5, distinguishing semi-implicit Euler from both explicit Euler (0) and the
  exact half-a-t-squared solution (-1.25).
- Gravity accelerates equally regardless of mass, with both components nonzero.
- The exact momentum change and the exact energy drift over long runs, each
  asserted against a hand-computed figure, with a check that the drift is far
  larger than the tolerance so the assertion is not vacuous.
- Potential energy sign pinned on both axes, not just the one gravity usually
  uses.
- A dropped ball bounces and settles on the floor over 20000 steps.
- Non-finite gravity is rejected by validation.
- Verified by mutation testing: six broken implementations each make the suite
  fail, including gravity applied after the position update (explicit Euler
  order), integrated with `dt` squared, scaled by mass as though it were a force
  rather than an acceleration, potential energy with a flipped sign or using
  velocity instead of position, and validation dropping the finite check.

## [M11] - 2026-09-09  (2D rigid bodies)

### Added

- `malloy_rigid` (STATIC, `malloy::rigid`): `RigidBody2D` (pose plus mass
  distribution), `MassProperties` and `mass_properties` from a shape and a
  density, the explicit parallel-axis `shift_inertia`, world/local conversions,
  `velocity_at`, a concrete `RigidWorld` with pose integration and
  `apply_impulse_at`, and total linear momentum, angular momentum and kinetic
  energy diagnostics.
- Area properties in `malloy_collide`: `area`, `centroid`, and
  `second_moment_of_area` about the centroid, for `Circle` and `Aabb`. Pure
  geometry, with no density and no mass anywhere.
- `malloy_rigid_tests`.
- `type rigid` in the scenario format, with a `rigid_body` key carrying mass,
  inertia, the local centre-of-mass offset, pose, and both velocities.
- `scenarios/spinning_bodies.scn`.

### Architecture Notes

- Implements ADR 0007. `RigidBody2D` is its own type rather than a widened
  `nbody::Body2D`: the two obey different equations of motion, and gravity has
  no use for an angle. `Body2D` and `Particle2D` are untouched.
- The three responsibilities ADR 0007 required to stay separable are separate:
  shape area properties live in `malloy_collide` with no density; mass-property
  construction and the parallel-axis step live in `malloy_rigid`; integration
  lives in `RigidWorld`. A centroid mistake therefore fails a geometry test
  with an exact closed-form expected value, never a rotational one.
- `inertia` is documented as being about the centre of mass, and `r` is measured
  from the centre of mass everywhere it appears. One documented reference point
  is what stops a parallel-axis term being applied twice or not at all.
- `step()` translates the CENTRE OF MASS and derives the body origin from it, so
  a body whose origin is offset orbits its centre rather than spinning about the
  wrong point.
- The angle is not wrapped by integration. Canonicalisation stays a separate
  concern with one owner (ADR 0007), and a test pins that the angle keeps
  accumulating past 2*pi.
- Impulse-only: no persistent forces, no force or torque accumulators, and no
  rigid-body contact response. Accumulators would introduce a determinism
  surface (accumulation order across callers is observable, as pair order was in
  M10) and nothing needs them yet. Forces belong with ballistics.
- Static or infinite-mass bodies are not represented. Nothing needs them until
  contact response does, and inventing a representation early would be
  speculative (rule 11).
- Third domain, third concrete runner, one more `switch` arm. `malloy_sim_core`
  is still exactly three types.

### Tests

- Every rotational test uses one deliberately asymmetric body: origin away from
  the centre of mass, nonzero angle, inertia not 1, mass not 1, both velocity
  components nonzero, and nonzero spin. Per `docs/05`, a body missing any of
  these hides a whole class of mistake.
- Mass properties against closed-form values with a density that is not 1, plus
  a cross-check against the textbook `I = mR^2/2` and `I = m(w^2+h^2)/12`
  relations, so a formula and its cross-check cannot both be wrong the same way.
- Parallel-axis with a nonzero distance, and a bad distance returning the input
  rather than a plausible wrong answer.
- Pose round-tripping, a quarter turn pinning counter-clockwise as positive, and
  a centre of mass that is the origin plus the ROTATED offset.
- `velocity_at` evaluated at the centre of mass, one unit away from it, and at
  the body origin, which is the case that distinguishes an arm measured from the
  centre of mass from one measured from the origin.
- An offset spinning body whose centre of mass must not move while its origin
  swings a quarter turn around it.
- Invariants: with no impulses, linear momentum, angular momentum and kinetic
  energy hold over a 5000-step run.
- Impulses: through the centre of mass changes linear velocity only; off centre
  changes angular velocity by exactly `(r x J)/I` with both components of `r`
  and `J` nonzero; mirroring the arm mirrors the spin, so both torque signs
  occur; and total momentum changes by exactly `J` and `p x J`.
- Verified by mutation testing: twelve broken implementations each make the
  suite fail. They include the torque arm measured from the body origin, a
  flipped cross-product sign, a clockwise `rotate`, a wrong-signed `omega x r`,
  `step` moving the origin instead of the centre of mass, angular momentum
  missing either its spin or its orbital term, parallel-axis using `m*d`, mass
  properties dropping density from the inertia, and both second-moment constants
  being wrong. All twelve were caught on the first attempt, which is the
  asymmetric-body rule from `docs/05` doing its job.

## [M10] - 2026-09-06  (colliding particles + multi-domain dispatch)

### Added

- `malloy_particles` (STATIC, `malloy::particles`): `Particle2D`,
  `ParticleSettings`, and a concrete `ParticleWorld` with non-rotational contact
  response (positional correction split by inverse mass, plus an impulse along
  the contact normal), wall containment, and `total_momentum` /
  `total_kinetic_energy` diagnostics.
- `malloy_particles_tests`.
- A `type` key in the scenario format selecting the domain, with `restitution`,
  `bounds`, and `particle` keys for the particles domain.
- `scenarios/bouncing_particles.scn`, the first non-gravity template.

### Changed

- `Scenario` carries a `ScenarioType` tag and both domains' field sets. `type`
  defaults to `NBody` when absent, so the format change is additive and both
  existing templates still parse and run byte-identically.
- `apps/nbody_terminal/main.cpp` dispatches on that tag to one concrete runner
  per domain, and reports the quantities each domain actually conserves.
- `print_view` takes a point list rather than a body list, so both domains share
  the ASCII view without either knowing the other's type.

### Architecture Notes

- This is the first milestone with two domains, and it is what ADR 0006 was
  waiting for: the `type` key was introduced only once a second world type
  actually existed. The whole dispatch mechanism is one switch and one concrete
  runner per domain. No base class, no virtual step, no registry, and
  `malloy_sim_core` is unchanged at three types.
- `Particle2D` is a separate type rather than a widened `nbody::Body2D`.
  Gravity has no use for a radius, and `Body2D` is documented as pure
  simulation state, so each domain owns its own concrete state instead. This
  also settles the M9 question of where a collision radius lives.
- M10 was re-scoped from rigid bodies to colliding particles, so collision
  became demonstrable one milestone sooner. Rigid bodies (orientation, angular
  velocity, torque) moved to M11.
- Walls are immovable, so they carry momentum away. Momentum is a conserved
  quantity only for a run where nothing touches a wall, and the tests and the
  template both say so rather than asserting a conservation that does not hold.

### Tests

- Invariants: particle/particle collisions conserve momentum at every
  restitution, restitution 1 also conserves kinetic energy exactly, and anything
  below it strictly removes energy.
- Exact hand-computed results: equal-mass head-on elastic collision exchanges
  velocities; restitution 0 leaves no separation at all; free flight moves by
  exactly `velocity * dt`.
- All four walls, each a separate branch, with position and both velocity
  components asserted.
- Containment over a 4000-step run in a crowded box, and no energy created from
  nothing over a 3000-step elastic run.
- Determinism to exact equality, and validation of settings, particles, and a
  particle too large for its box.
- Multi-domain parsing: absent `type` still means nbody, a key from the wrong
  domain is a line-numbered error, an unknown type is rejected by name, `type`
  after a domain key is rejected, and every new key's field count is checked.
- Verified by mutation testing. Nine mutations were applied; two escaped and
  exposed real coverage gaps, both since closed:
  - re-impulsing an already separating pair conserves both momentum and energy,
    so no invariant could see it; it needed a direct velocity assertion.
  - splitting the positional correction by the wrong mass is invisible with
    equal masses and never touches velocity; it needed an unequal-mass pair.
  A third mutation (resolving each pair twice) is NOT caught. It was originally
  recorded here as an equivalent mutant on the strength of reasoning; measuring
  it afterwards disproved that. Diffing a full 6000-step run shows the results
  diverge from about step 4500, in the eighth significant digit and growing,
  because the doubled pass applies an extra rounding-level positional
  correction. It is a change in update order, not a physics error, and no
  portable test can catch it: the only assertion that would is a hardcoded
  golden value, which asserts the cross-toolchain bitwise determinism docs/04
  explicitly declines to claim.

## [M9] - 2026-09-06  (collision primitives)

### Added

- `malloy_collide` (STATIC, `malloy::collide`): `Circle` and `Aabb` shapes with
  their own validation, cheap `overlaps` tests, and `contact` queries returning
  `std::optional<Contact>` (normal, penetration depth, contact point) for all
  three shape pairs.
- `malloy_collide_tests`.

### Architecture Notes

- `malloy_collide` depends only on `malloy::math` and knows nothing about
  `Body2D` or any simulation type, exactly as `malloy_ascii` knows points rather
  than bodies. Pairing a body with a shape is the caller's job, so
  `malloy_nbody` stays free of collision concerns and `Body2D` keeps its
  documented scope of position, velocity, and mass.
- Shipped as a support library, not a domain: it has no world and no scenario
  template, so rule 16 does not apply to it. M10 (rigid bodies) is what will
  make collision demonstrable.
- Contact conventions are fixed and documented: the normal points from `a` to
  `b` and is unit length, penetration is never negative, and moving `b` by
  `+normal * penetration` separates the pair exactly. Shapes that merely touch
  produce a contact with zero penetration rather than none, because the boundary
  is exactly representable and therefore testable.
- Every configuration where the normal is geometrically undefined has a fixed,
  documented answer rather than a NaN: coincident circle centers and an exactly
  centered circle inside a box both give +x, and an equal box overlap on both
  axes resolves along x. Fixed choices keep degenerate cases repeatable
  (docs/04 determinism).
- No broadphase. Pair testing is the caller's loop, matching the existing O(n^2)
  gravity loop. A spatial hash is the right answer when N actually hurts, and
  building it now would be speculative infrastructure.
- No new `StepStatus` values were needed, so `malloy_sim_core` is unchanged and
  still contains exactly three types (ADR 0004, ADR 0006).

### Tests

- Separated, exactly touching, and overlapping cases for all three shape pairs,
  with hand-computed penetration depths and unit normals including diagonal
  ones.
- Degenerate and hostile input: coincident centers, zero-radius circles,
  zero-area boxes, inverted boxes, NaN and infinite coordinates and radii, a
  circle centered exactly inside a box, and coordinates large enough that both
  the squared distance and the squared radius sum overflow.
- A round trip asserting the convention actually works: moving `b` by
  `+normal * penetration` leaves the pair exactly touching.
- A 61x61 sweep asserting `overlaps` and `contact().has_value()` agree, since
  they are separate code paths that could silently diverge.
- Verified by mutation testing: nine broken implementations (flipped normal,
  dropped touching case, removed coincident fallback, deepest-axis separation,
  forgotten radius in the inside case, changed tie-break, both dropped
  validation clauses, and removed overflow guards) each make the suite fail.
  The overflow mutation initially survived, which showed the first version of
  that test never reached the guard; the test was corrected rather than the
  claim being softened.

## [M8] - 2026-09-06  (simple 2D debug visualization)

### Added

- `malloy_ascii` (STATIC, `malloy::ascii`): `Viewport`, `fit_viewport` (bounding
  box of the finite points plus a margin, widened when an extent is zero), and
  `render` (points into a framed character grid, y up, with out-of-view and
  non-finite points clipped).
- `malloy_ascii_tests`.

### Changed

- `apps/nbody_terminal/main.cpp` prints an ASCII view of the body positions
  after each diagnostics line. One viewport is held for the whole run, seeded
  from the initial state and only ever grown, so successive frames share a
  scale and a near-stationary body keeps its cell.

### Tests

- Grid placement (center, y-up orientation, custom characters), clipping of
  out-of-view points, empty input, and `fit_viewport` margin and
  degenerate-extent behavior.
- Boundary and malformed input: non-finite coordinates, a zero-extent viewport,
  and non-positive grid sizes, each of which must degrade to an empty or
  clamped grid rather than index out of range.

### Architecture Notes

- `malloy_ascii` depends only on `malloy::math`: it knows about points, not
  bodies, so the physics libraries stay free of presentation code.
- Framing policy (which viewport a frame shows) lives in the app; the library
  only fits and draws.
- Still no graphics API, no terminal control sequences, and no CLI parser.

## [M7] - 2026-06-19  (scenario/config loading)

### Added

- `malloy_scenario` (STATIC, `malloy::scenario`): a minimal line-based text
  parser turning a scenario file into `{SimulationSettings, NBodySettings,
  bodies, steps, output_every}`. Parsing returns a result (line number +
  message) and never throws; semantic validation stays in `NBodyWorld`.
- Example scenarios in `scenarios/` (`two_body.scn`, `three_body_triangle.scn`).
- `malloy_scenario_tests`.

### Changed

- `apps/nbody_terminal/main.cpp` loads and runs a scenario file given as its
  single argument; with no argument it runs the built-in scenarios. The report
  handles any body count (N<2 omits the separation column).

### Architecture Notes

- No CLI parser and no serialization library: a single positional path and a
  hand-rolled plain-text format. Config parsing lives in its own library, not
  in the dumb app or the physics library.

## [M6] - 2026-06-19  (N-body diagnostics)

### Added

- Whole-system N-body diagnostics in `malloy_nbody`
  (`include/malloy/nbody/diagnostics.hpp`): `total_kinetic_energy`,
  `total_potential_energy` (softened), `total_energy`, `total_momentum`,
  `center_of_mass`, `total_angular_momentum`.
- A second hardcoded demo scenario: a rotating equilateral three-body (Lagrange)
  configuration, exercising N>2.

### Changed

- `apps/nbody_terminal/main.cpp` refactored to run multiple scenarios via a
  shared helper and report system diagnostics (separation, total energy, total
  angular momentum).

### Tests

- Known-value diagnostics test and an N=3 conservation test (linear momentum to
  machine precision; energy and angular momentum bounded over a run).

### Architecture Notes

- The app stays dumb: still no CLI/config; all diagnostics live in the library.

## [M5] - 2026-06-19  (terminal N-body demo)

### Added

- `apps/nbody_terminal/main.cpp` now runs the hardcoded normalized sun + planet
  orbit (G=1, dt=0.001, softening=1e-6, 10000 steps), printing radius and
  specific orbital energy every 1000 steps and returning nonzero on
  validation/step failure.
- `malloy::nbody::specific_orbital_energy` (`include/malloy/nbody/diagnostics.hpp`).

### Changed

- `malloy_nbody_terminal` now links `malloy::nbody`.

### Tests

- Specific-orbital-energy known-value and approximate-conservation tests.

### Architecture Notes

- The app stays dumb: all physics (including the energy formula) lives in the
  library, not `main.cpp`.

## [M4] - 2026-06-19  (malloy_nbody)

### Added

- `malloy_nbody` (STATIC, `malloy::nbody`): `Body2D`, `NBodySettings`,
  `NBodyWorld` with softened pairwise gravity and semi-implicit Euler in the
  documented update order.

### Tests

- `malloy_nbody_tests`: all 11 required M4 cases (settings/state validation,
  single-body zero acceleration, softening no-NaN, force symmetry, determinism,
  near-circular two-body orbit).

### Architecture Notes

- `NBodyWorld` is concrete; validation returns `StepStatus` and never throws.

## [M3] - 2026-06-19  (malloy_time + malloy_sim_core)

### Added

- `malloy_time` (INTERFACE, `malloy::time`): `FixedStep`.
- `malloy_sim_core` (STATIC, `malloy::sim_core`): `SimulationSettings`,
  `StepStatus`, `StepResult`.

### Tests

- `malloy_time_tests`, `malloy_sim_core_tests`.

### Architecture Notes

- `malloy_sim_core` kept tiny: no engine kernel, no polymorphism (ADR 0004).

## [M2] - 2026-06-19  (malloy_math)

### Added

- `malloy_math` (INTERFACE, `malloy::math`): `Real = double`, `Vec2`, and
  vector/scalar helpers (`dot`, lengths, distances, `normalize`, `approx_equal`,
  `is_finite`).
- `MALLOY_CHECK_VEC2_NEAR` test helper.

### Tests

- `malloy_math_tests`.

## [M1] - 2026-06-19  (CMake skeleton and smoke test)

### Added

- Initial CMake skeleton and `CMakePresets.json` (Visual Studio 2026 MSVC
  debug/release).
- `malloy_nbody_terminal` app stub and `malloy_smoke_tests` CTest target.
- MIT `LICENSE`; project planning docs.

### Tests

- Smoke test passes through CTest.

### Architecture Notes

- Locked C++20 + CMake + VS Code + MSVC baseline. No physics code yet.
