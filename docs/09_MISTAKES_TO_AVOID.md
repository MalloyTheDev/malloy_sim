# 09 - Mistakes To Avoid

1. Turning `malloy_sim_core` into an engine kernel.
2. Adding rendering before terminal N-body works.
3. Adding ECS before `std::vector<Body2D>` actually fails.
4. Using real astronomical SI values in the first demo.
5. Using `float` for positions/velocities.
6. Enabling fast-math for physics.
7. Letting `main.cpp` contain physics formulas.
8. Creating empty folders and fake architecture.
9. Making CMake clever too early.
10. Expanding scope immediately after M5.
11. Writing a symmetric test, which a wrong implementation can pass
    (`docs/05`, "Prefer asymmetric configurations").
12. Fitting a statistical tolerance to the run it checks, or reseeding until a
    check passes (`docs/05`, ADR 0010).
13. Reaching for `<random>`, `rand`, a time-based seed or a global generator
    (ADR 0010).
14. Trusting a documented figure that no `# check` line compares against a run
    (`CLAUDE.md`, Template library).
15. Using the slope of a formula without checking it. It can be infinite where the value
    is a good one (`malloy_formula`, ADR 0027).

## Scope creep watchlist

Do not add any of the following until a dedicated post-M5 milestone explicitly
calls for it:

a graphics library (Raylib, SDL, GLFW, SFML), a GUI toolkit (Dear ImGui) or
window, input or drawing code anywhere but `malloy_viewer`, quantum, ECS,
serialization beyond scenario and scene files, CLI parser, logging framework, asset
manager, threading beyond what the next paragraph allows, or a package manager.
One thread steps a run. Another may step other whole runs, made from copies, and may run a
script, read a file and build a shape (approved on 2027-01-02, ADR 0032). It gets a copy and hands
back a finished thing. No two threads touch one run, and no library starts a thread.
A scene folder that holds its models and materials is part of the scene file, not an
asset manager. Scenes were approved on 2027-01-01 (ADR 0013).
(The pure render model and camera mathematics in `malloy_view3d` belong there:
it has no graphics dependency, ADR 0012.)

Plugins are permanently rejected, as are scripts that compute physics and a
general-purpose game or level editor. Scripts and nodes that make objects for a
scene are allowed (ADR 0025, ADR 0027), and so is shaping the models a scene holds (ADR 0028).
A node that a person makes is a group, a formula
or a script in the scene, and never a library that the program loads. Formulas are allowed inside a recipe in a scene file, and
still not in `.scn` files or packs. Sculpting, rigging, unwrapping and painting textures, and
cleaning up scans are not allowed. The rejected ones are not on the list above, because that list means
"not before its milestone". A data-driven custom-universe builder, with
user-defined constants and laws that still run as a deterministic simulation,
is planned as a future milestone candidate
([#107](https://github.com/MalloyTheDev/malloy_sim/issues/107)). It is not
shipped.

Being on this list means "not before its milestone", not "unwanted". Rendering
in 3D, with the windowing, input and camera that come with it, had its
milestone in M41 (raylib, the viewer only, ADR 0012). The GUI over the viewer
was authorized and is in, within its scope report; its checks on a Windows
display are still to do
([#81](https://github.com/MalloyTheDev/malloy_sim/issues/81)). Making scenarios
in the app was approved on 2027-01-01, within its own scope report (ADR 0018): its
libraries are in, its screens are not. Install and export rules
had theirs when the libraries became a package, approved the same day
([#82](https://github.com/MalloyTheDev/malloy_sim/issues/82), ADR 0019). The
mistake is adding any of them early, not adding them.

Several items that were on this list have since had their milestone and are no
longer scope creep: config files (the scenario format, M7), collision geometry
(M9), rigid bodies (M11), and 3D, which began with `Vec3` and 3D gravity (M19)
and has since given all five domains a 3D form, quaternions, the inertia tensor as a
construction step, and 3D contact geometry (M20 to M34), and M40 added the
per-point contact solver, and M41 the real-time viewer. What remains of 3D,
immovable 3D bodies and viewer and GUI features beyond #81 and ADR 0018 among it,
is still gated, and each piece needs its own milestone (`CLAUDE.md` rule 6,
`docs/07_POST_M5_ROADMAP.md`).

The rule is the "until" clause, not the list. A list of names goes stale as
milestones land; the discipline of requiring a milestone first does not.
