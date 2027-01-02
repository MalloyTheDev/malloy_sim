# Scope report: changing a world while it runs

Written 2027-01-01 against `main` at `8de7bc2`. `CLAUDE.md` and proposed ADR
0013, section 4, ask for this report before a milestone. No integrator, solver,
force or tolerance changes, so the parts about a continuous model do not apply;
what must not change takes their place.

Evidence is marked **run** (run locally), **read** (in this repository) or
**inferred**.

## 1. Need and consumer

The owner described the app on 2027-01-01 as one running world that people build
in: objects are added, thrown, changed and removed while it runs, and it can go
back to the start. The same day they asked for the sciences as libraries for
games. Both need the same calls.

- **A person in the app** adds a moon, changes its mass, throws it, deletes it,
  and goes back to the start to try again.
- **A game or another program** links one domain library and spawns, removes and
  pushes bodies between steps.

## 2. Scope

**In this step: the worlds.** Calls to add, remove and replace an object, to
replace the settings and to push an object, on all ten worlds, each in its own
domain library. `moment()` (ADR 0018) then gives the objects and settings the
world has now, and not those it started with.

**After the design for the whole app: the record.** Changes as plain data with
their ticks, going back to any tick by replaying, and undo. A trial outside the
repository did this for one world and repeated every run to the last bit. The app
is to hold several sciences in one scene, with one list of changes and one undo,
and names for objects that outlast an index. So it waits for that design.

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| Screens | The viewer's world view is designed separately and will call this. |
| A file that holds a changed run | A new format, which is the owner's decision. |
| Changing `dt` in a running world | Elapsed time is the tick times `dt`, and every stability check is made for one `dt`. Playback speed is the front end's. |
| A force on one body, from another science or from a person dragging it | It has to enter the step, as the force setting does (section 3). CLAUDE.md rule 5 wants a milestone for it. |
| Joining, splitting or breaking bodies | New physics, not a change between steps. |
| Immovable 3D bodies | #74. |

## 3. Evidence

| Fact | Where | Class |
|---|---|---|
| A world had no call that changes its bodies or settings, but for `RigidWorld::apply_impulse_at` | the worlds' headers | read |
| A failed step swaps the old buffers back, and nothing outside a step reads the spare ones | docs/04 | read |
| The rigid worlds keep the last step's contact impulses, each with two indices, pairs first and then planes, in the order they were detected | `warm_contacts()` | read |
| A spring world checks the stability of its network once, when it is built | `springs.cpp`, `springs3d.cpp` | read |
| A thermal wall draws from a stream that is seeded when the world is built | ADR 0010 | read |
| A run continued from its bodies alone differs where bodies rest on each other, by up to 1.7e-6 in `box_stack` | `docs/research/scenario-making/SCOPE.md` | run |

**A push in every step.** Five unit boxes of mass 1 in a stack, friction 0.5, `dt`
0.005, 2,000 steps, with the same constant force given in three ways (**run**). The
numbers are how far the furthest box was from its place at the end:

| Force on each box | As a setting | By replacing | By an impulse |
|---|---|---|---|
| 20 down, no bounce | 1.3e-5 | 7.7e-2 | 1.3e-5 |
| 200 down and 3 sideways, no bounce | 1.2e-3 | 1.5e-1 | 1.2e-3 |
| 20 down, no bounce, no gravity | 8.5e-6 | 4.6e-2 | 8.5e-6 |
| 20 down, restitution 0.5 | 1.3e-5 | 7.7e-2 | 1.3e-5 |
| 200 down and 3 sideways, restitution 0.5 | 1.2e-3 | 1.6e-1 | 1.2e-2 |
| 20 down, restitution 0.5, no gravity | 8.5e-6 | 1.0e-2 | 1.1e-2 |

In the last case the stack also trembles, at up to 0.4. The impact phase bounces
what arrives faster than gravity and the force setting explain, and it cannot know
about a push from outside.

## 4. How it is built

- **The point worlds** (gravity, particles, charges): the object is asked its own
  `is_valid()`, and a particle whether it fits between the walls, which is all that
  `validate()` asks of it. Settings are validated with the whole world.
- **The spring worlds**: the changed bodies, network and forces are put together
  beside the old ones, screened for stability and validated, and only then take
  their place.
- **The rigid worlds**: as the point worlds, and the remembered contacts are
  dropped and renumbered as ADR 0020 says. Renumbering keeps their order, which
  the next step's matching relies on.

## 5. What must not change

- A run without changes: every state, report line and template result, bit for
  bit.
- The step contracts, the solvers, and every tolerance.
- The domain libraries' dependencies.

## 6. Risks

| Risk | How it is handled |
|---|---|
| A stale index in a contact or a spring after a removal | Each node of a network is removed in turn and the springs compared with a list made by hand. Boxes are taken out of a stack and every contact that is left is compared with the one it was. |
| A refused change that leaves half of itself | Each refusal is followed by a comparison of the whole state, and of the next 50 steps with a world that was never asked. |
| A remembered impulse that the new settings would not allow | The remembered friction is cut to the new limit. A box and a ball on a slope whose friction is lowered must move as in a world built with it. |
| A body dropped inside another | Allowed, as at the start of a scenario. The solver pushes them apart. |
| A network that is stable until one more spring | The stability check runs on the changed network, and refuses. |
| A caller hands over a reference into the world's own list | Tested for each call. |

## 7. Tests and acceptance

`tests/world_changes.hpp` holds what all ten worlds promise, and each domain's own
test executable asks it of its worlds:

- a change before the first step gives the world that had it from the start, for
  each object in turn, over 50 steps;
- a refusal leaves the whole state as it was, and has the right status;
- gravity or another number can be changed and put back with nothing of the detour
  left;
- a push is the same as replacing the velocity, where nothing is remembered;
- a world can be emptied and filled again.

Then, by domain: springs and contacts renumbered, friction lowered under a resting
box and ball, the random stream and the wall
tallies carried over, momentum conserved after a change, and in the 3D rigid world
an impulse at a point of a turned, spinning box, and a stack pushed in every step.

All 33 templates run as before.

## 8. State

The calls are in the repository. The record of changes, going back and undo are in
`malloy_scene` (`docs/research/scene/SCOPE.md`, ADR 0022). The viewer changes
and removes things and changes settings through it. It throws things too, which is a
push, and does not add anything yet.
