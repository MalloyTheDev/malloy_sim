# ADR 0026 - Everyday Pressure Is One Kind Of Pipe

## Status

Accepted. The owner approved the design on 2027-01-02. It is step 5 of the order of work
(`docs/07_POST_M5_ROADMAP.md`, ADR 0013).

What is built is the library, `malloy_pipes`, and tanks and pipes in a scene with six scene
files. The screens are not built.
The scope report is `docs/research/everyday-pressure/SCOPE.md`.

## Context

The owner asked for water science that is not only planets: pressure and what goes with it,
in a world that is changed while it runs. Two kinds of people need it: one who puts up a
tank, drills a hole, joins a pipe, turns a pump and reads what happens, and one who links a
library into a game and wants plumbing that behaves. Later steps need it too: pressure at
depth for boats (step 9), and feed water and pumps for a kettle and a power plant (11, 13).

Water in pipes can be a great deal: pressure waves, air, half-full pipes, heat. What can be
proved first is water that fills its pipes. There are formulas, measurements and a public
program to prove it against.

## Decision

**Everyday pressure is one library with one kind of pipe.** Pipes join tanks, junctions,
lakes and the open air. A hole, a tap, a nozzle, a valve, a check valve and a pump are
values of a pipe. They differ in one term of the same law.

**Pipes are always full, and water does not give way.** It has weight and has to be set
moving, so it swings and takes time to start. The bang of a slammed valve (water hammer),
air in pipes and heat in the water are other steps.

**All flows and levels are solved together, once for each step, and the step is implicit.**
There is no largest step. It is the implicit midpoint while dt can follow a pipe, and is
taken nearer to the end of the step where it cannot (docs/04, How pipes step). No water is
lost at any dt, to rounding. The energy that the size of the step costs is never below 0 and
is counted on a line of its own, never hidden in friction.

**The network solver stays private until a second science needs it.** That is probably
circuits, step 15. Its headers sit in `include/malloy/pipes/detail/`, which is not installed,
and no other library uses them.

**A vessel that a pipe holds is not removed.** ADR 0020 lets springs go with their body. A
pipe holds moving water and a count of what it did, so the caller takes it away first.

**Runs of this science are not promised to be the same on two computers, or with two
compilers.** Friction needs a logarithm and powers, and those differ from one math library
to the next. The same program on the same system repeats a run to the last bit, as every
world does.

**What its place in a scene has added to ADR 0022** is a seventh kind of change, `pour`, which is a
bucket of water, and an end of a pipe that may be 0, the open air.

**A step can cost far more than the one before it,** since a network can be hard to solve. So no
count of pipes bounds a run, as it does for the other sciences. `last_work()` counts what the last
step has cost, the same in every run, and the terminal app stops a run by the sum.

**It is in the package `malloy`** (ADR 0019), as the eleventh library.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| Each tank's level by itself and each pipe by its formula, step by step | Junctions that hold no water cannot be done, and a small tank on a wide pipe needs a tiny dt. |
| No inertia, as EPANET does it | No swing in a U-tube, no surge tank, no start. A network at rest comes out the same either way. |
| Always the end of the step (backward Euler) | A U-tube at dt 1/60 would lose about 15 per cent of its swing in each swing. |
| Always the midpoint | A short pipe flips between too much and too little for ever. |
| A weight for each pipe by itself | The pressure at a junction flickers for ever after any tap is turned. The first version did that. |
| Cutting the step where a tank runs dry | Inflow and outflow fight at the mouth, and the step is cut without end. |
| A class each for pump, valve and hole | Laws that differ in one term, and as many lists to renumber. |
| A logarithm of our own, to be the same on every computer | Possible later without a change to the interface. Not worth it while docs/04 promises that for no library. |
| Pipes that go with their tank, inside the library | Water and counts would vanish without a word. A scene can do it openly. |

## Consequences

- There is a second domain that is neither 2D nor 3D. This one knows heights and no places.
  It has no momentum to report, since the walls take it up.
- The push of this science is `pour()`, a bucket of water, and no impulse.
- A mouth in a tank is measured from its floor, and one in the open air from the level that
  the whole world shares. Who moves a tank moves the open ends of its holes and taps too.
- `reading()` solves the next step without taking it, so that pressures are right after a
  change. It costs as much as a step.
- A failed step names a place, `trapped_junction()`, when more water is put into junctions
  than can leave them.
- The books show that the sums lose nothing. They do not show that a pipe is right: a wrong
  friction balances just as well.
- A network with a small leak, or with a demand that moves in every step, is less exact: a
  swing in it dies away too soon. Counting what the step loses makes that visible.
- Pressures in the step in which a valve is shut at once depend on dt and mean nothing.
  The reading marks them, and a screen shows none.

## Related

- ADR 0006: one library for each domain.
- ADR 0009: three dimensions are the destination. This is a science of heights.
- ADR 0019: what a packaged library promises.
- ADR 0020: how a running world is changed.
- ADR 0021: trust labels.
- ADR 0022: where the scene part goes.
