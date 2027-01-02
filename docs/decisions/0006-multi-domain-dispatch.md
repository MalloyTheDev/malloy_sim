# ADR 0006 - Multi-Domain Dispatch Without Abstraction

## Status

Note, 2027-01-02: tanks, pipes and pumps (`malloy_pipes`, ADR 0026) are the second domain
that is neither 2D nor 3D. It knows heights and no places. It has its own library, world,
settings and tests, as decided here, and no scenario `type`.

Note, 2027-01-01: a car on a road (`malloy_cars`, ADR 0024) is the first domain that is
neither 2D nor 3D. It moves along one line. It has its own library, world, settings and
tests, as decided here, and no scenario `type`: its place will be in the scene file (ADR
0022).

Note, 2027-01-01: the goal now covers every science, not only physics (ADR 0021). A
science whose math is already here is a pack of text files that a library runs. This
decision is unchanged for libraries.

Note, 2027-01-01: the owner approved a scene that holds several sciences (ADR 0013,
section 3; ADR 0022). The `type` key stays what it is for a `.scn` file. A scene
file may hold several domains, each built by the same concrete code. The library
above them, `malloy_scene`, may step several concrete worlds in one hand-written
function. It has no base class, no registry and no scheduler, no domain may link it,
and no domain knows that it is linked to another.

Note, 2026-10-12 (M41): the two front ends, the terminal app and the 3D viewer,
share a run layer in `malloy_scenario` (`make_<type>_world`, readouts, report
lines). Each keeps its own plain switch over the type, as decided here (ADR
0012).

Accepted, and implemented as of M10.

Note, 2026-10-11 (M39): two statements below are narrower than the code now
is. Domains also link `malloy_time`, and the particle and rigid domains link the
support library `malloy_collide`; neither is a domain, so no domain references
another. And a header-only leak, which the Rationale says the link step cannot
see, is now caught by `malloy_layering_tests` (issue #13): it fails if a library
includes a module it does not link, or if one domain links or includes another.
The `type` key now selects ten scenario types across five domains.

## Context

MalloySim's goal is an all-in-one science physics simulation: many domains,
each with ready-to-run templates. The obvious way to build that is a generic
engine with a simulation interface every domain implements.

That is exactly the failure mode this project was set up to avoid.
`docs/01_V3_ARCHITECTURE_DECISION.md` names a speculative engine framework in
`malloy_sim_core` as the biggest risk, `docs/09_MISTAKES_TO_AVOID.md` lists
turning `malloy_sim_core` into an engine kernel as mistake 1, and `CLAUDE.md`
rules 11 and 12 forbid `ISimulation`, `WorldBase`, `Engine`, and friends.

The two goals look contradictory. They are not.

## Decision

Each physics domain is its own library with its own concrete world type, its own
settings type, and its own test executable. Domains share only `malloy::math`
and the tiny `malloy::sim_core` vocabulary. No domain references another, and
no domain derives from anything.

A scenario file selects its domain with a `type` key. The loader dispatches on
that key with a plain switch, calling one concrete parser and constructing one
concrete world.

Implemented in M10, when `malloy_particles` became the second domain:

```text
type nbody          # or: particles
dt 0.001
steps 10000
body 1.0  0.0 0.0  0.0 0.0
```

`type` defaults to `nbody` when absent, so the format change was additive and
both existing templates kept working untouched. A key belonging to another
domain is a parse error rather than being ignored.

There is no base class, no virtual `step()`, no registry, and no plugin
mechanism. Adding a domain means adding a library, a parser branch, and a test
executable. It does not mean touching `malloy_sim_core`.

The `type` key was introduced only once a second domain actually existed, which
happened in M10. Before that the format stayed exactly as M7 shipped it.

## Rationale

All-in-one science simulators in the wild are not single generic engines. They
are collections of concrete simulations behind a thin shell. The generic engine
is what a project builds when it wants to look finished before any physics
works.

Concrete-per-domain keeps every property this project already has:

- `malloy_sim_core` stays three types.
- `NBodyWorld` stays concrete and owns its own `step()`.
- Each domain validates its own input and returns status rather than throwing.
- Each domain is independently testable, and a test executable links only the
  module it tests, so link-time dependency leaks stay visible. Header-only leaks
  do not: every module exposes the whole `include/` tree, so using another
  module's header without linking it still compiles (`docs/05`).
- The dependency direction still points one way, with nothing pointing upward.

The cost is real and accepted: a switch statement grows by one branch per
domain, and shared behavior is duplicated rather than inherited. That
duplication is cheaper than the abstraction it replaces, and it can be
factored later against evidence from domains that actually exist.

## Consequences

- Breadth is bounded by finished domains, not by framework capability. This is
  intended: depth over breadth.
- A domain is not done until it has validation, an invariant checked by tests,
  malformed-input tests, and at least one scenario template (`CLAUDE.md` rule 16).
- If a genuine shared abstraction ever becomes obvious from three or more real
  domains, it may be extracted then, with this ADR superseded rather than
  quietly ignored.
