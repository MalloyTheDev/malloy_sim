# ADR 0008 - SpringWorld Is A Local Composition Boundary

## Status

Accepted, implemented in M13.

## Context

M13 introduces springs, which are the first force model with a topology: a
spring connects two specific bodies, and a body may be an endpoint of several.
That makes it the first many-to-one force pipeline in the project.

Springs could have gone into `ParticleWorld`, which already owns bodies,
collision, walls, and uniform gravity. That was rejected. Gravity is
environmental configuration, one setting that applies to everything. A spring
network is interaction topology, which is new state. Putting it into
`ParticleWorld` would make the particle domain own a specific force model, and
the same argument would then admit cloth, rods, distance constraints, cables and
breakable joints, until `ParticleWorld` became the general physics engine rather
than one domain.

## Decision

`malloy_springs` owns `Spring`, `SpringNetwork`, `SpringBody2D`, and
`accumulate_spring_forces`, which is a pure kernel: it reads body state and
writes into a force buffer, and it neither integrates nor mutates any body.

Beside it, `SpringWorld` composes that kernel with the minimal translational
integration needed to make the domain runnable and testable. Its step contract
is fixed and documented:

```text
1. clear the per-body force accumulator
2. evaluate springs in stable network order
3. accumulate equal and opposite endpoint forces
4. integrate bodies in stable index order
```

`ParticleWorld` is not modified. No generic force-provider API is introduced.

## SpringWorld is not the engine-wide force architecture

`SpringWorld` is the M13 domain-level composition boundary. It exists to make
spring dynamics independently runnable and testable without modifying existing
world APIs. Generalized external-force composition across domains is
intentionally deferred until additional force-producing systems provide
sufficient requirements for a stable shared abstraction.

This paragraph is here so that a later milestone does not conclude that
`SpringWorld` already solves generic force composition. It does not. It is
deliberately local.

The eventual architecture may well converge on a shared pipeline:

```text
gravity  ---+
springs  ---+
drag     ---+--> force buffer --> body integration
buoyancy ---+
thrusters --+
contacts ---+
```

but one force producer is not enough evidence to design that interface
correctly. Designing it now would mean choosing between
`step(dt, forces)`, `apply_forces(forces)`, `accumulator()`,
`ExternalForceProvider`, `ForceGenerator` and similar on the strength of a
single example. Two or three genuinely different producers, such as springs plus
drag plus buoyancy, give empirical grounds for the choice.

## Duplicated integration is intentional, with a trigger

`SpringWorld` repeats roughly five transparent lines that `ParticleWorld` also
has:

```text
acceleration = force / mass
velocity += acceleration * dt
position += velocity * dt
```

That duplication is accepted for M13. Five obvious lines carry less
architectural risk than a premature abstraction.

The refactoring trigger is explicit: **if a third domain independently needs the
same translational integration path, reassess extracting a shared translational
integrator or a generic force-composition mechanism.** Two copies can be
coincidence. Three copies are evidence of an abstraction.

## Reassessment at M18, five domains in

This ADR said to reassess extracting a shared translational integrator once a
third domain independently needed the same path. There are now five: nbody,
particles, rigid, springs and charges. The reassessment was done, and the answer
is still no, for a reason M18 supplied rather than one assumed here.

The five paths are not the same path. `nbody` computes accelerations from pairs
and kicks once. `particles` kicks with gravity, moves, then resolves contacts
and walls. `rigid` moves a centre of mass while advancing an angle, then
resolves contacts and ground planes. `springs` accumulates forces through a
network first. And `charges` puts a ROTATION between the kick and the move,
because a magnetic force turns a velocity rather than adding to it.

What is genuinely common across all five is one line, `x += v * dt`. Extracting
one line would remove no meaningful duplication and would create a coupling
point that four domains would use slightly differently and the fifth would not
fit at all. (Since issue #19, `nbody` and `charges` move in two halves, one on each
side of the kick, so even that line is no longer common to all five.)

M18 is therefore evidence AGAINST extraction rather than for it. The trigger
fired, the question was asked, and the duplication stays.

## M38: a gas adds no path

M38 reads a box of colliding particles as a gas. It could have been built as a
`GasWorld`, and that would have been a sixth copy of the particle path, the
duplication this ADR's trigger exists to catch. It was not: the gas IS
`ParticleWorld`, `ParticleWorld::step` is unchanged, and the new code is a
wall-impulse tally (bookkeeping inside the existing wall resolver) plus pure
functions over the particle list. No translational path was added, so the
trigger did not fire. The right response to "a new domain needs the same
integration" was, here, that it was not a new domain.

## Deferred

Rigid-body spring attachment points and the torque they generate stay deferred.
A rigid-body spring needs local anchors transformed into world space, and each
endpoint then generates a moment arm and a torque, which would turn M13 into
force accumulation plus torque accumulation plus attachment transforms plus
angular integration plus spring topology plus damping. That is too many concepts
to validate in one milestone. M13 connects body centres only.
