# ADR 0020 - A Running World Changes Between Steps, Through Its Own Calls

## Status

Accepted. The owner asked on 2027-01-01 for objects that can be added, removed
and changed while a simulation runs, with a way back to the start. ADR 0018 had
left that out on purpose.

This record covers the worlds. How an app records the changes, goes back in time
and undoes one is ADR 0022.

The scope report is `docs/research/live-changes/SCOPE.md`.

Note, 2027-01-02: two worlds have joined the ten, cars on a road (ADR 0024) and tanks, pipes
and pumps (ADR 0026). Both keep the five rules, with one exception to rule 2 in a
`PipeWorld`: a vessel that a pipe holds is not removed. The call is refused
until the pipe is gone, since a pipe holds moving water and a count of what it did. Its push
(rule 4) is a bucket of water, `pour()`.

## Context

A world took its bodies when it was built and then only let them be read. So a
person who wanted to drop a moon beside a planet had to start again, and a game
that links a domain library could not spawn or remove anything.

Three things make it more than handing out a mutable list:

- a world's state is more than its bodies: contact impulses kept for the next
  step (ADR 0011), a random stream (ADR 0010), the stability check of a spring
  network, tallies of wall impulse and heat, the tick;
- an index is the only name a body has, and contacts and springs hold indices;
- the same start gives the same run (docs/04). For a run that was changed, the
  changes and their ticks have to be part of what "the same" means.

## Decision

**Each of the ten worlds has calls of its own** to `add`, `remove` and `replace`
an object, to replace its settings (the spring worlds: their network), and to
push an object with an impulse. They are ordinary member functions in the domain
library, with no base class and no shared vocabulary (rules 11 to 13). A game
links the domain and calls them; the app uses the same ones.

Every call works between two steps, and keeps to five rules:

1. **All or nothing.** A call refuses what `validate()` would refuse about what it
   is handed, with the same status, and then nothing has changed, just as after a
   failed step. Settings and networks are checked with the whole world.
2. **Order is kept.** A new object goes to the end of its list. Removing one
   moves the later ones down by one, and springs and remembered contacts are
   renumbered with them. Removing a spring body removes its springs.
3. **Only what the change touches is forgotten.** The contact impulses of a
   replaced or removed body are dropped, and those on a ground plane that is gone
   or changed. Every other one stays. When the
   friction is lowered, what is remembered of it is cut to what the surfaces now
   give, since the solver would never take the rest back: a box would stand on a
   slope that has become smooth.
4. **A push is not a replacement.** An impulse changes a velocity and leaves the
   contact impulses alone. In `Rigid3DWorld` it is applied at a point, as it
   already was in `RigidWorld`.
5. **Time goes on.** The tick, the random stream and the tallies continue. `dt`
   is fixed for the life of a world, since elapsed time is the tick times `dt`.
   The seed is read when a world is built and never again.

**A changed run repeats.** The same changes at the same ticks give the same states
to the last bit, on the same binary and platform. So whoever wants to repeat a run
keeps the changes with their ticks. The world keeps none.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| A mutable reference to the bodies | Nothing would be validated, and contacts, springs and the stability check would go stale without a word. |
| Starting a new world from the present moment (ADR 0018, `moment()`) | The contact solver's memory, the tallies and the time are lost at every change, and a run is cut into pieces. |
| Pushing a body by replacing it with a faster one | Its contacts are forgotten each time. A stack of five unit boxes pushed that way in every step moved by 0.01 to 0.16, where the same force as a setting moved it by 1e-5 to 1e-3. |
| Stable handles in place of indices | A second name for everything, in ten worlds. What needs a lasting name sits above the worlds and can keep the table. |
| A queue of changes inside each world | Worlds would own a scheduler. The caller already knows when a step ends. |

## Consequences

- An index is valid until something before it is removed.
- Pointers into `bodies()` and the other lists do not survive a change, as they
  do not survive a step (docs/04).
- Conservation holds between changes. Adding a planet adds its energy and
  momentum, and the readouts show a jump that is real.
- A push costs the same however large the world is, and so do `add` and `replace`
  in the point worlds. `replace` in a rigid world also looks through the remembered
  contacts, and a spring world checks its whole network again. Removing moves the
  rest of the list.
- **A steady force is not an impulse.** Given as one before every step it is right
  while nothing bounces, and while it is not much stronger than gravity. Beyond
  that the impact phase takes the added velocity for an arrival and bounces it. A
  constant force on every body is a setting of `Rigid3DWorld`. A force on one body that another
  science works out has to be told to the step itself, and that is a milestone of
  its own (CLAUDE.md rule 5).
