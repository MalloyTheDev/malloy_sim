# Scope report: what happens when something is too far out to calculate well

Written 2027-01-02 against `main` at `c298ef8`, for issue #109. The owner approved it the same
day, with the pick for each choice, and it is built. ADR 0029 says how, and goes before this
where the two differ: it compares the sums every ten steps, and the mark in the world and in
the list is still to come. It takes the proposal beside it (`ADR-0015-c-proposed.md`) on to
worlds that are changed while they run, and it ends with the three choices.

Evidence is marked **run** (run locally), **read** (in this repository) or **worked out**.

## 1. The problem

A place is kept as a number with about 16 digits. That is like a ruler whose marks get wider
the farther they are from the middle of the world, which is 0, 0, 0. A thing can only stand on
a mark, so each small move is rounded to one. Two people 10 m apart each walk 1 m, out where
Neptune is, 4.5e12 m from the Sun, with 1000 steps a second (**run**):

| Who | Should go | Goes |
|---|---|---|
| Walks across the line to the Sun | 1 m | 1 m |
| Walks along it | 1 m | 1.95 m |

Energy and momentum stay right to the last digit here, since they come from the speed. So
nothing in the output shows it. Farther out they stand still (issue #109, **read**).

Somebody who walks for a minute, 60 m, can end up off by this much (**worked out**, for a world
without pull between its things; with it, up to twice as much):

| Distance from the middle | Off by up to |
|---|---|
| 100,000 km | 0.4 mm |
| 1 million km, past the Moon | 4 mm |
| 150 million km, the Sun from here | 0.9 m |
| 4.5 billion km, Neptune | 29 m |

Planets do not notice. In 20 years of Sun, Earth and Moon with a step of 10 minutes, rounding
takes at most 24 m from Earth's moves (**run**).

**It is rare for a thing to get there by itself.** At a steady speed it takes billions of steps
before rounding is a millionth of the way (**worked out**). It happens when something is placed
far out, or flies out fast and is stopped there. So it matters most when a person builds there.

## 2. What is proposed

**Say it, and go on.** The world keeps running, with the same numbers as today. The thing gets
a warning, as overlaps and fast pairs do.

**The rule.** For each thing that can move, the run adds up the most that rounding can have
taken from its moves: in each step half a mark of the ruler, or the whole move if that is less.
It warns when this sum is more than both of these:

- a thousandth of the thing's own size, or of the distance to the middle of the nearest other
  thing, whichever is less. For a thing that is alone and has no size, a thousandth of the way
  it has gone, once it has gone for 1000 steps.
- a billionth of the way it has gone since it was last pushed or given a speed. Without this,
  two things that pass through one point would set it off anywhere.

A thing that is placed gets the warning at once when one mark of the ruler, where it stands, is
more than that thousandth.

**In the window.** The thing is marked in the world and in the list, and its warning reads:

> **Walker** has lost up to 0.98 m to rounding. It is so far from 0, 0, 0 that small moves do
> not come out right. Build it nearer to the middle.

The inspector always shows the sum for the thing that is selected ("Lost to rounding: up to
0.98 m"), also when all is well. Nothing pops up and nothing pauses. A mark that is there stays
until the thing is placed again or the run goes back to before it.

**In the terminal app.** One line that starts with `warning:` after the run, where warnings go
now, with the thing and the step it was first true for. The reports stay as they are, and the
run still counts as a success.

**When the world is changed while it runs:**

| What happens | The sum |
|---|---|
| A thing is added | starts at 0 |
| Its place is set by hand | starts again at 0 |
| It is pushed, thrown or given a speed | goes on, and its way starts again at 0 |
| It is turned, or given another mass, size or charge | goes on |
| A setting, a spring or another thing changes | goes on |
| A step fails | as before the step |
| It is removed | goes with it |
| Going back, undo, opening a saved scene | as it was at that step |
| Starting a new scene from this moment | starts at 0 |

The sum and the way are kept with the world and in the copies that a run takes anyway, as the
count of fast pairs is. So they come out the same each time a run is gone back over. They are
no part of what a saved run is compared with.

A warning changes no number of the world, so a run can never part from itself because of it. A
guard that stops a run is part of its result, and has to give the same answer at every replay.

**Where it goes.** For scenes in `Worlds`, and for scenario files in a function that the loops
of the two programs call. It reads places and speeds after each step. The physics libraries
and their results are not touched. It takes 15 to 20 ns for each thing and step (**run**, in a
loop of its own). The nearest thing is looked for only when the sum is over the second limit,
and then only every 50 steps, since that takes longer the more things there are.

## 3. Evidence

All of this was **run**, with programs that are not in the repository. They would become the
tests.

**Scenes that are fine.** All 33 templates from start to end, 194,500 steps. Each was also
started again from up to 40 moments of itself and run for 400 steps, as a scene is that
somebody saves as it stands: 1,321 starts. None is far out, so a warning there is wrong. The
sum was looked at every 50 steps.

| Rule | Wrong in 33 full runs | Wrong in 1,321 new starts |
|---|---|---|
| The proposal: one limit for all, from the fastest thing at the start | 0 | 77 |
| The sum (section 2) | 0 | 0 |

The 77 are two stacks of boxes and a box that slid to rest. They have a tiny speed left, and
measured against that, every place is too coarse. The proposal would refuse to start them.

The seven scene files and eight more ordinary scenes get no warning from the sum either: two
weights at rest in empty space, Earth with a satellite, a star beside the middle with a probe,
the Sun with Earth and Moon for 20 years, a chain of springs at rest, atoms, one thing that
falls with a step of a microsecond, and two things dropped on one spot.

**Scenes that are wrong,** with 1000 steps a second. What the proposal would say is **worked
out**.

| Scene | What really happens | The proposal | The sum |
|---|---|---|---|
| The two walkers of section 1 | 1.95 m for 1 m | speaks | step 11 |
| The same two, both also moving at 5.4 km/s | 1.95 m for 1 m | silent | step 11 |
| The same two in a ship at 1000 km/s | 1.95 m for 1 m | silent | step 11 |
| Two people on Earth, going round the Sun; one walks | 1.4 m short in 60 s | silent | step 328 |
| One thing alone at 1e17 m (issue #109) | stands still | speaks | step 1000 |
| Two things at rest at 1e17 m, 7 m apart | both on one mark | silent | when placed |
| A box that creeps at 1 mm/s, at 5e10 m | stands still | speaks | step 500 |

Rules that compare each thing with its own speed were tried first. They warned in ordinary
scenes near the middle, and said nothing about the people on Earth.

## 4. What it does not do

- **It repairs nothing.** To walk on Neptune, a scene needs places that each have a middle of
  their own. That is left out for now (`docs/research/scene/SCOPE.md`).
- **It measures against what is near.** One walker with nothing nearby but the middle of a
  planet, 25,000 km away, gets no warning in the first hours, though the walk is twice as long
  as it should be. The inspector shows the sum from the first step.
- **It counts the moves that are lost, and no more.** When the rounding goes one way and then
  the other, less is lost than it says. Pull can make an error grow after that: the Moon of the
  20 years is off by 58 m with a sum of 24 m. How good the steps themselves are is another
  matter, as it is today.
- **Turning is not looked at,** and neither are forces that nearly cancel, nor the small moves
  that push things apart when they touch.
- **Two things on exactly one spot** say nothing until they move.
- **It can still be wrong in odd cases,** such as two weights that a spring of length 0 has
  drawn together, started again from there.
- **A program that uses one physics library by itself** gets no warning. It can have the
  function when somebody asks for it.
- docs/04 now says to stay within 1e12 m and that nothing checks it. That would change.

## 5. Tests it would need

Everything in section 3, each direction and both sides, in 2D and 3D and for cars. Adding,
setting a place, pushing, undo and going back give the same sums at the same steps as a fresh
run. Every report line stays the same byte for byte. The test that #109 describes asks for a
move that a number cannot hold, and would ask for the warning instead.

## 6. Choices for the owner

1. **What happens.**
   (a) Warn and go on.
   (b) Warn, and pause once in the window. Easy to add, and harder to miss.
   (c) Stop the run, and refuse to start one, as the proposal and the comments on #109 have it.
   **Pick: (a).** One lost probe should not end a world that somebody is building, and the
   warning shows on the thing itself. What it costs: a run that is partly wrong goes on, and
   somebody who does not read the warning uses wrong numbers.
2. **Which rule.**
   (a) The sum for each thing.
   (b) One limit for all, from the fastest thing at the start, as the proposal has it.
   **Pick: (a).** It was right in every scene of section 3, and it goes on working when things are
   added and thrown. What it costs: a little time for each thing and step, and more when many
   things are far out.
3. **How strict.**
   (a) A thousandth of the size or the gap.
   (b) A hundredth.
   **Pick: (a).** No scene that was tried near the middle comes close to it, and a warning that
   comes early can still be acted on. (b) speaks ten times later.

With these picks nothing that runs today stops running. With 1 (c), files that were accepted
before are refused, the physics libraries have to change for the design in the proposal, and
their version number goes up (docs/13).
