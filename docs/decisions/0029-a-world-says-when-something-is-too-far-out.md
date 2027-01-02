# ADR 0029 - A World Says When Something Is Too Far Out

## Status

Accepted. The owner approved it on 2027-01-02, with the three choices of the scope report
(`docs/research/issue-109/SCOPE.md`). It settles what issue #109 asks, and takes the place
of the supplement 0015(c) proposed there.

What is built is the sum and the marks (`malloy/scenario/rounding.hpp`), in every scene, and
the warning of the terminal app. In the window there is a mark at the name of the object, in
the world and in the list, with the sentence among its numbers, the row of the inspector and the
row in the lab.

**Water in pipes keeps no such sum** (ADR 0026, 2027-01-02). It has heights of a few meters and no
places, and its books of water and energy show what rounding does.

## Context

A position is a number with about 16 digits, so the places it can hold lie further apart the
further out they are: 0.1 mm at 1e12, and 16 at 1e17. A step that is shorter is lost, or comes
out longer than it should. Two people at the distance of Neptune who should walk 1 m walk
1.95 m. Every readout says that all is well, because energy and momentum are worked out
from the speed.

The proposal for issue #109 stopped a run there, or refused to start it, by one limit for the
whole world from its fastest thing. That would refuse 77 of 1,321 runs that are started again
from a moment of a shipped template, since a stack of boxes at rest has hardly any speed
left. It says nothing when everything moves together, as people on a planet do. And a world
that somebody is building should not end because of one thing in it.

## Decision

**It says so, and the run goes on.** With the same numbers, to the last bit, as without the
warning. So a run can be gone over again whether or not anything in it is marked.

**Each thing has its own sum.** In each step it grows by the most that rounding can take from
a move: half the space between two places, or the whole move where that is less, for each
axis. Gravity and charges move in two halves, and both count. A thing is marked when its sum
is more than both of these:

- a thousandth of its size, or of the distance to the middle of the nearest other thing. For
  one that is alone and has no size, a thousandth of the way it has gone since it was placed
  or last given a speed, against what was lost since then, and after a thousand steps. What
  was lost since then has to be more than 1e-12 of all the way since it was placed: pushes
  that stop a thing can leave a speed of 1e-17, which is no move that anybody misses.
- a billionth of the way it has gone since it was placed or last given a speed. Most things
  that pass through one point near the middle would be marked without this.

**A thing that is placed is judged at once.** It is marked when two places where it stands lie
further apart than that thousandth.

**The sum follows the changes of a run.** A new place starts it again at 0 and takes the mark
off. A push or a new speed keeps both. The way starts again, and for one that is alone so do
the thousand steps and the loss it is compared with. A mass, a size, a turn and a setting
change nothing. What is removed takes its sum along. The sums are in the copies that a
timeline keeps, so a mark comes at the same step each time, and goes when the run is taken
back to before it. They are no part of the print that a saved run is compared with.

**It is above the physics.** The libraries of the domains are not touched and have no such
warning. Whoever uses one alone can add the steps to a `Rounding` of their own.

**It may cost little.** The sums take 5 to 30 ns for each thing and step. They are compared at
every tenth step, and the neighbors of a thing are looked for only when its sum has grown by
a tenth since the last time, when something is placed, and at every thousandth step. So a
mark can be a tenth late, or a thousand steps when another comes near, and one that only
passes by in between can be missed. A thing is compared with at most 500 others to either
side along a slanted line, which puts a limit on what a file made for it can cost.

## Rejected alternatives

| Alternative | Why not |
|---|---|
| Stopping the run, or refusing the file | One lost probe would end a whole world, and the rule that was proposed refused good runs |
| Pausing once in the window | It interrupts somebody who is building. The mark stays on the thing |
| One limit for the whole world | It is wrong for things at rest, and silent for those that move together |
| Comparing each thing with its own speed | It warned in ordinary scenes, and said nothing about people on a moving planet |
| Positions with more digits, or places with a middle of their own | They would repair it. Several places are left for later (`docs/research/scene/SCOPE.md`) |
| A count in each world, as for fast pairs | Ten copies of one rule, in libraries that do not know each other |

## Consequences

- Somebody who does not read the warning uses wrong numbers.
- It counts moves that are lost. Pull can make the error grow beyond the sum, and turning,
  forces that nearly cancel, and the small moves that push things apart are not counted.
- One walker with nothing near but the middle of a planet gets no mark for hours. The row
  "Lost to rounding" of the inspector shows the sum from the first step.
- One that is alone, has no size, and is pushed more often than every thousand steps gets no
  mark. The inspector shows its sum.
- In a crowd of tens of thousands that is far out, the 500 comparisons leave some things
  without a mark. Others have one, so the run is warned about.
- Two points that stand on one spot, or pass within 1e-8 m of each other, can be marked
  where nobody would call them far out. That was seen 10 km from the middle, with places
  2e-12 m apart.
- A thing added beside another is judged, and the other is not, since it may have been right
  to stand there. When both are there at the start, both are.
- `lost_to_rounding` is a number that a check in a scene file can name.
