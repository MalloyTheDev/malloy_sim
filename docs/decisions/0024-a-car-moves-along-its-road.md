# ADR 0024 - A Car Moves Along Its Road

## Status

Accepted. The owner approved the design on 2027-01-01. It is step 4 of the order of work
(`docs/07_POST_M5_ROADMAP.md`, ADR 0013).

What is built is the library, `malloy_cars`, and cars and roads as the science of a scene,
with six scene files. The screens are not built. The scope report is
`docs/research/car/SCOPE.md`.

## Context

The owner asked for worlds that are not planets, "a road with a car" first. Two kinds of
people need it: one who sets a hill and the pedals in the app and reads how far a car
rolls or takes to stop, and one who links a library into a game and wants to know what a
car should do.

A car can be a great deal: gears, four tires that slip, a suspension, a body that hits
things. Most of that needs solid bodies that take a steady push (step 8) and comes with
the car on four wheels (step 9). What can be proved before that is how a car moves along a
road, and there are formulas to prove it against.

## Decision

**A car moves along its road, and owns its place there.** Its place is one number, the
distance along the road, and its speed is another. `CarWorld` holds the road and the cars,
and nothing else moves them. So a car is not a body of the rigid world, and it has neither a
2D nor a 3D form. Where a distance lies in space is for whoever draws the road.

**The road is a list of straight stretches,** each a length along the road and a grade. It
is level before the first and after the last. Slopes join at a corner, and there are no
bends.

**A car touches nothing.** Not another car, and nothing beside the road. Cars pass through
each other, and a screen has to say so.

**Gravity pulls on the mass. The mass and the turning parts together resist a change of
speed.** Wheels are harder to speed up, and they are not heavier for it.

**What slows a rolling car is the published road load,** A + B v + C v^2, as coast-down
tests give it. It is not split into air and tires, since three numbers do not say how.

**Brakes and drive are shares of grip.** The car has one grip for all four tires, in g. A
full brake is the most those tires can do on the slope the car is on, and the drive is cut
to the same limit. So full braking without a road load slows a car by exactly
g (grip cos + sin), whatever it weighs, and a car holds on a slope up to a grade of exactly
its grip.

**The step is the explicit midpoint for the force and the mean speed for the move,** cut
where the slope changes, where the car comes to rest and where it reaches its speed limit
(docs/04, How a car steps). It is second order, its place and its speed belong to one
moment, and the work of all forces adds up to the change of energy to rounding at any
timestep. The other worlds keep their steps.

**A real car has published numbers, and every guess is named as one.** The library holds a
small table of real cars (`real_cars.hpp`): the test weight, the road load and the rated
power as a public list prints them, with the source of each. `make_car()` turns a line into
a car. What the list does not say, such as the most push or the grip, is a guess with a name
of its own, and whoever shows a number that rests on one has to say so. A car whose numbers
have unclear terms is not in the table.

**It is in the package `malloy`** (ADR 0019), as the tenth library.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| A box in the rigid world, pushed along x | Its wheels do not turn, a stop is first order, and a steady push needs step 8. |
| Semi-implicit Euler, as the other worlds take | It is 0.25 m off after coasting for two minutes, where this step is off by 1e-5 m, and it misses a stop by half a step. |
| The exact formula for each step | There is one only for a single slope without a power limit. |
| The mean slope over a step in place of a cut | First order where a car at its speed limit meets a crest. |
| Grip times the whole moving mass times g cos | A car would hold on a slope about 3 per cent steeper than its tires allow. |
| Infinity for "no speed limit" | No file can hold it. 0 is no limit, as radius 0 is no collider. |
| A launch and a power made up for well-known fast cars | A car that people know and that is plainly wrong costs trust in the rest. |
| Energy drawn from a battery or a tank | The simple fits that were tried are too far off to be shown as a fact. |
| A `.scn` type for cars | A science that comes after the scene gets a place in the scene file (ADR 0022). |

## Consequences

- "Every domain has a 2D and a 3D form" and "every domain has a momentum" are no longer
  true. A road takes up momentum without limit, so a car's is not conserved and is not
  reported.
- Three numbers that other worlds do not have tell where a car's energy went: the work of
  the drive, the heat lost to the road load and the heat in the brakes. Each car keeps them
  from the moment it joins.
- A push is divided by the mass and the turning parts together.
- When the road changes, a car keeps its distance along it, and so its height can jump, and
  its energy with it. Whoever records the change has to book that.
- The balance of energy shows that the sums lose nothing. It does not show that a car is
  right: a wrong drag balances just as well.
- The car on four wheels (step 9) has to pass the same coast-down. It replaces the mover,
  the single grip, the turning mass and the part of the road load that its tires then give.

## Note of 2027-01-02: where the fields of a car live

A science without a `.scn` type still needs names, limits and words for its values. They are
in the run layer of `malloy_scenario`, beside those of the other sciences, under an eleventh
`ScenarioType` that the parser of scenario files does not know. So a scene changes, checks,
saves and undoes a car as it does everything else, and the limits stay in `Car::is_valid()`
and `CarWorld::validate()` alone. The price is an enumerator that `.scn` code has to answer
for, in each switch, with nothing to do.

A scene holds the cars as its one science. Cars beside a science of another kind wait for a
scene that holds several (ADR 0022). Until then a road has no start and no heading: it begins
at the origin and runs along x.

## Related

- ADR 0006: one library for each domain.
- ADR 0009: three dimensions are the destination. This is a science on a line.
- ADR 0019: what a packaged library promises.
- ADR 0020: how a running world is changed.
- ADR 0022: where the scene part goes.
