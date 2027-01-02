# Scope report: a car on a straight road (step 4)

Written 2027-01-01 against `main` at `a3df09e`, as ADR 0013, section 4, asks before any
code. The owner approved it the same day, with ADR 0024. It was then brought up to
`42d6fc4`, where the scene file is on `main` (`docs/14_SCENE_FILE.md`).

**Where it stands.** The library of section 5 is in, with its tests and its place in the
package. Since 2027-01-02 so are cars in a scene and their scene files (sections 11 and 12),
which meets `CLAUDE.md` rule 16. The screens (sections 6 and 7) are not built.

Evidence is marked **run** (measured), **read** (in this repository or in a source that was
opened), **worked out** (on paper), **guess**, or **inferred**.

The library was first written and tested as a trial outside the repository, against
`c75552d`. Numbers marked **run** were measured with that trial, by GCC 13 and Clang 18,
which printed the same tables.

## 1. Need and consumer

The owner asked on 2027-01-01 for worlds that are not planets, "a road with a car"
first. The consumers are:

- **A person in the app** who picks a real car, sets a hill and the pedals, and reads
  how far it rolls, how long it takes to stop and what each force does.
- **A game or another program** that links one library and wants to know what a car
  should do: coasting, stopping, climbing, top speed.

It is a good first new science because its answers can be proved against formulas, its
cars come with official road loads, and a few real cars have measured runs to compare with.

## 2. Scope

**In this step**

- A library, `malloy_cars`: one straight road of hills and any number of cars on it.
  Each car is one moving mass with its road load, a push limit, a power limit, one
  grip for all tires, a throttle and a brake.
- Calls to add, remove, replace and push cars and to change the road while it runs
  (ADR 0020).
- Pure functions for what can be said without running: coasting time and distance,
  stopping distance, top speed, the force that holds a speed.
- A table of real cars, each number with its source.

**Out of scope, with the reason**

| Left out | Why |
|---|---|
| Steering, bends, tires that slip, weight on each wheel, suspension | Step 9, four wheels. It needs step 8 first |
| Gears, clutch, an engine curve, fuel or battery use | No open data for the cars of section 9. The model stops at the road. They have no step of their own yet |
| Cars that touch each other or anything else | The point car has no body. Cars pass through each other, and the screen says so |
| Wind, air density, rain | The road load is published for still air. Splitting it into air and tires needs more than three numbers |
| Driver reaction, ABS, brakes that fade | A person's or a part's behavior, not the car's motion |
| Reverse gear | Nothing to check it with. A car can roll back |
| Hop over a crest, load in a dip | The road is made of straight pieces that join at a corner |

## 3. The model

SI units. The names are those of the code.

| Field of `Car` | Symbol | Meaning |
|---|---|---|
| `position`, `velocity` | s, v | along the road, m and m/s. v below 0 is rolling back |
| `mass` | m | the whole car with driver and load, wheels included, kg |
| `turning_mass` | mt | the turning parts, as the extra mass they are to a change of speed, kg |
| `drag_constant`, `drag_linear`, `drag_square` | A, B, C | the published road load: N, N s/m, N s2/m2 |
| `drive_force` | F | the most push, at the road, N |
| `power` | P | the most power, at the road, W |
| `speed_limit` | vL | the drive stops pushing here, m/s. 0 is no limit |
| `grip` | mu | what all four tires can do on a level road, in g |
| `throttle`, `brake` | pt, pb | 0 to 1 |

With M = m + mt and theta the slope of the road:

```text
M dv/dt = drive - m g sin(theta) - sign(v) (A + B|v| + C v^2 + brake)

drive = min( pt min(F, P/|v|),  grip limit,  what brings v to vL )      never below 0
brake = pb x grip limit

grip limit of a push d (+1 forwards, -1 backwards)
      = mu M g cos(theta) - d mt g sin(theta)                            never below 0
```

- **Gravity pulls on m only.** Wheels are harder to speed up. They are not heavier.
- **The grip limit** is the push at which the tires pass on mu m g cos(theta). The brakes
  also stop the wheels, which the tires never feel, and that is where M and mt come in.
  So without a road load, full braking slows the car by exactly g (mu cos + sin), and a
  car holds on a slope up to a grade of exactly mu (**run**, one part in a million on each
  side).
- **The road load comes on top of the grip.** That is right for its air part. Its rolling
  part also goes through the tires and should use up grip, but the published numbers do not
  split the two. So a real car with the same grip stops a little longer: the Focus at 60 mph
  and grip 0.90 slows at 0.935 g here.
- **At rest** the road load A and the brake hold the car as long as they can. Then
  nothing moves.
- **The drive never brakes.** A hill may push a car past vL.
- **Throttle and brake together** are each cut to the grip limit by themselves.
- **B below 0 is real.** 13 of 127 rows of EPA's list have it (**read**). A car is valid
  when its road load is not below 0 at any speed: B >= -2 sqrt(A C).
- **The road** is a list of stretches, each a length along the road and a grade (rise over
  run). It starts at s = 0 and height 0, and is level before the first and after the last.

What the model assumes, and what that costs: section 8.

## 4. The step

Explicit midpoint for the force, the mean speed for the move:

```text
a0 = net(v0) / M              vh = v0 + a0 dt/2
v1 = v0 + net(vh) dt / M      s1 = s0 + (v0 + v1)/2 dt
```

Three things are done inside the step:

- **It is cut where the slope changes.** The force is then taken again for the shorter
  piece. Without the cut a car at its speed limit that crosses a crest is first order:
  2.6e-2 m off after 20 s at dt 1/60. With it, 6.9e-7 m (**run**).
- **It is cut where the car comes to rest.** For the rest of the step the car stands, or
  starts to roll the other way. It starts from rest at most once in a step, or a car with
  no drag at the bottom of a dip would stop and start without end.
- **It is cut where the car reaches its speed limit.** A hill that carries the car on past the
  limit would otherwise lose it the rest of that step: 9.4e-2 m after a minute down 6 % at dt
  1/60, and hardly less at 1/240. The review of the library found this. With the cut the same
  run is exact to rounding (**run**).

| Promise | Why it holds |
|---|---|
| Position and speed are second order | explicit midpoint, and no piece of a step straddles a jump of the slope or the speed limit |
| The energy books close to rounding, at any dt, on any road, with any pedals | every force works over the same distance, the mean speed times the time, so the works add up to the change of (1/2) M v^2 |
| Position and speed belong to one moment | as in gravity and charges since #19 |
| A run repeats to the last bit | one fixed order, nothing random |
| The same result on every computer stays possible (docs/04) | the step uses + - x / and square roots. No sin, cos or tan |

**Largest step.** dt (|B| + 2 C |v|) must stay below M. `validate()` refuses a car that
breaks this. At dt 1/60 the limit for the eight cars is above 50 km/s, so it never decides
a scene's step (**worked out**).

**One limit that is not refused.** Power divided by a very small speed changes fast, and a
car with a strong push and next to no power then goes wrong. 1500 kg, 6 kN, a 30 % hill, dt
1/60 (**run**): right on 200 W, too slow on 100 W, too fast on 60 W, and on 20 W it never moves
although `forces()` shows a push. The number to watch is dt F^2 / (M P): it is 2 at 200 W, and
0.006 for the Focus. Below 1 all was right. The screen should warn above 1.

## 5. The library

Nothing derived from anything (ADR 0006). It links `malloy::math`, `malloy::sim_core` and
`malloy::time` only, and it is about 1200 lines with comments. The headers are the word on
the interface. This is its outline:

```cpp
namespace malloy::cars

struct Car;            // the fields of section 3, all Real. moving_mass(), is_valid()
struct CarTally;       // distance, drive_work, road_heat, brake_heat since it joined
struct CarForces;      // drive, hill, brake, the three parts of the road load. road(), net()
struct Stretch;        // length, grade
struct RoadSettings;   // gravity, stretches
class  RoadProfile;    // height(s), run(s), grade(s), by binary search

class CarWorld
{
    CarWorld(SimulationSettings, RoadSettings, std::vector<Car>);
    StepStatus validate() const;
    StepResult step();
    StepStatus add(const Car&), remove(index), replace(index, const Car&);
    StepStatus set_road_settings(const RoadSettings&);
    bool apply_impulse(index, impulse);                 // divided by M
    std::optional<CarForces> forces(index) const;       // now, as the next step begins
    cars(), tallies(), road(), road_settings(), simulation_settings(),
    tick_count(), elapsed_time();
};

coast_time, coast_distance, stopping_distance, top_speed     // empty when it never happens
holding_force, road_load, drive_limit, grip_limit, tire_load, slope_of
kinetic_energy, potential_energy, total_energy

struct RealCar;                                     // a line of EPA's list, as printed
real_cars, find_real_car, make_car                  // the table of section 9
```

How the calls keep ADR 0020:

- A refusal changes nothing, and a failed step puts cars and tallies back.
- `replace()` keeps the tally, because that is how a pedal is moved. `remove()` drops it.
- A new road leaves every car at its distance along the road. Its height may jump, and
  the energy with it. That jump is real and the scene's ledger has to book it.
- A car that `validate()` would refuse for being too fast for dt is refused by `add()`.

Every value on a screen has a function here, so no app computes one (`CLAUDE.md` rule 14).

**Cost** (**run**, g++ Release): about 0.09 microseconds for one car and one step, 8 for 100
cars, 900 for 10,000. With 100,000 stretches, 10,000 cars take about 3.3 milliseconds.

## 6. World view

What the first car can really give of the approved drawing of a road with a car. None of it is
built.

| In the drawing | First car | From, or the step that brings it |
|---|---|---|
| Name | yes | the scene's object |
| Mass, 1,400 kg | yes | `mass` |
| Speed, 80.0 km/h, and its arrow | yes | `velocity` |
| Engine, 90 kW | under another name | `power` is at the road: "Power at the road". Engines and gears have no step yet |
| Grip, 0.90 | yes | `grip`, marked as a guess |
| If it brakes now, stops in 28 m | yes | `stopping_distance` on the slope it is on |
| Energy to lose, 346 kJ | yes | `kinetic_energy`, turning parts included |
| Follow, Delete | yes | view only, and `remove` |
| Push | yes, along the road | `apply_impulse`. No sideways handles |
| Forces tab | yes | `forces()`: drive, hill, road load, brake, sum |
| Path tab | yes | speed against distance |
| Two arrows of 3.4 kN on the wheels | **no, step 9** | they need the wheelbase and the weight split. Show one arrow for all four tires, 13.7 kN, from `tire_load` |
| Hit shape, 3 boxes | **no, step 9**, and 12 for imported shapes | leave the row out |
| Parts tab | **no, step 9** | leave it out |
| Look, car.glb | no, step 7 | a plain built-in shape until then |
| Straight | yes | a stretch, with its length and slope |
| Car, Van | yes | the table of section 9 |
| Bend | **no, step 9** | nothing here limits speed in a bend |
| Guard rail | **no, step 9** and #74 | a car would pass through it |
| Lamp post, Tree, grass | as scenery | say "for looks" on the tile |
| Ball, Box, Crates, Spring | they run, but meet neither the car nor the road | the road is a line for cars and no surface for other things. Say so once when both are in a scene |
| Timeline, undo, Save | the scene gives them | step 2 |

**The drawing's numbers.** 28 m and 346 kJ are right for a car with no drag and no
turning parts (27.98 m and 345.7 kJ, **worked out**). With 3 % turning parts the energy is
356 kJ. With the road loads of the eight cars below it stops in 27.1 to 27.5 m.

**What the panel needs that the drawing lacks:** throttle, brake, hold speed, the slope,
the road load, and a mark on every number that is a guess.

"Stops in" needs the words "on this slope, once the brakes are on". On a hill too steep for
its grip the function answers that the car never stops, and the panel says that.

## 7. Lab view

| Graph | Lines |
|---|---|
| Speed and distance over time | the run, the known answer dashed, and the gap on its own scale |
| Forces along the road | drive, the three parts of the road load, hill, brake, sum |
| Where the energy went | in: drive, height given up. Out: road, brakes, height gained. In less out |
| Force against speed | push available and road load. They cross at the top speed |

| Test | Compared with | What a gap means |
|---|---|---|
| Coast, 55 to 45 mph | the formula | the error of the step |
| The same, as EPA does it | EPA's printed time | the car's data |
| Stop, 60 to 0 mph | the formula | the error of the step |
| Roll back on a hill | two formulas, up and down | the turn round |
| Climb at full throttle | the speed where power meets load | how near it is to steady |
| 0 to 60 mph | a second way to add it up | the error of the step. For the shipped cars the time itself is a guess |

None of this is built either. A known answer belongs to one slope and one setting of the
pedals. When either changes, the dashed line ends there.

**EPA's test and the road differ by 1.5 %.** EPA's printed time is for a machine that turns
one axle, and fits 1.5 % of turning mass. On a road all wheels turn, and 3 % is the usual
figure. So the same car takes 1.48 % longer on our road than EPA prints. The lab must
run EPA's own case for that comparison and say so, or a right answer looks wrong.

## 8. What it cannot be trusted for

| Number | Good for | Not for |
|---|---|---|
| Coasting | the conditions the road load was measured in: level, still, mild | wind, rain, cold, other tires, an open window |
| Stopping distance | comparing speeds and hills | a real car to better than about 20 % (**worked out** from the spread of measured grips), unless its own was measured. Dry 0.86 to 0.95 and wet 0.4 to 0.88 in US government tests (**read**) |
| Full throttle, one gear, when push and power were fitted to that car | its other times, within a few per cent for the one car tried (section 10) | |
| Full throttle of a shipped car | a rough idea | a claim about that model. Push and power are guesses by one rule |
| Overtaking in a shipped car | | the rule for push and power comes near the 0 to 60 times of two measured cars with gears, and then misses their passing times by far |
| Top speed | what the power allows | cars held back by rpm or software |
| Pushing off on two driven wheels | | the model lets all four tires push |
| Energy | at the road | fuel or battery |
| The energy books | that the sums lose nothing | that the car is right. A wrong drag balances just as well |
| Slopes | grades of real roads | the road load is not changed by the slope. At 6 % that is under 0.2 % of it |

## 9. The cars it starts with

They are in the library (`real_cars.hpp`), with the numbers and units that EPA prints.
`make_car()` turns one into SI units and adds the guesses below. The coast here is the
library's, with the 1.5 % of turning mass of EPA's test (section 7).

| Car | Test weight, kg | A, N | B, N s/m | C, N s2/m2 | Coast 55 to 45 mph, ours | EPA prints | Apart |
|---|---:|---:|---:|---:|---:|---:|---:|
| 2007 Ford Focus 2.0 | 1360.8 | 123.04 | 2.878 | 0.3835 | 16.34 s | 16.32 | +0.13 % |
| 2007 Ford Fusion 2.3 | 1644.3 | 127.84 | 5.044 | 0.3679 | 17.63 | 17.61 | +0.11 |
| 2007 Ford Explorer 4WD | 2268.0 | 139.90 | 8.988 | 0.5856 | 16.31 | 16.29 | +0.10 |
| 2005 Ford F150 pickup | 2268.0 | 120.99 | 8.995 | 0.6166 | 16.40 | 16.38 | +0.11 |
| 2005 Dodge Caravan minivan | 2041.2 | 153.29 | 3.848 | 0.5151 | 18.71 | 18.71 | -0.01 |
| 2005 Ford Expedition | 2721.6 | 147.86 | 12.018 | 0.5676 | 17.70 | 17.68 | +0.11 |
| 2005 Jeep Wrangler | 1644.3 | 168.10 | 5.603 | 0.8874 | 10.17 | 10.17 | +0.01 |
| 2005 Ford E150 van | 2381.4 | 144.75 | 10.816 | 0.7089 | 14.64 | 14.63 | +0.10 |

**Where each number comes from**

| Number | Status | Source |
|---|---|---|
| Test weight, A, B, C | published | US EPA, test car lists of 2005 and 2007, the TARGET coefficients. The weight is the car with driver and load, in steps, so label it that way |
| Turning mass, 3 % | guess, a convention | ICCT and TNO reports. TNO calls it low for real cars |
| Most push, 0.42 g | guess | fitted to one car with gears that was timed on a track for the US Department of Energy (DOE) |
| Power, 0.70 of the rated power | guess | between what that car and a second one of the same tests ask for |
| Grip, 0.90 | guess | NHTSA, dry asphalt, 0.86 to 0.95 |
| Speed limit | none published | |

The DOE sheets print no licence, so their numbers are not repeated here.

With those guesses 0 to 60 mph takes 8.6 to 10.7 s for the eight. The screen must mark the
guesses.

**Terms.** EPA's data licence says "Unless otherwise specified, all data produced by the U.S EPA
is by default in the public domain", and asks for no credit. Nothing on the list's own page
says otherwise. That is taken as clear enough to ship. Four doubts remain:
- no page names this list itself;
- part of it was sent in by the makers;
- the sentence speaks of US copyright;
- another EPA page lets its "documents" be used for "non-commercial, scientific and
  educational purposes" and says that commercial use may be protected. The list is data and
  not a document, so the data licence fits better. This is not legal advice.

Ship this line with the table: "Road load numbers: US EPA, Data on Cars used for Testing
Fuel Economy. Not endorsed by EPA or the makers." Names only, no logos.

**Held back**

| Car | Why |
|---|---|
| 2013 Nissan Leaf | **Unclear terms.** The sheet its numbers are from prints no licence, and an outside contractor probably wrote it. None of its numbers are in this repository |
| 2008 Ford Mustang V8, 2004 Dodge Viper | The rule for push and power comes from cars with far less power for their weight. It does not fit these, and the Viper would come out far too slow |
| 2008 Ford Escape Hybrid | The power that the list gives looks like the gasoline engine alone |

All eight are from two makers, Ford and Chrysler. Only the first part of each EPA list
could be read here, and the lists are in order of maker. The eight rows were read from EPA's
own files twice, separately, and compared digit by digit: weight, A, B, C, rated power and
coast time all agree (**run**). One row in EPA's list is itself misprinted (the 2007 Ram's weight), so a row that
misses its printed time by more than 0.2 % never ships.

## 10. Checks, and how close they came

All of this is **run**, with the trial.

Every tolerance in the first table is worked out before the run, from the error law of the
step. The derivations are beside the checks in `tests/cars/`. The known answers are written
again in the tests and never taken from the library.

| Check | Known answer | Error at dt 1/60 | 1/240 | 1/1000 |
|---|---|---|---|---|
| Coast 120 s from 60 mph, five cars, two with B below 0 | closed form | 2.1e-5 m, 1.4e-7 m/s | 1.3e-6, 8.7e-9 | 7.4e-8, 5.0e-10 |
| Stop from five speeds on four slopes, with drag | closed form | 9.1e-6 m | 5.7e-7 | 3.3e-8 |
| The same without drag | v^2 / (2 g (mu cos + sin)) | rounding, under 1e-10 m | | |
| Constant power without drag | v^2 = v0^2 + 2Pt/M | 1.1e-5 m/s, 1.7e-4 m | 7.1e-7, 1.1e-5 | 4.1e-8, 6.0e-7 |
| Top speed on 0, 3 and 6 % | P = v R(v) + m g v sin | rounding, under 1e-10 m/s | | |
| Speed a hill rolls a car to, both ways | m g sin = R(v) | rounding | | |
| Holding at rest, and on a 20 % grade for 5 minutes (FMVSS 135) | the balance of forces | right to one part in a million | | |
| Speed limit over hills | the limit, and R(vL) x distance | rounding | | |
| Energy books, ten minutes of random pedals | in = out | at most 1.3e-6 J of 4.3e7, at every dt | | |
| Whole trips over hills | a small-step driver written for the tests | 1.0e-4 m | | |

**Is the table right?** This checks the data and our reading of it, and not the real world.
EPA's "coast-down time" is a target for the test machine and was most likely worked out from
the same A, B and C. So agreement shows that a row is whole, that the units are right and
that the step adds up. It does not show that the car on a road coasts like that.

| Check | Result |
|---|---|
| EPA's coast-down times, 57 rows read at least twice, run as a simulation | 55 within 0.2 %. Misses: a 2003 PT Cruiser at -0.29 %, and the 2007 Ram. Both fit with another weight, so the printed ones look like misprints |
| All 127 rows that were read, most of them once | 112 within 0.2 % |
| The 25 rows of the earlier trial | 19 within 0.2 %. The other six miss by 0.9 to 13 %, and at least one is an entry that EPA's list shares between two weights |

Ford's rows all run 0.05 to 0.16 % long and Chrysler's do not. Ford's are explained if its
sums used 32.2 ft/s2 for gravity (**inferred**, for most of it).

**Against the world**

| Check | Result |
|---|---|
| An electric car with one gear, the 2013 Nissan Leaf, with push and power fitted to two of its measured times. Run outside the repository, since its numbers have unclear terms | its other times, on hills too, came out within a few per cent |
| A 1977 car coasting from 80 to 2 km/h, 39 times over 145.7 s (NASA TM-73763) | worst 0.54 s. A, B and C are fitted to the same times, so this tests the shape of the road load and predicts nothing |

No public test was found that gives a car's road load AND an independent measured coast. That
check is open, and the lab should say so.

**Deliberate defects.** 90, put into a copy of the trial's library one at a time. Its tests
caught every one.

**The plan in the repository**

1. `malloy_cars_tests`: the trial's two test programs as one. 52 of the EPA rows are part of it.
   The cars of the DOE sheets and the rows of the cars held back stay out.
2. `tests/world_changes.hpp` asked of `CarWorld`. It has to learn `cars()`, tallies, a speed
   that is one number, and a push that is divided by M.
3. The five templates of section 11, with the scene part.
4. The deliberate defects again, on the code as it lands.
5. Both compilers, sanitizers, and Windows.

**Numerical budget.** At dt 1/60, 1e-3 m and 5e-5 m/s after two minutes of any driving. The
worst measured was 1.9e-4 m, in 150 random trips, and 1.1e-5 m/s. The data is a thousand
times less certain.

## 11. In a file

ADR 0022 settled it: a new science gets a place in the scene file and **no `.scn` type**. The
file is on `main` (`docs/14_SCENE_FILE.md`), and cars are in it. What it holds of them:

| Statement | Holds |
|---|---|
| `science ID cars`, with its own number and name, and its `setting` lines | `dt`, `steps`, `output_every` and `gravity` (9.80665). A start and a heading of the road come with a scene of several sciences |
| `object` of the kind `stretch` | `length`, `grade`. The stretches follow one another in the order of the file |
| `object` of the kind `car` | `mass`, `turning_mass`, `drag_constant`, `drag_linear`, `drag_square`, `drive_force`, `power`, `speed_limit`, `grip`, `throttle`, `brake`, `position`, `velocity` |

- **One road for each science.** A second road is a second science of the same kind. The lines
  of the file leave room for it, and this version runs one science in a scene. So no value
  has to be a list, and every stretch has an Id to select, change and undo.
- **No place in space** is stored for a car or a stretch. ADR 0022 allows that, and section 12
  says where the picture gets it.
- **Units.** A new scene is in SI and says so (ADR 0016), so real cars need no exception.
- **Rule 16** (a template for every domain) is met by scene files, which the terminal app
  runs with their checks.
- **Steps.** One step of the cars for each step of the scene is enough.
- Today `.scn` files, `is_3d()` and the scenario parser stay as they are.

**Templates,** as scene files in `scenes/`. dt 0.01. Numbers from the library (**run**), next
to an independent answer. Two things were added when they were written: the cars in
`car_braking` roll on for a second before the pedal goes down, which is a change of the run,
so that their places there are 22.222222 m further; and a sixth file, `car_eight_real_cars`,
has every listed car at 45 mph, within 0.015 m/s, when its printed coasting time says so.

| Template | Check | Library | Known | Tolerance |
|---|---|---|---|---|
| `car_coast_down`, the 2007 Focus from 60 mph, 120 s | velocity | 5.266654771 | 5.266654744 | 3e-7 |
| | position | 1674.778698 | 1674.778693 | 4e-5 |
| `car_braking`, 1400 and 2800 kg, each with 3 % of turning parts, from 80 km/h at 0.90, 4 s | position | 27.975753442 | 27.975753442 | 2e-9 |
| | brake heat, both | 1068148.148 | 1068148.148 | 1e-3 |
| `car_over_a_hill`, up and down 6 % without drag | velocity on the climb, 10 s | 21.578586022 | 21.578586022 | 2e-9 |
| | velocity after it, 40 s | 25 | 25 | 2e-9 |
| `car_full_throttle`, the Focus of `make_car()` | velocity at 2 s | 8.033701813 | 8.033701743 | 1e-7 |
| | velocity at 4 s | 15.521218180 | 15.521222905 | 4e-5 |
| `car_hill_hold`, thrown up 10 % and back, and one held | velocity at 20 s | -8.866346721 | -8.866346746 | 3e-7 |
| | position | 100.079582423 | 100.079581216 | 7e-6 |

How the tolerances are made (**worked out**), with a the slowing or speeding up, a' and a'' its
changes with speed, and t the time:

- **Smooth driving.** Speed: t dt^2 (|a''| a^2 / 24 + a'^2 a / 6). Position: t dt^2 |a' a| / 12, and t
  times the speed error. The stop on the hill adds a' a dt^2 / 4.
- **The change from full push to full power** falls inside a step, which is not cut there. At
  4 s it adds at most dt^2 a F^2 / (8 M P), 1.7e-5 m/s, and the power law after it 1.6e-5.
- **No drag.** Every step is exact, so only the last printed digit and rounding count.

Each excludes a wrong answer that somebody could make: the coast with the turning parts
forgotten ends at 4.888 m/s, for one.

The quantities are `total_energy`, `kinetic_energy`, `potential_energy`, `position`, `velocity`, `height`, `drive_work`,
`road_heat`, `brake_heat` and `energy_balance`. **There is no `momentum_x` or `momentum_y`**, which
every other domain has: a road takes up momentum without limit.

## 12. In the scene

Built for a scene whose one science is cars. What is marked (later) waits for a scene that
holds several.

- **Several sciences at once** (later, ADR 0022): a list in place of `Scene::science`, and a line
  for each world in the step. Changes and their records stay as they are.
- **Where the fields live** (settled, ADR 0024): in the run layer of `malloy_scenario`, beside
  those of the other sciences, under a `ScenarioType` that no scenario file can name. The
  limits are `Car::is_valid()` and `CarWorld::validate()`, and are not written twice.
- **How the calls map:** a pedal, a mass or a slope is `Set`. Gravity is `SetSetting`, and so
  are the start and the heading (later). A shove is `Push`, along the road only: one across it is refused. Cars and
  stretches come and go with `Add` and `Remove`. Dragging a pedal is one undo.
- **The road moves the car.** `CarWorld` owns its place and speed, one number each. That is a
  third kind of mover beside gravity and solid bodies, and an object has one at most.
- **From a distance to a place.** The library gives `run(s)`, `height(s)` and `grade(s)`, and
  `place_on_road()` in the run layer makes a place of them: from the origin, along x and up z.
  A start and a heading are added to it (later).
- **When a stretch changes or goes,** a car keeps its distance along the road, so its height can
  jump, and the readout `energy_balance` jumps with it. Booking that as energy put in by the
  change is (later). A new stretch goes to the end, any
  stretch can be removed, and the cars keep their distance along the road.
- **No link, no effect.** A car and a crate in one scene do not meet until step 9.
- **Brake heat** can be handed to the heat science later as one number for each step. It is
  already counted once, at the mean speed.
- **What step 9 keeps:** the table, the measures, the lab tests and the formulas. A car on four
  wheels must pass the same coast-down. **What it replaces:** the mover, the single grip, the
  turning mass, and the part of the road load that its tires then give. Counting both
  would be drag twice.

## 13. Files

- **New with the library:** `include/malloy/cars/`, `src/cars/`, `tests/cars/`, this report
  and ADR 0024.
- **Changed with it:** `CMakeLists.txt` (library, test, package), `tests/package/`,
  `tests/layering/` (the layer AND the separate list `domains`, which would fail silently),
  `tests/world_changes.hpp`, and the documents that count libraries, worlds and tests.
- **Rules with new words:** docs/03 (`malloy_cars`), docs/04 (How a car steps), docs/05 (what a
  car is tested against), docs/07 (step 4), docs/13, and the sentences of `CLAUDE.md` about a
  momentum and two forms for every domain.
- **With the scene part:** `scenes/car_*.mscene`, `tests/scene/car_tests.cpp`, and the places of
  cars and roads in `malloy_scenario` (the run layer) and `malloy_scene`.
- **Dependencies:** none. **Licences:** the code is our own work from textbook equations. No
  code was copied or ported, and no GPL source was opened.

The public interface becomes part of the `malloy` package, so later changes to it raise the
minor version (ADR 0019).

## 14. Decisions and what was rejected

ADR 0024 says it: a car moves along its road and owns its place there, it touches nothing, its
brakes are a share of grip, and its step is the midpoint of section 4. ADR 0006, 0009, 0013
and 0019 have dated notes: a domain that is neither 2D nor 3D, and ten libraries.

| Rejected | Why |
|---|---|
| A box in the rigid world, pushed along x | Wheels do not turn, a stop is first order, and a steady push needs step 8 |
| Semi-implicit Euler | 0.25 m off in the coast where this is 1e-5 m, and a stop is off by half a step |
| The exact formula for each step | It exists for one slope without a power limit only |
| The mean slope of a step instead of a cut | First order where a speed limit meets a crest |
| Grip as mu M g cos | A car would hold on a slope 3 % steeper than its tires allow |
| Infinity for "no speed limit" | No file can hold it. 0 follows "radius 0 is no collider" |
| An invented launch and power for the Mustang and the Viper | A well-known car that is plainly wrong costs trust in the rest |
| Energy drawn from a battery | The simple fit that was tried is too far off to show as a fact |

## 15. Building it, and the gate

The scene with one science is on `main` (`fd5abba`), which docs/07 asks for first, and so is
its file (`42d6fc4`). The parts:

1. The library, its tests and the package. They do not link the scene. **In.**
2. The cars and the road in the scene, as its one science. **In.**
3. Their part of the scene file, with six templates. **In.**
4. The world view and the lab view, in the approved screens.

Each part is reviewed by somebody who did not write it, before it is pushed. Done means:
the checks of section 10 pass again on the repository's own code, every template runs, every
deliberate defect is caught, and all CI jobs pass with Windows among them.

## 16. Open

- **The owner's:** whether the Leaf may ship before its terms are clear. The recommendation is
  no.
- **A new stretch goes to the end of the road.** One between two others needs an order of
  objects that the scene does not have. Until then it is made by changing those after it.
- **Nobody has found yet:** a federal source for the steepest city streets. For roads there are
  design limits: 3 % for a highway at 70 mph, 5 to 6 % for a rural main road in the mountains at
  55 mph, and 17 % for a park road in the mountains at 15 mph.

## Sources

Opened on 2027-01-01.

- EPA test car lists, 2005 and 2007: https://www.epa.gov/sites/default/files/2016-07/05tstcar.csv , https://www.epa.gov/sites/default/files/2016-07/07tstcar.csv
- EPA's terms: https://edg.epa.gov/EPA_Data_License.html
- 55 to 45 mph: 40 CFR 86.118-78, https://corpora.tika.apache.org/base/docs/govdocs1/900/900383.pdf
- Turning mass: ICCT 2016, https://theicct.org/sites/default/files/publications/ICCT_Coastdowns-EU_201605.pdf ; TNO 2015 R10955, https://publications.tno.nl/publication/34636635/EhjTuI/TNO-2015-R10955.pdf
- How steep roads are built: Federal Highway Administration, https://www.fhwa.dot.gov/policy/otps/truck/wusr/chap08.cfm and https://www.fhwa.dot.gov/construction/accelerated/wswy0503.cfm ; National Park Service, Park Road Standards, https://highways.dot.gov/federal-lands/design/library/park-road-std.pdf
- The cars timed on a track: fact sheets on 2013 cars by the US Department of Energy. They print no
  licence, so they are named here and not quoted.
- NASA TM-73763: https://ntrs.nasa.gov/api/citations/19780009995/downloads/19780009995.pdf
- Grip: https://www.nhtsa.gov/sites/nhtsa.gov/files/braketst.pdf , https://www.nhtsa.gov/sites/nhtsa.gov/files/woods.pdf , https://www.nhtsa.gov/sites/nhtsa.gov/files/nhtsalvabs5.2-5.3final.pdf
- FMVSS 135: https://www.law.cornell.edu/cfr/text/49/571.135
