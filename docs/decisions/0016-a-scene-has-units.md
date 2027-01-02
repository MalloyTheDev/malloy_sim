# ADR 0016 - A Scene Has Units, And Nothing Is Converted

## Status

Accepted. The owner approved the rule on 2027-01-01 with the scene (ADR 0013): a new
scene is in SI, and a `.scn` file has no units. It is in the build for scenes
(`malloy_scene`, ADR 0022).

ADR 0005 stays what it is, the values of the first N-body demo.

This record does not decide how a user gives a universe other constants or laws, nor
whether a `.scn` file gets a line that declares its units. Both stay with
[#107](https://github.com/MalloyTheDev/malloy_sim/issues/107).

## Context

The libraries compute with plain `double` numbers. That is enough for one science by
itself: with G = 1, any consistent set of numbers is right. It is not enough for a
scene. Somebody who builds a road wants to type kilograms and meters. Materials and
every science after the five come with measured numbers, and two sciences in one scene
have to mean the same thing by a mass.

Eight templates use gravity of about 9.8 and look like SI. Nothing says so, and a
program that guessed would be wrong about the next file.

## Decision

**A scene says what its numbers are in:** SI, or nothing (`scenario::Units`). It is one
choice for the whole scene, every science in it included.

- **SI** is meter, kilogram, second, coulomb, and what is built from them. Angles are
  in radians. A screen may take and show degrees.
- **None** is what there was before. A quantity is shown by its dimensions: `L / T`.

**A new scene is in SI.** A `.scn` file is opened without units, because it does not say.
Whoever knows better can open it as SI, and nothing ever guesses from the numbers.

**Nothing is converted,** not when a scene is opened, not when its units are changed, and
not between sciences. Units say what a number means. They do not alter one.

**A constant of nature is an ordinary setting of its science.** A new SI scene starts
with the measured value, and one without units with 1:

| Setting | Constant | SI value (CODATA 2022) |
|---|---|---|
| `g` of gravity | gravitational constant | 6.67430e-11 m^3 / (kg s^2) |
| `coulomb` of charges | Coulomb constant | 8.9875517862e9 N m^2 / C^2 |

A setting can be changed. In an SI scene a value that is not the measured one gives a
warning, and the scene runs.

**The libraries do not know about units.** A domain takes numbers, as before. Labels come
from one function, `scenario::unit_label()`, which is handed the units.

**The temperature of a gas stays an energy** (M38). In SI it reads in joules. Kelvin
comes with the first science that holds heat.

## Sources

NIST, "CODATA Recommended Values of the Fundamental Physical Constants: 2022",
physics.nist.gov/constants. The Coulomb constant is 1 / (4 pi e0) with the value of the
vacuum permittivity given there, 8.8541878188e-12 F/m.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| Quantities with units in their C++ type | The domain libraries are used by other projects, with numbers of their own. Every formula would change for an error that the labels already show. |
| Other systems beside SI: centimeters, solar masses, electron volts | Each needs conversions between sciences and its own constants. A screen can show other units of an SI number without the scene knowing. |
| Units for each science | Two sciences in a scene could then disagree about a mass. |
| Converting a file to SI when it is opened | It has no scale to convert by. |
| Fixing the constants in an SI scene | Changing one is a good experiment. The warning says that it was done. |

## Consequences

- With SI numbers, sizes differ widely: a charge of 1 C pulls with 9e9 N at one meter.
  What the libraries accept is unchanged (docs/04).
- A record of a run carries the units with its start.
- A scene saved as a `.scn` file loses its units, and opens without.
- The eight templates with gravity near 9.8 keep their files and their numbers.
