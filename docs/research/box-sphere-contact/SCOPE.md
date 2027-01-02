# Scope report: a ball that lands on a box's face (3D)

Written 2027-01-01 against `main` at `a3df09e`. A correctness fix under ADR 0013, found
while testing the count of fast pairs (#90). Every result below was run locally.

## What is wrong

`collide::contact(Box3, Sphere)` builds its normal from `sphere.center - nearest`, where
`nearest` is the box's nearest point, rebuilt from the box's centre and axes. Both carry rounding of about
one ulp of their coordinates. When the centre is that close to a face, the difference is
all rounding. The gap does not have to be that small for harm: the error in the normal
is about the ulp divided by the gap, so 1e-8 off a face at coordinates near 1e6 is
already 1 per cent.

| Check on the old code | Wrong |
|---|---|
| Centres 0 to 1e-4 in front of a face of a turned box, half of them near 1e6: the normal off by more than 1 per cent, or NaN | 250 of 1000 |
| Centres on a face of a box that is not turned, positions in hundredths | 12 of 601 |
| Balls thrown so that a step ends with the centre on a face, restitution 1 | 158 of 400 |

The step returns Ok each time. No template reaches the case.

## What changes

The part of the centre beyond each pair of faces is taken in the box's frame. It is 0
exactly within the slab, and a difference of two close numbers, which is exact, just
outside it. The normal is the sum of the box's axes weighted by the three parts.

- The case of a centre inside the box is as it was.
- Public functions, types and file formats are as they were.
- Two places so far apart that their difference overflows give no contact, where they
  gave a NaN one.
- An exact touch still counts, at faces, edges and corners.
- Results change by rounding for ordinary contacts. All 33 templates print the same.

## Where else it could be

| Pair | Has it? |
|---|---|
| 2D circle and axis-aligned box | No. The nearest point is a clamp of the centre's own coordinates, so the difference is exact. A test now holds it |
| 2D turned box and disc | Not built, and refused at load (#48) |
| Sphere and sphere, circle and circle | No. The difference is of the two given centres |
| Anything and a plane | No. The normal is given |
| Box and box | No. The normal is one of the boxes' axes or their cross product |
| The count of fast pairs | It asks this query whether a contact resists the move, so it is now right there too |

The square of a gap below about 1e-154 cannot be represented with full precision. This
query now scales first, which matters only for a box of about that size. The circle and
sphere pairs, and the 2D circle and box, still square the gap as it is, so two things
less than 1e-154 apart, which for a simulation is the same place, can get a normal whose
length is off.

## Done when

The two tests above give 0, edges and corners are covered, the independent review's
findings are fixed, and every build passes with every template printing the same.
