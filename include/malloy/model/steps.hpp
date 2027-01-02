#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/model/mesh.hpp>

// What a hand does to a mesh, as small records with typed numbers. A record names points,
// edges and faces by their lasting numbers, so the same records on the same start give the
// same mesh. Keeping the list, and going back in it, is the caller's: the scene has the
// only list of changes (ADR 0022).
namespace malloy::model
{
// What the numbers of each tool are. Lengths are in meters.
enum class Tool : std::uint8_t
{
    Box,      // size x y z, center x y z
    Cylinder, // radius, height, sides, center x y z. Stands along z
    Ball,     // radius, rings, sectors, center x y z
    Move,     // by x y z
    Turn,     // about point x y z, axis x y z, degrees
    Size,     // about point x y z, factors x y z
    Pull,     // distance, direction x y z or zeros for straight out, middle plane
    Inset,    // width, middle plane
    RingCut,  // how many cuts, then where each one is along the chosen edge, from 0 to 1
    PlaneCut, // point x y z, normal x y z, what becomes of the part in front
    Round,    // width, steps
    Join,     // the chosen points become one: x y z, and 1 to put it there or 0 for their mean
    Bridge,   // none. Two faces become a tunnel
    Delete,   // none
    Fill,     // none. Closes the hole that the chosen edge is on
    Paint,    // material, 0 to 255
    SetMark,  // round mark 0 to 2 as in RoundMark, sharp 0 or 1
    Between,  // the second chosen face moves until it is this far from the first
};
// A middle plane is where Mirror will join the other half: 1 for x = 0, 2 for y = 0, 3 for
// z = 0, and 0 for none. Pull builds no wall there, and Inset lets the rim slide along it.
//
// The part in front of a PlaneCut stays with 0, goes and the hole is closed with 1, and goes
// and leaves the hole open, for Mirror, with 2.
inline constexpr std::size_t tool_count{18};

// Limits of single tools. Those of every mesh are in mesh.hpp.
inline constexpr int max_sides{1024};     // Cylinder, and the sectors of a Ball. At least 3
inline constexpr int max_rings{512};      // Ball. At least 2
inline constexpr int max_cuts{6};         // RingCut. At least 1
inline constexpr int max_round_steps{32}; // Round, and the modifier. At least 1
// A direction is shorter than this by mistake or by rounding, so it is refused.
inline constexpr Real min_direction{1e-9};

const char* tool_name(Tool tool); // for a person. "Unknown" for a value that is none of them

struct Step
{
    Tool tool{Tool::Box};
    // No number twice. Their order is the order of what is made, and for Bridge and Between
    // it says which face is the first.
    std::vector<Id> faces;
    std::vector<Id> edges;
    std::vector<Id> points;
    std::vector<Real> numbers;
};

// Empty when done. Otherwise one sentence for the person, and nothing has changed. Anything
// may be in the step: a file or a script can have written it.
std::string apply(Mesh& mesh, const Step& step);

struct Replayed
{
    Mesh mesh;           // after the steps that were done
    std::size_t done{0}; // how many
    std::string problem; // why the next one could not be, empty when all were

    bool ok() const { return problem.empty(); }
};

// Recorded steps, one after the other. Stops at the first that is refused.
Replayed replay(const Mesh& start, std::span<const Step> steps);

// Whether an old step can have other numbers: steps[which] gets `numbers`, and it and
// everything after it is done both ways. Empty when it can. Refused when a step is, and when
// any step then makes other points, edges or faces than before, since the later steps name
// them and would take hold of the wrong ones.
std::string check_new_size(const Mesh& start, std::span<const Step> steps, std::size_t which,
                           std::span<const Real> numbers);
} // namespace malloy::model
