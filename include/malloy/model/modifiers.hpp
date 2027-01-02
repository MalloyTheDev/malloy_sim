#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/model/mesh.hpp>

// Changes that follow a rule and can be altered later. Each one makes a new mesh from the
// one before it and never touches the hand-made mesh at the bottom.
namespace malloy::model
{
enum class Rule : std::uint8_t
{
    Mirror, // axis 1 x, 2 y, 3 z. Then the side to keep, 1 or -1
    Round,  // width, steps, and the angle in degrees: sharper edges are rounded
    Repeat, // how many in all, and the step from one to the next x y z
    Smooth, // how many times
    Hollow, // thickness of the wall
};
inline constexpr std::size_t rule_count{5};

// Limits of single modifiers. Those of every mesh are in mesh.hpp, and how finely an edge
// can be rounded is in steps.hpp.
inline constexpr int max_copies{1000};      // Repeat. At least 1
inline constexpr int max_smooth_rounds{10}; // Smooth. At least 1
// Hollow, as a share of the longest side. Thinner ones can't be checked (check.cpp asks a ten
// millionth of the model under each face).
inline constexpr Real thinnest_wall{1e-6};

struct Modifier
{
    Rule rule{Rule::Mirror};
    std::vector<Real> numbers;
    bool on{true};
};

// A mesh, and whether it is the one that was asked for. Ask ok() before using it: with a
// problem the mesh is a good one, but an earlier one.
struct Made
{
    Mesh mesh;
    std::string
        problem; // one sentence that starts with the modifier's name. Empty when it worked

    bool ok() const { return problem.empty(); }
};

// One modifier, also when it is off. With a problem the mesh is a copy of `from`. Anything
// may be in the modifier: a file or a script can have written it.
Made apply(const Mesh& from, const Modifier& modifier);

// The first of the list first, without those that are off. Stops at the first that fails:
// the mesh is then what that one was given, the problem names it, and the later ones were
// not tried.
Made evaluate(const Mesh& base, std::span<const Modifier> stack);
} // namespace malloy::model
