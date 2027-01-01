#pragma once

#include <optional>
#include <string>
#include <vector>

#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/scenario.hpp>

// Why a scenario cannot run, naming the object and the value (issue #71). A
// world's validate() answers with a category, "invalid state", and that is all
// its step() needs. A person fixing a file, or a draft in the app, needs to know
// which body and what about it.
namespace malloy::scenario
{
struct Problem
{
    std::optional<Entity> entity; // empty when it is about the whole scenario
    std::string reason;           // "mass must be above 0"
    // The value to mend, so that a front end can say it beside that field: the
    // first of a Field's `names` (draft.hpp), such as "mass" or "px", or for the
    // whole scenario the name of a setting, such as "dt". Empty when it is about
    // several values, or about none.
    std::string field{};

    bool operator==(const Problem&) const = default;
};

// "Body 2: mass must be above 0", or the reason alone for the whole scenario.
std::string describe(ScenarioType type, const Problem& problem);

// The same with the line of the file the object came from in front, when it has
// one: "line 12: Body 2: mass must be above 0".
std::string describe(ScenarioType type, const Problem& problem, const SourceLines& lines);

// Every reason the scenario's world would refuse it, in both dimensions: the
// settings first, then the bodies, planes and springs in file order. At most 100
// are listed. Empty exactly when validate(scenario) is Ok. A spring is judged with
// its nodes and the timestep, so springs are listed once those are in order.
//
// It holds no limit of its own. It asks the domain's own is_valid() about one
// value at a time, put into an object that is otherwise valid, so a rule
// changed in a domain is changed here too.
std::vector<Problem> problems(const Scenario& scenario);

// What a 3D world accepts but is probably a mistake: bodies that start inside
// each other, below a ground plane or outside the walls, and two masses, charges
// or joined nodes at the same point. None of them stops a run. At most 100 are
// listed, and none for a 2D scenario.
//
// Touching is not overlapping. Contact deeper than a millionth of the smaller
// body's size is, since that is the depth the contact solver starts to push at.
// The scenario must be one that validates.
std::vector<Problem> warnings(const Scenario& scenario);
} // namespace malloy::scenario
