#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <malloy/nodes/build.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/timeline.hpp>

// "Build it again": from the nodes of a recipe to one change of the run (ADR 0027).
//
// What the nodes give now is held against what they gave the last time, which the changes of the
// run tell, and only what differs is changed. So a wheel whose mass was typed anew goes on
// rolling where it is, with its new mass. A thing is known again by its item, which comes from
// the node that made it, and never by its place in a list.
//
// What was changed by hand is stronger than the nodes. A value that somebody set stays, a name
// that somebody gave stays, and a thing that somebody took out stays out.
namespace malloy::nodes
{
struct Rebuilt
{
    std::vector<scene::Change> changes; // one group for Timeline::change(), with a scene::Build
    std::size_t added{0};
    std::size_t removed{0};
    std::size_t changed{0}; // things with another value or another name
    std::size_t kept{0};    // values, names and things that the nodes give otherwise, and hands
                            // had changed
    std::size_t unsure{0};  // things whose values were left as they are, because nobody can say
                            // here what the nodes gave them: they were there when the run
                            // began, and were built with a script that may not run
    std::string error;      // and then there are no changes
    std::string error_at;   // as in Built

    bool ok() const { return error.empty(); }
};

// What building the recipe as it stands now comes to. It takes new numbers from the run and
// changes nothing else of it.
Rebuilt build_again(scene::Timeline& run, scene::Id recipe, const Scripts& scripts = {},
                    const Limits& limits = {});

// That, and the change itself. Nothing is left half done: when the run refuses any of it, the
// reasons are in `problems` and nothing has changed.
struct BuiltInto
{
    Rebuilt rebuilt;
    std::vector<scene::Problem> problems;

    bool ok() const { return rebuilt.ok() && problems.empty(); }
};
BuiltInto build_into(scene::Timeline& run, scene::Id recipe, const Scripts& scripts = {},
                     const Limits& limits = {});
} // namespace malloy::nodes
