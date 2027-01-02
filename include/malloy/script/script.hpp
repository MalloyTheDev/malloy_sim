#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/scenario/draft.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/timeline.hpp>

// Scripts that fill a scene (ADR 0025): text in the language Lua that makes objects, one
// by one or in loops. docs/16_SCRIPTS.md is the guide for whoever writes one.
//
// A script only makes objects. It never sees a running world, computes no physics for one,
// and sets nothing of the scene: what it made is handed to the run as one change, which is
// undone in one go. It comes from outside, so it reaches nothing but its own numbers and
// text, and it is stopped when it takes too long or too much. Nothing of Lua shows here.
namespace malloy::script
{
// One `param("Boxes", 12, 3, 30)` of a script: a number that is offered in a box, so that
// it can be changed without reading the script.
struct Parameter
{
    std::string name;
    double value{0.0}; // what this run of the script used
    double start{0.0}; // what the script gives when nobody has chosen
    std::optional<double> low;
    std::optional<double> high;
    bool whole{false}; // every number of the call was a whole one, and so is the value
};

// A value for the parameter of that name. One outside its range is moved into it.
struct Chosen
{
    std::string name;
    double value{0.0};
};

struct Error
{
    std::size_t line{0}; // from 1, or 0 when it is about no line
    bool near{false};    // the line is where the script last was, and not the cause
    std::string message;
};

// "line 12: box: size is missing"
std::string describe(const Error& error);

// Where a script is stopped. All but the time give the same answer every time, and the
// time is for what the count of instructions misses.
struct Limits
{
    std::uint64_t instructions{50'000'000};
    double seconds{5.0};
    std::size_t memory{std::size_t{64} << 20U}; // of Lua itself
    std::size_t text{std::size_t{64} << 10U};   // one piece of text
    std::size_t source{std::size_t{256} << 10U};
    std::size_t objects{10'000};
    // For a run on another thread whose answer nobody waits for any more: it ends soon after
    // this becomes true, with an error.
    const std::atomic<bool>* stop{nullptr};
};

// An object that a script made. The ends of a spring are places in the list of all of
// them, from 1, and become Ids in add_to().
struct Made
{
    scenario::Object object;
    std::string name;
    std::size_t line{0};
};

struct Result
{
    std::vector<Made> made;
    std::vector<Parameter> parameters; // those it came to, also when it failed after them
    std::vector<std::string> output;   // the lines of print()
    std::vector<Error> errors;         // one at most
    std::uint64_t instructions{0};     // about how many it took, and how long
    double seconds{0.0};

    bool ok() const { return errors.empty(); }
};

// Runs a script for a scene, whose science says what it can make and whose settings it can
// read: now() of a run, or its start. Changes nothing.
Result run_script(std::string_view source, const scene::Scene& scene,
                  std::span<const Chosen> chosen = {}, const Limits& limits = {});

// Adds what a script made to a run, as one change: all of it, or none and why, with the
// lines.
struct Added
{
    std::vector<scene::Id> ids; // one for each of `made`, in its order
    std::vector<Error> errors;

    bool ok() const { return errors.empty(); }
};
Added add_to(scene::Timeline& run, const std::vector<Made>& made);
} // namespace malloy::script
