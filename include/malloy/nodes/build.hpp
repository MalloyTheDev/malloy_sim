#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <malloy/formula/formula.hpp>
#include <malloy/math/quat.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/nodes/model.hpp>
#include <malloy/scenario/draft.hpp>
#include <malloy/scene/scene.hpp>

// From nodes to plain named objects. Everything is counted before it is made, nothing is
// handed over unless all of it could be made, and the same nodes give the same objects in the
// same program. Nothing here knows a run: rebuild.hpp takes what comes out to one.
namespace malloy::nodes
{
// --- Scripts ---

// A node made of a script needs something that runs Lua, and this library has none. So
// whoever builds hands it in: script::for_nodes() (script/for_nodes.hpp).
struct ScriptCall
{
    std::string_view text;
    const scene::Scene& scene;
    std::vector<std::pair<std::string, Real>> numbers; // for each param(), by its name
    std::uint64_t instructions{0};                     // what is left of the limits
    Real seconds{0.0};
};
struct ScriptThing
{
    scenario::Object object; // the ends of a spring are places in the list, from 1
    std::string name;
};
struct ScriptAnswer
{
    std::vector<ScriptThing> things;
    std::vector<std::string> asked; // the names of its param()s
    std::string error;
    std::uint64_t instructions{0}; // what it took
    Real seconds{0.0};
};
using RunScript = std::function<ScriptAnswer(const ScriptCall&)>;

// The fingerprints of definitions with a script that the person lets run. They are kept on
// the person's own computer, and never in a scene or in a file that is passed on.
using Allowed = std::set<std::string>;
std::string write_allowed(const Allowed& allowed);
std::string read_allowed(const std::string& text, Allowed& into);

struct Scripts
{
    RunScript run;
    Allowed allowed;
};

// --- What goes along the wires ---

// One thing on its way through the nodes. `item` is its name for good, which comes from its
// cause: the way to the node that made it, and before that each copy it is, such as
// `6#3:5` for copy 3 that node 6 made of what node 5 made.
struct Thing
{
    std::string name;
    std::string item;
    scenario::Object object; // its place, its turn and its velocity are those below
    math::Vec3 at{};
    math::Quat turn{};
    math::Vec3 velocity{};
    std::vector<std::string> needs; // items that have to be there: the two ends of a spring, or
                                    // the world that this one goes round
};
using Things = std::shared_ptr<const std::vector<Thing>>;

struct Value
{
    bool things{false};
    Real number{0.0};
    formula::Unit unit;
    Things list;
};

// --- Building ---

struct Item
{
    std::string item;
    std::string name;
    scenario::Object object; // but for the ends of a spring, which are 0 here
    std::string a;           // and these are their items
    std::string b;
};

struct Built
{
    std::vector<Item> items; // in an order in which they can be added
    std::string error;       // in people's words, with the way to the node
    std::string error_at;    // the node, as `7/12`: node 12 of the graph inside node 7

    bool ok() const { return error.empty(); }
};

// What the nodes give in a scene of this kind: its science says which things there can be,
// its units whether units are checked, and its settings what an orbit needs.
Built build(const Document& document, const scene::Scene& scene, const Scripts& scripts = {},
            const Limits& limits = {});

// What comes out of one output of the graph, or of a definition's with what its inputs start
// with. For showing a value on a wire.
struct Shown
{
    Value value;
    std::string error;
};
Shown value_of(const Document& document, const std::string& where, int node, int out,
               const scene::Scene& scene, const Scripts& scripts = {}, const Limits& limits = {});
} // namespace malloy::nodes
