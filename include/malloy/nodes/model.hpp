#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/scenario/scenario.hpp>

// Nodes that make things for a scene, and the ones that people make themselves (ADR 0027).
// Plain data, as the text of one recipe of a scene holds it (text.hpp). docs/17_NODES.md is
// the guide for whoever builds with them.
//
// A kind of node is a value of an enum, and nobody outside this library can add one: a node
// that a person made is always the one kind Mine, which points to a definition by its lasting
// id. Nothing here steps, and no node is asked for anything during a step.
namespace malloy::nodes
{
using math::Real;

enum class Kind : unsigned char
{
    Number,
    Math,
    Random,
    World, // a planet, a star, a moon: a body of gravity
    Orbit,
    Ball,
    Box,
    Ground,
    Particle,
    Charge,
    Bead,
    Springs,
    Ring,
    Grid,
    Line,
    Scatter,
    Pick,
    Move,
    Speed,
    Put,
    Mine,
    Grey, // not a kind: a node whose kind or version this program does not know
};

// One input or output. Its number is given once and never used again, its label can change
// at any time, and a wire or a typed value holds the number.
struct Port
{
    int number{0};
    std::string word; // what typed text calls it, in a node made of formulas or a script
    std::string label;
    bool out{false};
    bool things{false}; // things, or else a number with what follows
    std::string unit;   // as formula::to_text() writes it
    Real start{0.0};
    Real lowest{-std::numeric_limits<Real>::infinity()};
    Real highest{std::numeric_limits<Real>::infinity()};
    bool above{false}; // the lowest value itself does not count: "above 0"
    bool whole{false}; // 12 and not 12.5
    bool gone{false};  // taken away, and kept so that it can come back
};

// What the things of a graph are called after is the way to the node that made them, such as
// `7/12` for node 12 inside node 7. That name has to last, or building again would take a
// thing for another one. So when nodes are put into a group, or taken out of one, they go on
// under the name they had, which `as` and `inner` hold.
struct Node
{
    int number{0};
    Kind kind{Kind::Number};
    std::string name;
    Real x{0.0}; // on the map of the graph
    Real y{0.0};
    std::map<int, Real> values; // by input number, only what the person typed
    std::string
        word; // what the menu of the node says (choices()), a unit for Number, an id for Mine
    std::string as; // the way to it, where that is not its number
    std::map<std::string, std::string>
        inner;       // the same for nodes inside a Mine, by the way from it
    std::string raw; // Grey only: all that followed its number in the text
};

// The node number 0 is the graph's own edge: a wire from 0 comes in through an input of
// the definition and a wire to 0 goes out through an output.
struct Link
{
    int from{0};
    int out{0};
    int to{0};
    int in{0};
    bool operator==(const Link&) const = default;
};

struct Graph
{
    int last{0}; // the highest node number ever used
    std::map<int, Node> nodes;
    std::vector<Link> links; // by target. Wires into one input keep their order
};

enum class Body : unsigned char
{
    Graph,
    Formulas,
    Script,
    Grey, // a definition this program cannot read, kept as it came
};

// A node that somebody made: of other nodes, of typed formulas, or of a script in Lua.
struct Definition
{
    std::string id; // 32 hexadecimal digits, for good
    std::string name;
    std::string about;
    std::string by;
    std::vector<Port> ports; // in the order they show. Each number is there once
    Body body{Body::Graph};
    Graph graph;
    std::map<int, std::string> formulas; // by output number
    std::string script;
    std::vector<std::string> raw; // Grey only
};

// The same shape for what a graph uses, for "My nodes" and for a file from someone else.
using Definitions = std::map<std::string, Definition>;

// What one recipe of a scene holds: a graph, with a full copy of each definition it uses.
struct Document
{
    Definitions definitions;
    Graph graph;
};

// Where building is stopped. All but the time give the same answer every time.
struct Limits
{
    int nesting{16};
    std::size_t nodes{20'000};          // after opening every node up
    std::size_t wires{100'000};         // the same
    std::size_t operations{20'000'000}; // of all typed formulas of one build together
    std::size_t things{20'000}; // made on the way, not only those that end up in the scene
    std::uint64_t script_instructions{50'000'000}; // of all scripts of one build together
    Real script_seconds{5.0};
    // For a build on another thread whose answer nobody waits for any more: it ends soon after
    // this becomes true, with an error. script::for_nodes() takes one for its scripts.
    const std::atomic<bool>* stop{nullptr};
};
inline constexpr std::size_t max_line = 10'000; // bytes of a line of the text
inline constexpr std::size_t max_script = 64'000;
inline constexpr std::size_t max_graph_nodes = 2000;
inline constexpr std::size_t max_graph_links = 10'000;
inline constexpr std::size_t max_ports = 64; // those that are gone count too
inline constexpr std::size_t max_definitions = 1000;
inline constexpr std::size_t max_way = 120; // letters of the way to a node
inline constexpr int max_number = 1'000'000'000;

struct KindInfo
{
    Kind kind{Kind::Number};
    std::string_view word; // in the text of a recipe, and never changed
    std::string_view title;
    std::string_view about; // a sentence for whoever looks for it
    std::vector<Port> ports;
};
const std::vector<KindInfo>& kinds(); // all but Grey, in the order of the enum
const KindInfo& info(Kind kind);      // not for Grey

// Whether the things of this kind belong in a scene of this science. Kinds that make no
// things of their own fit everywhere.
bool fits(Kind kind, scenario::ScenarioType science);

// What the menu of a node offers, the first of which is what a new node has. Empty for a kind
// that has no menu: the word of a Number is a unit that is typed, and that of a Mine an id.
struct ChoiceInfo
{
    std::string_view word; // in the text
    std::string_view label;
};
const std::vector<ChoiceInfo>& choices(Kind kind);

const Port* find_port(const std::vector<Port>& ports, int number, bool out);
// The port of a node, or null when the node has none such or its ports are not known. The
// units of a Number, a Math and a Random are those of what they are given.
const Port* port_of(const Definitions& definitions, const Node& node, int number, bool out);
bool any_unit(Kind kind);
// What an input has when nobody typed a number: the port's, or the mass of a real world.
Real start_of(const Node& node, const Port& port);

// The graph of the document for "", or of a definition made of nodes. Null without one.
Graph* graph_at(Document& document, const std::string& where);
const Graph* graph_at(const Document& document, const std::string& where);

// Node numbers so that each comes after those it takes from. Empty for a graph with a ring
// of wires, and for one without nodes.
std::vector<int> order_of(const Graph& graph);
void tidy(Graph& graph); // the order links are kept in

// How deep a definition goes, and how much it has when everything inside is opened.
struct Opened
{
    int nesting{1};
    std::size_t nodes{0};
    std::size_t wires{0};
};
// Why these definitions cannot be opened up, or nothing: one that holds itself, with the
// chain of names, or too many nested. Fills `opened` with what it found.
std::string check_inside(const Definitions& definitions, const Limits& limits,
                         std::map<std::string, Opened>* opened = nullptr);
// The definition and every one it uses inside, as far as they are here.
std::set<std::string> all_inside(const Definitions& definitions, const std::string& id);

// Why a name or a label cannot be used, as the end of a sentence that began with it: broken
// UTF-8, control characters, and the marks that turn the direction of writing, which could
// make one script look like another.
std::string text_error(std::string_view text, std::size_t longest);
std::string number_text(Real value);
bool inside(const Port& port, Real value);
bool usable(Real value);                  // finite, and small enough to be written and read back
std::string range_text(const Port& port); // "from 3 to 200", "above 0"
} // namespace malloy::nodes
