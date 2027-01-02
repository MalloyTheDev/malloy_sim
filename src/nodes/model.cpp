#include <malloy/nodes/model.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <functional>

#include <malloy/nbody/real_bodies.hpp>

namespace malloy::nodes
{
namespace
{
constexpr Real no_end = std::numeric_limits<Real>::infinity();

Port number_in(int number, const char* label, const char* unit, Real start, Real lowest = -no_end,
               Real highest = no_end)
{
    Port port;
    port.number = number;
    port.label = label;
    port.unit = unit;
    port.start = start;
    port.lowest = lowest;
    port.highest = highest;
    return port;
}
Port above_zero(int number, const char* label, const char* unit, Real start)
{
    Port port = number_in(number, label, unit, start, 0.0);
    port.above = true;
    return port;
}
Port whole_in(int number, const char* label, Real start, Real lowest, Real highest)
{
    Port port = number_in(number, label, "", start, lowest, highest);
    port.whole = true;
    return port;
}
Port plain(int number, const char* label, bool out, bool things, const char* unit = "")
{
    Port port;
    port.number = number;
    port.label = label;
    port.out = out;
    port.things = things;
    port.unit = unit;
    return port;
}
Port things_in(int number, const char* label) { return plain(number, label, false, true); }
Port things_out(int number, const char* label) { return plain(number, label, true, true); }
Port number_out(int number, const char* label, const char* unit = "")
{
    return plain(number, label, true, false, unit);
}

// The whole numbers that a Real holds one by one, so that two seeds are never the same.
constexpr Real highest_seed = 9007199254740991.0;
constexpr Real most_copies = 10'000.0;

// The numbers of the ports are in the recipes that people keep, so none of them changes, and
// a new one takes a number that its kind has never had.
std::vector<KindInfo> all_kinds()
{
    return {
        {Kind::Number,
         "Number",
         "Number",
         "A number with a unit, for as many nodes as need it.",
         {number_in(1, "Value", "", 0), number_out(2, "Value")}},
        {Kind::Math,
         "Math",
         "Math",
         "Two numbers into one.",
         {number_in(1, "A", "", 0), number_in(2, "B", "", 0), number_out(3, "Result")}},
        {Kind::Random,
         "Random",
         "Random number",
         "A number between two others. The same seed gives the same one every time.",
         {whole_in(1, "Seed", 1, 0, highest_seed), number_in(2, "Lowest", "", 0),
          number_in(3, "Highest", "", 1), number_out(4, "Number")}},
        {Kind::World,
         "World",
         "Planet or star",
         "A body that pulls the others.",
         {above_zero(1, "Mass", "kg", 1), number_in(2, "X", "m", 0), number_in(3, "Y", "m", 0),
          number_in(4, "Z", "m", 0), number_in(5, "Speed along x", "m/s", 0),
          number_in(6, "Speed along y", "m/s", 0), number_in(7, "Speed along z", "m/s", 0),
          things_out(8, "World"), number_out(9, "Mass", "kg")}},
        {Kind::Orbit,
         "Orbit",
         "Orbit",
         "Puts one world on its way round another.",
         {things_in(1, "What"), things_in(2, "Round what"),
          above_zero(3, "Half the long way", "m", 1),
          number_in(4, "How far from round", "", 0, 0, 0.999999),
          number_in(5, "Tilt (degrees)", "", 0),
          number_in(6, "Turn of the tilt (degrees)", "", 0),
          number_in(7, "Nearest point (degrees)", "", 0),
          number_in(8, "Where it starts (degrees)", "", 0), things_out(9, "In orbit")}},
        {Kind::Ball,
         "Ball",
         "Ball",
         "A solid ball.",
         {above_zero(1, "Radius", "m", 0.5), above_zero(2, "Mass", "kg", 1),
          number_in(3, "X", "m", 0), number_in(4, "Y", "m", 0), number_in(5, "Bottom at", "m", 0),
          things_out(6, "Ball")}},
        {Kind::Box,
         "Box",
         "Box",
         "A solid box.",
         {above_zero(1, "Width", "m", 1), above_zero(2, "Depth", "m", 1),
          above_zero(3, "Height", "m", 1), above_zero(4, "Mass", "kg", 1),
          number_in(5, "X", "m", 0), number_in(6, "Y", "m", 0), number_in(7, "Bottom at", "m", 0),
          things_out(8, "Box")}},
        {Kind::Ground,
         "Ground",
         "Ground",
         "A floor without an end, or a slope.",
         {number_in(1, "Height", "m", 0), number_in(2, "Slope (degrees)", "", 0, -90, 90),
          things_out(3, "Ground")}},
        {Kind::Particle,
         "Particle",
         "Particle",
         "A small ball that does not turn, as in a gas.",
         {above_zero(1, "Mass", "kg", 1), above_zero(2, "Radius", "m", 0.1),
          number_in(3, "X", "m", 0), number_in(4, "Y", "m", 0), number_in(5, "Z", "m", 0),
          number_in(6, "Speed along x", "m/s", 0), number_in(7, "Speed along y", "m/s", 0),
          number_in(8, "Speed along z", "m/s", 0), things_out(9, "Particle")}},
        {Kind::Charge,
         "Charge",
         "Charge",
         "A small thing with an electric charge.",
         {above_zero(1, "Mass", "kg", 1), number_in(2, "Charge", "C", 1),
          number_in(3, "X", "m", 0), number_in(4, "Y", "m", 0), number_in(5, "Z", "m", 0),
          number_in(6, "Speed along x", "m/s", 0), number_in(7, "Speed along y", "m/s", 0),
          number_in(8, "Speed along z", "m/s", 0), things_out(9, "Charge")}},
        {Kind::Bead,
         "Bead",
         "Bead",
         "A small mass that springs can hold.",
         {above_zero(1, "Mass", "kg", 1), number_in(2, "X", "m", 0), number_in(3, "Y", "m", 0),
          number_in(4, "Z", "m", 0), number_in(5, "Speed along x", "m/s", 0),
          number_in(6, "Speed along y", "m/s", 0), number_in(7, "Speed along z", "m/s", 0),
          things_out(8, "Bead")}},
        {Kind::Springs,
         "Springs",
         "Springs between neighbors",
         "Joins each bead to the next one, in the order they come.",
         {things_in(1, "Beads"), above_zero(2, "Stiffness", "N/m", 100),
          number_in(3, "Damping", "N s/m", 0, 0),
          number_in(4, "Length (0 is as it stands)", "m", 0, 0), things_out(5, "Joined")}},
        {Kind::Ring,
         "Ring",
         "Ring",
         "Copies in a circle, the first along x.",
         {things_in(1, "What"), whole_in(2, "How many", 12, 1, most_copies),
          number_in(3, "Radius", "m", 3, 0), things_out(4, "Ring")}},
        {Kind::Grid,
         "Grid",
         "Grid",
         "Copies in rows, with the middle where the one was.",
         {things_in(1, "What"), whole_in(2, "How many along x", 3, 1, most_copies),
          whole_in(3, "How many along y", 3, 1, most_copies),
          whole_in(4, "How many along z", 1, 1, most_copies),
          number_in(5, "Apart along x", "m", 1), number_in(6, "Apart along y", "m", 1),
          number_in(7, "Apart along z", "m", 1), things_out(8, "Grid")}},
        {Kind::Line,
         "Line",
         "Line",
         "Copies one step after another.",
         {things_in(1, "What"), whole_in(2, "How many", 5, 1, most_copies),
          number_in(3, "Step along x", "m", 1), number_in(4, "Step along y", "m", 0),
          number_in(5, "Step along z", "m", 0), number_in(6, "Turn for each (degrees)", "", 0),
          things_out(7, "Line")}},
        {Kind::Scatter,
         "Scatter",
         "Scatter",
         "Copies at places by chance in a box.",
         {things_in(1, "What"), whole_in(2, "How many", 20, 1, most_copies),
          whole_in(3, "Seed", 1, 0, highest_seed), number_in(4, "From x", "m", -5),
          number_in(5, "To x", "m", 5), number_in(6, "From y", "m", -5),
          number_in(7, "To y", "m", 5), number_in(8, "From z", "m", 0),
          number_in(9, "To z", "m", 0), things_out(10, "Scattered")}},
        {Kind::Pick,
         "Pick",
         "Pick some",
         "Lets some of the things through, by chance.",
         {things_in(1, "What"), number_in(2, "Share", "", 0.5, 0, 1),
          whole_in(3, "Seed", 1, 0, highest_seed), things_out(4, "Picked")}},
        {Kind::Move,
         "Move",
         "Move and turn",
         "Turns everything together, and then moves it.",
         {things_in(1, "What"), number_in(2, "X", "m", 0), number_in(3, "Y", "m", 0),
          number_in(4, "Z", "m", 0), number_in(5, "Turn (degrees)", "", 0),
          things_out(6, "Moved")}},
        {Kind::Speed,
         "Speed",
         "Give speed",
         "Adds to how fast everything goes.",
         {things_in(1, "What"), number_in(2, "Speed along x", "m/s", 0),
          number_in(3, "Speed along y", "m/s", 0), number_in(4, "Speed along z", "m/s", 0),
          number_in(5, "Spin about its x (rad/s)", "1/s", 0),
          number_in(6, "Spin about its y (rad/s)", "1/s", 0),
          number_in(7, "Spin about its z (rad/s)", "1/s", 0), things_out(8, "Sped up")}},
        {Kind::Put,
         "Put",
         "Put in scene",
         "What goes in here is what the graph builds.",
         {things_in(1, "What")}},
        {Kind::Mine, "Mine", "My node", "A node that somebody made.", {}},
    };
}
} // namespace

const std::vector<KindInfo>& kinds()
{
    static const std::vector<KindInfo> all = all_kinds();
    return all;
}

const KindInfo& info(Kind kind) { return kinds()[static_cast<std::size_t>(kind)]; }

bool fits(Kind kind, scenario::ScenarioType science)
{
    using scenario::ScenarioType;
    switch (kind)
    {
    case Kind::World:
    case Kind::Orbit:
        return science == ScenarioType::NBody3D;
    case Kind::Ball:
    case Kind::Box:
    case Kind::Ground:
        return science == ScenarioType::Rigid3D;
    case Kind::Particle:
        return science == ScenarioType::Particles3D;
    case Kind::Charge:
        return science == ScenarioType::Charges3D;
    case Kind::Bead:
    case Kind::Springs:
        return science == ScenarioType::Springs3D;
    case Kind::Ring: // a place in space means nothing to a car on its road or to a tank
    case Kind::Grid:
    case Kind::Line:
    case Kind::Scatter:
    case Kind::Move:
    case Kind::Speed:
        return science != ScenarioType::Cars && science != ScenarioType::Pipes;
    default:
        return true;
    }
}

const std::vector<ChoiceInfo>& choices(Kind kind)
{
    static const std::vector<ChoiceInfo> none;
    static const std::vector<ChoiceInfo> math{
        {"", "Add"},          {"subtract", "Subtract"}, {"multiply", "Multiply"},
        {"divide", "Divide"}, {"larger", "The larger"}, {"smaller", "The smaller"}};
    static const std::vector<ChoiceInfo> axis{
        {"", "About z"}, {"x", "About x"}, {"y", "About y"}};
    static const std::vector<ChoiceInfo> ring{{"", "Each turned along"}, {"keep", "Not turned"}};
    static const std::vector<ChoiceInfo> start{{"", "By angle"},
                                               {"time", "By time (mean anomaly)"}};
    static const std::vector<ChoiceInfo> joined{{"", "Open"},
                                                {"closed", "Last to first as well"}};
    static const std::vector<ChoiceInfo> worlds = []
    {
        std::vector<ChoiceInfo> all{{"", "Your own"}};
        for (const nbody::RealBody& body : nbody::real_bodies())
        {
            all.push_back({body.id, body.name});
        }
        return all;
    }();
    switch (kind)
    {
    case Kind::Math:
        return math;
    case Kind::Move:
        return axis;
    case Kind::Ring:
        return ring;
    case Kind::Orbit:
        return start;
    case Kind::Springs:
        return joined;
    case Kind::World:
        return worlds;
    default:
        return none;
    }
}

bool any_unit(Kind kind)
{
    return kind == Kind::Number || kind == Kind::Math || kind == Kind::Random;
}

Real start_of(const Node& node, const Port& port)
{
    const nbody::RealBody* const real =
        node.kind == Kind::World && port.number == 1 ? nbody::real_body(node.word) : nullptr;
    return real == nullptr ? port.start : real->mass;
}

const Port* find_port(const std::vector<Port>& ports, int number, bool out)
{
    const auto at = std::ranges::find_if(ports, [&](const Port& p)
                                         { return p.number == number && p.out == out; });
    return at == ports.end() ? nullptr : &*at;
}

const Port* port_of(const Definitions& definitions, const Node& node, int number, bool out)
{
    if (node.kind == Kind::Grey)
    {
        return nullptr;
    }
    if (node.kind != Kind::Mine)
    {
        return find_port(info(node.kind).ports, number, out);
    }
    const auto found = definitions.find(node.word);
    return found == definitions.end() ? nullptr : find_port(found->second.ports, number, out);
}

const Graph* graph_at(const Document& document, const std::string& where)
{
    if (where.empty())
    {
        return &document.graph;
    }
    const auto found = document.definitions.find(where);
    return found == document.definitions.end() || found->second.body != Body::Graph
               ? nullptr
               : &found->second.graph;
}
Graph* graph_at(Document& document, const std::string& where)
{
    return const_cast<Graph*>(graph_at(static_cast<const Document&>(document), where));
}

std::vector<int> order_of(const Graph& graph)
{
    std::map<int, int> waits;
    std::map<int, std::vector<int>> next;
    for (const auto& [number, node] : graph.nodes)
    {
        waits[number] = 0;
    }
    for (const Link& link : graph.links)
    {
        if (link.from != 0 && link.to != 0)
        {
            ++waits[link.to];
            next[link.from].push_back(link.to);
        }
    }
    std::set<int> ready; // the lowest number first, so that the order is the graph's alone
    for (const auto& [number, count] : waits)
    {
        if (count == 0)
        {
            ready.insert(number);
        }
    }
    std::vector<int> order;
    while (!ready.empty())
    {
        const int number = *ready.begin();
        ready.erase(ready.begin());
        order.push_back(number);
        for (const int to : next[number])
        {
            if (--waits[to] == 0)
            {
                ready.insert(to);
            }
        }
    }
    return order.size() == graph.nodes.size() ? order : std::vector<int>{};
}

void tidy(Graph& graph)
{
    std::ranges::stable_sort(graph.links, [](const Link& a, const Link& b)
                             { return a.to != b.to ? a.to < b.to : a.in < b.in; });
}

std::string check_inside(const Definitions& definitions, const Limits& limits,
                         std::map<std::string, Opened>* opened)
{
    std::map<std::string, Opened> done;
    std::vector<std::string> chain;
    std::string error;
    const std::function<Opened(const Definition&)> look =
        [&](const Definition& definition) -> Opened
    {
        if (const auto known = done.find(definition.id); known != done.end())
        {
            return known->second;
        }
        if (const auto again = std::ranges::find(chain, definition.id); again != chain.end())
        {
            error = "A node cannot be inside itself: " + definition.name;
            for (std::size_t i = chain.size();
                 i-- > static_cast<std::size_t>(again - chain.begin());)
            {
                error += (i + 1 == chain.size() ? " is inside " : ", which is inside ") +
                         definitions.at(chain[i]).name;
            }
            error += ".";
            return {};
        }
        if (static_cast<int>(chain.size()) >= limits.nesting)
        {
            error = definition.name + " is more than " + std::to_string(limits.nesting) +
                    " nodes deep.";
            return {};
        }
        chain.push_back(definition.id);
        Opened all;
        all.wires = definition.graph.links.size();
        for (const auto& [number, node] : definition.graph.nodes)
        {
            ++all.nodes;
            const auto inner =
                node.kind == Kind::Mine ? definitions.find(node.word) : definitions.end();
            if (inner != definitions.end() && error.empty())
            {
                const Opened in = look(inner->second);
                all.nesting = std::max(all.nesting, in.nesting + 1);
                all.nodes = std::min(all.nodes + in.nodes, std::size_t{1} << 60U);
                all.wires = std::min(all.wires + in.wires, std::size_t{1} << 60U);
            }
        }
        chain.pop_back();
        if (error.empty() && all.nesting > limits.nesting)
        {
            error = definition.name + " is more than " + std::to_string(limits.nesting) +
                    " nodes deep.";
        }
        done[definition.id] = all;
        return all;
    };
    for (const auto& [id, definition] : definitions)
    {
        if (error.empty())
        {
            look(definition);
        }
    }
    if (opened != nullptr)
    {
        *opened = std::move(done);
    }
    return error;
}

std::set<std::string> all_inside(const Definitions& definitions, const std::string& id)
{
    std::set<std::string> found;
    std::vector<std::string> open{id};
    while (!open.empty())
    {
        const auto at = definitions.find(open.back());
        open.pop_back();
        if (at != definitions.end() && found.insert(at->first).second)
        {
            for (const auto& [number, node] : at->second.graph.nodes)
            {
                if (node.kind == Kind::Mine)
                {
                    open.push_back(node.word);
                }
            }
        }
    }
    return found;
}

std::string text_error(std::string_view text, std::size_t longest)
{
    if (text.size() > longest)
    {
        return "is longer than " + std::to_string(longest) + " letters";
    }
    for (std::size_t i = 0; i < text.size();)
    {
        const auto byte = [&](std::size_t at)
        { return at < text.size() ? static_cast<unsigned char>(text[at]) : 0U; };
        const unsigned first = byte(i);
        const std::size_t length = first < 0x80 ? 1 : first >= 0xF0 ? 4 : first >= 0xE0 ? 3 : 2;
        constexpr std::array<unsigned, 5> marks{0, 0x7F, 0x1F, 0x0F, 0x07};
        constexpr std::array<unsigned, 5> least{0, 0, 0x80, 0x800, 0x10000};
        unsigned code = first & marks[length];
        bool good = first < 0x80 || (first >= 0xC0 && first < 0xF8);
        for (std::size_t n = 1; n < length; ++n)
        {
            good = good && (byte(i + n) & 0xC0U) == 0x80U;
            code = (code << 6U) | (byte(i + n) & 0x3FU);
        }
        if (!good || code < least[length] || code > 0x10FFFF || (code >= 0xD800 && code < 0xE000))
        {
            return "is not text this program can read";
        }
        if ((code < 0x20 && code != '\t') || (code >= 0x7F && code < 0xA0) || code == 0x061C ||
            (code >= 0x200B && code <= 0x200F) || (code >= 0x2028 && code <= 0x202E) ||
            (code >= 0x2060 && code <= 0x2069) || code == 0xFEFF)
        {
            return "holds a character that does not show";
        }
        i += length;
    }
    return {};
}

std::string number_text(Real value)
{
    std::array<char, 40> text{};
    return {text.data(), std::to_chars(text.data(), text.data() + text.size(), value).ptr};
}

bool usable(Real value) { return value >= -1e300 && value <= 1e300; }

bool inside(const Port& port, Real value)
{
    return value <= port.highest && (port.above ? value > port.lowest : value >= port.lowest) &&
           (!port.whole || value == std::floor(value));
}

std::string range_text(const Port& port)
{
    std::string out;
    if (port.lowest != -no_end)
    {
        out =
            port.above ? "above " + number_text(port.lowest) : "from " + number_text(port.lowest);
    }
    if (port.highest != no_end)
    {
        out += (out.empty()  ? "at most "
                : port.above ? " and at most "
                             : " to ") +
               number_text(port.highest);
    }
    else if (!port.above && !out.empty())
    {
        out = "at least " + number_text(port.lowest);
    }
    if (port.whole)
    {
        out = out.empty() ? "a whole number" : "a whole number " + out;
    }
    return out;
}
} // namespace malloy::nodes
