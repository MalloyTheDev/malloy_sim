#include "node_desk.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

#include <malloy/formula/formula.hpp>
#include <malloy/nodes/text.hpp>
#include <malloy/scenario/quantity.hpp>

namespace viewer
{
namespace nodes = malloy::nodes;
namespace scene_layer = malloy::scene;
using malloy::scenario::ScenarioType;
using nodes::Kind;

namespace
{
constexpr const char* recipe_kind = "nodes";
constexpr std::size_t most_tries = 40; // for the numbers that nodes give, each a try of its own

std::string with_unit(double value, const std::string& unit)
{
    return malloy::scenario::format_number(value) + (unit.empty() ? "" : " " + unit);
}

// What the menu of a node says: "Multiply".
std::string choice_of(const nodes::Node& node)
{
    for (const nodes::ChoiceInfo& choice : nodes::choices(node.kind))
    {
        if (choice.word == node.word)
        {
            return std::string{choice.label};
        }
    }
    return node.word.empty() ? "no unit" : node.word;
}

// What an input has, typed or not, or nothing for one that is not there.
std::optional<double> value_at(const nodes::Document& document, const nodes::Node& node, int input)
{
    if (const auto typed = node.values.find(input); typed != node.values.end())
    {
        return typed->second;
    }
    const nodes::Port* const port = nodes::port_of(document.definitions, node, input, false);
    return port == nullptr ? std::nullopt : std::optional<double>{nodes::start_of(node, *port)};
}

void differences_of(const nodes::Document& before, const nodes::Node& old,
                    const nodes::Document& now, const nodes::Node& node,
                    bool units, std::vector<std::string>& out)
{
    const std::string title = title_of(now, node);
    if (old.kind != node.kind || old.raw != node.raw)
    {
        out.push_back(title + " is another node");
        return;
    }
    if (old.word != node.word)
    {
        out.push_back(title + ": " + choice_of(old) + " to " + choice_of(node));
    }
    if (old.name != node.name)
    {
        out.push_back("The name " + title_of(before, old) + " to " + title);
    }
    std::set<int> inputs;
    for (const auto& [input, value] : old.values)
    {
        inputs.insert(input);
    }
    for (const auto& [input, value] : node.values)
    {
        inputs.insert(input);
    }
    for (const int input : inputs)
    {
        const std::optional<double> from = value_at(before, old, input);
        const std::optional<double> to = value_at(now, node, input);
        const nodes::Port* const port = nodes::port_of(now.definitions, node, input, false);
        if (from == to || port == nullptr)
        {
            continue;
        }
        const PortWords words = words_of(node, *port, units);
        out.push_back((node.kind == Kind::Number ? title : words.label) + ' ' +
                      (from ? malloy::scenario::format_number(*from) + " to " : std::string{}) +
                      with_unit(to.value_or(0.0), words.unit));
    }
}

// Puts a node in, and returns its number. What the kinds are called here is all ours, so none
// of this can be refused.
int put(nodes::Document& graph, Kind kind, const char* name, double x, double y,
        const std::vector<std::pair<int, double>>& values = {}, const char* word = "")
{
    int number = 0;
    nodes::add_node(graph, "", kind, word, &number);
    nodes::rename_node(graph, "", number, name);
    nodes::move_node(graph, "", number, x, y);
    for (const auto& [input, value] : values)
    {
        nodes::set_value(graph, "", number, input, value);
    }
    return number;
}

void wire(nodes::Document& graph, int from, int out, int to, int in)
{
    nodes::make_link(graph, "", {from, out, to, in});
}
} // namespace

PortWords words_of(const nodes::Node& node, const nodes::Port& port, bool units)
{
    PortWords words{port.label, {}};
    if (units)
    {
        words.unit = node.kind == Kind::Number ? node.word : port.unit;
    }
    for (const auto& [end, unit] : {std::pair{" (degrees)", "\xC2\xB0"}, std::pair{" (rad/s)", "rad/s"}})
    {
        if (words.label.ends_with(end)) // the unit stands where the others do
        {
            words.label.resize(words.label.size() - std::string_view{end}.size());
            words.unit = units || unit[0] != 'r' ? unit : "";
        }
    }
    return words;
}

std::string title_of(const nodes::Document& document, const nodes::Node& node)
{
    if (!node.name.empty())
    {
        return node.name;
    }
    if (node.kind == Kind::Mine)
    {
        const auto found = document.definitions.find(node.word);
        return found == document.definitions.end() ? "My node" : found->second.name;
    }
    return node.kind == Kind::Grey ? "Unknown node" : std::string{nodes::info(node.kind).title};
}

std::vector<std::string> what_differs(const nodes::Document& before, const nodes::Document& now,
                                      bool units)
{
    std::vector<std::string> out;
    for (const auto& [number, node] : now.graph.nodes)
    {
        const auto old = before.graph.nodes.find(number);
        if (old == before.graph.nodes.end())
        {
            out.push_back(title_of(now, node) + " is new");
        }
        else
        {
            differences_of(before, old->second, now, node, units, out);
        }
    }
    for (const auto& [number, node] : before.graph.nodes)
    {
        if (!now.graph.nodes.contains(number))
        {
            out.push_back(title_of(before, node) + " is gone");
        }
    }
    // The wires of a node that is new or gone say nothing more.
    const auto both = [&](const nodes::Link& link) {
        return before.graph.nodes.contains(link.from) && before.graph.nodes.contains(link.to) &&
               now.graph.nodes.contains(link.from) && now.graph.nodes.contains(link.to);
    };
    const auto ends = [](const nodes::Link& link) {
        return std::tuple{link.from, link.out, link.to, link.in};
    };
    const auto all = [&](const nodes::Graph& graph) {
        std::set<std::tuple<int, int, int, int>> wires;
        for (const nodes::Link& link : graph.links)
        {
            wires.insert(ends(link));
        }
        return wires;
    };
    const auto wires_before = all(before.graph);
    const auto wires_now = all(now.graph);
    bool rewired = false;
    for (const nodes::Link& link : now.graph.links)
    {
        if (both(link) && !wires_before.contains(ends(link)))
        {
            out.push_back("A wire to " + title_of(now, now.graph.nodes.at(link.to)));
            rewired = true;
        }
    }
    for (const nodes::Link& link : before.graph.links)
    {
        if (both(link) && !wires_now.contains(ends(link)))
        {
            out.push_back("No wire from " + title_of(now, now.graph.nodes.at(link.from)) + " to " +
                          title_of(now, now.graph.nodes.at(link.to)));
            rewired = true;
        }
    }
    if (out.empty() && !rewired && before.graph.links != now.graph.links)
    {
        out.push_back("The order of the wires");
    }
    for (const auto& [id, definition] : now.definitions)
    {
        const auto old = before.definitions.find(id);
        if (old != before.definitions.end() &&
            nodes::write(old->second) != nodes::write(definition))
        {
            out.push_back("What is inside " + definition.name);
        }
    }
    return out;
}

// --- which graph ---

void NodeDesk::open(Id recipe)
{
    if (recipe != recipe_)
    {
        recipe_ = recipe;
        way_in_.clear();
        text_.clear();
        built_.clear();
        unreadable_.clear();
        refusal_.clear();
        name_.clear();
        document_ = std::make_shared<const nodes::Document>();
        waiting_.clear();
        built_before_ = false;
        untried_ = true;
        ++version_;
    }
}

void NodeDesk::look_at(const scene_layer::Timeline& run, int run_number, std::uint64_t run_version)
{
    if (run_number != run_number_)
    {
        run_number_ = run_number;
        open(scene_layer::no_id);
    }
    const auto ours = [&](Id id) {
        const scene_layer::Recipe* const recipe = run.recipe(id);
        return recipe != nullptr && recipe->kind == recipe_kind;
    };
    if (!ours(recipe_))
    {
        Id newest = scene_layer::no_id;
        for (const scene_layer::Recipe& recipe : run.recipes())
        {
            newest = recipe.kind == recipe_kind ? std::max(newest, recipe.id) : newest;
        }
        open(newest);
    }
    if (recipe_ == scene_layer::no_id)
    {
        return;
    }
    const scene_layer::Recipe& recipe = *run.recipe(recipe_);
    name_ = recipe.name;
    units_ = run.start().units != scene_layer::Units::None;
    if (run_version != run_version_)
    {
        run_version_ = run_version;
        untried_ = true; // what an orbit needs is in the settings of the scene
    }
    const bool other = recipe.text != text_;
    if (other)
    {
        read(recipe); // it was undone, or somebody else wrote it
    }
    if (other || recipe.built != built_ || built_before_ != !recipe.built.empty())
    {
        compare(recipe.built);
    }
}

void NodeDesk::read(const scene_layer::Recipe& recipe)
{
    text_ = recipe.text;
    nodes::Document document;
    unreadable_ = nodes::read_document(text_, document); // which is as it was when it cannot be
    document_ = std::make_shared<const nodes::Document>(std::move(document));
    keep_way_in();
    refusal_.clear();
    untried_ = true;
    ++version_;
}

void NodeDesk::compare(const std::string& built)
{
    built_ = built;
    built_before_ = !built.empty();
    waiting_.clear();
    nodes::Document before;
    if (built_before_ && built != text_ && nodes::read_document(built, before).empty())
    {
        waiting_ = what_differs(before, *document_, units_);
    }
}

const nodes::Graph& NodeDesk::graph() const
{
    const nodes::Graph* const inside = nodes::graph_at(*document_, where());
    return inside == nullptr ? document_->graph : *inside;
}

const std::string& NodeDesk::where() const
{
    static const std::string outermost;
    return way_in_.empty() ? outermost : way_in_.back().definition;
}

bool NodeDesk::enter(int node)
{
    const nodes::Graph& here = graph();
    const auto found = here.nodes.find(node);
    if (found == here.nodes.end() || found->second.kind != Kind::Mine ||
        nodes::graph_at(*document_, found->second.word) == nullptr)
    {
        return false;
    }
    way_in_.push_back({found->second.word, node});
    untried_ = true;
    ++version_;
    return true;
}

void NodeDesk::leave()
{
    if (!way_in_.empty())
    {
        way_in_.pop_back();
        untried_ = true;
        ++version_;
    }
}

// An edit or an undo can take away the node that was entered, or put another one in its place.
void NodeDesk::keep_way_in()
{
    const nodes::Graph* here = &document_->graph;
    for (std::size_t i = 0; i < way_in_.size(); ++i)
    {
        const auto found = here->nodes.find(way_in_[i].node);
        const nodes::Graph* const inside =
            found == here->nodes.end() || found->second.word != way_in_[i].definition
                ? nullptr
                : nodes::graph_at(*document_, way_in_[i].definition);
        if (inside == nullptr)
        {
            way_in_.resize(i);
            return;
        }
        here = inside;
    }
}

// --- changing it ---

std::optional<NodeDesk::Edit> NodeDesk::edit(
    const std::function<std::string(nodes::Document&)>& make, const std::string& field)
{
    if (recipe_ == scene_layer::no_id || !unreadable_.empty())
    {
        return std::nullopt;
    }
    nodes::Document changed = *document_;
    refusal_ = make(changed);
    if (!refusal_.empty())
    {
        ++refusals_;
        return std::nullopt;
    }
    std::string text = nodes::write(changed);
    if (text == text_)
    {
        return std::nullopt;
    }
    document_ = std::make_shared<const nodes::Document>(std::move(changed));
    keep_way_in();
    text_ = text;
    untried_ = true;
    ++version_;
    compare(built_);
    return Edit{{recipe_, recipe_kind, name_, std::move(text), {}}, field};
}

std::optional<NodeDesk::Edit> NodeDesk::rename(const std::string& name)
{
    if (recipe_ == scene_layer::no_id || name == name_)
    {
        return std::nullopt;
    }
    name_ = name;
    return Edit{{recipe_, recipe_kind, name, text_, {}}, {}};
}

NodeDesk::Edit NodeDesk::first(const std::string& name, const nodes::Document& document)
{
    return Edit{{scene_layer::no_id, recipe_kind, name, nodes::write(document), {}}, {}};
}

// --- what came of it ---

void NodeDesk::try_it(const scene_layer::Timeline& run)
{
    if (!untried_)
    {
        return;
    }
    untried_ = false;
    gives_ = 0;
    wrong_.clear();
    wrong_at_.clear();
    shown_.clear();
    if (recipe_ == scene_layer::no_id || !unreadable_.empty())
    {
        return;
    }
    const scene_layer::Scene scene = run.now();
    const nodes::Built built = nodes::build(*document_, scene);
    gives_ = built.items.size();
    wrong_ = built.error;
    bool begins = true;
    for (const char c : built.error_at) // "7/12"
    {
        if (c < '0' || c > '9')
        {
            begins = true;
            continue;
        }
        if (begins)
        {
            wrong_at_.push_back(0);
            begins = false;
        }
        wrong_at_.back() = wrong_at_.back() * 10 + (c - '0');
    }
    std::size_t tries = 0;
    for (const auto& [number, node] : graph().nodes)
    {
        if (node.kind != Kind::Math && node.kind != Kind::Random && node.kind != Kind::Mine)
        {
            continue; // it says itself what it gives
        }
        const auto definition = document_->definitions.find(node.word);
        if (node.kind == Kind::Mine && definition == document_->definitions.end())
        {
            continue;
        }
        for (const nodes::Port& port : node.kind == Kind::Mine ? definition->second.ports
                                                               : nodes::info(node.kind).ports)
        {
            if (!port.out || port.things || port.gone || tries == most_tries)
            {
                continue;
            }
            ++tries;
            const nodes::Shown shown =
                nodes::value_of(*document_, where(), number, port.number, scene);
            const std::string unit = malloy::formula::to_text(shown.value.unit);
            shown_[{number, port.number}] =
                shown.error.empty()
                    ? Given{with_unit(shown.value.number, units_ ? unit : std::string{}), unit, {}}
                    : Given{{}, {}, shown.error};
        }
    }
}

const std::string* NodeDesk::shown(int node, int out) const
{
    const auto found = shown_.find({node, out});
    return found == shown_.end() || !found->second.error.empty() ? nullptr : &found->second.text;
}

std::string NodeDesk::unit_of(int node, int out) const
{
    const auto found = shown_.find({node, out});
    return found == shown_.end() ? std::string{} : found->second.unit;
}

std::string NodeDesk::trouble(int node, int out) const
{
    const auto found = shown_.find({node, out});
    return found == shown_.end() ? std::string{} : found->second.error;
}

int NodeDesk::wrong_at() const
{
    if (wrong_at_.size() <= way_in_.size())
    {
        return 0;
    }
    for (std::size_t i = 0; i < way_in_.size(); ++i)
    {
        if (wrong_at_[i] != way_in_[i].node)
        {
            return 0; // it is somewhere else
        }
    }
    return wrong_at_[way_in_.size()];
}

std::set<int> NodeDesk::after(int node) const
{
    std::map<int, std::vector<int>> next;
    for (const nodes::Link& link : graph().links)
    {
        next[link.from].push_back(link.to);
    }
    std::set<int> found{node};
    std::vector<int> open{node};
    while (!open.empty())
    {
        const int from = open.back();
        open.pop_back();
        for (const int to : next[from])
        {
            if (found.insert(to).second)
            {
                open.push_back(to);
            }
        }
    }
    return found;
}

// --- a graph to begin with ---

std::optional<FirstNodes> first_nodes(const scene_layer::Scene& scene, bool floor)
{
    const bool si = scene.units == scene_layer::Units::SI;
    nodes::Document graph;
    switch (scene.science.settings.type)
    {
    case ScenarioType::NBody3D:
    {
        const int planet = si ? put(graph, Kind::World, "Planet", 0, 0, {}, "earth")
                              : put(graph, Kind::World, "Planet", 0, 0, {{1, 1.0}});
        const int moon = put(graph, Kind::World, "Moon", 0, 300, {{1, si ? 7.35e22 : 0.001}});
        const int orbit = put(graph, Kind::Orbit, "Orbit", 260, 140, {{3, si ? 3.844e8 : 1.0}});
        const int ring = put(graph, Kind::Ring, "Moons", 520, 140, {{2, 3.0}, {3, 0.0}});
        const int end = put(graph, Kind::Put, "Put in scene", 780, 40);
        wire(graph, moon, 8, orbit, 1);
        wire(graph, planet, 8, orbit, 2);
        wire(graph, orbit, 9, ring, 1);
        wire(graph, planet, 8, end, 1);
        wire(graph, ring, 4, end, 1);
        return FirstNodes{"Planet with moons", "A planet, and three moons a third of the way apart.",
                          std::move(graph)};
    }
    case ScenarioType::Rigid3D:
    {
        const int stone =
            put(graph, Kind::Box, "Stone", 0, 0, {{1, 0.2}, {2, 0.6}, {3, 1.0}, {4, 20.0}});
        const int ring = put(graph, Kind::Ring, "Ring", 260, 0, {{2, 12.0}, {3, 2.5}});
        const int end = put(graph, Kind::Put, "Put in scene", 520, 0);
        wire(graph, stone, 8, ring, 1);
        wire(graph, ring, 4, end, 1);
        if (!floor)
        {
            const int ground = put(graph, Kind::Ground, "Ground", 260, 200);
            wire(graph, ground, 3, end, 1);
        }
        return FirstNodes{"Stones in a ring", "Twelve stones that stand in a ring.",
                          std::move(graph)};
    }
    case ScenarioType::Particles3D:
    {
        const int one = put(graph, Kind::Particle, "Particle", 0, 0);
        const int grid = put(graph, Kind::Grid, "Grid", 260, 0, {{2, 4.0}, {3, 4.0}, {4, 4.0}});
        const int end = put(graph, Kind::Put, "Put in scene", 520, 0);
        wire(graph, one, 9, grid, 1);
        wire(graph, grid, 8, end, 1);
        return FirstNodes{"Block of particles", "64 particles in rows.", std::move(graph)};
    }
    case ScenarioType::Charges3D:
    {
        const int one = put(graph, Kind::Charge, "Charge", 0, 0,
                            {{1, si ? 0.001 : 1.0}, {2, si ? 1e-6 : 1.0}});
        const int ring = put(graph, Kind::Ring, "Ring", 260, 0, {{2, 8.0}, {3, 1.0}});
        const int end = put(graph, Kind::Put, "Put in scene", 520, 0);
        wire(graph, one, 9, ring, 1);
        wire(graph, ring, 4, end, 1);
        return FirstNodes{"Charges in a ring", "Eight charges that push each other apart.",
                          std::move(graph)};
    }
    case ScenarioType::Springs3D:
    {
        const int bead = put(graph, Kind::Bead, "Bead", 0, 0);
        const int line = put(graph, Kind::Line, "Line", 260, 0, {{2, 8.0}});
        const int springs = put(graph, Kind::Springs, "Springs", 520, 0);
        const int end = put(graph, Kind::Put, "Put in scene", 780, 0);
        wire(graph, bead, 8, line, 1);
        wire(graph, line, 7, springs, 1);
        wire(graph, springs, 5, end, 1);
        return FirstNodes{"Chain of beads", "Eight beads with a spring between each two.",
                          std::move(graph)};
    }
    default:
        return std::nullopt;
    }
}

// --- where they stand ---

std::string tidy_up(nodes::Document& document, const std::string& where,
                    const std::function<std::pair<double, double>(int node)>& size)
{
    const nodes::Graph* const graph = nodes::graph_at(document, where);
    if (graph == nullptr)
    {
        return "There are no nodes there.";
    }
    const std::vector<int> order = nodes::order_of(*graph);
    std::map<int, int> column;
    for (const int node : order) // each comes after those it takes from
    {
        for (const nodes::Link& link : graph->links)
        {
            if (link.to == node && link.from != 0)
            {
                column[node] = std::max(column[node], column[link.from] + 1);
            }
        }
        column.try_emplace(node, 0);
    }
    for (auto node = order.rbegin(); node != order.rend(); ++node)
    {
        // One that takes from nobody stands just before the first that takes from it.
        int next = -1;
        bool takes = false;
        for (const nodes::Link& link : graph->links)
        {
            takes = takes || (link.to == *node && link.from != 0);
            if (link.from == *node && link.to != 0)
            {
                next = next < 0 ? column[link.to] : std::min(next, column[link.to]);
            }
        }
        if (!takes && next > 0)
        {
            column[*node] = next - 1;
        }
    }

    constexpr double apart_x = 70.0;
    constexpr double apart_y = 30.0;
    std::map<int, std::vector<int>> columns;
    std::vector<int> fixed; // those of a later version, which may not be moved
    for (const int node : order)
    {
        if (graph->nodes.at(node).kind == Kind::Grey)
        {
            fixed.push_back(node);
        }
        else
        {
            columns[column[node]].push_back(node);
        }
    }
    // The first place from `top` down where a box of this size lies on none of them.
    const auto free_from = [&](double left, double top, double wide, double high) {
        for (std::size_t i = 0; i < fixed.size(); ++i)
        {
            const nodes::Node& there = graph->nodes.at(fixed[i]);
            const auto [w, h] = size(fixed[i]);
            if (left < there.x + w && there.x < left + wide && top < there.y + h + apart_y &&
                there.y < top + high + apart_y)
            {
                top = there.y + h + apart_y;
                i = static_cast<std::size_t>(-1); // and look at all of them again
            }
        }
        return top;
    };
    std::map<int, std::pair<double, double>> places;
    std::map<int, double> middles; // of the nodes that have a place
    double x = 0.0;
    for (auto& [number, all] : columns)
    {
        // In the order of what they take from, so that few wires cross.
        const auto wanted = [&](int node) {
            double sum = 0.0;
            int count = 0;
            for (const nodes::Link& link : graph->links)
            {
                if (link.to == node && middles.contains(link.from))
                {
                    sum += middles[link.from];
                    ++count;
                }
            }
            return count == 0 ? graph->nodes.at(node).y : sum / count;
        };
        std::map<int, double> wants;
        for (const int node : all)
        {
            wants[node] = wanted(node);
        }
        std::stable_sort(all.begin(), all.end(), [&](int a, int b) { return wants[a] < wants[b]; });
        double y = 0.0;
        double wide = 0.0;
        for (const int node : all)
        {
            const auto [w, h] = size(node);
            y = free_from(x, y, w, h);
            places[node] = {x, y};
            middles[node] = y + h * 0.5;
            y += h + apart_y;
            wide = std::max(wide, w);
        }
        x += wide + apart_x;
    }
    for (const auto& [node, at] : places)
    {
        if (std::string error = nodes::move_node(document, where, node, std::round(at.first),
                                                 std::round(at.second));
            !error.empty())
        {
            return error;
        }
    }
    return {};
}
} // namespace viewer
