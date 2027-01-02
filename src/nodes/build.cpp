#include <malloy/nodes/build.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <unordered_map>
#include <unordered_set>
#include <variant>

#include <malloy/nbody/orbit.hpp>
#include <malloy/nodes/text.hpp>
#include <malloy/particles/splitmix64.hpp>

namespace malloy::nodes
{
namespace
{
using math::Quat;
using math::Vec3;
using scenario::Object;
using scenario::ObjectKind;

using Values = std::map<int, Value>;

constexpr std::size_t max_item = 200; // bytes, as scene::origin_error() has it

// Why there is nothing to hand over. It is thrown by the functions below alone, and caught
// in build() and value_of(), so none of it leaves this file.
struct Stop
{
    std::string text;
    std::string at;
};

// The units in definitions have been checked when they were read or changed.
formula::Unit unit_of(const std::string& text)
{
    const auto read = formula::parse_unit(text);
    const auto* const unit = std::get_if<formula::Unit>(&read);
    return unit == nullptr ? formula::Unit{} : *unit;
}

std::string with_unit(const std::string& unit) { return unit.empty() ? "no unit" : unit; }

constexpr Real radians(Real degrees) { return degrees * (std::numbers::pi_v<Real> / 180); }

// A turn by any number of degrees. Whole rounds change nothing, and a quarter is exact.
Quat turn_about(const Vec3& axis, Real degrees)
{
    const Real angle = std::remainder(degrees, Real{360});
    if (angle == Real{0})
    {
        return {};
    }
    const Real half = radians(angle) / 2;
    return {std::cos(half), axis * std::sin(half)};
}

Value things_value(std::vector<Thing> things)
{
    Value value;
    value.things = true;
    value.list = std::make_shared<const std::vector<Thing>>(std::move(things));
    return value;
}

Value number_value(Real number, const formula::Unit& unit = {})
{
    Value value;
    value.number = number;
    value.unit = unit;
    return value;
}

void set(Object& object, std::string_view field, std::initializer_list<Real> values)
{
    const std::span<Real> into = scenario::values_of(object, field);
    std::copy_n(values.begin(), std::min(values.size(), into.size()), into.begin());
}

Object object_of(ObjectKind kind)
{
    Object object{kind, {}};
    for (const scenario::Field& field : scenario::fields(kind))
    {
        object.values.insert(object.values.end(), field.count, field.start);
    }
    set(object, "axisx", {0, 0, 1}); // an axis has a direction also while there is no turn
    return object;
}

bool is_zero(const Vec3& v) { return v.x == Real{0} && v.y == Real{0} && v.z == Real{0}; }

bool is_plane(const Thing& thing) { return thing.object.kind == ObjectKind::Plane3; }

// The graph that is being worked out, and the node it is inside of.
struct Frame
{
    const Frame* outer{nullptr};
    const Node* use{nullptr};
    const Graph& graph;
    std::string at;  // "7/", for messages that point to a node
    std::string way; // "Wheel, inside it ", for people
};

// The lasting name of a node, from the outermost graph on (model.hpp, Node).
std::string name_of(const Frame& frame, const Node& node)
{
    std::string name = node.as.empty() ? std::to_string(node.number) : node.as;
    for (const Frame* in = &frame; in->use != nullptr; in = in->outer)
    {
        // The longest part of the way that has a name outside, and the rest after it.
        const Node& use = *in->use;
        std::size_t end = name.size();
        auto known = use.inner.find(name);
        while (known == use.inner.end() && end != std::string::npos)
        {
            end = name.rfind('/', end - 1);
            known = end == std::string::npos ? known : use.inner.find(name.substr(0, end));
        }
        name = known != use.inner.end()
                   ? known->second + name.substr(end)
                   : (use.as.empty() ? std::to_string(use.number) : use.as) + '/' + name;
    }
    return name;
}

// The turn that the values of an object say.
Quat typed_turn(const Object& object)
{
    const auto axis = scenario::values_of(object, "axisx");
    const auto angle = scenario::values_of(object, "angle");
    return axis.size() == 3 && angle.size() == 1
               ? math::from_axis_angle({axis[0], axis[1], axis[2]}, angle[0])
               : Quat{};
}

class Builder
{
public:
    Builder(const Document& document, const scene::Scene& scene, const Scripts& scripts,
            const Limits& limits)
        : document_{document},
          scene_{scene},
          scripts_{scripts},
          limits_{limits},
          units_{scene.units == scene::Units::SI}
    {
    }

    // Before anything is opened up.
    void look_over() const
    {
        std::map<std::string, Opened> opened;
        const std::string bad = check_inside(document_.definitions, limits_, &opened);
        if (!bad.empty())
        {
            throw Stop{bad, {}};
        }
        std::size_t nodes = document_.graph.nodes.size();
        std::size_t wires = document_.graph.links.size();
        for (const auto& [number, node] : document_.graph.nodes)
        {
            const auto inner = opened.find(node.word);
            if (node.kind == Kind::Mine && inner != opened.end())
            {
                nodes += inner->second.nodes;
                wires += inner->second.wires;
            }
        }
        if (nodes > limits_.nodes || wires > limits_.wires)
        {
            const bool few = nodes > limits_.nodes;
            throw Stop{"With every node opened this is " + std::to_string(few ? nodes : wires) +
                           (few ? " nodes" : " wires") + ". The most is " +
                           std::to_string(few ? limits_.nodes : limits_.wires) + ".",
                       {}};
        }
    }

    // Works out the wanted ends of a graph. `given` is what comes in through its edge.
    std::map<std::pair<int, int>, Value> run(const Frame& frame, const Values& given,
                                             const std::vector<std::pair<int, int>>& wanted)
    {
        const Graph& graph = frame.graph;
        std::map<std::pair<int, int>, Value> values;
        for (const auto& [port, value] : given)
        {
            values[{0, port}] = value;
        }
        std::map<int, std::vector<const Link*>> into;
        for (const Link& link : graph.links)
        {
            into[link.to].push_back(&link);
        }
        const std::map<int, std::set<int>> needed = reach(graph, wanted).nodes;
        for (const int number : order_of(graph))
        {
            const auto wants = needed.find(number);
            if (wants == needed.end())
            {
                continue;
            }
            const Node& node = graph.nodes.at(number);
            if (limits_.stop != nullptr && *limits_.stop)
            {
                throw Stop{"It was stopped.", {}};
            }
            try
            {
                Values out =
                    node_values(frame, node, inputs(node, into[number], values, wants->second),
                                wants->second);
                for (auto& [port, value] : out)
                {
                    values[{number, port}] = std::move(value);
                }
            }
            catch (Stop& stop)
            {
                if (stop.at.empty()) // the first place it is caught is where it began
                {
                    stop.at = frame.at + std::to_string(number);
                    stop.text = frame.way + node.name + ": " + stop.text;
                }
                throw;
            }
        }
        return values;
    }

private:
    // What the wanted ends of a graph need: outputs of its nodes, and inputs of its own. So
    // a node that nobody uses stops nothing, inside another node as well.
    struct Reached
    {
        std::map<int, std::set<int>> nodes;
        std::set<int> inputs;
    };
    Reached reach(const Graph& graph, const std::vector<std::pair<int, int>>& wanted)
    {
        Reached out;
        std::vector<std::pair<int, int>> open;
        const auto need = [&](int node, int end)
        {
            if (node == 0)
            {
                out.inputs.insert(end);
            }
            else if (out.nodes[node].insert(end).second)
            {
                open.emplace_back(node, end);
            }
        };
        std::map<int, std::vector<const Link*>> into;
        for (const Link& link : graph.links)
        {
            into[link.to].push_back(&link);
        }
        for (const auto& [node, end] : wanted)
        {
            need(node, end);
        }
        while (!open.empty())
        {
            const auto [number, end] = open.back();
            open.pop_back();
            const Node& node = graph.nodes.at(number);
            const std::set<int>* const only = inputs_for(node, end);
            for (const Link* const link : into[number])
            {
                const auto source = graph.nodes.find(link->from);
                if ((only == nullptr || only->contains(link->in)) &&
                    !left_over(node, link->in, false) &&
                    (link->from == 0 || !left_over(source->second, link->out, true)))
                {
                    need(link->from, link->out);
                }
            }
        }
        return out;
    }

    // The inputs that an output of a node made of nodes needs. Null for all of them.
    const std::set<int>* inputs_for(const Node& node, int end)
    {
        const auto found = node.kind == Kind::Mine ? document_.definitions.find(node.word)
                                                   : document_.definitions.end();
        if (found == document_.definitions.end() || found->second.body != Body::Graph)
        {
            return nullptr;
        }
        const auto [known, fresh] =
            inputs_for_.emplace(std::pair{node.word, end}, std::set<int>{});
        if (fresh)
        {
            std::vector<std::pair<int, int>> ends;
            for (const Link& link : found->second.graph.links)
            {
                if (link.to == 0 && link.in == end)
                {
                    ends.emplace_back(link.from, link.out);
                }
            }
            known->second = reach(found->second.graph, ends).inputs; // a map keeps its places
        }
        return &known->second;
    }

    // An end of a wire that the node had once. Such a wire is kept and not used.
    bool left_over(const Node& node, int number, bool out) const
    {
        const auto inner = node.kind == Kind::Mine ? document_.definitions.find(node.word)
                                                   : document_.definitions.end();
        if (inner == document_.definitions.end() || inner->second.body == Body::Grey)
        {
            return false;
        }
        const Port* const port = find_port(inner->second.ports, number, out);
        return port == nullptr || port->gone;
    }

    const std::vector<Port>& ports_of(const Node& node) const
    {
        if (node.kind == Kind::Grey)
        {
            throw Stop{
                "This program does not know this kind of node. It needs a newer version, or "
                "the node taken out of the way.",
                {}};
        }
        if (node.kind != Kind::Mine)
        {
            return info(node.kind).ports;
        }
        const auto found = document_.definitions.find(node.word);
        if (found == document_.definitions.end())
        {
            throw Stop{"What this node does is not in the scene.", {}};
        }
        if (found->second.body == Body::Grey)
        {
            throw Stop{"It was made with a newer version, and this program cannot read it.", {}};
        }
        return found->second.ports;
    }

    Values inputs(const Node& node, const std::vector<const Link*>& wires,
                  const std::map<std::pair<int, int>, Value>& values, const std::set<int>& wanted)
    {
        // An input that leads to nothing wanted is not looked at, whatever is wired to it.
        bool all = false;
        std::set<int> used;
        for (const int end : wanted)
        {
            if (const std::set<int>* const only = inputs_for(node, end))
            {
                used.insert(only->begin(), only->end());
                continue;
            }
            all = true;
        }
        Values in;
        for (const Port& port : ports_of(node))
        {
            if (port.out || port.gone)
            {
                continue;
            }
            const bool idle = !all && !used.contains(port.number);
            const auto typed = node.values.find(port.number);
            Value value =
                number_value(typed == node.values.end() ? start_of(node, port) : typed->second,
                             unit_of(node.kind == Kind::Number ? node.word : port.unit));
            value.things = port.things;
            std::vector<Things> lists;
            bool wired = false;
            for (const Link* const link : wires)
            {
                const auto from = values.find({link->from, link->out});
                if (idle || link->in != port.number ||
                    from == values.end()) // or a leftover of its source
                {
                    continue;
                }
                if (from->second.things != port.things || (!port.things && wired))
                {
                    throw Stop{port.label + (from->second.things == port.things
                                                 ? " has two wires, and takes one."
                                             : port.things ? " needs things, and gets a number."
                                                           : " needs a number, and gets things."),
                               {}};
                }
                wired = true;
                if (port.things)
                {
                    lists.push_back(from->second.list);
                }
                else
                {
                    value = from->second;
                }
            }
            if (port.things)
            {
                value.list = join(lists);
            }
            else if (!idle)
            {
                check(port, value, any_unit(node.kind));
            }
            in[port.number] = std::move(value);
        }
        return in;
    }

    void check(const Port& port, const Value& value, bool free_unit) const
    {
        if (units_ && !free_unit && !formula::same(value.unit, unit_of(port.unit)))
        {
            throw Stop{port.label + " needs " + with_unit(port.unit) + ", and gets " +
                           with_unit(formula::to_text(value.unit)) + ".",
                       {}};
        }
        if (!usable(value.number))
        {
            throw Stop{port.label + " is not a number that can be used.", {}};
        }
        if (!inside(port, value.number))
        {
            throw Stop{port.label + " must be " + range_text(port) +
                           (port.unit.empty() || !units_ ? "" : " " + port.unit) + ". It is " +
                           number_text(value.number) + ".",
                       {}};
        }
    }

    // Every thing that is made or copied is counted first, whether it is kept or not.
    void count(std::size_t more)
    {
        if (more > limits_.things - std::min(made_, limits_.things))
        {
            throw Stop{"This would make more than " + std::to_string(limits_.things) + " things.",
                       {}};
        }
        made_ += more;
    }

    Things join(const std::vector<Things>& lists)
    {
        if (lists.size() == 1)
        {
            return lists[0];
        }
        auto all = std::make_shared<std::vector<Thing>>();
        for (const Things& list : lists)
        {
            // Only carried along, so this is another count, with room for ten times as many.
            carried_ += list->size();
            if (carried_ / 10 > limits_.things)
            {
                throw Stop{
                    "Things are collected here over and over. This would take too much memory.",
                    {}};
            }
            all->insert(all->end(), list->begin(), list->end());
        }
        return all;
    }

    // --- The kinds ---

    Values node_values(const Frame& frame, const Node& node, Values in,
                       const std::set<int>& wanted)
    {
        const auto number = [&](int port) { return in[port].number; };
        const auto vec = [&](int port)
        { return Vec3{number(port), number(port + 1), number(port + 2)}; };
        const auto list = [&]() -> const std::vector<Thing>& { return *in[1].list; };
        if (!fits(node.kind, scene_.science.settings.type))
        {
            throw Stop{"This scene is about something else, so it cannot be made here.", {}};
        }
        const std::string name = name_of(frame, node);
        switch (node.kind)
        {
        case Kind::Number:
            return {{2, in[1]}};
        case Kind::Math:
            return {{3, math(node.word, in[1], in[2])}};
        case Kind::Random:
            return {{4, chance(in[1].number, in[2], in[3])}};
        case Kind::World:
            return {{8, world(node, name, number(1), vec(2), vec(5))},
                    {9, number_value(number(1), unit_of("kg"))}};
        case Kind::Orbit:
            return {{9, orbit(node, in)}};
        case Kind::Ball:
        {
            Object object = object_of(ObjectKind::Sphere3);
            set(object, "mass", {number(2)});
            set(object, "radius", {number(1)});
            return {{6, one(node, name, std::move(object),
                            {number(3), number(4), number(5) + number(1)})}};
        }
        case Kind::Box:
        {
            Object object = object_of(ObjectKind::Box3);
            set(object, "mass", {number(4)});
            set(object, "hx", {number(1) / 2, number(2) / 2, number(3) / 2});
            return {{8, one(node, name, std::move(object),
                            {number(5), number(6), number(7) + number(3) / 2})}};
        }
        case Kind::Ground:
        {
            const Real slope = radians(number(2));
            Object object = object_of(ObjectKind::Plane3);
            set(object, "nx", {std::sin(slope), 0, std::cos(slope)});
            set(object, "offset", {number(1) * std::cos(slope)});
            return {{3, one(node, name, std::move(object), {})}};
        }
        case Kind::Particle:
        {
            Object object = object_of(ObjectKind::Particle3);
            set(object, "mass", {number(1)});
            set(object, "radius", {number(2)});
            return {{9, one(node, name, std::move(object), vec(3), vec(6))}};
        }
        case Kind::Charge:
        {
            Object object = object_of(ObjectKind::Charge3);
            set(object, "mass", {number(1)});
            set(object, "q", {number(2)});
            return {{9, one(node, name, std::move(object), vec(3), vec(6))}};
        }
        case Kind::Bead:
        {
            Object object = object_of(ObjectKind::SpringNode3);
            set(object, "mass", {number(1)});
            return {{8, one(node, name, std::move(object), vec(2), vec(5))}};
        }
        case Kind::Springs:
            return {{5, springs(node, name, list(), number(2), number(3), number(4))}};
        case Kind::Ring:
        {
            const auto many = static_cast<std::size_t>(number(2));
            const Vec3 out{number(3), 0, 0};
            return {{4, copies(name, list(), many,
                               [&](std::size_t i, std::vector<Thing>& copy)
                               {
                                   const Quat turn = turn_about(
                                       {0, 0, 1}, Real{360} * static_cast<Real>(i) / number(2));
                                   if (node.word.empty())
                                   {
                                       place(copy, {}, out);
                                       place(copy, turn, {});
                                   }
                                   else
                                   {
                                       place(copy, {}, rotate(turn, out));
                                   }
                               })}};
        }
        case Kind::Grid:
            return {{8, grid(name, list(), vec(2), vec(5))}};
        case Kind::Line:
        {
            const auto many = static_cast<std::size_t>(number(2));
            return {{7, copies(name, list(), many,
                               [&](std::size_t i, std::vector<Thing>& copy)
                               {
                                   const Real k = static_cast<Real>(i);
                                   turn_each(copy, turn_about({0, 0, 1}, number(6) * k));
                                   place(copy, {}, vec(3) * k);
                               })}};
        }
        case Kind::Scatter:
        {
            particles::SplitMix64 draw{static_cast<std::uint64_t>(number(3))};
            const auto between = [&](int from)
            { return number(from) + (number(from + 1) - number(from)) * draw.uniform(); };
            const auto many = static_cast<std::size_t>(number(2));
            return {{10, copies(name, list(), many,
                                [&](std::size_t, std::vector<Thing>& copy)
                                {
                                    // Three draws for each copy, so that a longer row begins like a shorter one.
                                    const Real x = between(4);
                                    const Real y = between(6);
                                    const Real z = between(8);
                                    place(copy, {}, {x, y, z});
                                })}};
        }
        case Kind::Pick:
        {
            particles::SplitMix64 draw{static_cast<std::uint64_t>(number(3))};
            count(list().size());
            std::vector<Thing> picked;
            for (const Thing& thing : list())
            {
                if (draw.uniform() < number(2))
                {
                    picked.push_back(thing);
                }
            }
            return {{4, things_value(std::move(picked))}};
        }
        case Kind::Move:
        {
            count(list().size());
            std::vector<Thing> moved = list();
            const Vec3 axis{node.word == "x" ? Real{1} : Real{0},
                            node.word == "y" ? Real{1} : Real{0},
                            node.word.empty() ? Real{1} : Real{0}};
            place(moved, turn_about(axis, number(5)), vec(2));
            return {{6, things_value(std::move(moved))}};
        }
        case Kind::Speed:
            return {{8, speed(list(), vec(2), vec(5))}};
        case Kind::Put:
            return {{0, in[1]}};
        case Kind::Mine:
            return mine(frame, node, std::move(in), wanted);
        case Kind::Grey:
            break;
        }
        return {};
    }

    Value one(const Node& node, const std::string& item, Object object, const Vec3& at,
              const Vec3& velocity = {})
    {
        count(1);
        Thing thing;
        thing.name = node.name;
        thing.item = item;
        thing.object = std::move(object);
        thing.at = at;
        thing.velocity = velocity;
        return things_value({std::move(thing)});
    }

    Value world(const Node& node, const std::string& item, Real mass, const Vec3& at,
                const Vec3& velocity)
    {
        if (!node.word.empty() && !units_)
        {
            throw Stop{
                "This scene has no units, so a real world does not fit in it. Choose your own, "
                "and type a mass.",
                {}};
        }
        Object object = object_of(ObjectKind::Body3);
        set(object, "mass", {mass});
        return one(node, item, std::move(object), at, velocity);
    }

    Value orbit(const Node& node, const Values& in)
    {
        const auto only = [&](int port, const char* label) -> const Thing&
        {
            const Things& list = in.at(port).list;
            if (list->size() != 1 || list->front().object.kind != ObjectKind::Body3)
            {
                throw Stop{std::string{label} + " takes one world, and gets " +
                               std::to_string(list->size()) + " things.",
                           {}};
            }
            return list->front();
        };
        Thing moving = only(1, "What");
        const Thing& center = only(2, "Round what");
        if (moving.item == center.item)
        {
            throw Stop{moving.name + " cannot go round itself.", {}};
        }
        count(1);
        const auto number = [&](int port) { return in.at(port).number; };
        const Real strength = scene_.science.settings.nbody_settings.g *
                              (scenario::values_of(moving.object, "mass")[0] +
                               scenario::values_of(center.object, "mass")[0]);
        nbody::OrbitShape shape;
        shape.semi_major = number(3);
        shape.eccentricity = number(4);
        shape.inclination = radians(number(5));
        shape.node = radians(number(6));
        shape.argument = radians(number(7));
        const Real start = radians(number(8));
        const auto angle = node.word == "time" ? nbody::true_anomaly(shape.eccentricity, start)
                                               : std::optional<Real>{start};
        std::optional<nbody::RelativeMotion> motion;
        if (angle)
        {
            shape.true_anomaly = *angle;
            motion = nbody::on_orbit(shape, strength);
        }
        if (!motion)
        {
            throw Stop{
                "There is no such orbit with these numbers. The scene needs gravity that pulls.",
                {}};
        }
        moving.at = center.at + motion->position;
        moving.velocity = center.velocity + motion->velocity;
        moving.needs = {center.item};
        return things_value({std::move(moving)});
    }

    Value springs(const Node& node, const std::string& name, const std::vector<Thing>& beads,
                  Real stiffness, Real damping, Real length)
    {
        const auto is_bead = [](const Thing& t)
        { return t.object.kind == ObjectKind::SpringNode3; };
        const auto many = static_cast<std::size_t>(std::ranges::count_if(beads, is_bead));
        if (many != beads.size())
        {
            throw Stop{"It joins beads, and gets something else as well.", {}};
        }
        const bool closed = node.word == "closed" && many > 2;
        const std::size_t joints = many < 2 ? 0 : many - (closed ? 0 : 1);
        count(many + joints);
        std::vector<Thing> out = beads;
        for (std::size_t i = 0; i < joints; ++i)
        {
            const Thing& a = beads[i];
            const Thing& b = beads[(i + 1) % many];
            if (a.item == b.item)
            {
                throw Stop{"It gets " + a.name + " twice, and would join it to itself.", {}};
            }
            Thing spring;
            spring.name = node.name + ' ' + std::to_string(i + 1);
            spring.item = name + '#' + a.item; // after where it begins, and not after its place
            check_length(spring);
            spring.object = object_of(ObjectKind::Spring);
            set(spring.object, "rest_length",
                {length > Real{0} ? length : math::length(b.at - a.at)});
            set(spring.object, "stiffness", {stiffness});
            set(spring.object, "damping", {damping});
            spring.needs = {a.item, b.item};
            out.push_back(std::move(spring));
        }
        return things_value(std::move(out));
    }

    Value speed(const std::vector<Thing>& things, const Vec3& more, const Vec3& spin)
    {
        count(things.size());
        std::vector<Thing> out = things;
        const bool turns = !is_zero(spin);
        for (Thing& thing : out)
        {
            thing.velocity += more;
            const std::span<Real> own = scenario::values_of(thing.object, "wx");
            if (turns && own.size() != 3)
            {
                throw Stop{thing.name + " does not turn, so it takes no spin.", {}};
            }
            if (turns)
            {
                own[0] += spin.x;
                own[1] += spin.y;
                own[2] += spin.z;
            }
        }
        return things_value(std::move(out));
    }

    Value math(const std::string& operation, const Value& a, const Value& b) const
    {
        if (operation == "multiply")
        {
            return result(a.number * b.number, formula::times(a.unit, b.unit));
        }
        if (operation == "divide")
        {
            return result(a.number / b.number, formula::over(a.unit, b.unit));
        }
        same_units("A", a, "B", b);
        return result(operation == "subtract"  ? a.number - b.number
                      : operation == "larger"  ? std::max(a.number, b.number)
                      : operation == "smaller" ? std::min(a.number, b.number)
                                               : a.number + b.number,
                      a.unit);
    }

    Value chance(Real seed, const Value& low, const Value& high) const
    {
        same_units("Lowest", low, "Highest", high);
        particles::SplitMix64 draw{static_cast<std::uint64_t>(seed)};
        return result(low.number + (high.number - low.number) * draw.uniform(), low.unit);
    }

    void same_units(const char* one, const Value& a, const char* other, const Value& b) const
    {
        if (units_ && !formula::same(a.unit, b.unit))
        {
            throw Stop{std::string{one} + " is in " + with_unit(formula::to_text(a.unit)) +
                           " and " + other + " in " + with_unit(formula::to_text(b.unit)) +
                           ", so they do not go together.",
                       {}};
        }
    }

    static Value result(Real number, const formula::Unit& unit)
    {
        if (!usable(number))
        {
            throw Stop{"The result is not a number that can be used.", {}};
        }
        return number_value(number, unit);
    }

    static void check_length(const Thing& thing)
    {
        if (thing.item.size() > max_item || thing.name.size() > max_item)
        {
            throw Stop{"These are copies of copies too many times over.", {}};
        }
    }

    // --- Copies ---

    // Turns everything about the origin, all together, and then moves it. What a body spins
    // about are its own axes, which turn with it, so its spin is as it was.
    static void place(std::vector<Thing>& things, const Quat& turn, const Vec3& by)
    {
        const bool turns = !is_zero(turn.v);
        for (Thing& thing : things)
        {
            if (is_plane(thing))
            {
                const std::span<Real> n = scenario::values_of(thing.object, "nx");
                const Vec3 normal =
                    turns ? rotate(turn, Vec3{n[0], n[1], n[2]}) : Vec3{n[0], n[1], n[2]};
                set(thing.object, "nx", {normal.x, normal.y, normal.z});
                scenario::values_of(thing.object, "offset")[0] += dot(normal, by);
                continue;
            }
            if (turns)
            {
                thing.at = rotate(turn, thing.at);
                thing.turn = normalize(turn * thing.turn);
                thing.velocity = rotate(turn, thing.velocity);
            }
            thing.at += by;
        }
    }

    // Turns each about its own middle.
    static void turn_each(std::vector<Thing>& things, const Quat& turn)
    {
        for (Thing& thing : things)
        {
            std::vector<Thing> alone{std::move(thing)};
            const Vec3 at = alone[0].at;
            alone[0].at = {};
            place(alone, turn, {});
            alone[0].at += at;
            thing = std::move(alone[0]);
        }
    }

    // `put(i, copy)` puts copy i, from 0, where it belongs, and `mark(i)` is what it is called
    // after.
    template <class Put, class Mark>
    Value copies(const std::string& name, const std::vector<Thing>& things, std::size_t many,
                 const Put& put, const Mark& mark)
    {
        if (things.empty())
        {
            return things_value({}); // however many copies of nothing
        }
        count(many * things.size());
        std::unordered_set<std::string_view> here;
        for (const Thing& thing : things)
        {
            here.insert(thing.item);
        }
        std::vector<Thing> out;
        out.reserve(many * things.size());
        for (std::size_t i = 0; i < many; ++i)
        {
            std::vector<Thing> copy = things;
            put(i, copy);
            const std::string number = mark(i);
            const std::string before = name + '#' + number + ':';
            for (Thing& thing : copy)
            {
                thing.name += ' ' + number;
                for (std::string& need :
                     thing.needs) // a copy of a spring holds the copies of its ends
                {
                    need = here.contains(need) ? before + need : need;
                }
                thing.item.insert(0, before);
                check_length(thing);
                out.push_back(std::move(thing));
            }
        }
        return things_value(std::move(out));
    }
    template <class Put>
    Value copies(const std::string& name, const std::vector<Thing>& things, std::size_t many,
                 const Put& put)
    {
        return copies(name, things, many, put,
                      [](std::size_t i) { return std::to_string(i + 1); });
    }

    // Each is called after its column, its row and its layer, so that one more row takes no
    // other thing's name.
    Value grid(const std::string& name, const std::vector<Thing>& things, const Vec3& counts,
               const Vec3& apart)
    {
        const auto across = static_cast<std::size_t>(counts.x);
        const auto deep = static_cast<std::size_t>(counts.y);
        const auto high = static_cast<std::size_t>(counts.z);
        const auto split = [&](std::size_t i)
        { return std::array<std::size_t, 3>{i % across, i / across % deep, i / across / deep}; };
        return copies(
            name, things, across * deep * high,
            [&](std::size_t i, std::vector<Thing>& copy)
            {
                const auto [x, y, z] = split(i);
                place(copy, {},
                      {(static_cast<Real>(x) - (counts.x - 1) / 2) * apart.x,
                       (static_cast<Real>(y) - (counts.y - 1) / 2) * apart.y,
                       (static_cast<Real>(z) - (counts.z - 1) / 2) * apart.z});
            },
            [&](std::size_t i)
            {
                const auto [x, y, z] = split(i);
                return std::to_string(x + 1) + ',' + std::to_string(y + 1) + ',' +
                       std::to_string(z + 1);
            });
    }

    // --- Nodes that people made ---

    Values mine(const Frame& frame, const Node& node, Values in, const std::set<int>& wanted)
    {
        const Definition& definition = document_.definitions.at(node.word);
        Values out = definition.body == Body::Graph ? group(frame, node, definition, in, wanted)
                     : definition.body == Body::Formulas ? formulas(definition, in, wanted)
                                                         : script(frame, node, definition, in);
        for (const Port& port : definition.ports)
        {
            if (const auto made = out.find(port.number); made != out.end() && !port.things)
            {
                check(port, made->second, false);
            }
        }
        return out;
    }

    Values group(const Frame& frame, const Node& node, const Definition& definition,
                 const Values& in, const std::set<int>& wanted)
    {
        const Frame inner{&frame, &node, definition.graph,
                          frame.at + std::to_string(node.number) + '/',
                          frame.way + node.name + ", inside it "};
        std::vector<std::pair<int, int>> ends;
        for (const Link& link : definition.graph.links)
        {
            if (link.to == 0 && wanted.contains(link.in))
            {
                ends.emplace_back(link.from, link.out);
            }
        }
        const auto values = run(inner, in, ends);
        Values out;
        for (const Port& port : definition.ports)
        {
            if (!port.out || port.gone || !wanted.contains(port.number))
            {
                continue;
            }
            // An output is read as an input would be, so the same is checked of it.
            std::vector<Things> lists;
            std::size_t wires = 0;
            for (const Link& link : definition.graph.links)
            {
                const auto found = values.find({link.from, link.out});
                if (link.to != 0 || link.in != port.number || found == values.end())
                {
                    continue;
                }
                ++wires;
                if (found->second.things != port.things || (!port.things && wires > 1))
                {
                    throw Stop{"What is wired to " + port.label + " inside it does not fit.", {}};
                }
                lists.push_back(found->second.list);
                out[port.number] = found->second;
            }
            if (wires == 0)
            {
                throw Stop{"Nothing inside it is wired to " + port.label + ".", {}};
            }
            if (port.things)
            {
                out[port.number].list = join(lists);
            }
        }
        return out;
    }

    // A formula is read once, however often its node is used: the units of its inputs are
    // those of the ports, or they would not have come this far.
    const std::variant<formula::Formula, formula::Problem>& compiled(const Definition& definition,
                                                                     const Port& port)
    {
        const auto known = compiled_.find({definition.id, port.number});
        if (known != compiled_.end())
        {
            return known->second;
        }
        std::vector<formula::Name> names;
        for (const auto& [number, input] : inputs_of(definition))
        {
            names.push_back({input->word, unit_of(input->unit)});
        }
        const auto text = definition.formulas.find(port.number);
        return compiled_
            .emplace(std::pair{definition.id, port.number},
                     text == definition.formulas.end()
                         ? formula::Problem{0, 0, "There is none."}
                         : formula::compile(text->second, names, unit_of(port.unit), units_))
            .first->second;
    }
    static std::map<int, const Port*> inputs_of(const Definition& definition)
    {
        std::map<int, const Port*> inputs; // in the order of their numbers, as Values are
        for (const Port& port : definition.ports)
        {
            if (!port.out && !port.gone)
            {
                inputs[port.number] = &port;
            }
        }
        return inputs;
    }

    Values formulas(const Definition& definition, const Values& in, const std::set<int>& wanted)
    {
        std::vector<Real> numbers;
        for (const auto& [port, value] : in)
        {
            numbers.push_back(value.number);
        }
        Values out;
        for (const Port& port : definition.ports)
        {
            if (!port.out || port.gone || !wanted.contains(port.number))
            {
                continue;
            }
            const auto& made = compiled(definition, port);
            if (const auto* const problem = std::get_if<formula::Problem>(&made))
            {
                throw Stop{"The formula for " + port.label + ": " + problem->text, {}};
            }
            const auto& formula = std::get<formula::Formula>(made);
            operations_ += formula.operations() + 1;
            if (operations_ > limits_.operations)
            {
                throw Stop{"The formulas of these nodes together are too much to work out.", {}};
            }
            const Real value = formula.value(numbers);
            if (!usable(value))
            {
                throw Stop{"The formula for " + port.label +
                               " gives no number that can be used with these values.",
                           {}};
            }
            out[port.number] = number_value(value, unit_of(port.unit));
        }
        return out;
    }

    Values script(const Frame& frame, const Node& node, const Definition& definition,
                  const Values& in)
    {
        if (!scripts_.run)
        {
            throw Stop{"This program has nothing that runs scripts.", {}};
        }
        if (!scripts_.allowed.contains(fingerprint(definition)))
        {
            throw Stop{"Its script has not been allowed on this computer yet.", {}};
        }
        // The limits are for all scripts of a build together: a node that is used a hundred
        // times would otherwise get them a hundred times.
        constexpr const char* all_used =
            "The scripts of these nodes together took too long and were stopped.";
        if (instructions_ >= limits_.script_instructions || seconds_ >= limits_.script_seconds)
        {
            throw Stop{all_used, {}};
        }
        ScriptCall call{definition.script,
                        scene_,
                        {},
                        limits_.script_instructions - instructions_,
                        limits_.script_seconds - seconds_};
        for (const auto& [port, value] : in)
        {
            call.numbers.emplace_back(find_port(definition.ports, port, false)->word,
                                      value.number);
        }
        ScriptAnswer answer = scripts_.run(call);
        const bool others = instructions_ > 0;
        instructions_ += answer.instructions;
        seconds_ += answer.seconds;
        if (!answer.error.empty())
        {
            const bool used_up = instructions_ >= limits_.script_instructions ||
                                 seconds_ >= limits_.script_seconds;
            throw Stop{used_up && others ? std::string{all_used} : "The script: " + answer.error,
                       {}};
        }
        for (const auto& [name, value] : call.numbers)
        {
            if (std::ranges::find(answer.asked, name) == answer.asked.end())
            {
                throw Stop{"The script does not ask for " + name + ".", {}};
            }
        }
        count(answer.things.size());
        const std::string before = name_of(frame, node);
        std::vector<Thing> things;
        for (std::size_t i = 0; i < answer.things.size(); ++i)
        {
            things.push_back(from_script(node, before, answer.things[i], i + 1));
        }
        for (Thing& thing : things)
        {
            if (thing.object.kind == ObjectKind::Spring)
            {
                for (const char* const end : {"a", "b"})
                {
                    const Real place = scenario::values_of(thing.object, end)[0];
                    if (!(place >= Real{1} && place <= static_cast<Real>(things.size())))
                    {
                        throw Stop{"The script made a spring that holds nothing.", {}};
                    }
                    thing.needs.push_back(things[static_cast<std::size_t>(place) - 1].item);
                }
                if (thing.needs.front() == thing.needs.back())
                {
                    throw Stop{"The script made a spring that joins a thing to itself.", {}};
                }
            }
        }
        for (const Port& port : definition.ports)
        {
            if (port.out && !port.gone)
            {
                return {{port.number, things_value(std::move(things))}};
            }
        }
        return {};
    }

    static Thing from_script(const Node& node, const std::string& before, ScriptThing& made,
                             std::size_t number)
    {
        Thing thing;
        // Its name in the script is the better one: it stays when something before it is gone.
        thing.item =
            before + (made.name.empty() ? '#' + std::to_string(number) : '=' + made.name);
        thing.name = made.name.empty() ? node.name + ' ' + std::to_string(number) : made.name;
        if (thing.item.size() > max_item)
        {
            throw Stop{"The name " + thing.name.substr(0, 40) + "... is too long.", {}};
        }
        thing.object = std::move(made.object);
        if (const auto at = scenario::values_of(thing.object, "px"); at.size() == 3)
        {
            thing.at = {at[0], at[1], at[2]};
        }
        if (const auto velocity = scenario::values_of(thing.object, "vx"); velocity.size() == 3)
        {
            thing.velocity = {velocity[0], velocity[1], velocity[2]};
        }
        if (const auto axis = scenario::values_of(thing.object, "axisx"); axis.size() == 3)
        {
            thing.turn = typed_turn(thing.object);
        }
        return thing;
    }

    const Document& document_;
    const scene::Scene& scene_;
    const Scripts& scripts_;
    const Limits& limits_;
    bool units_;
    std::map<std::pair<std::string, int>, std::set<int>> inputs_for_;
    std::map<std::pair<std::string, int>, std::variant<formula::Formula, formula::Problem>>
        compiled_;
    std::size_t operations_{0}; // of all formulas so far
    std::size_t made_{0};
    std::size_t carried_{0};
    std::uint64_t instructions_{0}; // of all scripts so far
    Real seconds_{0.0};
};

// The values of the object with its place, its turn and its velocity.
Item finished(const Thing& thing)
{
    Item item{thing.item, thing.name, thing.object, {}, {}};
    set(item.object, "px", {thing.at.x, thing.at.y, thing.at.z});
    set(item.object, "vx", {thing.velocity.x, thing.velocity.y, thing.velocity.z});
    // One that no node turned keeps what its script said, to the letter.
    const Quat typed = typed_turn(item.object);
    if (!scenario::values_of(item.object, "axisx").empty() &&
        !(typed.w == thing.turn.w && is_zero(typed.v - thing.turn.v)))
    {
        // Half a turn or less, about an axis of length 1, or along z where there is no turn.
        const Quat q = thing.turn.w < Real{0} ? thing.turn * Real{-1} : thing.turn;
        const Real sine = math::length(q.v);
        const Vec3 axis = sine > Real{0} ? q.v * (Real{1} / sine) : Vec3{0, 0, 1};
        set(item.object, "axisx", {axis.x, axis.y, axis.z});
        set(item.object, "angle", {Real{2} * std::atan2(sine, q.w)});
    }
    if (thing.object.kind == ObjectKind::Spring)
    {
        set(item.object, "a", {0});
        set(item.object, "b", {0});
        item.a = thing.needs[0];
        item.b = thing.needs[1];
    }
    return item;
}

// What "Put in scene" got, once each, with all that it needs.
std::vector<Item> collect(const Document& document, Builder& builder)
{
    std::vector<std::pair<int, int>> ends;
    for (const auto& [number, node] : document.graph.nodes)
    {
        if (node.kind == Kind::Put)
        {
            ends.emplace_back(number, 0);
        }
    }
    const Frame outermost{nullptr, nullptr, document.graph, {}, {}};
    const auto values = builder.run(outermost, {}, ends);
    std::unordered_set<std::string> here;
    std::vector<const Thing*> things;
    for (const auto& end : ends)
    {
        for (const Thing& thing : *values.at(end).list)
        {
            if (!here.insert(thing.item).second)
            {
                throw Stop{
                    document.graph.nodes.at(end.first).name + ": " + thing.name +
                        " comes into the scene twice, along two ways. Use a second node or a "
                        "ring for a second one.",
                    std::to_string(end.first)};
            }
            things.push_back(&thing);
        }
    }
    std::vector<Item> items;
    std::vector<Item> springs; // after what they join
    for (const Thing* const thing : things)
    {
        for (const std::string& need : thing->needs)
        {
            if (!here.contains(need))
            {
                throw Stop{thing->name +
                               (thing->object.kind == ObjectKind::Spring
                                    ? " holds something that is not put in the scene."
                                    : " goes round something that is not put in the scene."),
                           {}};
            }
        }
        (thing->object.kind == ObjectKind::Spring ? springs : items).push_back(finished(*thing));
    }
    items.insert(items.end(), std::make_move_iterator(springs.begin()),
                 std::make_move_iterator(springs.end()));
    return items;
}
} // namespace

Built build(const Document& document, const scene::Scene& scene, const Scripts& scripts,
            const Limits& limits)
{
    Built built;
    try
    {
        Builder builder{document, scene, scripts, limits};
        builder.look_over();
        built.items = collect(document, builder);
    }
    catch (const Stop& stop)
    {
        built.error = stop.text;
        built.error_at = stop.at;
    }
    return built;
}

Shown value_of(const Document& document, const std::string& where, int node, int out,
               const scene::Scene& scene, const Scripts& scripts, const Limits& limits)
{
    Shown shown;
    const Graph* const graph = graph_at(document, where);
    if (graph == nullptr || (node != 0 && !graph->nodes.contains(node)))
    {
        shown.error = "There is no such node.";
        return shown;
    }
    try
    {
        Values given;
        if (!where.empty())
        {
            for (const Port& port : document.definitions.at(where).ports)
            {
                if (!port.out && !port.gone)
                {
                    given[port.number] = port.things
                                             ? things_value({})
                                             : number_value(port.start, unit_of(port.unit));
                }
            }
        }
        Builder builder{document, scene, scripts, limits};
        builder.look_over();
        const Frame frame{nullptr, nullptr, *graph, {}, {}};
        const auto values = builder.run(frame, given, {{node, out}});
        const auto found = values.find({node, out});
        if (found == values.end())
        {
            shown.error = "It does not give that.";
        }
        else
        {
            shown.value = found->second;
        }
    }
    catch (const Stop& stop)
    {
        shown.error = stop.text;
    }
    return shown;
}

std::string write_allowed(const Allowed& allowed)
{
    std::string out = "malloy_allowed_scripts 1\n";
    for (const std::string& each : allowed)
    {
        out += each + '\n';
    }
    return out;
}

std::string read_allowed(const std::string& text, Allowed& into)
{
    Allowed made;
    std::size_t at = text.find('\n');
    if (text.substr(0, at) != "malloy_allowed_scripts 1")
    {
        return "This is not the list of allowed scripts.";
    }
    while (at != std::string::npos && at + 1 < text.size())
    {
        const std::size_t end = std::min(text.find('\n', at + 1), text.size());
        const std::string each = text.substr(at + 1, end - at - 1);
        if (each.size() != 64 || each.find_first_not_of("0123456789abcdef") != std::string::npos)
        {
            return "The list of allowed scripts is damaged, so none of it is used.";
        }
        made.insert(each);
        at = end;
    }
    into = std::move(made);
    return {};
}
} // namespace malloy::nodes
