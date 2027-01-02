#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>

#include <malloy/nodes/share.hpp>
#include <malloy/scene/scene.hpp>

// What the tests of nodes share.

// As MALLOY_CHECK_TRUE, and it prints what there is to say about it as well.
#define NODES_CHECK(expression, said)                                                            \
    do                                                                                           \
    {                                                                                            \
        if (!(expression))                                                                       \
        {                                                                                        \
            std::cerr << "NODES_CHECK failed: " #expression " at " << __FILE__ << ':'            \
                      << __LINE__ << '\n'                                                        \
                      << (said) << '\n';                                                         \
            return 1;                                                                            \
        }                                                                                        \
    } while (false)

namespace node_tests
{
using namespace malloy::nodes;
using malloy::math::Real;
using malloy::math::Vec3;
using malloy::scenario::ObjectKind;
using malloy::scenario::ScenarioType;
using malloy::scene::Scene;

inline Scene rigid() { return malloy::scene::blank_scene(ScenarioType::Rigid3D); }

// Three values of an item, from the field of this name on, and one value.
inline Vec3 vec(const Item& item, const char* field)
{
    const auto v = malloy::scenario::values_of(item.object, field);
    return v.size() == 3 ? Vec3{v[0], v[1], v[2]} : Vec3{NAN, NAN, NAN};
}
inline Real one(const Item& item, const char* field)
{
    const auto v = malloy::scenario::values_of(item.object, field);
    return v.empty() ? Real(NAN) : v[0];
}
inline malloy::math::Quat turn(const Item& item)
{
    return malloy::math::from_axis_angle(vec(item, "axisx"), one(item, "angle"));
}

// Ids that are the same in every run, for the tests and the example files.
struct TestIds
{
    std::shared_ptr<int> count{std::make_shared<int>(0)};
    std::string seed;
    std::string operator()() const;
};

inline void must(const std::string& error)
{
    if (!error.empty())
    {
        std::printf("An example could not be made: %s\n", error.c_str());
        std::exit(1);
    }
}

inline int node(Document& document, const std::string& where, Kind kind,
                const std::string& word = {}, const std::string& name = {})
{
    int number = 0;
    must(add_node(document, where, kind, word, &number));
    Node& made = graph_at(document, where)->nodes[number];
    made.name = name.empty() ? made.name : name;
    made.x = 180.0 * ((number - 1) % 5);
    made.y = 120.0 * ((number - 1) / 5);
    return number;
}
inline int number_node(Document& document, const std::string& name, const std::string& unit,
                       Real value)
{
    const int number = node(document, "", Kind::Number, unit, name);
    must(set_value(document, "", number, 1, value));
    return number;
}
inline void wire(Document& document, const std::string& where, int from, int out, int to, int in)
{
    must(make_link(document, where, {from, out, to, in}));
}

// A node in the outermost graph with its numbers and the wires into it, in one go.
struct From
{
    int node{0};
    int out{0};
    int in{0};
};
inline int make(Document& document, Kind kind, const std::vector<std::pair<int, Real>>& values,
                const std::vector<From>& wires = {}, const std::string& word = {})
{
    const int number = node(document, "", kind, word);
    for (const auto& [input, value] : values)
    {
        must(set_value(document, "", number, input, value));
    }
    for (const From& from : wires)
    {
        wire(document, "", from.node, from.out, number, from.in);
    }
    return number;
}

// The nodes of one ring of dominoes, not grouped yet. 1 to 3 are Thickness, Width and
// Mass, 4 to 6 Height, Dominoes and Radius, 7 the box, 8 the ring, 9 puts it in the document.
inline Document plain_dominoes(Real height = 0.5, Real count = 4, Real radius = 2)
{
    Document document;
    number_node(document, "Thickness", "m", 0.07);
    number_node(document, "Width", "m", 0.25);
    number_node(document, "Mass", "kg", 1);
    number_node(document, "Height", "m", height);
    number_node(document, "Dominoes", "", count);
    number_node(document, "Radius", "m", radius);
    node(document, "", Kind::Box, {}, "Domino");
    node(document, "", Kind::Ring);
    node(document, "", Kind::Put);
    wire(document, "", 1, 2, 7, 2);
    wire(document, "", 2, 2, 7, 1);
    wire(document, "", 3, 2, 7, 4);
    wire(document, "", 4, 2, 7, 3);
    wire(document, "", 7, 8, 8, 1);
    wire(document, "", 5, 2, 8, 2);
    wire(document, "", 6, 2, 8, 3);
    wire(document, "", 8, 4, 9, 1);
    return document;
}

// The same as a node of one's own. Its inputs are 1 Height, 2 Dominoes, 3 Radius and its
// output is 4. The one use is node 10.
inline Document domino_node(const TestIds& ids, std::string& id, Real height = 0.5,
                            Real count = 4, Real radius = 2)
{
    Document document = plain_dominoes(height, count, radius);
    const Regrouped made =
        make_from(document, "", {1, 2, 3, 7, 8}, "Domino ring", rigid(), {}, ids);
    must(made.error);
    id = made.id;
    Allowed none;
    document.definitions[id].about =
        "Dominoes that stand in a circle, each ready to push the next.";
    document.definitions[id].by = "MalloySim examples";
    must(set_range(document, id, 1, height, 0.05, 5, none));
    must(set_range(document, id, 2, count, 3, 200, none));
    must(set_range(document, id, 3, radius, 0.1, 50, none));
    must(rename_port(document, id, 4, "Dominoes", none));
    std::vector<Port>& ports =
        document.definitions[id].ports; // shown as Dominoes, Radius, Height
    std::rotate(ports.begin(), ports.begin() + 1, ports.begin() + 3);
    return document;
}

inline std::string TestIds::operator()() const
{
    // Spread out by a small mixing of the count, which is enough for ids in a test.
    std::string out;
    std::uint64_t state = static_cast<std::uint64_t>(++*count) * 0x9E3779B97F4A7C15ULL;
    for (const char c : seed)
    {
        state = state * 1099511628211ULL + static_cast<unsigned char>(c);
    }
    while (out.size() < 32)
    {
        state = (state ^ (state >> 30U)) * 0xBF58476D1CE4E5B9ULL + 0x94D049BB133111EBULL;
        state ^= state >> 27U;
        out += "0123456789abcdef"[(state >> 40U) & 0xFU];
    }
    return out;
}
} // namespace node_tests
