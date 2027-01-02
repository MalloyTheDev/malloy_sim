#include <algorithm>
#include <atomic>
#include <numbers>

#include <bit>

#include <malloy/nodes/detail/sha256.hpp>
#include "../test_check.hpp"
#include "examples.hpp"

// Known answers are worked out by hand or come from a published source, and were written
// down before the code ran.
using namespace node_tests;
namespace formula = malloy::formula;
namespace scenario = malloy::scenario;

namespace
{
// All of a list of things but their items, to the bit.
std::string bytes(const std::vector<Item>& items, bool with_item = false)
{
    std::string out;
    for (const Item& item : items)
    {
        out += item.name + ' ' + std::to_string(static_cast<int>(item.object.kind)) +
               (with_item ? ' ' + item.item + ' ' + item.a + ' ' + item.b : "");
        for (const Real v : item.object.values)
        {
            out += ' ' + std::to_string(std::bit_cast<std::uint64_t>(v));
        }
        out += '\n';
    }
    return out;
}
bool has(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}
bool round_trip(const Document& document)
{
    Document again;
    return read_document(write(document), again).empty() && write(again) == write(document);
}
const Port& port(const Document& document, const std::string& id, int number)
{
    return *std::ranges::find(document.definitions.at(id).ports, number, &Port::number);
}

int hashing()
{
    // FIPS 180-4 examples and NIST's long one.
    MALLOY_CHECK_TRUE(sha256("") ==
                      "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    MALLOY_CHECK_TRUE(sha256("abc") ==
                      "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    MALLOY_CHECK_TRUE(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
                      "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    MALLOY_CHECK_TRUE(sha256("abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijk"
                             "lmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu") ==
                      "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");
    MALLOY_CHECK_TRUE(sha256(std::string(1'000'000, 'a')) ==
                      "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    return 0;
}

int building()
{
    // Four dominoes, radius 2, height 0.5: on the axes, a quarter turn each, middle at 0.25.
    const Document scene = plain_dominoes();
    const Built built = build(scene, rigid());
    NODES_CHECK(built.error.empty() && built.items.size() == 4, built.error);
    const Real at[4][2] = {{2, 0}, {0, 2}, {-2, 0}, {0, -2}};
    for (std::size_t i = 0; i < built.items.size(); ++i)
    {
        const Item& t = built.items[i];
        const Vec3 place = vec(t, "px");
        MALLOY_CHECK_NEAR(place.x, at[i][0], 1e-15);
        MALLOY_CHECK_NEAR(place.y, at[i][1], 1e-15);
        const Vec3 half = vec(t, "hx");
        MALLOY_CHECK_TRUE(place.z == 0.25 && half.x == 0.125 && half.y == 0.035 &&
                          half.z == 0.25);
        MALLOY_CHECK_TRUE(one(t, "mass") == 1);
        // Turned by the same angle as it went round.
        const Real angle = static_cast<Real>(i) * std::numbers::pi / 4;
        const auto q = turn(t);
        MALLOY_CHECK_NEAR(std::abs(q.w * std::cos(angle) + q.v.z * std::sin(angle)), 1, 1e-15);
        const std::string number = std::to_string(i + 1);
        MALLOY_CHECK_EQ(t.item, "8#" + number + ":7");
        MALLOY_CHECK_EQ(t.name, "Domino " + number);
    }
    MALLOY_CHECK_TRUE(round_trip(scene));
    Document odd = scene;
    odd.graph.nodes[1].name = "5\" \\ deep \\\" \xC3\xBC";
    MALLOY_CHECK_TRUE(round_trip(odd));

    // A ball, moved by (1, 2, 3) after a quarter turn: its speed along y becomes one along -x.
    // A speed of 5 along y comes from its own node.
    Document ball;
    node(ball, "", Kind::Ball);
    node(ball, "", Kind::Move);
    node(ball, "", Kind::Put);
    node(ball, "", Kind::Speed);
    wire(ball, "", 1, 6, 4, 1);
    wire(ball, "", 4, 8, 2, 1);
    wire(ball, "", 2, 6, 3, 1);
    must(set_value(ball, "", 4, 3, 5));
    for (const auto& [input, value] : {std::pair{2, 1.0}, {3, 2.0}, {4, 3.0}, {5, 90.0}})
    {
        must(set_value(ball, "", 2, input, value));
    }
    const Built single = build(ball, rigid());
    NODES_CHECK(single.items.size() == 1, single.error);
    const Item& moved = single.items[0];
    MALLOY_CHECK_TRUE(vec(moved, "px").x == 1 && vec(moved, "px").z == 3.5 && moved.item == "1");
    MALLOY_CHECK_NEAR(vec(moved, "vx").x, -5, 1e-14);
    MALLOY_CHECK_NEAR(vec(moved, "vx").y, 0, 1e-14);

    // One thing along two ways would be two things with one name.
    wire(ball, "", 1, 6, 3, 1);
    MALLOY_CHECK_TRUE(has(build(ball, rigid()).error, "comes into the scene twice"));
    // Math, by hand: 7 - 2, 7 x 2, 7 / 2, the larger. And meters do not add to seconds.
    for (const auto& [word, answer] : {std::pair{"", 9.0},
                                       {"subtract", 5.0},
                                       {"multiply", 14.0},
                                       {"divide", 3.5},
                                       {"larger", 7.0}})
    {
        Document sum;
        number_node(sum, "a", "m", 7);
        number_node(sum, "b", std::string{word} == "multiply" ? "s" : "m", 2);
        node(sum, "", Kind::Math, word);
        wire(sum, "", 1, 2, 3, 1);
        wire(sum, "", 2, 2, 3, 2);
        const Shown shown = value_of(sum, "", 3, 3, rigid());
        MALLOY_CHECK_TRUE(shown.error.empty() && shown.value.number == answer);
        MALLOY_CHECK_TRUE(formula::to_text(shown.value.unit) ==
                          (std::string{word} == "multiply" ? "m s"
                           : std::string{word} == "divide" ? ""
                                                           : "m"));
        sum.graph.nodes[2].word = "s";
        MALLOY_CHECK_TRUE(std::string{word} == "multiply" || std::string{word} == "divide" ||
                          has(value_of(sum, "", 3, 3, rigid()).error, "A is in m and B in s"));
    }
    return 0;
}

// Wires into one input keep the order they were made in, and so do the things.
int order()
{
    Document scene;
    const int put = node(scene, "", Kind::Put);
    for (int i = 0; i < 40; ++i)
    {
        node(scene, "", Kind::Ball);
    }
    std::string wanted;
    for (int i = 41; i > 1; --i)
    {
        wire(scene, "", i, 6, put, 1);
        wanted += std::to_string(i) + ' ';
    }
    Document again;
    must(read_document(write(scene), again));
    for (const Document& each : {scene, again})
    {
        std::string got;
        for (const Item& thing : build(each, rigid()).items)
        {
            got += thing.item + ' ';
        }
        NODES_CHECK(got == wanted, got);
    }
    return 0;
}

int grouping()
{
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "group"};
    const Document before = plain_dominoes();
    const Built plain = build(before, rigid());
    Document scene = before;

    const Regrouped made =
        make_from(scene, "", {1, 2, 3, 7, 8, 9}, "Domino ring", rigid(), {}, ids);
    NODES_CHECK(made.error.empty() && made.node == 10 && made.notes.size() == 1, made.error);
    MALLOY_CHECK_TRUE(scene.graph.nodes.size() == 5 &&
                      scene.definitions.size() == 1); // 4, 5, 6, 9 and the new one
    const Definition& inside = scene.definitions.at(made.id);
    MALLOY_CHECK_TRUE(inside.ports.size() == 4 && inside.ports[0].label == "Height" &&
                      inside.ports[0].unit == "m" && inside.ports[0].start == 0.5);
    MALLOY_CHECK_TRUE(inside.ports[1].label == "Dominoes" && inside.ports[1].unit.empty() &&
                      inside.ports[1].start == 4);
    MALLOY_CHECK_TRUE(inside.ports[3].out && inside.ports[3].things);
    const Built grouped = build(scene, rigid());
    NODES_CHECK(bytes(grouped.items, true) == bytes(plain.items, true), grouped.error);
    // Every thing is called what it was, or building again would take it for another.
    MALLOY_CHECK_EQ(grouped.items[2].item, std::string{"8#3:7"});
    MALLOY_CHECK_TRUE(round_trip(scene));

    // And back: the same graph, but for the highest number that was ever used.
    Document opened = scene;
    const Regrouped back = open_up(opened, "", 10);
    NODES_CHECK(back.error.empty(), back.error);
    MALLOY_CHECK_TRUE(opened.graph.last == 10);
    opened.graph.last = 9;
    opened.definitions.clear();
    MALLOY_CHECK_TRUE(write(opened) == write(before));

    // Only the box goes inside: the ring stays outside and takes from it. Only the ring:
    // the box comes in through an input. Both build the same.
    for (const std::set<int>& chosen :
         {std::set<int>{7}, {8}, {1, 4, 7}, {5, 8}, {4, 5, 6, 7, 8}})
    {
        Document part = before;
        const Regrouped group = make_from(part, "", chosen, "Part", rigid(), {}, ids);
        const Built same = build(part, rigid());
        NODES_CHECK(group.error.empty() && bytes(same.items, true) == bytes(plain.items, true),
                    group.error + same.error);
        MALLOY_CHECK_TRUE(open_up(part, "", 10).error.empty());
        part.graph.last = 9;
        part.definitions.clear();
        MALLOY_CHECK_TRUE(write(part) == write(before));
    }
    // A value of its own, and no wire: opening puts it into the node inside.
    std::string id;
    Document use = domino_node(ids, id);
    must(remove_node(use, "", 4));
    must(set_value(use, "", 10, 1, 0.75));
    const Built own_value = build(use, rigid());
    MALLOY_CHECK_TRUE(own_value.items.size() == 4 && vec(own_value.items[0], "px").z == 0.375);
    MALLOY_CHECK_TRUE(open_up(use, "", 10).error.empty() &&
                      use.graph.nodes.at(7).values.at(3) == 0.75);
    MALLOY_CHECK_TRUE(bytes(build(use, rigid()).items, true) == bytes(own_value.items, true));

    // A second use gets new numbers, and its things are still called what they were.
    Document two = domino_node(ids, id);
    const int second = node(two, "", Kind::Mine, id);
    wire(two, "", second, 4, 9, 1);
    const Built both = build(two, rigid());
    MALLOY_CHECK_TRUE(both.items.size() == 8 &&
                      both.items[4].item ==
                          std::to_string(second) + "/8#1:" + std::to_string(second) + "/7");
    MALLOY_CHECK_TRUE(two.graph.nodes.at(second).name == "Domino ring 2");
    MALLOY_CHECK_TRUE(open_up(two, "", 10).error.empty() &&
                      open_up(two, "", second).error.empty());
    const Built apart = build(two, rigid());
    NODES_CHECK(bytes(apart.items, true) == bytes(both.items, true), apart.error);

    // A node between the chosen ones, nothing chosen, nothing that comes out.
    Document wrong = before;
    MALLOY_CHECK_TRUE(has(make_from(wrong, "", {4, 8}, "x", rigid(), {}, ids).error,
                          "Domino is between the chosen nodes"));
    MALLOY_CHECK_TRUE(
        has(make_from(wrong, "", {9}, "x", rigid(), {}, ids).error, "Choose the nodes"));
    MALLOY_CHECK_TRUE(has(make_from(wrong, "", {55}, "x", rigid(), {}, ids).error, "no node 55"));
    MALLOY_CHECK_TRUE(has(make_from(wrong, "", {7}, "", rigid(), {}, ids).error, "needs a name"));
    MALLOY_CHECK_TRUE(write(wrong) == write(before));
    MALLOY_CHECK_TRUE(has(open_up(wrong, "", 7).error, "not made of nodes"));
    MALLOY_CHECK_TRUE(has(add_node(two, id, Kind::Put, ""), "cannot be inside"));

    // Grouping inside a definition changes the name of nothing, on either use of it.
    Document deep = domino_node(ids, id);
    const int other = node(deep, "", Kind::Mine, id);
    wire(deep, "", other, 4, 9, 1);
    const Built flat = build(deep, rigid());
    const Regrouped inner = make_from(deep, id, {1, 7}, "Domino", rigid(), {}, ids);
    const Built nested = build(deep, rigid());
    NODES_CHECK(inner.error.empty(), inner.error + nested.error);
    MALLOY_CHECK_TRUE(bytes(flat.items, true) == bytes(nested.items, true) &&
                      nested.items.size() == 8);
    MALLOY_CHECK_TRUE(round_trip(deep));
    MALLOY_CHECK_TRUE(open_up(deep, id, inner.node).error.empty() &&
                      bytes(build(deep, rigid()).items, true) == bytes(flat.items, true));

    // Opened next to a Math, a typed number keeps its unit in a Number node.
    Document sum;
    number_node(sum, "Long", "m", 3);
    node(sum, "", Kind::Math, "multiply", "Twice");
    must(set_value(sum, "", 2, 2, 2));
    node(sum, "", Kind::Box);
    wire(sum, "", 1, 2, 2, 1);
    wire(sum, "", 2, 3, 3, 3);
    node(sum, "", Kind::Put);
    wire(sum, "", 3, 8, 4, 1);
    const std::string tall = bytes(build(sum, rigid()).items);
    MALLOY_CHECK_TRUE(make_from(sum, "", {2}, "Double", rigid(), {}, ids).error.empty());
    must(remove_node(sum, "", 1)); // the start value, 3 m, is used now
    MALLOY_CHECK_TRUE(bytes(build(sum, rigid()).items) == tall);
    MALLOY_CHECK_TRUE(open_up(sum, "", 5).error.empty() &&
                      bytes(build(sum, rigid()).items) == tall);
    MALLOY_CHECK_TRUE(sum.graph.nodes.at(6).kind == Kind::Number &&
                      sum.graph.nodes.at(6).word == "m");
    return 0;
}

int changing()
{
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "change"};
    std::string id;
    Allowed none;
    Document scene = domino_node(ids, id);
    const int second = node(scene, "", Kind::Mine, id);
    wire(scene, "", second, 4, 9, 1);
    must(set_value(scene, "", second, 1, 0.8));
    must(set_value(scene, "", second, 2, 5));
    const std::string start = bytes(build(scene, rigid()).items);
    const Document before = scene;
    MALLOY_CHECK_TRUE(build(scene, rigid()).items.size() == 9 && leftovers(scene).empty() &&
                      uses_of(scene, id) == 2);

    // Another label: nothing else moves.
    MALLOY_CHECK_TRUE(rename_port(scene, id, 1, "How tall", none).empty() &&
                      port(scene, id, 1).label == "How tall");
    MALLOY_CHECK_TRUE(scene.graph.links == before.graph.links &&
                      bytes(build(scene, rigid()).items) == start);
    MALLOY_CHECK_TRUE(has(rename_port(scene, id, 1, "", none), "has no name") &&
                      has(rename_port(scene, id, 77, "x", none), "no such"));

    // Away: the box inside goes back to its own height, 1 m. The wire on the first use
    // and the 0.8 on the second are listed, and are back when the input is.
    MALLOY_CHECK_TRUE(remove_port(scene, id, 1, none).empty());
    const Built without = build(scene, rigid());
    MALLOY_CHECK_TRUE(without.items.size() == 9 && 2 * vec(without.items[0], "hx").z == 1 &&
                      2 * vec(without.items[8], "hx").z == 1);
    const std::vector<std::string> left = leftovers(scene);
    MALLOY_CHECK_TRUE(left.size() == 3);
    MALLOY_CHECK_TRUE(
        std::ranges::find(left, "Domino ring 2: 0.8 m is kept for How tall, which is gone.") !=
        left.end());
    MALLOY_CHECK_TRUE(
        std::ranges::find(left, "Domino ring: a wire is kept for How tall, which is gone.") !=
        left.end());
    MALLOY_CHECK_TRUE(
        std::ranges::find(left,
                          "Inside Domino ring, a wire is kept for How tall, which is gone.") !=
        left.end());
    MALLOY_CHECK_TRUE(has(set_value(scene, "", second, 1, 0.9), "no such number") &&
                      has(make_link(scene, "", {5, 2, second, 1}), "nothing to wire"));
    MALLOY_CHECK_TRUE(round_trip(scene));
    MALLOY_CHECK_TRUE(bring_back(scene, id, 1, none).empty() &&
                      bytes(build(scene, rigid()).items) == start && leftovers(scene).empty());
    MALLOY_CHECK_TRUE(has(remove_port(scene, id, 4, none), "no output")); // its only output

    // A new one starts at its start value, on both, with a number no one else would pick.
    int added = 0;
    Port gap;
    gap.label = "Lean";
    gap.unit = "m";
    gap.start = 0.25;
    MALLOY_CHECK_TRUE(add_port(scene, id, gap, none, &added, ids).empty() && added >= 1000);
    wire(scene, id, 0, added, 7, 1);
    MALLOY_CHECK_TRUE(2 * vec(build(scene, rigid()).items[0], "hx").x == 0.25 &&
                      2 * vec(build(scene, rigid()).items[8], "hx").x == 0.25);
    must(set_value(scene, "", second, added, 0.3));
    MALLOY_CHECK_TRUE(2 * vec(build(scene, rigid()).items[0], "hx").x == 0.25 &&
                      2 * vec(build(scene, rigid()).items[8], "hx").x == 0.3);

    // Another unit: the old number is gone for good, its values are left over, and
    // nothing that was typed as meters is read as seconds.
    Document units = before;
    int now = 0;
    MALLOY_CHECK_TRUE(change_unit(units, {}, id, 1, "s", 2, none, &now, ids).empty() &&
                      now != 1 && now >= 1000);
    MALLOY_CHECK_TRUE(port(units, id, 1).gone && port(units, id, 1).unit == "m" &&
                      port(units, id, now).unit == "s" && port(units, id, now).start == 2);
    MALLOY_CHECK_TRUE(leftovers(units).size() == 2);
    NODES_CHECK(has(build(units, rigid()).error,
                    "Domino ring, inside it Domino: Height needs m, and gets s."),
                build(units, rigid()).error);
    MALLOY_CHECK_TRUE(
        has(change_unit(units, {}, id, now, "furlong", 2, none), "There is no unit"));
    // With no use and no copy in the library nothing can hang on it: changed in place.
    Document unused = before;
    must(remove_node(unused, "", 10));
    must(remove_node(unused, "", second));
    MALLOY_CHECK_TRUE(change_unit(unused, {{id, {}}}, id, 1, "s", 2, none, &now, ids).empty() &&
                      now != 1);
    unused = before;
    must(remove_node(unused, "", 10));
    must(remove_node(unused, "", second));
    MALLOY_CHECK_TRUE(change_unit(unused, {}, id, 1, "s", 2, none, &now, ids).empty() &&
                      now == 1 && port(unused, id, 1).unit == "s");

    // Another start value reaches only the uses that have none of their own.
    Document starts = before;
    must(remove_node(starts, "", 4));
    Document over = starts; // "above" holds as long as the lowest value is that one
    std::ranges::find(over.definitions.at(id).ports, 1, &Port::number)->above = true;
    const auto above = [&] { return find_port(over.definitions.at(id).ports, 1, false)->above; };
    must(set_range(over, id, 1, 0.6, find_port(over.definitions.at(id).ports, 1, false)->lowest, 0.9,
                   none));
    MALLOY_CHECK_TRUE(above());
    must(set_range(over, id, 1, 0.6, 0.1, 0.9, none));
    MALLOY_CHECK_TRUE(!above());
    MALLOY_CHECK_TRUE(set_range(starts, id, 1, 0.6, 0.5, 0.7, none).empty());
    NODES_CHECK(has(build(starts, rigid()).error,
                    "Domino ring 2: Height must be from 0.5 to 0.7 m. It is 0.8."),
                build(starts, rigid()).error);
    must(set_value(starts, "", second, 1, 0.7));
    MALLOY_CHECK_TRUE(2 * vec(build(starts, rigid()).items[0], "hx").z == 0.6 &&
                      2 * vec(build(starts, rigid()).items[8], "hx").z == 0.7);
    MALLOY_CHECK_TRUE(
        has(set_range(starts, id, 1, 9, 0.5, 0.7, none), "start value must be from 0.5 to 0.7"));
    MALLOY_CHECK_TRUE(set_value(starts, "", second, 1, 0.71) ==
                      "Height must be from 0.5 to 0.7.");

    // The inside: change the thickness once, and both uses have it.
    must(set_value(starts, id, 1, 1, 0.1));
    MALLOY_CHECK_TRUE(2 * vec(build(starts, rigid()).items[0], "hx").y == 0.1 &&
                      2 * vec(build(starts, rigid()).items[8], "hx").y == 0.1);
    // Only this one: a copy with its own id.
    std::string mine;
    MALLOY_CHECK_TRUE(make_own_copy(starts, "", second, none, mine, ids).empty() && mine != id &&
                      starts.definitions.size() == 2);
    must(set_value(starts, mine, 1, 1, 0.2));
    MALLOY_CHECK_TRUE(2 * vec(build(starts, rigid()).items[0], "hx").y == 0.1 &&
                      2 * vec(build(starts, rigid()).items[8], "hx").y == 0.2);

    // A node inside itself, directly and along a way round.
    MALLOY_CHECK_TRUE(has(add_node(scene, id, Kind::Mine, id),
                          "A node cannot be inside itself: Domino ring is inside Domino ring."));
    Document chain = before;
    const Regrouped big = make_from(chain, "", {10}, "Course", rigid(), {}, ids);
    NODES_CHECK(big.error.empty() && chain.definitions.at(big.id).graph.nodes.size() == 1,
                big.error);
    const std::string refused = add_node(chain, id, Kind::Mine, big.id);
    NODES_CHECK(has(refused, "Domino ring is inside Course, which is inside Domino ring.") ||
                    has(refused, "Course is inside Domino ring, which is inside Course."),
                refused);
    MALLOY_CHECK_TRUE(graph_at(chain, id)->nodes.size() == 5);

    // Wires: a number has one, things have many, and no ring of wires.
    Document wires = plain_dominoes();
    wire(wires, "", 5, 2, 8, 3);
    MALLOY_CHECK_TRUE(std::ranges::count(wires.graph.links, 8, &Link::to) == 3);
    MALLOY_CHECK_TRUE(has(make_link(wires, "", {8, 4, 8, 1}), "close a ring") &&
                      has(make_link(wires, "", {7, 8, 8, 2}), "takes a number"));
    MALLOY_CHECK_TRUE(has(make_link(wires, "", {1, 2, 8, 1}), "takes things") &&
                      has(build(wires, rigid()).error, "Radius needs m, and gets no unit"));
    return 0;
}

int limits()
{
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "limits"};
    // Each level holds the one below twice: 2^n boxes. Counted, and never opened.
    Document scene;
    std::string below;
    for (int level = 0; level < 40; ++level)
    {
        Definition made;
        made.id = ids();
        made.name = "Level " + std::to_string(level);
        made.ports = {{1, {}, "Out", true, true, {}}};
        for (int i = 1; i <= 2; ++i)
        {
            Node inner;
            inner.number = i;
            inner.kind = level == 0 ? Kind::Box : Kind::Mine;
            inner.word = below;
            inner.name = "Part";
            made.graph.nodes[i] = inner;
            made.graph.links.push_back({i, level == 0 ? 8 : 1, 0, 1});
        }
        made.graph.last = 2;
        below = made.id;
        scene.definitions[below] = made;
        scene.graph = {};
        node(scene, "", Kind::Put);
        scene.graph.nodes[2] = {2, Kind::Mine, "Top", 0, 0, {}, below, {}, {}, {}};
        scene.graph.last = 2;
        scene.graph.links = {{2, 1, 1, 1}};
        const Built built = build(scene, rigid());
        const std::size_t boxes = std::size_t{2} << level;
        if (level < 10)
        {
            NODES_CHECK(built.items.size() == boxes, built.error);
            MALLOY_CHECK_TRUE(round_trip(scene));
        }
        else if (level == 15)
        {
            MALLOY_CHECK_TRUE(has(
                built.error, "With every node opened this is 131072 nodes. The most is 20000."));
        }
        else if (level == 16)
        {
            MALLOY_CHECK_TRUE(has(built.error, "Level 16 is more than 16 nodes deep."));
            Document again;
            MALLOY_CHECK_TRUE(
                has(read_document(write(scene), again), "more than 16 nodes deep") &&
                again.definitions.empty());
            break;
        }
    }
    // Things are counted before they are made, those on the way too.
    Document many = plain_dominoes(0.5, 10000);
    const int ring = node(many, "", Kind::Ring);
    must(set_value(many, "", ring, 2, 10000));
    std::erase(many.graph.links, Link{8, 4, 9, 1});
    wire(many, "", 8, 4, ring, 1);
    wire(many, "", ring, 4, 9, 1);
    NODES_CHECK(build(many, rigid()).error == "Ring 2: This would make more than 20000 things.",
                build(many, rigid()).error);
    MALLOY_CHECK_TRUE(build(many, rigid()).items.empty());
    must(set_value(many, "", 5, 1, 2.5));
    MALLOY_CHECK_TRUE(has(build(many, rigid()).error,
                          "How many must be a whole number from 1 to 10000. It is 2.5."));
    // 12,000 in two rings are fine. To collect the same 8 things twelve times is not when
    // the most is 8, although only 8 are made.
    Document rings = plain_dominoes(0.5, 6000);
    const int box = node(rings, "", Kind::Box);
    const int more = node(rings, "", Kind::Ring);
    must(set_value(rings, "", more, 2, 6000));
    wire(rings, "", box, 8, more, 1);
    wire(rings, "", more, 4, 9, 1);
    NODES_CHECK(build(rings, rigid()).items.size() == 12000, build(rings, rigid()).error);
    must(set_value(rings, "", 5, 1, 3));
    must(set_value(rings, "", more, 2, 3));
    Definition pass;
    pass.id = ids();
    pass.name = "Pass";
    pass.ports = {{1, {}, "In", false, true, {}}, {2, {}, "Out", true, true, {}}};
    pass.graph.links = {{0, 1, 0, 2}};
    rings.definitions[pass.id] = pass;
    std::erase_if(rings.graph.links, [](const Link& link) { return link.to == 9; });
    for (int i = 0; i < 12; ++i)
    {
        const int use = node(rings, "", Kind::Mine, pass.id);
        wire(rings, "", 8, 4, use, 1);
        wire(rings, "", more, 4, use, 1);
        wire(rings, "", use, 2, 9, 1);
    }
    Limits eight;
    eight.things = 8;
    NODES_CHECK(has(build(rings, rigid(), {}, eight).error, "collected here over and over"),
                build(rings, rigid(), {}, eight).error);
    MALLOY_CHECK_TRUE(has(build(rings, rigid()).error, "comes into the scene twice"));
    Document into;
    MALLOY_CHECK_TRUE(
        has(read_document(std::string(malloy::scene::max_recipe_text + 1, ' '), into),
            "more than 4 MB"));
    // Errors say the way in people's words, and where the trouble is.
    std::string id;
    Document deep = domino_node(ids, id);
    const int second = node(deep, "", Kind::Mine, id);
    wire(deep, "", second, 4, 9, 1);
    Allowed none;
    must(set_range(deep, id, 1, 0.5, -10, 10, none));
    deep.graph.nodes[second].values[1] = 0;
    const Built wrong = build(deep, rigid());
    NODES_CHECK(wrong.error ==
                    "Domino ring 2, inside it Domino: Height must be above 0 m. It is 0.",
                wrong.error);
    MALLOY_CHECK_TRUE(wrong.error_at == std::to_string(second) + "/7" && wrong.items.empty());
    return 0;
}

// A node with a mistake stops nothing as long as what it gives leads nowhere, inside another
// node as well.
int only_what_is_needed()
{
    const TestIds ids{.seed = "needed"};
    Document document;
    const int big = number_node(document, "Big", "", 1e300);
    const int wrong = make(document, Kind::Math, {}, {{big, 2, 1}, {big, 2, 2}}, "multiply");
    const int ball = make(document, Kind::Ball, {});
    const int random = make(document, Kind::Random, {}, {{wrong, 3, 2}});
    const int put = make(document, Kind::Put, {}, {{ball, 6, 1}});
    MALLOY_CHECK_EQ(build(document, rigid()).items.size(), std::size_t{1});
    const Regrouped group =
        make_from(document, "", {ball, random, put}, "Both", rigid(), {}, ids);
    NODES_CHECK(group.error.empty(), group.error);
    const Built built = build(document, rigid());
    NODES_CHECK(built.items.size() == 1, built.error);
    // It has an input for the sum that is too large, and nothing that comes out needs it.
    MALLOY_CHECK_TRUE(document.definitions.at(group.id).ports.size() == 2);
    NODES_CHECK(
        has(value_of(document, "", wrong, 3, rigid()).error, "not a number that can be used"),
        "");
    for (const auto& [id, definition] : document.definitions)
    {
        for (const auto& [number, inner] : definition.graph.nodes)
        {
            MALLOY_CHECK_TRUE(inner.as.empty() && inner.inner.empty());
        }
    }
    return 0;
}

// An input of a node that leads to nothing inside takes whatever is wired to it.
int idle_inputs()
{
    const TestIds ids{.seed = "idle"};
    Document document = plain_dominoes();
    const Regrouped group = make_from(document, "", {1, 2, 3, 7, 8}, "Ring", rigid(), {}, ids);
    must(group.error);
    Allowed none;
    const auto& ports = document.definitions.at(group.id).ports;
    const int count = std::ranges::find(ports, "Dominoes", &Port::label)->number;
    must(set_range(document, group.id, count, 2, 1, 2, none)); // the wire brings 4
    MALLOY_CHECK_TRUE(has(build(document, rigid()).error, "Dominoes must be from 1 to 2"));
    std::erase_if(document.definitions.at(group.id).graph.links,
                  [&](const Link& link) { return link.from == 0 && link.out == count; });
    const Built built = build(document, rigid());
    NODES_CHECK(built.items.size() == 12, built.error); // as many as a ring starts with
    // And where the number is used outside as well, it is there and still not looked at.
    const int more =
        make(document, Kind::Line, {}, {{make(document, Kind::Ball, {}), 6, 1}, {5, 2, 2}});
    wire(document, "", more, 7, 9, 1);
    NODES_CHECK(build(document, rigid()).items.size() == 16, build(document, rigid()).error);
    return 0;
}

// What is opened up is counted before anything is done with it: wires, and what formulas take.
int work()
{
    Document document = plain_dominoes();
    Limits few;
    few.wires = document.graph.links.size();
    MALLOY_CHECK_TRUE(build(document, rigid(), {}, few).ok());
    --few.wires;
    MALLOY_CHECK_EQ(build(document, rigid(), {}, few).error,
                    std::string{"With every node opened this is 8 wires. The most is 7."});
    std::atomic<bool> stop{true};
    Limits stopped;
    stopped.stop = &stop;
    MALLOY_CHECK_TRUE(has(build(document, rigid(), {}, stopped).error, "It was stopped."));

    Document sums;
    std::string id;
    must(add_formula_node(sums, "Sum",
                          {{1, "y", "Y", true, false, ""}, {2, "x", "X", false, false, "", 1}},
                          {{1, "x + x + x + x"}}, id, TestIds{.seed = "sum"}));
    int last = node(sums, "", Kind::Mine, id);
    for (int i = 1; i < 10; ++i)
    {
        last = make(sums, Kind::Mine, {}, {{last, 1, 2}}, id);
    }
    Limits short_ones;
    short_ones.operations = 40; // ten times 3, and one more for each
    MALLOY_CHECK_EQ(value_of(sums, "", last, 1, rigid(), {}, short_ones).value.number, 1048576.0);
    --short_ones.operations;
    MALLOY_CHECK_TRUE(
        has(value_of(sums, "", last, 1, rigid(), {}, short_ones).error, "too much to work out"));
    return 0;
}

// Two people each add a node to their copy of one definition. The two are not one node.
int numbers_by_chance()
{
    std::string id;
    Document mine = domino_node(TestIds{.seed = "a"}, id);
    Document theirs = mine;
    int first = 0;
    int second = 0;
    int copy = 0;
    must(add_node(mine, id, Kind::Ball, {}, &first, TestIds{.seed = "b"}));
    must(add_node(theirs, id, Kind::Ball, {}, &second, TestIds{.seed = "c"}));
    must(copy_node(mine, id, first, &copy, TestIds{.seed = "d"}));
    MALLOY_CHECK_TRUE(first >= 1000 && second >= 1000 && copy >= 1000 && first != second &&
                      copy != first);
    MALLOY_CHECK_TRUE(round_trip(mine));
    // Should chance give a number twice, another is taken, and nothing is lost.
    std::vector<std::string> row{std::string(32, 'a'), std::string(32, 'a'),
                                 std::string(32, 'b')};
    std::size_t next = 0;
    const NewId again = [&] { return row.at(next++); };
    int one = 0;
    int two = 0;
    must(add_node(theirs, id, Kind::Ball, {}, &one, again));
    must(add_node(theirs, id, Kind::Box, {}, &two, again));
    MALLOY_CHECK_TRUE(one == 0xaaaaaaa && two == 0xbbbbbbb);
    MALLOY_CHECK_TRUE(theirs.definitions.at(id).graph.nodes.at(one).kind == Kind::Ball);

    // A definition that nothing uses any more can be taken out, and one in use stays.
    Document spare = mine;
    std::string unused;
    must(add_formula_node(spare, "Spare", {{1, "y", "Y", true, false, ""}}, {{1, "1"}}, unused,
                          TestIds{.seed = "spare"}));
    MALLOY_CHECK_EQ(drop_unused(spare), std::size_t{1});
    MALLOY_CHECK_TRUE(spare.definitions.contains(id) && !spare.definitions.contains(unused));

    // Where a script had an input before and has one of that name now, the one in use goes on.
    Document scripted;
    Allowed allowed;
    std::string row_id;
    const Port n{1, "n", "n", false, false, "", 1};
    const Port made{9, "", "Made", true, true, ""};
    Port gone{2, "n", "n", false, false, "", 1};
    gone.gone = true;
    must(add_script_node(scripted, "Row", {n, made}, "boxes", allowed, row_id,
                         TestIds{.seed = "r"}));
    const int used = scripted.definitions.at(row_id).ports.front().number;
    scripted.definitions.at(row_id).ports.push_back(gone);
    must(set_script(scripted, row_id, "more", {n, made}, allowed, TestIds{.seed = "s"}));
    MALLOY_CHECK_TRUE(!port(scripted, row_id, used).gone && port(scripted, row_id, 2).gone);

    int outside = 0; // the outermost graph is one person's, and counts on
    must(add_node(mine, "", Kind::Ball, {}, &outside));
    MALLOY_CHECK_EQ(outside, 11);

    for (const char* const hidden : {"\xD8\x9C", "\xE2\x80\x8B", "\xE2\x80\x8E", "\xE2\x80\xAE",
                                     "\xE2\x81\xA0", "\xEF\xBB\xBF"})
    {
        MALLOY_CHECK_FALSE(rename_node(mine, "", outside, std::string{"Ball"} + hidden).empty());
    }
    MALLOY_CHECK_TRUE(rename_node(mine, "", outside, "\xD9\x83\xD8\xB1\xD8\xA9").empty());
    for (const ScenarioType flat : {ScenarioType::Cars, ScenarioType::Pipes})
    {
        const std::vector<Offer> cars = offers({}, {}, flat);
        MALLOY_CHECK_TRUE(std::ranges::none_of(
            cars, [](const Offer& o)
            { return o.kind == Kind::Ring || o.kind == Kind::Grid || o.kind == Kind::Move; }));
    }
    return 0;
}

// An input that has to be above a number, and a count, keep that through a text.
int ranges()
{
    Document document;
    std::string id;
    must(add_formula_node(document, "Half",
                          {{1, "y", "Half", true, false, ""},
                           {2, "x", "Whole", false, false, "", 2, 0, 9, true, true}},
                          {{1, "x / 2"}}, id, TestIds{.seed = "range"}));
    Document again;
    must(read_document(write(document), again));
    const Port& x = port(again, id, 2);
    MALLOY_CHECK_TRUE(x.above && x.whole && x.lowest == 0 && x.highest == 9);
    MALLOY_CHECK_TRUE(!inside(x, 0) && inside(x, 1) && !inside(x, 1.5) && inside(x, 9) &&
                      !inside(x, 10));
    return 0;
}

// Many balls at once. One by one, each looks over all that are there.
std::vector<int> many_balls(Document& document, int count)
{
    std::vector<int> out{node(document, "", Kind::Ball)};
    Node ball = document.graph.nodes.at(out.front());
    while (static_cast<int>(out.size()) < count)
    {
        ball.number = ++document.graph.last;
        document.graph.nodes[ball.number] = ball;
        out.push_back(ball.number);
    }
    return out;
}

// What is made here can always be read again, however large it gets.
int large_ones()
{
    const TestIds ids{.seed = "large"};
    Document document;
    const int put = node(document, "", Kind::Put);
    const int all = node(document, "", Kind::Move);
    wire(document, "", all, 6, put, 1);
    std::set<int> first{all};
    for (const int ball : many_balls(document, 1499))
    {
        first.insert(ball);
        document.graph.links.push_back({ball, 6, all, 1});
    }
    const Regrouped group = make_from(document, "", first, "Many", rigid(), {}, ids);
    NODES_CHECK(group.error.empty() && round_trip(document), group.error);
    std::set<int> second{group.node};
    const std::vector<int> beside = many_balls(document, 499);
    second.insert(beside.begin(), beside.end());
    Document more = document; // 1,500 inside, the group itself and 499 beside it are 2,000
    MALLOY_CHECK_TRUE(make_from(more, "", second, "More", rigid(), {}, ids).error.empty() &&
                      round_trip(more));
    second.insert(node(document, "", Kind::Ball));
    const std::string before = write(document);
    MALLOY_CHECK_TRUE(has(make_from(document, "", second, "More", rigid(), {}, ids).error,
                          "to keep the names of"));
    MALLOY_CHECK_TRUE(write(document) == before);
    Document full;
    full.definitions = more.definitions;
    (void)many_balls(full, 1999);
    node(full, "", Kind::Mine, group.id);
    const std::string refused = open_up(full, "", 2000).error;
    NODES_CHECK(has(refused, "too many nodes") && round_trip(full), refused);
    MALLOY_CHECK_TRUE(!add_node(full, "", Kind::Ball, {}).empty() &&
                      full.graph.nodes.size() == 2000);
    // A script with a line that a text cannot hold.
    Allowed allowed;
    std::string id;
    const std::vector<Port> out{{1, {}, "Out", true, true, {}}};
    const std::string wrong =
        add_script_node(document, "Long", out, std::string(12'000, 'x'), allowed, id, ids);
    NODES_CHECK(!wrong.empty() && round_trip(document), wrong);
    return 0;
}

int formulas()
{
    // The speed of a round orbit of two masses, sqrt(G (M + m) / r), for the Moon at
    // 384,400 km. By hand: 6.6743e-11 x 6.04542e24 / 3.844e8 = 1.04965e6, root 1024.52.
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "formula"};
    const std::string text = "sqrt(G * (M + m) / r)";
    MALLOY_CHECK_TRUE((unknown_words(text, {}) == std::vector<std::string>{"G", "M", "m", "r"}));
    MALLOY_CHECK_TRUE((unknown_words("2e5 * x1 + 1e-3*pi - max(y, 3.5E+2)", {}) ==
                       std::vector<std::string>{"x1", "y"}));
    Document scene;
    std::string id;
    const std::vector<Port> ports{
        {1, "v", "Speed", true, false, "m/s"},
        {2, "G", "Pull of gravity", false, false, "m^3/(kg s^2)", 6.6743e-11},
        {3, "M", "Heavy one", false, false, "kg", 5.972e24},
        {4, "m", "Light one", false, false, "kg", 7.342e22},
        {5, "r", "Distance", false, false, "m", 3.844e8, 0}};
    must(add_formula_node(scene, "Orbit speed", ports, {{1, text}}, id, ids));
    const int use = node(scene, "", Kind::Mine, id);
    const Shown speed = value_of(scene, "", use, 1, rigid());
    NODES_CHECK(speed.error.empty(), speed.error);
    MALLOY_CHECK_NEAR(speed.value.number, 1024.5, 0.05);
    MALLOY_CHECK_TRUE(formula::to_text(speed.value.unit) == "m/s");
    MALLOY_CHECK_TRUE(round_trip(scene));
    must(set_value(scene, "", use, 5, 0));
    NODES_CHECK(has(value_of(scene, "", use, 1, rigid()).error,
                    "Orbit speed: The formula for Speed gives no number"),
                value_of(scene, "", use, 1, rigid()).error);

    // The label is free, the word in the text stays. Another unit does not fit the text.
    Allowed none;
    must(set_value(scene, "", use, 5, 3.844e8));
    MALLOY_CHECK_TRUE(rename_port(scene, id, 5, "How far", none).empty() &&
                      value_of(scene, "", use, 1, rigid()).value.number == speed.value.number);
    MALLOY_CHECK_TRUE(change_unit(scene, {}, id, 5, "s", 1, none, nullptr, ids).empty() &&
                      has(value_of(scene, "", use, 1, rigid()).error, "The formula for Speed: "));
    // Words that are new become inputs, here with no unit and the start value 1.
    Document words;
    must(add_formula_node(words, "Area", {{1, "a", "Area", true, false, ""}},
                          {{1, "wide * long"}}, id, ids));
    MALLOY_CHECK_TRUE(words.definitions.at(id).ports.size() == 3 &&
                      port(words, id, 2).word == "wide" && port(words, id, 3).start == 1);
    MALLOY_CHECK_TRUE(set_formula(words, id, 1, "wide * long * high", true, ids).empty() &&
                      words.definitions.at(id).ports.size() == 4);
    MALLOY_CHECK_TRUE(set_formula(words, id, 1, "wide * depth", false, ids).empty());
    node(words, "", Kind::Mine, id);
    NODES_CHECK(has(value_of(words, "", 1, 1, rigid()).error, "depth"),
                value_of(words, "", 1, 1, rigid()).error);
    MALLOY_CHECK_TRUE(has(
        add_formula_node(words, "Bad", {{1, "sqrt", "x", true, false, ""}}, {{1, "1"}}, id, ids),
        "already means something"));
    MALLOY_CHECK_TRUE(
        has(add_formula_node(words, "Bad",
                             {{1, "x", "x", true, false, ""}, {2, "y", "y", false, true, {}}},
                             {{1, "1"}}, id, ids),
            "not with things"));
    return 0;
}

int sharing()
{
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "share"};
    std::string id;
    Allowed mine;
    Document scene = domino_node(ids, id);
    const Regrouped course = make_from(scene, "", {10}, "Course", rigid(), {}, ids);
    std::string error;
    const std::string file = write_shared(scene.definitions, course.id, error);
    NODES_CHECK(error.empty() && file.starts_with("malloy_node 1 " + course.id + "\n"), error);
    Shared read;
    MALLOY_CHECK_TRUE(read_shared(file, read).empty() && read.id == course.id &&
                      read.definitions.size() == 2);
    MALLOY_CHECK_TRUE(write_shared(read.definitions, read.id, error) == file);
    // A mail program's line ends and a lost last one change nothing.
    std::string mailed;
    for (const char c : file)
    {
        mailed += c == '\n' ? "\r\n" : std::string{c};
    }
    Shared again;
    MALLOY_CHECK_TRUE(read_shared(mailed.substr(0, mailed.size() - 2), again).empty() &&
                      write_shared(again.definitions, again.id, error) == file);

    // Into an empty scene, and a second time: the same, so nothing to do.
    Definitions there;
    const Taken first = take_in(there, read, Choice::Ask, ids);
    MALLOY_CHECK_TRUE(first.error.empty() && first.id == course.id && there.size() == 2);
    for (const Compared& each : compare(there, read.definitions, {}))
    {
        MALLOY_CHECK_TRUE(each.found == Found::Same && each.differences.empty());
    }
    MALLOY_CHECK_TRUE(compare({}, read.definitions, {})[0].found == Found::New &&
                      take_in(there, read, Choice::Ask, ids).error.empty());

    // The ring inside is changed here. Its course is the same text, and still has to
    // come in under another id when both are kept, or it would use the ring from here.
    Document here{there, {}};
    must(set_value(here, id, 1, 1, 0.1));
    must(rename_port(here, id, 1, "Tall", mine));
    const auto found = compare(here.definitions, read.definitions, {});
    const auto& ring = *std::ranges::find(found, id, &Compared::id);
    MALLOY_CHECK_TRUE(ring.found == Found::Different && ring.can_replace &&
                      ring.differences.size() == 2);
    MALLOY_CHECK_TRUE(ring.differences[0] ==
                          "Input Height: the name is \"Height\", and \"Tall\" here." &&
                      ring.differences[1] == "What is inside is different.");
    Definitions kept = here.definitions;
    MALLOY_CHECK_TRUE(
        has(take_in(kept, read, Choice::Ask, ids).error, "Keep both, or use the new one") &&
        kept.size() == 2);
    const Taken both = take_in(kept, read, Choice::KeepBoth, ids);
    MALLOY_CHECK_TRUE(both.error.empty() && both.id != course.id && kept.size() == 4);
    Document test{kept, {}};
    for (const std::string& each : {course.id, both.id})
    {
        const int use = node(test, "", Kind::Mine, each);
        const Shown shown =
            value_of(test, "", use, test.definitions.at(each).ports.back().number, rigid());
        NODES_CHECK(shown.value.list &&
                        2 * scenario::values_of(shown.value.list->at(0).object, "hx")[1] ==
                            (each == course.id ? 0.1 : 0.07),
                    shown.error);
    }
    MALLOY_CHECK_TRUE(round_trip(test));
    Definitions newer = here.definitions;
    MALLOY_CHECK_TRUE(take_in(newer, read, Choice::UseNew, ids).error.empty() &&
                      newer.size() == 2 &&
                      fingerprint(newer.at(id)) == fingerprint(read.definitions.at(id)));

    // Two people each add an input to their copy. The numbers differ, so a width typed
    // on one is left over after the swap and never read as the other's gap.
    Document a{there, {}};
    Document b{there, {}};
    int wide = 0;
    int gap = 0;
    Port more;
    more.label = "Wide";
    must(add_port(a, id, more, mine, &wide, ids));
    more.label = "Gap";
    must(add_port(b, id, more, mine, &gap, ids));
    MALLOY_CHECK_TRUE(wide != gap);
    const int use = node(a, "", Kind::Mine, id);
    must(set_value(a, "", use, wide, 7));
    MALLOY_CHECK_TRUE(
        take_in(a.definitions, copy_of(b.definitions, id), Choice::UseNew, ids).error.empty());
    MALLOY_CHECK_TRUE(
        (leftovers(a) ==
         std::vector<std::string>{"Domino ring: 7 is kept for an input that is not there."}));
    // A file made by hand with one number for two meanings is not put in place.
    Shared forged = copy_of(there, id);
    forged.definitions.at(id).ports[0].unit = "s";
    MALLOY_CHECK_TRUE(!compare(there, forged.definitions, {})[0].can_replace);
    MALLOY_CHECK_TRUE(has(take_in(there, forged, Choice::UseNew, ids).error, "Keep both") &&
                      take_in(there, forged, Choice::KeepBoth, ids).error.empty());

    // Each put the other's node inside their own: together they would go round.
    Definitions one = scene.definitions;
    Document other{scene.definitions, {}};
    other.definitions.at(course.id).graph.nodes.clear();
    other.definitions.at(course.id).graph.links.clear();
    must(add_node(other, id, Kind::Mine, course.id));
    one.at(id).name = "Domino ring here";
    const Shared turned = copy_of(other.definitions, id);
    MALLOY_CHECK_TRUE(
        take_in(one, turned, Choice::UseNew, ids).error.empty()); // both replaced, no ring
    one = scene.definitions;
    Shared half = turned;
    half.definitions.erase(course.id);
    MALLOY_CHECK_TRUE(
        has(take_in(one, half, Choice::UseNew, ids).error, "cannot be inside itself") &&
        one.size() == 2);

    // Add shows what is built in, then one's own, and says where two copies differ.
    const std::vector<Offer> add =
        offers(here.definitions, scene.definitions, ScenarioType::Rigid3D);
    MALLOY_CHECK_TRUE(add.size() == 16 && add[0].name == "Number" && add[4].kind == Kind::Box);
    MALLOY_CHECK_TRUE(add[14].name == "Course" && add[14].differ && add[15].differ);
    MALLOY_CHECK_TRUE(add[15].in_library && add[15].in_graph);
    MALLOY_CHECK_TRUE(add[15].about.starts_with("Dominoes that stand"));
    return 0;
}

int unknown_kinds()
{
    // From a later version: a Fog node, a Box of version 2, and a body of a new sort.
    const std::string id = "00112233445566778899aabbccddeeff";
    const std::string text =
        "malloy_nodes 1\n"
        "definition " +
        id +
        " shader 3\n  name \"Glow\"\n  light  a b   c\n  | \"\n    end\nend\n"
        "graph\n  last 9\n"
        "  node 1 Box 1 \"Box\" 0 0\n"
        "  node 2 Put 1 \"Put in scene\" 0 0\n"
        "  node 3 Fog 1 \"Mist\"  with {odd} \\ things\n"
        "  node 4 Box 2 \"New box\" 0 0 rounded 0.1\n"
        "  node 5 Mine 1 \"Glow\" 0 0 is \"" +
        id +
        "\" set 3 0.5\n"
        "  node 6 Put 1 \"Put 2\" 0 0\n"
        "  link 1:8 2:1\n  link 3:7 5:3\nend";
    Document scene;
    const std::string error = read_document(text, scene);
    NODES_CHECK(error.empty(), error);
    MALLOY_CHECK_TRUE(write(scene) == text && scene.graph.nodes.at(3).kind == Kind::Grey &&
                      scene.graph.nodes.at(4).kind == Kind::Grey);
    MALLOY_CHECK_TRUE(scene.definitions.at(id).name == "Glow" &&
                      scene.definitions.at(id).body == Body::Grey);
    MALLOY_CHECK_TRUE(build(scene, rigid()).items.size() == 1 &&
                      build(scene, rigid()).error.empty()); // none of them is needed
    MALLOY_CHECK_TRUE(
        make_from(scene, "", {1, 3, 5}, "With fog", rigid(), {}, TestIds{}).error.empty() &&
        build(scene, rigid()).items.size() == 1);
    MALLOY_CHECK_TRUE(round_trip(scene));
    scene = {};
    must(read_document(text, scene));
    for (const auto& [number, port_number, words] :
         {std::tuple{3, 1, "Fog: This program does not know this kind"},
          {4, 6, "Box: This program does not know this kind"},
          {5, 1, "Fog: This program does not know this kind"}})
    {
        Document needed = scene;
        needed.graph.links.push_back({number, port_number, 6, 1});
        const Built built = build(needed, rigid());
        NODES_CHECK(has(built.error, words) &&
                        built.error_at == (number == 5 ? "3" : std::to_string(number)),
                    built.error);
    }
    Document alone = scene;
    must(remove_node(alone, "", 3));
    alone.graph.links.push_back({5, 1, 6, 1});
    MALLOY_CHECK_TRUE(build(alone, rigid()).error ==
                      "Glow: It was made with a newer version, and this program cannot read it.");
    std::string why;
    MALLOY_CHECK_TRUE(has(make_from(scene, "", {3}, "x", rigid(), {}, TestIds{}).error,
                          "does not know what goes along the wire from Fog"));
    MALLOY_CHECK_TRUE(write_shared(scene.definitions, id, why).empty() &&
                      has(why, "Glow holds something this program does not know"));
    const std::string before = write(scene);
    MALLOY_CHECK_TRUE(has(read_document("malloy_nodes 2\nend", scene),
                          "Line 1: these are not nodes that this program can read. They may be "
                          "from a newer one.") &&
                      write(scene) == before);

    // A wire from the fog to an input that is gone is a leftover, and stops nothing.
    std::string ring;
    Allowed none;
    Document old = domino_node(TestIds{}, ring);
    must(remove_node(old, "", 4));
    old.graph.nodes[4] = {4, Kind::Grey, "Fog", 0, 0, {}, {}, {}, {}, "Fog 1"};
    old.graph.links.push_back({4, 1, 10, 1});
    MALLOY_CHECK_TRUE(has(build(old, rigid()).error, "Fog: "));
    must(remove_port(old, ring, 1, none));
    NODES_CHECK(build(old, rigid()).items.size() == 4, build(old, rigid()).error);

    // A definition that is not there at all: the rest opens, and it is named when needed.
    Document missing;
    must(read_document("malloy_nodes 1\ngraph\n  last 2\n  node 1 Mine 1 \"Lost\" 0 0 is \"" +
                           id + "\"\n  node 2 Put 1 \"Put\" 0 0\n  link 1:1 2:1\nend",
                       missing));
    MALLOY_CHECK_TRUE(build(missing, rigid()).error ==
                      "Lost: What this node does is not in the scene.");
    return 0;
}

int damage()
{
    const std::string head = "malloy_nodes 1\ngraph\n  last 3\n";
    int wrong = 0;
    const auto refused = [&](const std::string& lines, const std::string& why)
    {
        Document scene;
        const std::string error = read_document(head + lines + "end", scene);
        if (!has(error, why) || !scene.graph.nodes.empty())
        {
            std::cerr << lines << " -> " << error << '\n';
            ++wrong;
        }
    };
    const std::string two = "  node 1 Number 1 \"a\" 0 0\n  node 2 Box 1 \"b\" 0 0\n";
    refused("  node 1 Number 1 \"a\" 0 0\n  node 1 Box 1 \"b\" 0 0\n", "node numbers go up");
    refused("  node 4 Number 1 \"a\" 0 0\n", "node numbers go up");
    refused("  node 1 Number 1 \"a\" 0 0 set 9 1\n", "no such input");
    refused("  node 1 Number 1 \"a\" 0 nan\n", "not a number that fits");
    refused("  node 1 Number 1 \"a\" 0 1e400\n", "not a number that fits");
    refused("  node 1 Number 1 \"a 0 0\n", "never closed");
    refused("  node 1 Number 1 \"a\"  0 0\n", "something is missing");
    refused("  node 1 Number 1 \"a\xE2\x80\xAE\" 0 0\n", "does not show");
    refused("  node 1 Number 1 \"a\xFF\" 0 0\n", "not text");
    refused("  node 1 Number 1 \"a\" 0 0 is \"N m\"\n", "is written J here");
    refused("  node 1 Math 1 \"a\" 0 0 is \"xor\"\n", "does not know \"xor\"");
    refused("  node 1 Mine 1 \"a\" 0 0 is \"12\"\n", "the id of a definition is missing");
    refused(two + "  link 1:2 3:1\n", "a node that is not there");
    refused(two + "  link 1:1 2:1\n", "an input or output that is not there");
    refused(two + "  link 0:1 2:1\n", "a node that is not there");
    refused(two + "  link 1:2 2:1\n  link 1:2 2:1\n", "twice");
    refused(
        "  node 1 Math 1 \"a\" 0 0\n  node 2 Math 1 \"b\" 0 0\n  link 1:3 2:1\n  link 2:3 1:1\n",
        "round in a ring");
    refused("  junk\n", "does not belong here");
    refused(two + "  link 1:2 2:1\n  node 3 Box 1 \"c\" 0 0\n", "nodes come before wires");
    const std::string mine = "  node 1 Mine 1 \"a\" 0 0 is \"" + std::string(32, 'a') + "\"\n";
    refused(mine + "  inner 2 3\n  inner 1 4\n", "these go up");
    refused(mine + "  inner 2 3\n  inner 2 4\n", "these go up");
    refused(mine + "  inner 2/ 3\n", "numbers with / between them");
    refused(mine + "  inner 2 " + std::string(121, '3') + "\n", "numbers with / between them");
    refused("  node 1 Box 1 \"a\" 0 0\n  inner 1 2\n", "under a node that somebody made");
    MALLOY_CHECK_EQ(wrong, 0);
    Document scene;
    MALLOY_CHECK_TRUE(has(read_document(head, scene), "ends too early") &&
                      has(read_document(head + "end\nmore\n", scene), "more after the end"));
    Shared shared;
    const std::string a(32, 'a');
    const std::string b(32, 'b');
    const auto group =
        [](const std::string& id, const std::string& name, const std::string& inside)
    {
        return "definition " + id + " nodes 1\n  name \"" + name +
               "\"\n  about \"\"\n  by \"\"\n  out 1 things \"\" \"Out\"\n  last 1\n  node 1 "
               "Mine 1 \"x\" 0 0 is \"" +
               inside + "\"\n  link 1:1 0:1\nend\n";
    };
    NODES_CHECK(has(read_shared("malloy_node 1 " + a + "\n" + group(a, "Wheel", b) +
                                    group(b, "Car", a) + "end",
                                shared),
                    "Wheel is inside Car, which is inside Wheel."),
                read_shared("malloy_node 1 " + a + "\n" + group(a, "Wheel", b) +
                                group(b, "Car", a) + "end",
                            shared));
    NODES_CHECK(
        has(read_shared("malloy_node 1 " + a + "\n" + group(a, "Wheel", b) + "end", shared),
            "a node that Wheel uses is not in the file"),
        read_shared("malloy_node 1 " + a + "\n" + group(a, "Wheel", b) + "end", shared));
    NODES_CHECK(
        has(read_shared("malloy_node 1 " + a + "\n" + group(a, "A", b) + group(a, "A", b) + "end",
                        shared),
            "is here twice"),
        read_shared("malloy_node 1 " + a + "\n" + group(a, "A", b) + group(a, "A", b) + "end",
                    shared));
    NODES_CHECK(has(read_shared("malloy_node 1 " + b + "\nend", shared), "nothing else") &&
                    shared.definitions.empty(),
                read_shared("malloy_node 1 " + b + "\nend", shared));
    return 0;
}
} // namespace

int known_tests();
int random_tests();
int rebuild_tests();

int main()
{
    if (hashing() != 0 || building() != 0 || order() != 0 || grouping() != 0 || changing() != 0 ||
        limits() != 0 || only_what_is_needed() != 0 || idle_inputs() != 0 || work() != 0 ||
        numbers_by_chance() != 0 || ranges() != 0 || large_ones() != 0 || formulas() != 0 ||
        sharing() != 0 || unknown_kinds() != 0 || damage() != 0 || known_tests() != 0 ||
        random_tests() != 0 || rebuild_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_nodes_tests passed\n";
    return 0;
}
