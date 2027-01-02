#include <atomic>
#include <chrono>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <thread>

#include <malloy/scene/file.hpp>

#include "../test_check.hpp"
#include "runs.hpp"

// What hands did in a run, and what the nodes build over it afterwards.
using namespace node_tests;

namespace
{
Timeline beads() { return begun(scene::blank_scene(ScenarioType::Springs3D)); }

bool set(Timeline& run, const std::string& item, const char* field, Real value)
{
    return run.change(scene::Set{id_of(run, item), field, {value}}).empty();
}
bool join(Timeline& run, const std::string& item, const char* end, const std::string& to)
{
    return set(run, item, end, static_cast<Real>(id_of(run, to)));
}
bool again(Timeline& run, Id recipe, const Document& document)
{
    return edit(run, recipe, document) && build_into(run, recipe).ok();
}
// "2 3", what a spring joins, or "" when it is not there.
std::string ends(const Timeline& run, const std::string& item)
{
    if (id_of(run, item) == scene::no_id)
    {
        return {};
    }
    const auto at = [&](const char* end)
    { return run.origin(static_cast<Id>(value(run, item, end))).item; };
    return at("a") + ' ' + at("b");
}

// What a hand did to a spring is one thing for each value, and its ends are two of them.
int test_values_of_springs()
{
    Chain chain(5);
    chain.order({1, 2, 3, 4});
    Timeline run = beads();
    const Id recipe = put_recipe(run, chain.document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    const std::string first = chain.spring(1);

    // An end that a hand moved stays. When the bead there goes, the nodes have the end again,
    // and the other values stay as the hand set them.
    MALLOY_CHECK_TRUE(set(run, first, "stiffness", 777) && join(run, first, "b", "4"));
    MALLOY_CHECK_TRUE(run.change(scene::SetName{id_of(run, first), "Mine"}).empty());
    chain.order({1, 3, 2, 4});
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(run, first), std::string{"1 4"});
    chain.order({1, 2, 3});
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(run, first), std::string{"1 2"});
    MALLOY_CHECK_EQ(value(run, first, "stiffness"), 777.0);
    MALLOY_CHECK_EQ(run.label(id_of(run, first)), std::string{"Mine"});
    MALLOY_CHECK_EQ(counts(build_into(run, recipe).rebuilt), std::string{"+0 -0 ~0 =0"});
    // From then on the end is the nodes', and the stiffness is still the hand's.
    must(set_value(chain.document, "", chain.springs, 2, 50));
    chain.order({1, 5, 2, 3});
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(run, first), std::string{"1 5"});
    MALLOY_CHECK_TRUE(value(run, first, "stiffness") == 777.0 &&
                      value(run, chain.spring(2), "stiffness") == 50.0);

    // All of that is known as well where a run begins with it.
    MALLOY_CHECK_TRUE(join(run, first, "b", "3"));
    Timeline later = begun(run.now());
    chain.order({1, 2, 5, 3});
    MALLOY_CHECK_TRUE(again(later, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(later, first), std::string{"1 3"});
    MALLOY_CHECK_EQ(value(later, first, "stiffness"), 777.0);

    // The bead that it should join is out. So it is out too, and holds no other instead.
    MALLOY_CHECK_TRUE(run.remove(id_of(run, "5")).empty());
    chain.order({3, 1, 2, 5});
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(run, chain.spring(3)), std::string{"3 1"});
    MALLOY_CHECK_EQ(ends(run, chain.spring(2)), std::string{});
    MALLOY_CHECK_EQ(run.worlds().count(scene_tests::EntityKind::Spring), std::size_t{2});

    // A hand took a spring out, and afterwards a bead of it. It took the spring by itself.
    MALLOY_CHECK_TRUE(run.remove(id_of(run, chain.spring(1))).empty());
    MALLOY_CHECK_TRUE(run.remove(id_of(run, "2")).empty());
    chain.order({1, 3});
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    MALLOY_CHECK_EQ(ends(run, chain.spring(1)), std::string{});

    // That holds where a run begins without it too.
    Chain short_one(3);
    short_one.order({1, 2, 3});
    Timeline without = beads();
    const Id third = put_recipe(without, short_one.document);
    MALLOY_CHECK_TRUE(build_into(without, third).ok());
    MALLOY_CHECK_TRUE(without.remove(id_of(without, short_one.spring(1))).empty());
    without = begun(without.now());
    short_one.order({1, 3, 2});
    MALLOY_CHECK_TRUE(again(without, third, short_one.document));
    MALLOY_CHECK_EQ(ends(without, short_one.spring(1)), std::string{});

    // What the nodes took out takes along what a hand did to it.
    const std::string second_one = short_one.spring(3);
    MALLOY_CHECK_TRUE(set(without, second_one, "stiffness", 777));
    short_one.order({1, 2});
    MALLOY_CHECK_TRUE(again(without, third, short_one.document));
    short_one.order({1, 3, 2});
    MALLOY_CHECK_TRUE(again(without, third, short_one.document));
    must(set_value(short_one.document, "", short_one.springs, 2, 30));
    MALLOY_CHECK_TRUE(again(without, third, short_one.document));
    MALLOY_CHECK_EQ(value(without, second_one, "stiffness"), 30.0);

    // A hand moves the one end to where the nodes then put the other, and the bead there was
    // goes: the nodes have both ends.
    Chain both(3);
    both.order({1, 2, 3});
    Timeline crossed = beads();
    const Id fourth = put_recipe(crossed, both.document);
    MALLOY_CHECK_TRUE(build_into(crossed, fourth).ok());
    MALLOY_CHECK_TRUE(join(crossed, both.spring(1), "a", "3"));
    both.order({1, 3});
    MALLOY_CHECK_TRUE(again(crossed, fourth, both.document));
    MALLOY_CHECK_EQ(ends(crossed, both.spring(1)), std::string{"1 3"});

    // One that went with its bead comes back between others, also in a run that begins so.
    Chain other(4);
    other.order({1, 2, 3});
    Timeline plain = beads();
    const Id second = put_recipe(plain, other.document);
    MALLOY_CHECK_TRUE(build_into(plain, second).ok());
    MALLOY_CHECK_TRUE(plain.remove(id_of(plain, "2")).empty());
    Timeline anew = begun(plain.now());
    other.order({1, 3});
    MALLOY_CHECK_TRUE(again(plain, second, other.document) &&
                      again(anew, second, other.document));
    MALLOY_CHECK_TRUE(ends(plain, other.spring(1)) == "1 3" &&
                      ends(anew, other.spring(1)) == "1 3");
    return 0;
}

// The world looks at every change by itself. What it takes at once it takes as an edit too.
int test_ways_there()
{
    // Lighter beads on softer springs, and back.
    Chain chain(6);
    chain.order({1, 2, 3, 4, 5, 6});
    const auto weigh = [&](Real mass, Real stiffness)
    {
        for (int i = 1; i <= 6; ++i)
        {
            must(set_value(chain.document, "", i, 1, mass));
        }
        must(set_value(chain.document, "", chain.springs, 2, stiffness));
    };
    weigh(1, 10000);
    Timeline run = beads();
    const Id recipe = put_recipe(run, chain.document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    weigh(0.005, 50);
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    weigh(1, 10000);
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    NODES_CHECK(differs(run, recipe, chain.document).empty(),
                differs(run, recipe, chain.document));

    // As stiff as the world just takes them, in many orders.
    const auto fits = [&]
    {
        Timeline fresh = beads();
        return build_into(fresh, put_recipe(fresh, chain.document)).ok();
    };
    Real stiff = 10000;
    Real too_stiff = 1e12;
    for (int i = 0; i < 40; ++i)
    {
        const Real between = std::sqrt(stiff * too_stiff);
        weigh(1, between);
        (fits() ? stiff : too_stiff) = between;
    }
    MALLOY_CHECK_TRUE(too_stiff < 1e12);
    weigh(1, stiff);
    MALLOY_CHECK_TRUE(again(run, recipe, chain.document));
    std::mt19937_64 random{5};
    std::vector<int> order{1, 2, 3, 4, 5, 6};
    for (int i = 0; i < 100; ++i)
    {
        std::ranges::shuffle(order, random);
        chain.order(order);
        MALLOY_CHECK_TRUE(edit(run, recipe, chain.document));
        const BuiltInto made = build_into(run, recipe);
        NODES_CHECK(made.ok() || !fits(), describe(made.problems.front()));
    }

    // 500 boxes in a row, and then as many in a field: never a thousand at once.
    Document boxes;
    const int box = make(boxes, Kind::Box, {});
    const int line = make(boxes, Kind::Line, {{2, 500}, {3, 2}}, {{box, 8, 1}});
    const int grid = make(boxes, Kind::Grid, {{2, 25}, {3, 20}, {5, 2}, {6, 2}}, {{box, 8, 1}});
    const int put = make(boxes, Kind::Put, {}, {{line, 7, 1}});
    Timeline field = begun(rigid());
    const Id second = put_recipe(field, boxes);
    MALLOY_CHECK_TRUE(build_into(field, second).ok());
    must(remove_node(boxes, "", line));
    wire(boxes, "", grid, 8, put, 1);
    MALLOY_CHECK_TRUE(edit(field, second, boxes));
    const BuiltInto made = build_into(field, second);
    NODES_CHECK(made.ok(), made.ok() ? "" : describe(made.problems.front()));
    MALLOY_CHECK_EQ(counts(made.rebuilt), std::string{"+500 -500 ~0 =0"});
    return 0;
}

int test_odd_ones()
{
    // A file that says that a bead is what the nodes call a spring.
    Chain chain(2);
    chain.order({1, 2});
    Timeline run = beads();
    const Id recipe = put_recipe(run, chain.document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    Scene wrong = run.now();
    std::erase_if(wrong.things,
                  [](const auto& thing) { return thing.object.kind == ObjectKind::Spring; });
    wrong.things[0].origin.item = chain.spring(1);
    Timeline damaged = begun(wrong);
    NODES_CHECK(build_into(damaged, recipe).ok(), "");
    MALLOY_CHECK_EQ(ends(damaged, chain.spring(1)), std::string{});

    // A file with two springs of one name. One of them is nobody's, and goes.
    Chain three(3);
    three.order({1, 2, 3});
    Timeline good = beads();
    const Id doubled = put_recipe(good, three.document);
    MALLOY_CHECK_TRUE(build_into(good, doubled).ok());
    Scene named = good.now();
    for (scene::Thing& thing : named.things)
    {
        if (thing.object.kind == ObjectKind::Spring)
        {
            thing.origin.item = three.spring(1);
        }
    }
    Timeline two = begun(named);
    for (const std::vector<int>& order : std::vector<std::vector<int>>{{1, 2}, {1}, {}})
    {
        three.order(order);
        MALLOY_CHECK_TRUE(again(two, doubled, three.document));
        MALLOY_CHECK_EQ(two.worlds().things().size(),
                        order.empty() ? std::size_t{0} : 2 * order.size() - 1);
    }

    // And one in which two things are called the same.
    Scene twice = run.now();
    twice.things[1].origin.item = "1";
    Timeline same = begun(twice);
    for (const std::vector<int>& order : std::vector<std::vector<int>>{{2, 1}, {1}, {}, {1, 2}})
    {
        chain.order(order);
        MALLOY_CHECK_TRUE(edit(same, recipe, chain.document));
        MALLOY_CHECK_TRUE(build_into(same, recipe).rebuilt.ok());
    }

    // Beside something far away, a move that a number can hold is still a move.
    Document far;
    make(far, Kind::World, {{1, 1}, {2, 4.5e12}});
    const int near = make(far, Kind::World, {{1, 1}, {2, 100}});
    make(far, Kind::Put, {}, {{1, 8, 1}, {near, 8, 1}});
    Timeline space = begun(scene::blank_scene(ScenarioType::NBody3D));
    const Id third = put_recipe(space, far);
    MALLOY_CHECK_TRUE(build_into(space, third).ok());
    must(set_value(far, "", near, 2, 104));
    MALLOY_CHECK_TRUE(again(space, third, far));
    MALLOY_CHECK_EQ(value(space, "2", "px"), 104.0);

    // A box whose moments a hand typed has no sides any more, and its mass can still change.
    Document one;
    const int box = make(one, Kind::Box, {});
    make(one, Kind::Put, {}, {{box, 8, 1}});
    Timeline typed = begun(rigid());
    const Id fourth = put_recipe(typed, one);
    MALLOY_CHECK_TRUE(build_into(typed, fourth).ok());
    Scene with_moments = typed.now();
    for (scene::Thing& thing : with_moments.things)
    {
        if (thing.origin.recipe == fourth)
        {
            thing.object = scene_tests::made(
                ObjectKind::RigidBody3,
                {{"mass", {1}}, {"px", {0, 0, 0.5}}, {"ix", {1, 1, 1}}, {"hx", {0.5, 0.5, 0.5}}});
        }
    }
    Timeline body = begun(with_moments);
    must(set_value(one, "", box, 1, 2));
    MALLOY_CHECK_TRUE(edit(body, fourth, one));
    const BuiltInto sides = build_into(body, fourth);
    NODES_CHECK(sides.ok(), sides.ok() ? "" : describe(sides.problems.front()));
    MALLOY_CHECK_EQ(counts(sides.rebuilt).substr(0, 5),
                    std::string{"+0 -0"}); // it is the same one

    // One that touches as a box and has moments of its own goes on as well, with new sides,
    // and is drawn as the model that it was drawn as.
    Scene with_model = with_moments;
    with_model.models.push_back(
        {++with_model.last_id, "Crate", "Crate.glb", std::string(64, 'a'), 1, 1.0, ""});
    const scene::Shown drawn{with_model.last_id, {2}, {0.1, 0, 0}, {}};
    for (scene::Thing& thing : with_model.things)
    {
        if (thing.origin.recipe == fourth)
        {
            thing.shown = drawn;
            thing.object = scene_tests::made(
                ObjectKind::Shape3,
                {{"mass", {1}}, {"px", {0, 0, 0.5}}, {"Ix", {1, 1, 1}}, {"hx", {0.5, 0.5, 0.5}}});
        }
    }
    Timeline shape = begun(with_model);
    MALLOY_CHECK_TRUE(edit(shape, fourth, one));
    MALLOY_CHECK_EQ(counts(build_into(shape, fourth).rebuilt).substr(0, 8),
                    std::string{"+0 -0 ~1"});
    MALLOY_CHECK_TRUE(value(shape, "1", "hx") == 1 && value(shape, "1", "Ix") == 1);
    MALLOY_CHECK_TRUE(shape.now().things.front().shown == drawn);

    // Its mass is a hand's where it is not what the nodes gave, and the moments stay.
    for (scene::Thing& thing : with_moments.things)
    {
        if (thing.origin.recipe == fourth)
        {
            malloy::scenario::values_of(thing.object, "mass")[0] = 5;
        }
    }
    must(set_value(one, "", box, 4, 2));
    Timeline heavy = begun(with_moments);
    MALLOY_CHECK_TRUE(again(heavy, fourth, one));
    MALLOY_CHECK_EQ(value(heavy, "1", "mass"), 5.0);
    with_moments.recipes.front().built = "damaged";
    Timeline unclear = begun(with_moments);
    MALLOY_CHECK_TRUE(edit(unclear, fourth, one));
    const BuiltInto left = build_into(unclear, fourth);
    MALLOY_CHECK_TRUE(left.ok() && left.rebuilt.unsure == 1);
    MALLOY_CHECK_TRUE(value(unclear, "1", "mass") == 5 && value(unclear, "1", "Ix") == 1);

    // A slope is the same slope however long a world keeps its normal.
    for (int degrees = 1; degrees < 89; ++degrees)
    {
        Document hill;
        const int ground = make(hill, Kind::Ground, {{2, degrees}});
        make(hill, Kind::Put, {}, {{ground, 3, 1}});
        Timeline first = begun(rigid());
        const Id fifth = put_recipe(first, hill);
        MALLOY_CHECK_TRUE(build_into(first, fifth).ok());
        Timeline second = begun(first.now());
        must(set_value(hill, "", ground, 2, degrees + 1));
        MALLOY_CHECK_TRUE(edit(second, fifth, hill));
        MALLOY_CHECK_EQ(counts(build_into(second, fifth).rebuilt), std::string{"+0 -0 ~1 =0"});
    }

    // Half a turn is the same half turn the other way, so a box that fell over stays there.
    Document fallen;
    const int crate = make(fallen, Kind::Box, {});
    const int turned = make(fallen, Kind::Move, {{5, 180}}, {{crate, 8, 1}});
    make(fallen, Kind::Put, {}, {{turned, 6, 1}});
    Timeline over = begun(rigid());
    const Id sixth = put_recipe(over, fallen);
    MALLOY_CHECK_TRUE(build_into(over, sixth).ok());
    must(set_value(fallen, "", turned, 5, -180));
    MALLOY_CHECK_TRUE(edit(over, sixth, fallen));
    MALLOY_CHECK_EQ(counts(build_into(over, sixth).rebuilt), std::string{"+0 -0 ~0 =0"});

    // A bead that is moved is the same bead, so no spring can join the two.
    Document loop;
    const int bead = make(loop, Kind::Bead, {});
    const int moved = make(loop, Kind::Move, {{2, 1}}, {{bead, 8, 1}});
    const int springs = make(loop, Kind::Springs, {}, {{bead, 8, 1}, {moved, 6, 1}});
    make(loop, Kind::Put, {}, {{springs, 5, 1}});
    NODES_CHECK(build(loop, beads().now()).error.find("would join it to itself") !=
                    std::string::npos,
                build(loop, beads().now()).error);

    // Any number of copies of nothing is nothing, and is done at once.
    Document nothing;
    const int grid = make(nothing, Kind::Grid, {{2, 10000}, {3, 10000}, {4, 10000}});
    make(nothing, Kind::Put, {}, {{grid, 8, 1}});
    const auto before = std::chrono::steady_clock::now();
    const Built empty = build(nothing, rigid());
    MALLOY_CHECK_TRUE(empty.ok() && empty.items.empty());
    MALLOY_CHECK_TRUE(std::chrono::steady_clock::now() - before < std::chrono::seconds{1});
    return 0;
}

// Hands and nodes take turns in a chain of beads, and now and then a run begins anew with what
// is there. Whatever they do, the world takes every build, and what a hand did stays.
int test_turns()
{
    std::mt19937_64 random{20270103};
    const auto below = [&](std::size_t n) { return static_cast<std::size_t>(random() % n); };
    std::size_t held = 0;
    std::size_t moved_ends = 0;
    for (int round = 0; round < 60; ++round)
    {
        Chain chain(6, round % 3 == 0 ? "closed" : "");
        std::vector<int> order{1, 2, 3, 4};
        chain.order(order);
        Timeline run = beads();
        const Id recipe = put_recipe(run, chain.document);
        MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
        std::map<std::pair<std::string, std::string>, Real> by_hand;      // item and field
        std::map<std::string, std::pair<std::string, std::string>> moved; // spring: end and bead
        std::set<std::string> taken;                                      // by itself
        std::set<std::string>
            both_ends;               // both otherwise than the nodes have them when a run began
        std::set<std::string> loose; // springs that went in a way where either is right
        for (int step = 0; step < 40; ++step)
        {
            const std::vector<scene::Thing> things = run.worlds().things();
            const scene::Thing* const thing =
                things.empty() ? nullptr : &things[below(things.size())];
            const std::string item = thing == nullptr ? "" : run.origin(thing->id).item;
            const bool spring = thing != nullptr && thing->object.kind == ObjectKind::Spring;
            const Real number = 1 + static_cast<Real>(below(9));
            const Real typed = number + 0.5; // which no node gives
            switch (thing == nullptr ? 9 : below(10))
            {
            case 0:
            case 1:
            {
                const char* const field =
                    spring ? (below(2) == 0 ? "stiffness" : "rest_length") : "mass";
                MALLOY_CHECK_TRUE(set(run, item, field, typed));
                by_hand[{item, field}] = typed;
                break;
            }
            case 2:
                if (spring)
                {
                    const std::string to = std::to_string(1 + below(6));
                    const char* const end = below(2) == 0 ? "a" : "b";
                    if (id_of(run, to) != scene::no_id && !moved.contains(item) &&
                        join(run, item, end, to))
                    {
                        moved[item] = {end, to};
                        ++moved_ends;
                    }
                }
                break;
            case 3:
                if (below(3) == 0)
                {
                    for (const scene::Change& change : run.worlds().removal(thing->id))
                    {
                        const std::string gone = run.origin(scene::subject(change)).item;
                        if (gone != item)
                        {
                            loose.insert(gone);
                        }
                    }
                    MALLOY_CHECK_TRUE(run.remove(thing->id).empty());
                    taken.insert(item);
                }
                break;
            case 4:
                must(set_value(chain.document, "", chain.springs, 2, 10 * number));
                break;
            case 5:
                must(set_value(chain.document, "", 1 + static_cast<int>(below(6)), 1, number));
                break;
            case 6:
                if (below(3) == 0)
                {
                    run = begun(run.now());
                    for (std::size_t i = 0; i < order.size(); ++i)
                    {
                        const std::string name = chain.spring(order[i]);
                        const std::string is = ends(run, name);
                        if (!is.empty() && is.substr(0, 1) != std::to_string(order[i]) &&
                            is.substr(2) != std::to_string(order[(i + 1) % order.size()]))
                        {
                            both_ends.insert(name);
                        }
                    }
                    // And an end that is where the nodes have it is theirs.
                    std::erase_if(
                        moved,
                        [&](const auto& each)
                        {
                            const auto at = std::ranges::find(
                                order, std::stoi(each.first.substr(each.first.find('#') + 1)));
                            if (at == order.end())
                            {
                                return true;
                            }
                            const std::string a = std::to_string(*at);
                            const std::string b =
                                std::to_string(at + 1 == order.end() ? order.front() : *(at + 1));
                            const std::string is = ends(run, each.first);
                            return is == a + ' ' + b || is == b + ' ' + a;
                        });
                    // Only what the last build gave is known to be out.
                    std::erase_if(taken,
                                  [&](const std::string& name)
                                  {
                                      const int at = std::stoi(name.substr(name.find('#') + 1));
                                      return std::ranges::find(order, at) == order.end() ||
                                             name.find('#') != std::string::npos;
                                  });
                    for (const int i : order)
                    {
                        loose.insert(chain.spring(i));
                    }
                }
                break;
            default:
            {
                std::vector<int> all{1, 2, 3, 4, 5, 6};
                std::ranges::shuffle(all, random);
                all.resize(below(7));
                order = all;
                chain.order(order);
            }
            }
            // What is gone takes along what a hand did to it.
            const auto forget = [&]
            {
                std::erase_if(by_hand, [&](const auto& each)
                              { return id_of(run, each.first.first) == scene::no_id; });
            };
            forget();
            MALLOY_CHECK_TRUE(edit(run, recipe, chain.document));
            const BuiltInto made = build_into(run, recipe);
            NODES_CHECK(made.ok(), made.ok() ? "" : describe(made.problems.front()));

            const std::string where =
                " in round " + std::to_string(round) + ", step " + std::to_string(step);
            forget();
            for (const auto& [what, is] : by_hand)
            {
                NODES_CHECK(value(run, what.first, what.second.c_str()) == is,
                            what.first + ' ' + what.second + where);
                ++held;
            }
            for (const std::string& name : taken)
            {
                NODES_CHECK(id_of(run, name) == scene::no_id, name + " is back" + where);
            }
            const bool closed =
                chain.document.graph.nodes.at(chain.springs).word == "closed" && order.size() > 2;
            for (std::size_t i = 0; i < order.size(); ++i)
            {
                const std::string name = chain.spring(order[i]);
                const std::string a = std::to_string(order[i]);
                if (!taken.contains(a))
                {
                    NODES_CHECK(id_of(run, a) != scene::no_id, a + " is not there" + where);
                }
                if (i + 1 == order.size() && !closed)
                {
                    NODES_CHECK(ends(run, name).empty(),
                                name + " joins " + ends(run, name) + where);
                    continue;
                }
                const std::string b = std::to_string(order[(i + 1) % order.size()]);
                const std::string is = ends(run, name);
                const bool both = id_of(run, a) != scene::no_id && id_of(run, b) != scene::no_id;
                if (const auto hand = moved.find(name); hand != moved.end() && !is.empty())
                {
                    const auto& [end, to] = hand->second;
                    if (id_of(run, to) != scene::no_id && to != a && to != b)
                    {
                        const std::string held_by =
                            value(run, name, end.c_str()) == static_cast<Real>(id_of(run, to))
                                ? to
                                : "";
                        NODES_CHECK(held_by == to || loose.contains(name),
                                    name + " let go of " + to + where);
                    }
                    continue;
                }
                if (!is.empty())
                {
                    NODES_CHECK(both_ends.contains(name) || is == a + ' ' + b ||
                                    is == b + ' ' + a,
                                name + " joins " + is + where);
                }
                else
                {
                    NODES_CHECK(!both || taken.contains(name) || loose.contains(name),
                                name + " is not there" + where);
                }
            }
            // Where that end came to be the nodes' again, no hand holds it any more.
            std::erase_if(moved,
                          [&](const auto& each)
                          {
                              const auto& [end, to] = each.second;
                              return id_of(run, each.first) == scene::no_id ||
                                     value(run, each.first, end.c_str()) !=
                                         static_cast<Real>(id_of(run, to));
                          });
            std::erase_if(both_ends, [&](const std::string& name)
                          { return id_of(run, name) == scene::no_id; });
            std::erase_if(loose, [&](const std::string& name)
                          { return id_of(run, name) != scene::no_id; });
        }
        const auto end = scene_tests::bits(run.worlds());
        while (run.can_undo())
        {
            run.undo();
        }
        while (run.can_redo())
        {
            run.redo();
        }
        MALLOY_CHECK_TRUE(scene_tests::bits(run.worlds()) == end);
    }
    NODES_CHECK(held > 1000 && moved_ends > 15,
                std::to_string(held) + ' ' + std::to_string(moved_ends));
    return 0;
}
} // namespace

int hands_tests()
{
    return test_values_of_springs() != 0 || test_ways_there() != 0 || test_odd_ones() != 0 ||
                   test_turns() != 0
               ? 1
               : 0;
}
