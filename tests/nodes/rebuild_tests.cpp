#include <algorithm>
#include <cctype>
#include <map>
#include <random>
#include <sstream>

#include <malloy/nodes/rebuild.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/try_many.hpp>

#include "../test_check.hpp"
#include "runs.hpp"

// Building in a run that goes on, and building again after the nodes have changed.
using namespace node_tests;
namespace
{
// Dominoes that stand on the floor of a rigid scene.
int test_in_a_run()
{
    Document document = plain_dominoes();
    must(set_value(document, "", 1, 1, 0.2)); // thick enough to stand where they are put
    Timeline run = begun(rigid());
    const std::vector<std::uint64_t> empty = scene_tests::bits(run.worlds());
    const Id recipe = put_recipe(run, document);
    const BuiltInto first = build_into(run, recipe);
    NODES_CHECK(first.ok() && counts(first.rebuilt) == "+4 -0 ~0 =0", counts(first.rebuilt));
    NODES_CHECK(differs(run, recipe, document).empty(), differs(run, recipe, document));
    MALLOY_CHECK_EQ(run.recipe(recipe)->built, write(document));
    MALLOY_CHECK_TRUE(run.origin(id_of(run, "8#3:7")) == (scene::Origin{recipe, "8#3:7"}));
    MALLOY_CHECK_EQ(run.label(id_of(run, "8#3:7")), std::string{"Domino 3"});

    // Somebody kicks one. A second later the nodes say that all weigh 3 kg, and the one that
    // moves goes on from where it is.
    const Id kicked = id_of(run, "8#1:7");
    MALLOY_CHECK_TRUE(run.change(scene::Push{kicked, {1.5, 0, 0}, {}}).empty());
    run.go_to(60);
    const std::vector<scene::Thing> before = run.worlds().things();
    const std::vector<std::uint64_t> moment = scene_tests::bits(run.worlds());
    must(set_value(document, "", 3, 1, 3));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    const BuiltInto heavier = build_into(run, recipe);
    NODES_CHECK(heavier.ok() && counts(heavier.rebuilt) == "+0 -0 ~4 =0",
                counts(heavier.rebuilt));
    MALLOY_CHECK_EQ(heavier.rebuilt.changes.size(), std::size_t{5}); // and the Build
    const std::vector<scene::Thing> after = run.worlds().things();
    MALLOY_CHECK_EQ(after.size(), before.size());
    MALLOY_CHECK_TRUE(run.tick() == 60 && value(run, "8#1:7", "mass") == 3);
    MALLOY_CHECK_TRUE(std::abs(value(run, "8#1:7", "px") - 2) > 1e-3); // it did move
    for (std::size_t i = 0; i < after.size(); ++i)
    {
        for (const char* const field : {"px", "vx", "wx"})
        {
            const auto was = malloy::scenario::values_of(before[i].object, field);
            const auto is = malloy::scenario::values_of(after[i].object, field);
            MALLOY_CHECK_TRUE(std::ranges::equal(was, is) && before[i].id == after[i].id);
        }
    }
    run.go_to(120);
    const std::vector<std::uint64_t> end = scene_tests::bits(run.worlds());

    // One step back takes the whole build back, and the nodes stay as they were typed. Then it
    // is the edit's turn.
    run.undo();
    MALLOY_CHECK_TRUE(run.tick() == 60 && scene_tests::bits(run.worlds()) == moment);
    MALLOY_CHECK_TRUE(run.recipe(recipe)->text == write(document));
    MALLOY_CHECK_TRUE(run.recipe(recipe)->built != write(document));
    run.redo();
    run.go_to(120);
    MALLOY_CHECK_TRUE(scene_tests::bits(run.worlds()) == end);

    // Saved and opened it is the same run, and its nodes can still be built again.
    std::istringstream file(scene::write_scene(scene::SceneFile{run.record(), 0, {}, {}}));
    scene::OpenedScene opened = scene::open_scene(file);
    NODES_CHECK(opened.run.has_value(), opened.errors.front());
    opened.run->go_to(120);
    MALLOY_CHECK_TRUE(scene_tests::bits(opened.run->worlds()) == end);
    must(set_value(document, "", 3, 1, 4));
    MALLOY_CHECK_TRUE(edit(*opened.run, recipe, document));
    const BuiltInto again = build_into(*opened.run, recipe);
    NODES_CHECK(again.ok() && counts(again.rebuilt) == "+0 -0 ~4 =0", counts(again.rebuilt));

    while (run.can_undo())
    {
        run.undo();
    }
    MALLOY_CHECK_TRUE(run.recipes().empty() && scene_tests::bits(run.worlds()) == empty);
    return 0;
}

int test_hands()
{
    Document document = plain_dominoes();
    Timeline run = begun(rigid());
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    const Id light = id_of(run, "8#1:7");
    const Id named = id_of(run, "8#2:7");
    const Id gone = id_of(run, "8#3:7");
    MALLOY_CHECK_TRUE(run.change(scene::Set{light, "mass", {0.25}}).empty());
    MALLOY_CHECK_TRUE(run.change(scene::Set{light, "turn", {1, 0, 0, 0.1}}).empty());
    MALLOY_CHECK_TRUE(run.change(scene::SetName{named, "The red one"}).empty());
    MALLOY_CHECK_TRUE(run.remove(gone).empty());
    Id mine = scene::no_id;
    MALLOY_CHECK_TRUE(
        run.add(scene_tests::made(ObjectKind::Box3,
                                  {{"mass", {1}}, {"hx", {1, 1, 1}}, {"px", {9, 9, 9}}}),
                "Mine", &mine)
            .empty());

    // Heavier, higher, and called something else. What hands did stays.
    must(set_value(document, "", 3, 1, 5));
    must(set_value(document, "", 4, 1, 0.7));
    must(rename_node(document, "", 7, "Stone"));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    const BuiltInto built = build_into(run, recipe);
    // Kept: a mass, a name, and the one that is out.
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+0 -0 ~3 =3", counts(built.rebuilt));
    MALLOY_CHECK_TRUE(value(run, "8#1:7", "mass") == 0.25 && value(run, "8#2:7", "mass") == 5);
    MALLOY_CHECK_TRUE(value(run, "8#1:7", "hx") == 0.125 && value(run, "8#4:7", "px", 2) == 0.35);
    MALLOY_CHECK_NEAR(value(run, "8#1:7", "angle"), 0.1, 1e-15);
    MALLOY_CHECK_EQ(run.label(light), std::string{"Stone 1"});
    MALLOY_CHECK_EQ(run.label(named), std::string{"The red one"});
    MALLOY_CHECK_TRUE(id_of(run, "8#3:7") == scene::no_id && run.label(mine) == "Mine");
    // Nothing new: nothing but the Build, and the run has the same bits.
    const auto bits = scene_tests::bits(run.worlds());
    const BuiltInto same = build_into(run, recipe);
    MALLOY_CHECK_TRUE(same.ok() && same.rebuilt.changes.size() == 1 &&
                      scene_tests::bits(run.worlds()) == bits);

    // Once what a hand did is undone, the nodes have their say again.
    Timeline other = begun(rigid());
    Document plain = plain_dominoes();
    const Id second = put_recipe(other, plain);
    MALLOY_CHECK_TRUE(build_into(other, second).ok());
    MALLOY_CHECK_TRUE(other.change(scene::Set{id_of(other, "8#1:7"), "mass", {9}}).empty());
    other.undo();
    must(set_value(plain, "", 3, 1, 5));
    MALLOY_CHECK_TRUE(edit(other, second, plain) && build_into(other, second).ok());
    MALLOY_CHECK_EQ(value(other, "8#1:7", "mass"), 5.0);
    // And a hand that set it on the way later than now, after going back, does not count yet.
    other.go_to(50);
    MALLOY_CHECK_TRUE(other.change(scene::Set{id_of(other, "8#1:7"), "mass", {9}}).empty());
    other.go_to(20);
    must(set_value(plain, "", 3, 1, 6));
    MALLOY_CHECK_TRUE(edit(other, second, plain) && build_into(other, second).ok());
    MALLOY_CHECK_EQ(value(other, "8#1:7", "mass"), 6.0);
    // Two recipes leave each other's things alone.
    const Id third = put_recipe(other, plain);
    MALLOY_CHECK_EQ(counts(build_into(other, third).rebuilt), std::string{"+4 -0 ~0 =0"});
    must(set_value(plain, "", 5, 1, 3));
    MALLOY_CHECK_TRUE(edit(other, third, plain));
    MALLOY_CHECK_EQ(build_into(other, third).rebuilt.removed, std::size_t{1});
    MALLOY_CHECK_EQ(other.worlds().count(scene_tests::EntityKind::Body), std::size_t{7});
    return 0;
}

// More, fewer, and nodes put into a group in between, which changes nothing in the world.
int test_counts_and_groups()
{
    Document document = plain_dominoes();
    Timeline run = begun(rigid());
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    run.go_to(10);
    const Id first = id_of(run, "8#1:7");
    const auto bits = scene_tests::bits(run.worlds());
    const TestIds ids{};
    MALLOY_CHECK_TRUE(
        make_from(document, "", {1, 2, 3, 7, 8}, "Ring", rigid(), {}, ids).error.empty());
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    BuiltInto built = build_into(run, recipe);
    NODES_CHECK(built.ok() && built.rebuilt.changes.size() == 1, counts(built.rebuilt));
    MALLOY_CHECK_TRUE(scene_tests::bits(run.worlds()) == bits);

    must(set_value(document, "", 5, 1, 6)); // it is at a new place, but for the first
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    built = build_into(run, recipe);
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+2 -0 ~3 =0", counts(built.rebuilt));
    MALLOY_CHECK_TRUE(id_of(run, "8#1:7") == first);
    MALLOY_CHECK_TRUE(open_up(document, "", 10).error.empty());
    must(set_value(document, "", 5, 1, 3));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    built = build_into(run, recipe);
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+0 -3 ~2 =0", counts(built.rebuilt));
    MALLOY_CHECK_TRUE(id_of(run, "8#1:7") == first);

    // An empty text takes all of it out.
    scene::Recipe none = *run.recipe(recipe);
    none.text.clear();
    MALLOY_CHECK_TRUE(run.set_recipe(none).empty());
    MALLOY_CHECK_EQ(counts(build_into(run, recipe).rebuilt), std::string{"+0 -3 ~0 =0"});
    MALLOY_CHECK_EQ(run.worlds().count(scene_tests::EntityKind::Body), std::size_t{0});
    return 0;
}

int test_springs()
{
    Document document;
    const int bead = make(document, Kind::Bead, {});
    const int line = make(document, Kind::Line, {{2, 4}}, {{bead, 8, 1}});
    const int joined = make(document, Kind::Springs, {}, {{line, 7, 1}}, "closed");
    make(document, Kind::Put, {}, {{joined, 5, 1}});
    Timeline run = begun(scene::blank_scene(ScenarioType::Springs3D));
    const Id recipe = put_recipe(run, document);
    BuiltInto built = build_into(run, recipe);
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+8 -0 ~0 =0", counts(built.rebuilt));
    NODES_CHECK(differs(run, recipe, document).empty(), differs(run, recipe, document));
    run.go_to(20);

    // Two more beads: the spring that closed the loop goes to the fifth now, with its length,
    // and the two that are new close it.
    must(set_value(document, "", line, 2, 6));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    built = build_into(run, recipe);
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+4 -0 ~1 =0", counts(built.rebuilt));
    MALLOY_CHECK_EQ(value(run, "3#2#4:1", "b"), static_cast<Real>(id_of(run, "2#5:1")));
    MALLOY_CHECK_EQ(value(run, "3#2#6:1", "b"), static_cast<Real>(id_of(run, "2#1:1")));
    MALLOY_CHECK_EQ(value(run, "3#2#4:1", "rest_length"), 1.0);

    // A spring of somebody's own holds a bead that goes, so it goes with it.
    Id own = scene::no_id;
    MALLOY_CHECK_TRUE(
        run.add(scene_tests::made(ObjectKind::Spring,
                                  {{"a", {static_cast<double>(id_of(run, "2#1:1"))}},
                                   {"b", {static_cast<double>(id_of(run, "2#6:1"))}},
                                   {"rest_length", {1}},
                                   {"stiffness", {5}}}),
                "Own", &own)
            .empty());
    // And a bead that somebody took out stays out, with the springs it had.
    MALLOY_CHECK_TRUE(run.remove(id_of(run, "2#2:1")).empty());
    must(set_value(document, "", line, 2, 5));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    built = build_into(run, recipe);
    NODES_CHECK(built.ok() && counts(built.rebuilt) == "+0 -3 ~1 =3", counts(built.rebuilt));
    MALLOY_CHECK_TRUE(run.worlds().seat(own) == std::nullopt);
    MALLOY_CHECK_TRUE(id_of(run, "2#2:1") == scene::no_id &&
                      id_of(run, "3#2#1:1") == scene::no_id);
    run.go_to(40);
    // Everything out at once, beads and springs.
    must(remove_node(document, "", 4));
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    built = build_into(run, recipe);
    NODES_CHECK(built.ok() && run.worlds().things().empty(), counts(built.rebuilt));
    return 0;
}

// A chain of beads that each have a node of their own, so that one can go, come in or change
// places. What a hand did to a spring stays with the bead it begins at.
int test_chains()
{
    const auto chain = [](const std::vector<int>& order, Document& document)
    {
        document.graph.links.clear();
        for (const int bead : order)
        {
            document.graph.links.push_back({bead, 8, 6, 1});
        }
        document.graph.links.push_back({6, 5, 7, 1});
        tidy(document.graph);
    };
    Document document;
    for (int i = 1; i <= 5; ++i)
    {
        make(document, Kind::Bead, {{2, i}, {3, i * i}});
    }
    make(document, Kind::Springs, {});
    node(document, "", Kind::Put);
    chain({1, 2, 3, 4}, document);
    Timeline run = begun(scene::blank_scene(ScenarioType::Springs3D));
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(run.change(scene::Set{id_of(run, "6#1"), "stiffness", {777}}).empty());
    bool hand = true;
    // A bead in front, two that change places, one in between, and one that goes.
    for (const std::vector<int>& order : std::vector<std::vector<int>>{{5, 1, 2, 3, 4},
                                                                       {5, 2, 1, 3, 4},
                                                                       {2, 5, 4, 1, 3},
                                                                       {1, 2, 3, 4},
                                                                       {4, 3, 2, 1, 5},
                                                                       {1, 3, 4},
                                                                       {4, 1, 2}})
    {
        chain(order, document);
        MALLOY_CHECK_TRUE(edit(run, recipe, document));
        const BuiltInto built = build_into(run, recipe);
        NODES_CHECK(built.ok(), built.ok() ? "" : describe(built.problems.front()));
        hand = hand && id_of(run, "6#1") != scene::no_id; // what goes takes that with it
        for (std::size_t i = 0; i + 1 < order.size(); ++i)
        {
            const std::string item = "6#" + std::to_string(order[i]);
            MALLOY_CHECK_EQ(value(run, item, "a"),
                            static_cast<Real>(id_of(run, std::to_string(order[i]))));
            MALLOY_CHECK_EQ(value(run, item, "b"),
                            static_cast<Real>(id_of(run, std::to_string(order[i + 1]))));
            MALLOY_CHECK_EQ(value(run, item, "stiffness"), order[i] == 1 && hand ? 777.0 : 100.0);
        }
    }
    // Somebody takes a bead out, and its springs go along. Then its node goes as well, and the
    // two beside it are joined.
    chain({1, 2, 3, 4}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(run.remove(id_of(run, "2")).empty());
    MALLOY_CHECK_TRUE(run.worlds().count(scene_tests::EntityKind::Spring) == 1);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(run.worlds().count(scene_tests::EntityKind::Spring) == 1);
    chain({1, 3, 4}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    NODES_CHECK(differs(run, recipe, document).empty(), differs(run, recipe, document));
    // A hand moves an end to a bead that goes: then the spring is back where the nodes have it.
    Document other;
    for (int i = 1; i <= 5; ++i)
    {
        make(other, Kind::Bead, {{2, i}, {3, i * i}});
    }
    make(other, Kind::Springs, {});
    make(other, Kind::Put, {}, {{5, 8, 1}});
    const auto loose = [&](const std::vector<int>& order)
    {
        chain(order, other);
        other.graph.links.push_back({5, 8, 7, 1});
        tidy(other.graph);
    };
    loose({1, 2, 3});
    Timeline moved = begun(scene::blank_scene(ScenarioType::Springs3D));
    const Id third = put_recipe(moved, other);
    MALLOY_CHECK_TRUE(build_into(moved, third).ok());
    MALLOY_CHECK_TRUE(
        moved.change(scene::Set{id_of(moved, "6#1"), "b", {static_cast<Real>(id_of(moved, "5"))}})
            .empty());
    chain({1, 2, 3}, other);
    MALLOY_CHECK_TRUE(edit(moved, third, other));
    const BuiltInto without = build_into(moved, third);
    NODES_CHECK(without.ok(), without.ok() ? "" : describe(without.problems.front()));
    MALLOY_CHECK_TRUE(id_of(moved, "5") == scene::no_id);
    NODES_CHECK(differs(moved, third, other).empty(), differs(moved, third, other));

    // One that went with a bead of other nodes is back where these have it.
    Document others;
    make(others, Kind::Bead, {{2, 50}});
    make(others, Kind::Put, {}, {{1, 8, 1}});
    chain({1, 2, 3}, other);
    other.graph.links.push_back({5, 8, 7, 1});
    tidy(other.graph);
    Timeline two = begun(scene::blank_scene(ScenarioType::Springs3D));
    const Id ours = put_recipe(two, other);
    const Id theirs = put_recipe(two, others);
    MALLOY_CHECK_TRUE(build_into(two, ours).ok() && build_into(two, theirs).ok());
    Id far = scene::no_id;
    for (const scene::Thing& thing : two.worlds().things())
    {
        far = two.origin(thing.id).recipe == theirs ? thing.id : far;
    }
    MALLOY_CHECK_TRUE(
        two.change(scene::Set{id_of(two, "6#1"), "b", {static_cast<Real>(far)}}).empty());
    must(remove_node(others, "", 1));
    MALLOY_CHECK_TRUE(edit(two, theirs, others) && build_into(two, theirs).ok());
    MALLOY_CHECK_TRUE(two.worlds().count(scene_tests::EntityKind::Spring) == 1);
    MALLOY_CHECK_EQ(counts(build_into(two, ours).rebuilt), std::string{"+1 -0 ~0 =0"});

    // A spring that a hand took out, with both its beads there, stays out.
    MALLOY_CHECK_TRUE(run.remove(id_of(run, "6#1")).empty());
    chain({1, 4, 3}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(id_of(run, "6#1") == scene::no_id);
    // An end that a hand moved to where the nodes would put the other one.
    chain({4, 3}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    make(document, Kind::Bead, {{2, 9}});
    chain({4, 3, 8}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(
        run.change(scene::Set{id_of(run, "6#4"), "a", {static_cast<Real>(id_of(run, "8"))}})
            .empty());
    chain({4, 8, 3}, document);
    MALLOY_CHECK_TRUE(edit(run, recipe, document) && build_into(run, recipe).ok());
    return 0;
}

// What the nodes gave the last time is known from the run: a setting that changed since then, a
// script that may not run here, and a row that got a second layer are no trouble.
int test_what_was_given()
{
    Scene space = scene::blank_scene(ScenarioType::NBody3D);
    space.science.settings.nbody_settings.g = 1;
    Document document;
    const int star = make(document, Kind::World, {{1, 100}});
    const int rock = make(document, Kind::World, {});
    const int orbit = make(document, Kind::Orbit, {}, {{rock, 8, 1}, {star, 8, 2}});
    make(document, Kind::Put, {}, {{star, 8, 1}, {orbit, 9, 1}});
    Timeline run = begun(space);
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    MALLOY_CHECK_TRUE(run.change(scene::SetSetting{run.start().science.id, "g", {4}}).empty());
    MALLOY_CHECK_EQ(counts(build_into(run, recipe).rebuilt), std::string{"+0 -0 ~1 =0"});
    MALLOY_CHECK_NEAR(value(run, "2", "vx", 1), std::sqrt(4 * 101.0), 1e-12);
    MALLOY_CHECK_TRUE(run.change(scene::SetSetting{run.start().science.id, "g", {0}}).empty());
    MALLOY_CHECK_TRUE(edit(run, recipe, Document{}));
    MALLOY_CHECK_EQ(counts(build_into(run, recipe).rebuilt), std::string{"+0 -2 ~0 =0"});

    // A grid gets a second layer, and what hands did to the first stays.
    Document blocks;
    const int box = make(blocks, Kind::Box, {});
    const int grid = make(blocks, Kind::Grid, {{2, 2}, {3, 1}, {5, 2}, {7, 2}}, {{box, 8, 1}});
    make(blocks, Kind::Put, {}, {{grid, 8, 1}});
    Timeline site = begun(rigid());
    const Id second = put_recipe(site, blocks);
    MALLOY_CHECK_TRUE(build_into(site, second).ok());
    MALLOY_CHECK_TRUE(site.change(scene::Set{id_of(site, "2#1,1,1:1"), "mass", {42}}).empty());
    MALLOY_CHECK_TRUE(site.remove(id_of(site, "2#2,1,1:1")).empty());
    must(set_value(blocks, "", grid, 4, 2));
    MALLOY_CHECK_TRUE(edit(site, second, blocks));
    MALLOY_CHECK_EQ(counts(build_into(site, second).rebuilt), std::string{"+2 -0 ~1 =1"});
    MALLOY_CHECK_EQ(value(site, "2#1,1,1:1", "mass"), 42.0);

    // Begun again from this moment, hands are still known by what they left, and a thing that
    // rolled away stays where it is.
    site.go_to(30);
    Timeline later = begun(site.now());
    MALLOY_CHECK_EQ(counts(build_into(later, second).rebuilt), std::string{"+0 -0 ~0 =1"});
    must(set_value(blocks, "", box, 4, 7));
    MALLOY_CHECK_TRUE(edit(later, second, blocks));
    const Real height = value(later, "2#1,1,2:1", "px", 2);
    MALLOY_CHECK_EQ(counts(build_into(later, second).rebuilt), std::string{"+0 -0 ~2 =2"});
    MALLOY_CHECK_EQ(value(later, "2#1,1,1:1", "mass"), 42.0);
    MALLOY_CHECK_TRUE(value(later, "2#1,1,2:1", "mass") == 7 &&
                      value(later, "2#1,1,2:1", "px", 2) == height);

    // What moved by itself goes where the nodes put it once they put it elsewhere, and a small
    // change is a change.
    must(set_value(blocks, "", box, 5, 3));
    must(set_value(blocks, "", box, 4, 7.0001));
    MALLOY_CHECK_TRUE(edit(later, second, blocks) && build_into(later, second).ok());
    MALLOY_CHECK_TRUE(value(later, "2#1,1,2:1", "px") == 2 &&
                      value(later, "2#1,1,2:1", "mass") == 7.0001);
    // A name that a hand gave is known by itself as well when a run begins with it.
    MALLOY_CHECK_TRUE(later.change(scene::SetName{id_of(later, "2#1,1,2:1"), "Mine"}).empty());
    Timeline named = begun(later.now());
    must(rename_node(blocks, "", box, "Crate"));
    MALLOY_CHECK_TRUE(edit(named, second, blocks) && build_into(named, second).ok());
    MALLOY_CHECK_EQ(named.label(id_of(named, "2#1,1,2:1")), std::string{"Mine"});
    MALLOY_CHECK_EQ(named.label(id_of(named, "2#1,1,1:1")), std::string{"Crate 1,1,1"});

    // Last digits that another computer rounds in another way are no change.
    Document ring = plain_dominoes(0.5, 7);
    Timeline here = begun(rigid());
    const Id third = put_recipe(here, ring);
    MALLOY_CHECK_TRUE(build_into(here, third).ok());
    std::string file = scene::write_scene(scene::SceneFile{here.record(), 0, {}, {}});
    int nudged = 0;
    for (std::size_t at = file.find(" from "); at != std::string::npos;
         at = file.find(" from ", at + 1))
    {
        const std::size_t line = file.rfind('\n', at);
        for (std::size_t i = line; i < at; ++i) // the 14th digit of every long number
        {
            std::size_t digits = 0;
            while (i + digits < at &&
                   (std::isdigit(static_cast<unsigned char>(file[i + digits])) != 0 ||
                    file[i + digits] == '.'))
            {
                ++digits;
            }
            if (digits > 16)
            {
                char& digit = file[i + 15];
                digit = digit == '5' ? '6' : '5';
                ++nudged;
            }
            i += digits;
        }
    }
    std::istringstream text(file);
    scene::OpenedScene opened = scene::open_scene(text);
    NODES_CHECK(opened.run.has_value() && nudged > 10,
                opened.errors.empty() ? "" : opened.errors.front());
    opened.run->go_to(0);
    MALLOY_CHECK_EQ(counts(build_into(*opened.run, third).rebuilt), std::string{"+0 -0 ~0 =0"});
    // So is a rounding where a thing should be at zero. It is small beside where the others are.
    Document middle;
    make(middle, Kind::Ball, {{1, 0.5}, {5, -0.5}});
    make(middle, Kind::Ring, {{2, 2}, {3, 1}}, {{1, 6, 1}});
    make(middle, Kind::Move, {{2, 1}}, {{2, 4, 1}});
    make(middle, Kind::Put, {}, {{3, 6, 1}});
    Timeline exact = begun(rigid());
    const Id fourth = put_recipe(exact, middle);
    MALLOY_CHECK_TRUE(build_into(exact, fourth).ok());
    file = scene::write_scene(scene::SceneFile{exact.record(), 0, {}, {}});
    const std::size_t power = file.find("e-1"); // another system may have come out at 0 itself
    if (power != std::string::npos)
    {
        const std::size_t from = file.rfind(' ', power) + 1;
        file.replace(from, file.find_first_of(" \n", power) - from, "0");
    }
    std::istringstream zero(file);
    scene::OpenedScene at_zero = scene::open_scene(zero);
    MALLOY_CHECK_TRUE(at_zero.run.has_value());
    at_zero.run->go_to(0);
    MALLOY_CHECK_EQ(counts(build_into(*at_zero.run, fourth).rebuilt), std::string{"+0 -0 ~0 =0"});
    return 0;
}

int test_refusals()
{
    Timeline run = begun(rigid());
    MALLOY_CHECK_FALSE(build_into(run, 99).ok());
    const Id other = run.new_id();
    MALLOY_CHECK_TRUE(run.set_recipe({other, "shapes", "", "x", {}}).empty());
    MALLOY_CHECK_FALSE(build_into(run, other).ok());
    const Id bad = run.new_id();
    MALLOY_CHECK_TRUE(run.set_recipe({bad, "nodes", "", "nonsense", {}}).empty());
    MALLOY_CHECK_TRUE(
        build_into(run, bad).rebuilt.error.starts_with("The nodes cannot be read. Line 1"));
    Document document = plain_dominoes();
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    const auto bits = scene_tests::bits(run.worlds());
    const std::size_t done = run.changes().size();
    document.graph.nodes.at(7).values[4] = -1;
    std::erase_if(document.graph.links,
                  [](const Link& link) { return link.to == 7 && link.in == 4; });
    MALLOY_CHECK_TRUE(edit(run, recipe, document));
    const BuiltInto wrong = build_into(run, recipe);
    MALLOY_CHECK_TRUE(wrong.rebuilt.error == "Domino: Mass must be above 0 kg. It is -1." &&
                      wrong.rebuilt.error_at == "7" && wrong.rebuilt.changes.empty());
    MALLOY_CHECK_TRUE(run.changes().size() == done && scene_tests::bits(run.worlds()) == bits);

    // What the run itself refuses, here beads of a spring at one place, changes nothing either.
    Document beads;
    const int bead = make(beads, Kind::Bead, {});
    const int line = make(beads, Kind::Line, {{2, 2}, {3, 1}}, {{bead, 8, 1}});
    const int joined = make(beads, Kind::Springs, {{2, 1e300}}, {{line, 7, 1}});
    make(beads, Kind::Put, {}, {{joined, 5, 1}});
    Timeline springs = begun(scene::blank_scene(ScenarioType::Springs3D));
    const Id stiff = put_recipe(springs, beads);
    const BuiltInto refused = build_into(springs, stiff);
    NODES_CHECK(refused.rebuilt.ok() == refused.problems.empty() || springs.changes().empty(),
                "changed");
    NODES_CHECK(!refused.problems.empty() && springs.worlds().things().empty() &&
                    springs.changes().empty(),
                refused.problems.size());
    return 0;
}

// --- At random ---

// Nodes changed in every way again and again, and built after each. At the first tick the run
// has to hold exactly what the nodes give, however it came there.
int test_random_edits()
{
    std::mt19937_64 random{20270102};
    const auto below = [&](std::uint64_t n) { return random() % n; };
    std::size_t built = 0;
    std::size_t groups = 0;
    std::size_t opened = 0;
    for (int round = 0; round < 30; ++round)
    {
        Document document;
        const bool chains = round % 2 == 0;
        const int part = make(document, chains ? Kind::Bead : Kind::Ball, {});
        const int parts = chains ? 8 : 6;
        const int line = make(document, Kind::Line, {{2, 3}, {4, 0.5}}, {{part, parts, 1}});
        const int ring = make(document, Kind::Ring, {{2, 3}}, {{line, 7, 1}});
        const int last =
            make(document, chains ? Kind::Springs : Kind::Move, {{2, 1}}, {{ring, 4, 1}});
        const int put = make(document, Kind::Put, {}, {{last, chains ? 5 : 6, 1}});
        const int many = number_node(document, "Many", "", 3);
        wire(document, "", many, 2, line, 2);
        Timeline run =
            begun(scene::blank_scene(chains ? ScenarioType::Springs3D : ScenarioType::Rigid3D));
        const Id recipe = put_recipe(run, document);
        const TestIds ids{.count = std::make_shared<int>(0), .seed = std::to_string(round)};
        std::vector<std::string> texts;
        for (int step = 0; step < 40; ++step)
        {
            std::vector<std::string> places{""};
            for (const auto& [id, definition] : document.definitions)
            {
                places.push_back(id);
            }
            const std::string where = places[below(places.size())];
            Graph& graph = *graph_at(document, where);
            if (graph.nodes.empty())
            {
                continue;
            }
            const auto pick = [&]
            {
                return std::next(graph.nodes.begin(),
                                 static_cast<std::ptrdiff_t>(below(graph.nodes.size())))
                    ->first;
            };
            const int node = pick();
            const Kind kind = graph.nodes.at(node).kind;
            switch (below(11))
            {
            case 0:
            case 1:
                (void)set_value(document, where, node, 1 + static_cast<int>(below(7)),
                                1 + static_cast<Real>(below(4)));
                break;
            case 2:
                (void)rename_node(document, where, node, "N" + std::to_string(below(5)));
                break;
            case 3:
            case 4:
            {
                std::set<int> chosen{node, pick(), pick()};
                groups +=
                    make_from(document, where, chosen, "Group", run.now(), {}, ids).error.empty()
                        ? 1
                        : 0;
                break;
            }
            case 7:
                if (kind != Kind::Put && graph.nodes.size() > 5)
                {
                    must(remove_node(document, where, node));
                }
                break;
            case 8:
            case 9: // the order of two wires
                if (graph.links.size() > 1)
                {
                    std::swap(graph.links[below(graph.links.size())],
                              graph.links[below(graph.links.size())]);
                    tidy(graph);
                }
                break;
            case 5:
                opened += open_up(document, where, node).error.empty() ? 1 : 0;
                break;
            case 6:
            {
                // A copy beside it, along the same wires out, which makes things of its own.
                int copy = 0;
                if (kind != Kind::Put && graph.nodes.size() < 12 &&
                    copy_node(document, where, node, &copy).empty())
                {
                    const std::vector<Link> wires = graph_at(document, where)->links;
                    for (const Link& link : wires)
                    {
                        if (link.from == node)
                        {
                            (void)make_link(document, where, {copy, link.out, link.to, link.in});
                        }
                    }
                }
                break;
            }
            default:
                if (kind == Kind::Springs)
                {
                    must(set_word(document, where, node, below(2) == 0 ? "" : "closed"));
                }
            }
            MALLOY_CHECK_TRUE(edit(run, recipe, document));
            const auto before = scene_tests::bits(run.worlds());
            const BuiltInto made = build_into(run, recipe);
            // All that the world may refuse here is that there are too many of them.
            const std::string said = made.problems.empty() ? "" : describe(made.problems.front());
            NODES_CHECK(said.empty() || said.find("maximum") != std::string::npos,
                        said + '\n' + write(document));
            if (!made.ok())
            {
                MALLOY_CHECK_TRUE(scene_tests::bits(run.worlds()) == before);
                continue;
            }
            ++built;
            texts.push_back(write(document));
            const std::string why = differs(run, recipe, document);
            NODES_CHECK(why.empty(), why + " in round " + std::to_string(round) + ", step " +
                                         std::to_string(step));
        }
        // All the way back and forth again.
        const auto end = scene_tests::bits(run.worlds());
        int steps = 0;
        for (; run.can_undo(); ++steps)
        {
            run.undo();
        }
        MALLOY_CHECK_TRUE(run.worlds().count(scene_tests::EntityKind::Body) == 0 &&
                          run.recipes().empty());
        for (; steps > 0; --steps)
        {
            run.redo();
        }
        MALLOY_CHECK_TRUE(scene_tests::bits(run.worlds()) == end &&
                          run.recipe(recipe)->text == write(document));
        (void)put;
    }
    NODES_CHECK(built > 600 && groups > 80 && opened > 20, std::to_string(built) + ' ' +
                                                               std::to_string(groups) + ' ' +
                                                               std::to_string(opened));
    return 0;
}

// One input of a node with three values, each in a run of its own: what the nodes come to is a
// group of changes, made in a copy of the run.
int test_tried_with_many_values()
{
    Document document = plain_dominoes();
    must(set_value(document, "", 1, 1, 0.2));
    Timeline run = begun(rigid());
    const Id recipe = put_recipe(run, document);
    MALLOY_CHECK_TRUE(build_into(run, recipe).ok());
    const Id domino = id_of(run, "8#1:7");
    scene::Plan plan;
    plan.values = {1.5, 2.5, 4};
    const Real before = value(run, "8#1:7", "mass");
    std::vector<std::vector<scene::Change>> changes;
    for (const Real mass : plan.values)
    {
        Timeline copy = run;
        must(set_value(document, "", 3, 1, mass));
        MALLOY_CHECK_TRUE(edit(copy, recipe, document));
        const Rebuilt rebuilt = build_again(copy, recipe);
        MALLOY_CHECK_TRUE(rebuilt.ok() && rebuilt.changed == 4);
        changes.push_back(rebuilt.changes);
    }
    plan.what = changes;
    plan.steps = 50;
    plan.wanted = {{{domino, "mass"}}, {{domino, "position_x"}}};
    scene::ManyRuns runs = scene::ManyRuns::begin(run.record(), plan).runs.value();
    while (runs.go_on(1000))
    {
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_EQ(runs.tried()[i].problem, std::string{});
        MALLOY_CHECK_EQ(runs.tried()[i].results[0], plan.values[i]);
        Timeline opened = std::move(*Timeline::begin(runs.record_of(i).record).run);
        MALLOY_CHECK_TRUE(opened.refused() == std::nullopt);
        opened.go_to(50);
        MALLOY_CHECK_EQ(runs.tried()[i].results[1],
                        *scene::measure(opened, domino, "position_x"));
    }
    MALLOY_CHECK_TRUE(run.tick() == 0 && value(run, "8#1:7", "mass") == before);
    return 0;
}
} // namespace

int hands_tests(); // in hands_tests.cpp

int rebuild_tests()
{
    return test_in_a_run() != 0 || test_hands() != 0 || test_counts_and_groups() != 0 ||
                   test_springs() != 0 || test_chains() != 0 || test_what_was_given() != 0 ||
                   test_refusals() != 0 || hands_tests() != 0 || test_random_edits() != 0 ||
                   test_tried_with_many_values() != 0
               ? 1
               : 0;
}
