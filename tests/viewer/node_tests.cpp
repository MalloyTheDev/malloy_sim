// The graph of nodes that is worked on in the window (ADR 0027): its edits go through the run's
// one Undo and leave the run alone, and what it says of itself is so (docs/12, section 13).
#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <malloy/nodes/change.hpp>
#include <malloy/nodes/rebuild.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/nodes/text.hpp>
#include <malloy/scene/file.hpp>

#include <test_check.hpp>

#include "node_desk.hpp"
#include "own_nodes.hpp"
#include "playback.hpp"
#include "scenes.hpp"

int run_node_tests();

namespace
{
namespace nodes = malloy::nodes;
namespace scene = malloy::scene;
using malloy::scenario::ScenarioType;
using nodes::Kind;
using viewer::NodeDesk;
using viewer::Playback;

Playback opened(const std::string& path)
{
    const viewer::LoadedFile file = viewer::load_file(path);
    return std::move(Playback::begin(file.start.value(), std::nullopt, 0.0).run).value();
}

// "A; B", so that a list can be compared and shown in one go.
std::string joined(const std::vector<std::string>& all)
{
    std::string out;
    for (const std::string& one : all)
    {
        out += (out.empty() ? "" : "; ") + one;
    }
    return out;
}

// Hands an edit to the run as the session does, and returns the number of the graph.
scene::Id hand_over(Playback& run, NodeDesk::Edit edit)
{
    if (edit.recipe.id == scene::no_id)
    {
        edit.recipe.id = run.new_id();
    }
    const scene::Id id = edit.recipe.id;
    return run.edit_recipe(std::move(edit.recipe), edit.field).empty() ? id : scene::no_id;
}

nodes::BuiltInto build(Playback& run, scene::Id recipe)
{
    nodes::BuiltInto built;
    run.change_by([&](scene::Timeline& timeline) {
        built = nodes::build_into(timeline, recipe);
        std::vector<scene::Problem> problems = built.problems;
        if (problems.empty() && !built.ok())
        {
            problems.push_back({scene::no_id, {}, {}, built.rebuilt.error});
        }
        return problems;
    });
    return built;
}

int test_edits_leave_the_run_alone()
{
    Playback run = opened(std::string{MALLOY_SCENARIO_DIR} + "/box_stack.scn");
    NodeDesk desk;
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.recipe(), scene::no_id);
    MALLOY_CHECK_FALSE(desk.edit([](nodes::Document&) { return std::string{}; }).has_value());

    run.play(0.0);
    for (int i = 1; i <= 30; ++i)
    {
        run.advance(i / 60.0, std::nullopt);
    }
    const std::uint64_t then = run.tick();
    const std::uint64_t version = run.version();
    MALLOY_CHECK_TRUE(then > 0);
    const auto first = viewer::first_nodes(run.scene().start(), true);
    MALLOY_CHECK_TRUE(first.has_value());
    const scene::Id id = hand_over(run, NodeDesk::first(first->name, first->document));
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.recipe(), id);
    MALLOY_CHECK_EQ(desk.name(), first->name);
    MALLOY_CHECK_FALSE(desk.built_before());
    MALLOY_CHECK_TRUE(run.unsaved());
    desk.try_it(run.scene());
    MALLOY_CHECK_TRUE(desk.wrong().empty());
    MALLOY_CHECK_EQ(desk.gives(), std::size_t{12});

    // Two edits of one drag, and one of a menu: two steps back.
    for (const double radius : {3.0, 4.0})
    {
        auto edit = desk.edit(
            [&](nodes::Document& d) { return nodes::set_value(d, "", 2, 3, radius); }, "drag");
        MALLOY_CHECK_TRUE(edit.has_value());
        MALLOY_CHECK_EQ(hand_over(run, std::move(*edit)), id);
    }
    run.end_field();
    auto menu = desk.edit([](nodes::Document& d) { return nodes::set_word(d, "", 2, "keep"); });
    MALLOY_CHECK_TRUE(menu.has_value() && hand_over(run, std::move(*menu)) == id);
    MALLOY_CHECK_EQ(run.tick(), then);
    MALLOY_CHECK_EQ(run.version(), version);
    MALLOY_CHECK_TRUE(run.state() == viewer::RunState::Running);
    run.undo(1.0);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_TRUE(desk.graph().nodes.at(2).word.empty());
    MALLOY_CHECK_EQ(desk.graph().nodes.at(2).values.at(3), 4.0);
    run.undo(1.0);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.graph().nodes.at(2).values.at(3), 2.5);
    run.redo(1.0);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.graph().nodes.at(2).values.at(3), 4.0);
    MALLOY_CHECK_EQ(run.tick(), then);
    MALLOY_CHECK_EQ(run.version(), version);
    MALLOY_CHECK_TRUE(run.state() == viewer::RunState::Running); // and it goes on

    // What cannot be is refused, and nothing is handed over.
    MALLOY_CHECK_FALSE(
        desk.edit([](nodes::Document& d) { return nodes::set_value(d, "", 2, 2, 0.0); })
            .has_value());
    MALLOY_CHECK_FALSE(desk.refusal().empty());
    MALLOY_CHECK_FALSE(
        desk.edit([](nodes::Document& d) { return nodes::set_value(d, "", 2, 3, 4.0); })
            .has_value()); // it is that already
    MALLOY_CHECK_TRUE(desk.refusal().empty());

    // A build is a change of the run like any other.
    const std::size_t before = run.worlds().ids(malloy::scenario::EntityKind::Body).size();
    const nodes::BuiltInto built = build(run, id);
    MALLOY_CHECK_TRUE(built.ok());
    MALLOY_CHECK_EQ(built.rebuilt.added, std::size_t{12});
    MALLOY_CHECK_TRUE(run.version() != version);
    MALLOY_CHECK_EQ(run.worlds().ids(malloy::scenario::EntityKind::Body).size(), before + 12);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_TRUE(desk.built_before() && desk.waiting().empty());
    MALLOY_CHECK_TRUE(run.scene().undo_words().starts_with("Build "));
    run.undo(2.0);
    MALLOY_CHECK_EQ(run.worlds().ids(malloy::scenario::EntityKind::Body).size(), before);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_FALSE(desk.built_before());

    // It goes, and another scene has none of it.
    MALLOY_CHECK_TRUE(run.remove_recipe(id).empty());
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.recipe(), scene::no_id);
    run.undo(3.0);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.recipe(), id);
    return 0;
}

// The graph is kept through a start with other settings and through a copy of the run, and
// both know whether it is saved.
int test_graphs_stay_with_the_run()
{
    Playback run = opened(std::string{MALLOY_SCENE_DIR} + "/satellites_from_nodes.mscene");
    NodeDesk desk;
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_TRUE(desk.unreadable().empty() && desk.built_before());
    MALLOY_CHECK_TRUE(desk.waiting().empty());
    desk.try_it(run.scene());
    MALLOY_CHECK_EQ(desk.gives(), std::size_t{4});
    MALLOY_CHECK_TRUE(desk.shown(3, 1) != nullptr);
    MALLOY_CHECK_EQ(*desk.shown(3, 1), std::string{"4.21642e+07 m"});
    MALLOY_CHECK_TRUE(desk.shown(1, 9) == nullptr); // which stands in the node already
    MALLOY_CHECK_FALSE(run.unsaved());

    auto edit = desk.edit([](nodes::Document& d) { return nodes::set_value(d, "", 6, 2, 4.0); });
    MALLOY_CHECK_TRUE(edit.has_value());
    hand_over(run, std::move(*edit));
    MALLOY_CHECK_TRUE(run.unsaved());
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(joined(desk.waiting()), std::string{"How many 3 to 4"});

    malloy::scenario::Scenario settings = run.scenario();
    settings.simulation.dt *= 2.0;
    Playback::Begun again = run.again(settings, std::nullopt, 0.0);
    MALLOY_CHECK_TRUE(again.run.has_value() && again.run->unsaved());
    again = again.run->again(run.scenario(), std::nullopt, 0.0);
    MALLOY_CHECK_TRUE(again.run.has_value() && again.run->unsaved()); // the graph still differs
    desk.look_at(again.run->scene(), 2, again.run->version());
    MALLOY_CHECK_EQ(desk.graph().nodes.at(6).values.at(2), 4.0);

    // A change after going back drops the later one, and the copy with it has the graph as it
    // was edited since.
    const scene::Id recipe = desk.recipe();
    MALLOY_CHECK_TRUE(build(run, recipe).ok());
    for (int i = 0; i < 5; ++i)
    {
        MALLOY_CHECK_TRUE(run.step(0.0));
    }
    const scene::Id earth = run.worlds().ids(malloy::scenario::EntityKind::Body).front();
    MALLOY_CHECK_TRUE(run.change({scene::SetName{earth, "Here"}}, {}).empty());
    run.go_to(2, 0.0);
    run.advance(0.0, std::nullopt);
    desk.look_at(run.scene(), 3, run.version());
    edit = desk.edit([](nodes::Document& d) { return nodes::set_value(d, "", 6, 2, 5.0); });
    hand_over(run, std::move(*edit));
    MALLOY_CHECK_TRUE(run.copies().empty()); // an edit drops nothing
    MALLOY_CHECK_TRUE(build(run, recipe).ok());
    MALLOY_CHECK_EQ(run.copies().size(), std::size_t{1});
    edit = desk.edit([](nodes::Document& d) { return nodes::set_value(d, "", 6, 2, 6.0); });
    hand_over(run, std::move(*edit));
    const auto other = viewer::first_nodes(run.scene().start(), true);
    const scene::Id second = hand_over(run, NodeDesk::first("Second", other->document));
    run.open_copy(0, 0.0);
    while (run.going_to())
    {
        run.advance(0.0, std::nullopt);
    }
    desk.look_at(run.scene(), 4, run.version());
    MALLOY_CHECK_TRUE(run.scene().recipe(recipe) != nullptr);
    MALLOY_CHECK_TRUE(run.scene().recipe(second) != nullptr);
    desk.open(recipe);
    desk.look_at(run.scene(), 4, run.version());
    MALLOY_CHECK_EQ(desk.graph().nodes.at(6).values.at(2), 6.0);
    MALLOY_CHECK_EQ(joined(desk.waiting()), std::string{"How many 4 to 6"});
    MALLOY_CHECK_TRUE(run.new_id() > second); // no number is given twice
    return 0;
}

int test_what_differs()
{
    nodes::Document before = viewer::first_nodes(scene::blank_scene(ScenarioType::Rigid3D), false)
                                 ->document;
    nodes::Document now = before;
    MALLOY_CHECK_TRUE(viewer::what_differs(before, now).empty());
    nodes::move_node(now, "", 1, 500.0, 20.0);
    MALLOY_CHECK_TRUE(viewer::what_differs(before, now).empty());
    nodes::set_value(now, "", 1, 3, 2.0);
    MALLOY_CHECK_EQ(joined(viewer::what_differs(before, now)),
                    std::string{"Height 1 to 2 m"});
    MALLOY_CHECK_EQ(joined(viewer::what_differs(before, now, false)),
                    std::string{"Height 1 to 2"});
    nodes::clear_value(now, "", 1, 3); // which is 1 as well, and was typed before
    MALLOY_CHECK_TRUE(viewer::what_differs(before, now).empty());
    nodes::set_word(now, "", 2, "keep");
    nodes::rename_node(now, "", 1, "Pillar");
    int number = 0;
    nodes::add_node(now, "", Kind::Number, "m", &number);
    nodes::make_link(now, "", {number, 2, 2, 3});
    MALLOY_CHECK_EQ(joined(viewer::what_differs(before, now)),
                    std::string{"The name Stone to Pillar; Ring: Each turned along to Not turned; Number is new"});
    std::swap(before, now);
    nodes::remove_link(now, "", {2, 4, 3, 1});
    const std::vector<std::string> back = viewer::what_differs(before, now);
    MALLOY_CHECK_TRUE(std::find(back.begin(), back.end(), "Number is gone") != back.end());
    MALLOY_CHECK_TRUE(std::find(back.begin(), back.end(), "No wire from Ring to Put in scene") !=
                      back.end());

    // A planet's own mass, where nobody typed one, and the degrees of an angle.
    before = viewer::first_nodes(scene::blank_scene(ScenarioType::NBody3D), false)->document;
    now = before;
    nodes::set_value(now, "", 3, 5, 30.0);
    MALLOY_CHECK_EQ(joined(viewer::what_differs(before, now)),
                    std::string{"Tilt 0 to 30 \xC2\xB0"});
    now = before;
    nodes::set_value(now, "", 1, 1, 6e24);
    MALLOY_CHECK_EQ(viewer::what_differs(before, now).front().substr(0, 13),
                    std::string{"Mass 5.97217e"});
    return 0;
}

// Every science that nodes have things for has a graph to begin with. It builds into an empty
// scene, with units and without, and the scene then runs.
int test_first_nodes_build()
{
    int with = 0;
    for (const ScenarioType type :
         {ScenarioType::NBody3D, ScenarioType::Rigid3D, ScenarioType::Particles3D,
          ScenarioType::Charges3D, ScenarioType::Springs3D, ScenarioType::Cars,
          ScenarioType::Pipes})
    {
        for (const scene::Units units : {scene::Units::SI, scene::Units::None})
        {
            const scene::Scene start = scene::blank_scene(type, units);
            const bool floor = std::any_of(start.things.begin(), start.things.end(), [](const auto& t) {
                return t.object.kind == malloy::scenario::ObjectKind::Plane3;
            });
            const auto first = viewer::first_nodes(start, floor);
            MALLOY_CHECK_EQ(first.has_value(),
                            type != ScenarioType::Cars && type != ScenarioType::Pipes);
            if (!first)
            {
                continue;
            }
            ++with;
            scene::Timeline::Begun begun = scene::Timeline::begin(start);
            MALLOY_CHECK_TRUE(begun.run.has_value());
            const scene::Id id = begun.run->new_id();
            const std::string text = nodes::write(first->document);
            MALLOY_CHECK_TRUE(begun.run->set_recipe({id, "nodes", first->name, text, {}}).empty());
            const nodes::BuiltInto built = nodes::build_into(*begun.run, id);
            MALLOY_CHECK_TRUE(built.ok() && built.rebuilt.added >= 4);
            for (int i = 0; i < 300; ++i)
            {
                MALLOY_CHECK_TRUE(begun.run->step().ok());
            }
            nodes::Document read;
            MALLOY_CHECK_TRUE(nodes::read_document(text, read).empty());
            MALLOY_CHECK_EQ(read.graph.nodes.size(), first->document.graph.nodes.size());
        }
    }
    MALLOY_CHECK_EQ(with, 10);
    // Where there is no floor the stones bring one.
    const scene::Scene solids = scene::blank_scene(ScenarioType::Rigid3D);
    MALLOY_CHECK_EQ(viewer::first_nodes(solids, false)->document.graph.nodes.size(),
                    viewer::first_nodes(solids, true)->document.graph.nodes.size() + 1);
    return 0;
}

int test_tidy()
{
    nodes::Document document;
    const viewer::LoadedFile file =
        viewer::load_file(std::string{MALLOY_SCENE_DIR} + "/satellites_from_nodes.mscene");
    MALLOY_CHECK_TRUE(
        nodes::read_document(file.start->file.record.start.recipes.front().text, document)
            .empty());
    const auto size = [](int node) { return std::pair{200.0, 80.0 + 20.0 * node}; };
    MALLOY_CHECK_TRUE(viewer::tidy_up(document, "", size).empty());
    const auto& all = document.graph.nodes;
    for (const auto& [a, one] : all)
    {
        for (const auto& [b, two] : all)
        {
            const bool apart = a == b || one.x + 200.0 <= two.x || two.x + 200.0 <= one.x ||
                               one.y + size(a).second <= two.y || two.y + size(b).second <= one.y;
            MALLOY_CHECK_TRUE(apart);
        }
    }
    for (const nodes::Link& link : document.graph.links) // from left to right
    {
        MALLOY_CHECK_TRUE(all.at(link.from).x + 200.0 < all.at(link.to).x);
    }
    const std::string once = nodes::write(document);
    MALLOY_CHECK_TRUE(viewer::tidy_up(document, "", size).empty());
    MALLOY_CHECK_EQ(nodes::write(document), once);
    MALLOY_CHECK_FALSE(viewer::tidy_up(document, "nowhere", size).empty());

    // One that only a later version knows stays where it is, and nothing is put on it.
    document.graph.nodes[90] = {90, nodes::Kind::Grey, "Fog", 0, 0, {}, {}, {}, {}, "Fog 1"};
    const double x = all.at(90).x;
    const double y = all.at(90).y;
    MALLOY_CHECK_TRUE(viewer::tidy_up(document, "", size).empty());
    MALLOY_CHECK_TRUE(all.at(90).x == x && all.at(90).y == y);
    for (const auto& [number, node] : all)
    {
        MALLOY_CHECK_TRUE(number == 90 || node.x >= x + 200.0 || node.x + 200.0 <= x ||
                          node.y >= y + size(90).second || node.y + size(number).second <= y);
    }
    return 0;
}

// A text that this version cannot read is shown as such, and stays letter for letter.
int test_unreadable_graph()
{
    Playback run = opened(std::string{MALLOY_SCENARIO_DIR} + "/box_stack.scn");
    const scene::Id id = run.new_id();
    MALLOY_CHECK_TRUE(run.edit_recipe({id, "nodes", "Odd", "malloy_nodes 9\n", {}}, {}).empty());
    const scene::Id shape = run.new_id();
    MALLOY_CHECK_TRUE(run.edit_recipe({shape, "shapes", "Other", "x", {}}, {}).empty());
    NodeDesk desk;
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_EQ(desk.recipe(), id); // the other one is no graph
    MALLOY_CHECK_FALSE(desk.unreadable().empty());
    MALLOY_CHECK_TRUE(desk.graph().nodes.empty());
    MALLOY_CHECK_FALSE(desk.edit([](nodes::Document& d) {
                               return nodes::add_node(d, "", Kind::Box, "");
                           }).has_value());
    desk.try_it(run.scene());
    MALLOY_CHECK_EQ(desk.gives(), std::size_t{0});
    MALLOY_CHECK_EQ(run.scene().recipe(id)->text, std::string{"malloy_nodes 9\n"});
    return 0;
}

// What is wrong names its node.
int test_wrong_node()
{
    Playback run = opened(std::string{MALLOY_SCENE_DIR} + "/satellites_from_nodes.mscene");
    NodeDesk desk;
    desk.look_at(run.scene(), 1, run.version());
    auto edit = desk.edit([](nodes::Document& d) { return nodes::set_word(d, "", 2, "m"); });
    MALLOY_CHECK_TRUE(edit.has_value());
    hand_over(run, std::move(*edit)); // a length in place of a time
    desk.look_at(run.scene(), 1, run.version());
    desk.try_it(run.scene());
    MALLOY_CHECK_FALSE(desk.wrong().empty());
    MALLOY_CHECK_EQ(desk.wrong_at(), 3);
    MALLOY_CHECK_EQ(desk.gives(), std::size_t{0});
    MALLOY_CHECK_TRUE(desk.shown(3, 1) == nullptr);
    return 0;
}
// What is shown is the graph that one is in, and its edits and its mistakes are of that one.
int test_inside_a_node()
{
    Playback run = opened(std::string{MALLOY_SCENARIO_DIR} + "/box_stack.scn");
    NodeDesk desk;
    const auto first = viewer::first_nodes(run.scene().start(), true);
    hand_over(run, NodeDesk::first(first->name, first->document));
    desk.look_at(run.scene(), 1, run.version());
    std::string id;
    int node = 0;
    const auto made = desk.edit([&](nodes::Document& document) {
        const nodes::Regrouped group =
            nodes::make_from(document, "", {1, 2}, "Domino ring", run.scene().start());
        id = group.id;
        node = group.node;
        return group.error;
    });
    MALLOY_CHECK_TRUE(made.has_value());
    hand_over(run, *made);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_TRUE(!desk.enter(99) && desk.where().empty());
    MALLOY_CHECK_TRUE(desk.enter(node) && desk.where() == id);
    MALLOY_CHECK_EQ(desk.graph().nodes.size(), std::size_t{2});

    const auto wrong = desk.edit([&](nodes::Document& document) {
        return nodes::remove_link(document, desk.where(), desk.graph().links.front());
    });
    MALLOY_CHECK_TRUE(wrong.has_value());
    hand_over(run, *wrong);
    desk.look_at(run.scene(), 1, run.version());
    desk.try_it(run.scene());
    MALLOY_CHECK_EQ(desk.gives(), std::size_t{0});

    // Undo takes back the node itself, and then nobody can be inside it.
    run.undo(1.0);
    run.undo(1.0);
    desk.look_at(run.scene(), 1, run.version());
    MALLOY_CHECK_TRUE(desk.where().empty());
    MALLOY_CHECK_EQ(desk.graph().nodes.size(), std::size_t{3});
    return 0;
}

int test_nodes_of_ones_own()
{
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() /
        ("malloy_own_nodes_" + std::to_string(std::random_device{}()));
    const std::string place = (folder / "deeper").string();
    const auto run = opened(std::string{MALLOY_SCENARIO_DIR} + "/box_stack.scn");
    nodes::Document document = viewer::first_nodes(run.scene().start(), true)->document;
    const nodes::Regrouped inner =
        nodes::make_from(document, "", {1}, "Stone", run.scene().start());
    const nodes::Regrouped outer =
        nodes::make_from(document, "", {inner.node, 2}, "Ring", run.scene().start());
    MALLOY_CHECK_TRUE(inner.error.empty() && outer.error.empty());

    viewer::OwnNodes mine{place};
    viewer::OwnNodes other_window{place};
    MALLOY_CHECK_TRUE(mine.all().empty() && mine.unreadable().empty());
    MALLOY_CHECK_TRUE(mine.keep(document.definitions, outer.id).empty());
    MALLOY_CHECK_EQ(mine.all().size(), std::size_t{2}); // with what it uses inside
    // Another window adds to what is there, and does not write over it.
    std::string half;
    MALLOY_CHECK_TRUE(nodes::add_formula_node(document, "Half", {{1, "y", "Half", true, false, ""}},
                                              {{1, "x / 2"}}, half)
                          .empty());
    MALLOY_CHECK_TRUE(other_window.keep(document.definitions, half).empty());
    MALLOY_CHECK_EQ(other_window.all().size(), std::size_t{3});
    // What another one uses inside stays as long as that one does.
    MALLOY_CHECK_TRUE(mine.take_out(inner.id).find("uses it") != std::string::npos);
    MALLOY_CHECK_TRUE(mine.take_out(outer.id).empty() && mine.take_out(inner.id).empty());
    MALLOY_CHECK_TRUE(!mine.take_out(inner.id).empty());
    MALLOY_CHECK_EQ(viewer::OwnNodes{place}.all().size(), std::size_t{1});

    // What is used inside is not put in the place of another version that is kept.
    MALLOY_CHECK_TRUE(mine.keep(document.definitions, outer.id).empty());
    nodes::Allowed allowed;
    MALLOY_CHECK_TRUE(
        nodes::describe_node(document, inner.id, "Pillar", "", "", allowed).empty());
    MALLOY_CHECK_TRUE(mine.keep(document.definitions, outer.id).find("another version") !=
                      std::string::npos);
    MALLOY_CHECK_EQ(mine.all().at(inner.id).name, std::string{"Stone"});
    MALLOY_CHECK_TRUE(mine.keep(document.definitions, inner.id).empty()); // asked for by itself
    MALLOY_CHECK_TRUE(mine.keep(document.definitions, outer.id).empty());
    MALLOY_CHECK_EQ(mine.all().at(inner.id).name, std::string{"Pillar"});

    // More than can be read again is not written.
    std::string bad;
    std::size_t kept_ones = 0;
    for (int i = 0; i < 200 && bad.empty(); ++i)
    {
        std::string id;
        nodes::Document large;
        std::string text;
        for (int line = 0; line < 500; ++line)
        {
            text += "-- " + std::string(97, 'x') + "\n";
        }
        MALLOY_CHECK_EQ(nodes::add_script_node(large, "Long", {{1, "", "Made", true, true, ""}},
                                               text, allowed, id),
                        std::string{});
        bad = mine.keep(large.definitions, id);
        kept_ones += bad.empty() ? 1U : 0U;
    }
    MALLOY_CHECK_TRUE(kept_ones > 10 && bad.find("cannot have this one too") != std::string::npos);
    MALLOY_CHECK_EQ(viewer::OwnNodes{place}.all().size(), 3 + kept_ones);

    // A file that cannot be read is left as it is.
    const std::filesystem::path file = folder / "deeper" / "my_nodes.txt";
    std::ofstream(file) << "from a later version\n";
    MALLOY_CHECK_TRUE(!mine.keep(document.definitions, outer.id).empty());
    MALLOY_CHECK_TRUE(!mine.take_out(half).empty() && !mine.unreadable().empty());
    std::ifstream kept(file);
    std::string line;
    std::getline(kept, line);
    kept.close();
    MALLOY_CHECK_EQ(line, std::string{"from a later version"});
    MALLOY_CHECK_EQ(mine.all().size(), 3 + kept_ones); // and those that were known still are

    // One in a file, as it is sent to somebody.
    std::string error;
    const std::string text = nodes::write_shared(document.definitions, outer.id, error);
    MALLOY_CHECK_TRUE(error.empty());
    const std::string sent = (folder / "ring.mnode").string();
    std::ofstream(sent, std::ios::binary) << text;
    const viewer::NodeFile came = viewer::read_node(sent);
    MALLOY_CHECK_TRUE(came.error.empty() && came.shared.id == outer.id);
    MALLOY_CHECK_EQ(came.shared.definitions.size(), std::size_t{2});
    MALLOY_CHECK_TRUE(!viewer::read_node(file.string()).error.empty());
    MALLOY_CHECK_TRUE(!viewer::read_node((folder / "none.mnode").string()).error.empty());
    MALLOY_CHECK_TRUE(!viewer::read_node(folder.string()).error.empty());
    MALLOY_CHECK_TRUE(viewer::is_node_path("/a/b.MNODE") && !viewer::is_node_path("b.mscene"));
    MALLOY_CHECK_EQ(viewer::node_file_name("Domino ring, 2"), std::string{"domino_ring_2.mnode"});
    MALLOY_CHECK_EQ(viewer::node_file_name("../.."), std::string{"node.mnode"});
    MALLOY_CHECK_EQ(viewer::node_file_name("Con"), std::string{"con_node.mnode"});
    MALLOY_CHECK_EQ(viewer::node_file_name("LPT1"), std::string{"lpt1_node.mnode"});
    std::filesystem::remove_all(folder);

    // Without a folder they last as long as the window.
    viewer::OwnNodes here;
    MALLOY_CHECK_TRUE(here.keep(document.definitions, half).empty() && here.all().size() == 1);
    return 0;
}
} // namespace

int run_node_tests()
{
    return test_edits_leave_the_run_alone() != 0 || test_graphs_stay_with_the_run() != 0 ||
                   test_what_differs() != 0 || test_first_nodes_build() != 0 || test_tidy() != 0 ||
                   test_unreadable_graph() != 0 || test_wrong_node() != 0 ||
                   test_inside_a_node() != 0 || test_nodes_of_ones_own() != 0
               ? 1
               : 0;
}
