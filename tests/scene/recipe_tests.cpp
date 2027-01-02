#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scene/file.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

// Recipes: texts that say how objects were built. They are kept in a scene, edited beside
// the run, and what they built is part of the run.
namespace
{
using namespace scene_tests;
using Recipes = std::vector<Recipe>;

OpenedScene opened(const std::string& text)
{
    std::istringstream input(text);
    return open_scene(input);
}

// Why a file is refused, or "it was opened".
std::string refused(const std::string& text)
{
    const OpenedScene scene = opened(text);
    return scene.run ? "it was opened" : scene.errors.front();
}

Object ball(double x) { return made(ObjectKind::Body3, {{"mass", {1e-3}}, {"px", {x, 0, 0}}}); }

// A planet and its star, which are 1 and 2, and the science is 3.
Scene two()
{
    Scene scene = busy(ScenarioType::NBody3D);
    scene.things.pop_back();
    scene.science.id = scene.last_id = 3;
    return scene;
}

Recipe nodes(Id id, std::string name, std::string text)
{
    return Recipe{id, "nodes", std::move(name), std::move(text), {}};
}

// Changes the text of a recipe and nothing else of it.
std::vector<Problem> write(Timeline& run, Id id, std::string text, const std::string& field = {})
{
    Recipe recipe = *run.recipe(id);
    recipe.text = std::move(text);
    return run.set_recipe(std::move(recipe), field);
}

// --- By hand ---

// The order of edits and changes, each step written down beforehand.
int test_one_undo_for_both()
{
    Timeline run = begun(two());
    MALLOY_CHECK_TRUE(run.recipes().empty() && run.recipe(1) == nullptr && !run.can_undo());
    MALLOY_CHECK_EQ(run.undo_words(), std::string{});
    MALLOY_CHECK_FALSE(run.undoes_edit() || run.redoes_edit());

    const Id ring = run.new_id();
    MALLOY_CHECK_EQ(ring, Id{4});
    Recipe first = nodes(ring, "Ring", "a");
    first.built = "not looked at";
    MALLOY_CHECK_TRUE(run.set_recipe(first).empty());
    MALLOY_CHECK_TRUE(run.recipes() == Recipes{nodes(4, "Ring", "a")});
    MALLOY_CHECK_TRUE(run.start().recipes == run.recipes() && run.now().recipes == run.recipes());
    MALLOY_CHECK_TRUE(run.undoes_edit() && run.can_undo() && run.changes().empty());
    MALLOY_CHECK_EQ(run.undo_words(), std::string{"Add Ring"});
    MALLOY_CHECK_EQ(run.label(4), std::string{"Ring"});

    // It builds at step 10, and is edited after that.
    run.go_to(10);
    const Id built = run.new_id();
    MALLOY_CHECK_TRUE(
        run.change({Build{4, "a"}, Add{{built, "One", ball(7), {4, "7/0"}}}}).empty());
    MALLOY_CHECK_EQ(run.undo_words(), std::string{"Build Ring"});
    MALLOY_CHECK_EQ(run.describe(run.changes()[0].change), std::string{"Build Ring"});
    MALLOY_CHECK_TRUE(write(run, 4, "b").empty());
    MALLOY_CHECK_EQ(run.undo_words(), std::string{"Edit Ring"});
    MALLOY_CHECK_EQ(run.recipe(4)->text, std::string{"b"});
    MALLOY_CHECK_EQ(run.recipe(4)->built, std::string{"a"});
    MALLOY_CHECK_TRUE(run.origin(built) == (Origin{4, "7/0"}));
    MALLOY_CHECK_TRUE(run.origin(1) == Origin{} && run.origin(99) == Origin{});

    // Back before the build the text is the same, and it had built nothing yet.
    run.go_to(9);
    MALLOY_CHECK_TRUE(run.recipe(4)->text == "b" && run.recipe(4)->built.empty());
    // An edit there keeps what is ahead.
    MALLOY_CHECK_TRUE(write(run, 4, "c").empty());
    MALLOY_CHECK_TRUE(run.tick() == 9 && run.changes().size() == 2);
    run.go_to(12);
    MALLOY_CHECK_TRUE(run.recipe(4)->text == "c" && run.recipe(4)->built == "a");
    MALLOY_CHECK_TRUE(run.worlds().has(built));
    MALLOY_CHECK_TRUE(run.start().recipes[0].text == "c" && run.start().recipes[0].built.empty());

    // And a change there drops what is ahead and no edit.
    run.go_to(5);
    MALLOY_CHECK_TRUE(run.change(Set{2, "mass", {2.0}}).empty());
    MALLOY_CHECK_TRUE(run.changes().size() == 1 && run.recipe(4)->text == "c");
    MALLOY_CHECK_TRUE(run.origin(built) == (Origin{4, "7/0"})); // also once it is gone

    // Undone one by one: the mass, c, b, and the recipe. The build is no more.
    run.go_to(8);
    run.undo();
    MALLOY_CHECK_TRUE(run.tick() == 5 && run.changes().empty() && run.recipe(4)->text == "c");
    run.undo();
    MALLOY_CHECK_TRUE(run.recipe(4)->text == "b" && run.tick() == 5 && run.redoes_edit());
    run.undo();
    MALLOY_CHECK_EQ(run.recipe(4)->text, std::string{"a"});
    run.undo();
    MALLOY_CHECK_TRUE(run.recipes().empty() && run.start().recipes.empty() && !run.can_undo());
    run.undo();
    MALLOY_CHECK_TRUE(run.recipes().empty() && run.tick() == 5);
    for (const char* const text : {"a", "b", "c"})
    {
        MALLOY_CHECK_TRUE(run.redoes_edit());
        run.redo();
        MALLOY_CHECK_TRUE(run.recipe(4)->text == text && run.changes().empty());
    }
    MALLOY_CHECK_TRUE(run.can_redo() && !run.redoes_edit());
    run.redo();
    MALLOY_CHECK_TRUE(run.changes().size() == 1 && !run.can_redo() && run.tick() == 5);

    // Either of the two empties what could be put back.
    run.undo();
    MALLOY_CHECK_TRUE(run.can_redo());
    write(run, 4, "d");
    MALLOY_CHECK_FALSE(run.can_redo());
    run.undo();
    MALLOY_CHECK_TRUE(run.can_redo() && run.recipe(4)->text == "c");
    run.change(Set{2, "mass", {4.0}});
    MALLOY_CHECK_FALSE(run.can_redo());
    return 0;
}

// An edit moves no clock, also while the screen is on its way somewhere.
int test_edits_move_nothing()
{
    Timeline run = begun(two());
    run.set_recipe(nodes(run.new_id(), "Ring", "a"));
    run.go_to(40);
    run.change(Set{2, "mass", {2.0}});
    run.go_to(60);
    const auto here = bits(run.worlds());
    write(run, 4, "b");
    MALLOY_CHECK_TRUE(run.undo_near() == 60 && run.redo_near() == 60 && run.undo_near() == 60);
    MALLOY_CHECK_TRUE(bits(run.worlds()) == here && run.reached() == 60);
    MALLOY_CHECK_TRUE(run.redo_near() == 60);

    write(run, 4, "c");
    run.change(Set{2, "mass", {3.0}}); // at 60
    run.go_to(25);
    run.head_for(60);
    write(run, 4, "d");
    MALLOY_CHECK_TRUE(run.undo_near() == 60 && run.redo_near() == 60 && run.tick() == 25);
    // A change takes the steps that are left first, so it stands where the way led.
    run.change(SetName{1, "Sun"});
    MALLOY_CHECK_TRUE(run.tick() == 60 && run.changes().back().tick == 60);
    MALLOY_CHECK_TRUE(run.changes().size() == 3 && run.recipe(4)->text == "d");

    // With copies or without, what the recipe had built is that of the tick.
    for (const Keep keep : {Keep{}, Keep{2, 1}})
    {
        Scene scene = two();
        scene.recipes.push_back({4, "nodes", "Ring", "now", "at the start"});
        scene.last_id = 4;
        Timeline again = begun(Record{scene, {}}, keep);
        for (const auto& [tick, text] : {std::pair{10, "ten"}, {30, "thirty"}, {50, "fifty"}})
        {
            again.go_to(static_cast<std::uint64_t>(tick));
            again.change(Build{4, text});
        }
        for (const auto& [tick, text] :
             {std::pair{49, "thirty"}, {50, "fifty"}, {29, "ten"}, {0, "at the start"},
              {30, "thirty"}, {10, "ten"}, {9, "at the start"}, {70, "fifty"}})
        {
            again.go_to(static_cast<std::uint64_t>(tick));
            MALLOY_CHECK_EQ(again.recipe(4)->built, std::string{text});
            MALLOY_CHECK_TRUE(again.recipe(4)->text == "now");
            MALLOY_CHECK_EQ(again.now().recipes[0].built, std::string{text});
            MALLOY_CHECK_EQ(again.start().recipes[0].built, std::string{"at the start"});
        }
        again.undo();
        MALLOY_CHECK_TRUE(again.tick() == 50 && again.recipe(4)->built == "thirty");
        again.redo();
        MALLOY_CHECK_TRUE(again.tick() == 50 && again.recipe(4)->built == "fifty");
        // A recipe that is removed and put back still has it.
        again.remove_recipe(4);
        again.go_to(35);
        again.undo();
        MALLOY_CHECK_TRUE(again.recipe(4)->built == "thirty" && again.tick() == 35);
        MALLOY_CHECK_EQ(again.start().recipes[0].built, std::string{"at the start"});
    }
    return 0;
}

// Edits in a row with the same field are one, and nothing else is.
int test_fields()
{
    Timeline run = begun(two());
    const Id one = run.new_id();
    const Id other = run.new_id();
    run.set_recipe(nodes(one, "One", "0"));
    run.set_recipe(nodes(other, "Other", "0"));
    const auto undone = [&](Id id) { // how the text of this one is after one undo
        Timeline copy = run;
        copy.undo();
        return copy.recipe(id) == nullptr ? std::string{"gone"} : copy.recipe(id)->text;
    };
    for (const char* const text : {"1", "12", "12.", "12.5"})
    {
        write(run, one, text, "node 1 width");
    }
    MALLOY_CHECK_EQ(undone(one), std::string{"0"});
    write(run, one, "13", "node 1 height"); // another field
    MALLOY_CHECK_EQ(undone(one), std::string{"12.5"});
    write(run, other, "1", "node 1 height"); // the same one of another recipe
    MALLOY_CHECK_EQ(undone(other), std::string{"0"});
    MALLOY_CHECK_EQ(undone(one), std::string{"13"});
    write(run, other, "2", "x");
    write(run, other, "3"); // no field
    write(run, other, "4");
    MALLOY_CHECK_EQ(undone(other), std::string{"3"});
    write(run, other, "5", "x");
    run.end_field();
    write(run, other, "6", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"5"});
    run.mark_saved();
    write(run, other, "7", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"6"});
    run.go_to(20);
    write(run, other, "8", "x"); // the clock does not end it, forward or back
    run.go_to(10);
    write(run, other, "9", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"6"});
    run.undo();
    write(run, other, "10", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"6"});
    run.redo(); // there is none
    write(run, other, "11", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"10"});

    // A change between two edits parts them, and an edit between two changes parts those.
    run.change(Set{1, "mass", {4.0}}, "x");
    write(run, other, "12", "x");
    MALLOY_CHECK_EQ(undone(other), std::string{"11"});
    run.change(Set{1, "mass", {3.0}}, "x");
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    run.change(Set{1, "mass", {2.0}}, "x"); // and this one takes the place of the last
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2});
    run.undo();
    MALLOY_CHECK_TRUE(run.changes().size() == 1 && run.undoes_edit());

    // One added and then edited in the same field goes in one step.
    const Id third = run.new_id();
    run.set_recipe(nodes(third, "", ""), "y");
    write(run, third, "1", "y");
    MALLOY_CHECK_EQ(run.undo_words(), "Add Recipe " + std::to_string(third));
    MALLOY_CHECK_EQ(undone(third), std::string{"gone"});
    // What changes nothing is no edit, so it takes nothing away and parts nothing.
    write(run, third, "2", "y");
    write(run, third, "2", "z");
    write(run, third, "3", "y");
    MALLOY_CHECK_EQ(undone(third), std::string{"gone"});
    run.undo();
    const Recipe same = *run.recipe(one);
    MALLOY_CHECK_TRUE(run.set_recipe(same).empty() && run.can_redo());

    // Two builds of one recipe at one tick in one field are one, as two values are.
    const std::size_t before = run.changes().size();
    run.change(Build{one, "p"}, "b");
    run.change(Build{one, "q"}, "b");
    MALLOY_CHECK_TRUE(run.changes().size() == before + 1 && run.recipe(one)->built == "q");
    run.change(Build{other, "q"}, "b");
    MALLOY_CHECK_TRUE(run.changes().size() == before + 2 && run.recipe(one)->built == "q");
    run.undo();
    MALLOY_CHECK_TRUE(run.changes().size() == before && run.recipe(one)->built.empty());
    return 0;
}

int test_removing()
{
    Timeline run = begun(two());
    std::vector<Id> ids;
    for (const char* const name : {"A", "B", "C"})
    {
        ids.push_back(run.new_id());
        run.set_recipe({ids.back(), "nodes", name, std::string{name} + " text", {}});
    }
    const Id built = run.new_id();
    run.change({Build{ids[1], "B text"}, Add{{built, {}, ball(5), {ids[1], "1"}}}});
    const Recipes all = run.recipes();
    MALLOY_CHECK_TRUE(all.size() == 3 && all[1].built == "B text");
    MALLOY_CHECK_TRUE(run.remove_recipe(ids[1]).empty());
    MALLOY_CHECK_TRUE(run.recipes() == (Recipes{all[0], all[2]}));
    MALLOY_CHECK_EQ(run.undo_words(), std::string{"Remove B"});
    MALLOY_CHECK_TRUE(run.worlds().has(built) && run.origin(built) == (Origin{ids[1], "1"}));
    MALLOY_CHECK_EQ(run.describe(run.changes()[0].change),
                    "Build Recipe " + std::to_string(ids[1]));
    MALLOY_CHECK_EQ(describe(run.remove_recipe(ids[1]).front()),
                    "Recipe " + std::to_string(ids[1]) + ": is not there");
    MALLOY_CHECK_EQ(first(run.change(Build{ids[1], "x"})),
                    "Recipe " + std::to_string(ids[1]) + ": is not there");

    // A run without the recipe is saved with the text of what it built, and opens.
    const OpenedScene file = opened(write_scene(to_file(run)));
    MALLOY_CHECK_TRUE(file.run && file.run->recipes() == run.recipes());
    MALLOY_CHECK_TRUE(file.run->changes() == run.changes());
    MALLOY_CHECK_TRUE(file.run->origin(built) == run.origin(built));

    run.undo();
    MALLOY_CHECK_TRUE(run.recipes() == all); // in its place, with what it built
    run.redo();
    MALLOY_CHECK_TRUE(run.recipes() == (Recipes{all[0], all[2]}));
    run.undo();
    run.undo(); // the build
    MALLOY_CHECK_TRUE(run.recipes().size() == 3 && run.recipe(ids[1])->built.empty());
    MALLOY_CHECK_TRUE(run.origin(built) == (Origin{ids[1], "1"}) && !run.worlds().has(built));
    run.redo();
    MALLOY_CHECK_TRUE(run.recipes() == all && run.worlds().has(built));
    MALLOY_CHECK_TRUE(run.now().things.back().origin == (Origin{ids[1], "1"}));
    return 0;
}

// Whether there is something to save.
int test_unsaved()
{
    Timeline run = begun(two());
    MALLOY_CHECK_FALSE(run.unsaved());
    run.set_recipe(nodes(run.new_id(), "Ring", "a"));
    MALLOY_CHECK_TRUE(run.unsaved());
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.redo();
    MALLOY_CHECK_TRUE(run.unsaved());
    run.mark_saved();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.undo();
    MALLOY_CHECK_TRUE(run.unsaved());
    run.redo();
    MALLOY_CHECK_FALSE(run.unsaved());
    write(run, 4, "b", "x");
    write(run, 4, "a", "x"); // the same again, and still somebody was at it
    MALLOY_CHECK_TRUE(run.unsaved());
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.change(Set{1, "mass", {4.0}});
    write(run, 4, "b");
    run.undo();
    MALLOY_CHECK_TRUE(run.unsaved()); // the mass
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    run.remove_recipe(4);
    MALLOY_CHECK_TRUE(run.unsaved());
    run.undo();
    MALLOY_CHECK_FALSE(run.unsaved());
    return 0;
}

// --- What is refused ---

// A scene that is right but for its recipes, each with its words.
int test_problems()
{
    Scene good = two();
    good.recipes = {{4, "nodes", "Ring", "node 1\n\tx\n", ""},
                    {5, "abcdefghijklmnopqrstuvwxyzabcdef", "", "", "b"}};
    good.things[0].origin = {4, "7/12"};
    good.things[1].origin = {6, ""}; // one that is gone
    good.last_id = 6;
    MALLOY_CHECK_TRUE(problems(good).empty() && warnings(good).size() == warnings(two()).size());
    MALLOY_CHECK_TRUE(to_draft(good).draft.bodies == to_draft(two()).draft.bodies);
    MALLOY_CHECK_TRUE(open_draft(to_draft(good).draft).recipes.empty());
    MALLOY_CHECK_TRUE(find_recipe(good, 5) == &good.recipes[1] && find_recipe(good, 1) == nullptr);
    MALLOY_CHECK_EQ(label(good.recipes[0]) + ", " + label(good.recipes[1]),
                    std::string{"Ring, Recipe 5"});
    const Timeline run = begun(good);
    MALLOY_CHECK_TRUE(run.recipes() == good.recipes && run.origin(1) == (Origin{4, "7/12"}));
    MALLOY_CHECK_TRUE(run.now().things[0].origin == (Origin{4, "7/12"}) &&
                      run.now().things[1].origin == (Origin{6, ""}));

    const auto with = [&](auto change) {
        Scene scene = good;
        change(scene);
        const std::vector<Problem> found = problems(scene);
        const bool starts = Timeline::begin(scene).run.has_value();
        return found.size() != 1 || starts ? std::to_string(found.size()) + " problems"
                                           : found[0].field + "|" + describe(found[0]);
    };
    const std::string letters = "kind|Ring: its kind must be 1 to 32 lower-case letters";
    for (const char* const kind : {"", "Nodes", "no des", "node1", "n\xC3\xA9",
                                   "abcdefghijklmnopqrstuvwxyzabcdefg"})
    {
        MALLOY_CHECK_EQ(with([&](Scene& s) { s.recipes[0].kind = kind; }), letters);
    }
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].id = no_id; }),
                    std::string{"|Recipe 0: has no number of its own"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].id = 7; }),
                    std::string{"|Recipe 7: has no number of its own"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].id = 5; }),
                    std::string{"|Recipe 5: has the number of something else"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].id = 1; }),
                    std::string{"|Recipe 1: has the number of something else"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].id = 3; }),
                    std::string{"|Recipe 3: has the number of something else"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].name = "a\nb"; }),
                    std::string{"name|Recipe 4: a name must be one line, without control "
                                "characters"});
    for (const char* const text : {"a\r\n", "\x1B", "\x7F", "a\xC2\x85", "\x01"})
    {
        MALLOY_CHECK_EQ(with([&](Scene& s) { s.recipes[0].text = text; }),
                        std::string{"text|Ring: a text must have no control characters but tabs "
                                    "and line ends"});
    }
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].text = std::string(1, '\0'); }),
                    std::string{"text|Ring: a text must have no control characters but tabs and "
                                "line ends"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[1].built = "\xFF"; }),
                    std::string{"built|Recipe 5: a text must be valid UTF-8"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.recipes[0].text = "ok\n\xED\xA0\x80"; }),
                    std::string{"text|Ring: a text must be valid UTF-8"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.things[0].origin = {7, "a"}; }),
                    std::string{"origin|Star: comes from a recipe that has no number of its own"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.things[0].origin = {no_id, "a"}; }),
                    std::string{"origin|Star: has a name in a recipe and no recipe"});
    MALLOY_CHECK_EQ(with([](Scene& s) { s.things[0].origin = {4, "a\tb"}; }),
                    std::string{"origin|Star: has a name in its recipe that cannot be used: a "
                                "name must be one line, without control characters"});

    // The limits, each with what just fits.
    const std::string line(32000, 'x');
    MALLOY_CHECK_TRUE(text_error(line + '\n' + line).empty() && text_error("").empty());
    MALLOY_CHECK_EQ(text_error("a\n" + line + 'x'),
                    std::string{"a line of a text can have at most 32000 bytes"});
    MALLOY_CHECK_EQ(text_error(line + "\xC3\xA9"),
                    std::string{"a line of a text can have at most 32000 bytes"});
    std::string large(4194304, '\n');
    MALLOY_CHECK_TRUE(text_error(large).empty());
    large += '\n';
    MALLOY_CHECK_EQ(text_error(large), std::string{"a text can have at most 4194304 bytes"});
    large.pop_back();
    Scene full = two();
    for (int i = 0; i < 8; ++i)
    {
        full.recipes.push_back({++full.last_id, "nodes", {}, large, large});
    }
    MALLOY_CHECK_TRUE(problems(full).empty());
    Timeline heavy = begun(full);
    full.recipes.push_back({++full.last_id, "nodes", {}, "x", {}});
    MALLOY_CHECK_EQ(first(problems(full)),
                    std::string{"the texts of the recipes can have at most 67108864 bytes"});
    // Not by an edit or a build either, and then nothing has changed.
    const std::string over = "the recipes and what they built can have at most 67108864 bytes of "
                             "text";
    const Id ninth = heavy.new_id();
    MALLOY_CHECK_EQ(first(heavy.set_recipe(nodes(ninth, {}, "x"))), over);
    MALLOY_CHECK_TRUE(heavy.recipes().size() == 8 && !heavy.can_undo());
    MALLOY_CHECK_TRUE(heavy.set_recipe(nodes(ninth, {}, "")).empty());
    MALLOY_CHECK_EQ(first(heavy.change(Build{ninth, "x"})), over);
    MALLOY_CHECK_TRUE(heavy.changes().empty());
    MALLOY_CHECK_TRUE(heavy.change(Build{ninth, ""}).empty());
    MALLOY_CHECK_TRUE(write(heavy, 4, large.substr(1)).empty());
    MALLOY_CHECK_TRUE(heavy.change(Build{ninth, "x"}, "f").empty());
    MALLOY_CHECK_TRUE(heavy.change(Build{ninth, "y"}, "f").empty()); // in the place of the last
    MALLOY_CHECK_EQ(first(heavy.change(Build{ninth, "y"})), over);
    Record record = heavy.record();
    record.changes.push_back({0, 9, Build{ninth, "x"}});
    MALLOY_CHECK_EQ(first(Timeline::begin(record).problems), over);

    Scene many = two();
    for (int i = 0; i < 1000; ++i)
    {
        many.recipes.push_back({++many.last_id, "nodes", {}, {}, {}});
    }
    Timeline crowd = begun(many);
    MALLOY_CHECK_EQ(first(crowd.set_recipe(nodes(crowd.new_id(), "Last", {}))),
                    std::string{"Last: is one too many: a scene can have at most 1000 recipes"});
    many.recipes.push_back({++many.last_id, "nodes", {}, {}, {}});
    MALLOY_CHECK_EQ(first(problems(many)), std::string{"a scene can have at most 1000 recipes"});
    return 0;
}

// A call that is refused leaves the recipes, the run and the undo as they were.
int test_refused_calls()
{
    Timeline run = begun(two());
    run.set_recipe(nodes(run.new_id(), "Ring", "a"));
    run.go_to(5);
    write(run, 4, "b");
    run.undo();
    const Recipes before = run.recipes();
    const Id fresh = run.new_id();
    const auto same = [&] {
        return run.recipes() == before && run.start().recipes == before && run.can_redo() &&
               run.changes().empty() && run.tick() == 5;
    };
    const auto set = [&](Recipe recipe) { return first(run.set_recipe(std::move(recipe))); };
    MALLOY_CHECK_EQ(set(nodes(77, "New", "x")), std::string{"New: needs a new number of its own"});
    MALLOY_CHECK_EQ(set(nodes(no_id, "New", "x")),
                    std::string{"New: needs a new number of its own"});
    MALLOY_CHECK_EQ(set(nodes(1, "New", "x")), std::string{"New: needs a new number of its own"});
    MALLOY_CHECK_EQ(set(nodes(4, "Ring", "\r")),
                    std::string{"Ring: a text must have no control characters but tabs and line "
                                "ends"});
    MALLOY_CHECK_EQ(set({4, "", "Ring", "x", ""}),
                    std::string{"Ring: its kind must be 1 to 32 lower-case letters"});
    MALLOY_CHECK_TRUE(same());
    MALLOY_CHECK_EQ(first(run.change(Build{fresh, "x"})),
                    "Recipe " + std::to_string(fresh) + ": is not there");
    MALLOY_CHECK_EQ(first(run.change(Build{1, "x"})), std::string{"Recipe 1: is not there"});
    MALLOY_CHECK_EQ(first(run.change(Build{4, "\x1B"})),
                    std::string{"Recipe 4: a text must have no control characters but tabs and "
                                "line ends"});
    MALLOY_CHECK_EQ(first(run.change({Build{4, "x"}, Set{1, "mass", {-1}}})),
                    std::string{"Star: mass must be above 0"});
    MALLOY_CHECK_EQ(first(run.change(Add{{fresh, "New", ball(5), {fresh + 1, "a"}}})),
                    std::string{"New: comes from a recipe that has no number of its own"});
    MALLOY_CHECK_TRUE(same() && run.recipe(4)->built.empty() && run.origin(fresh) == Origin{});
    MALLOY_CHECK_FALSE(run.change(SetName{4, "Ring"}).empty()); // a recipe is no object
    MALLOY_CHECK_TRUE(same());

    // A number that was used is not new, and a recipe's is no object's.
    MALLOY_CHECK_EQ(first(run.change(Add{{4, "New", ball(5)}})),
                    std::string{"New: needs a new number of its own"});
    MALLOY_CHECK_TRUE(run.add(ball(5)).empty());
    MALLOY_CHECK_EQ(first(run.set_recipe(nodes(run.start().last_id, {}, {}))),
                    "Recipe " + std::to_string(run.start().last_id) +
                        ": needs a new number of its own");

    // A world is not touched by a build, whatever is in it.
    Worlds worlds = *Worlds::make(busy(ScenarioType::Rigid3D));
    const auto here = bits(worlds);
    MALLOY_CHECK_TRUE(worlds.apply(Build{77, "a\nb"}).empty() && bits(worlds) == here);
    for (const Id id : {no_id, max_id + 1, worlds.science(), Id{2}})
    {
        MALLOY_CHECK_EQ(first(worlds.apply(Build{id, ""})),
                        "Recipe " + std::to_string(id) + ": is built without a number of its own");
    }
    MALLOY_CHECK_TRUE(subject(Build{77, "a"}) == 77 && same_target(Build{7, "a"}, Build{7, "b"}));
    MALLOY_CHECK_FALSE(same_target(Build{7, "a"}, Build{8, "a"}));

    // What no run could have written.
    const auto begins = [](std::vector<TimedChange> changes) {
        Scene scene = two();
        scene.recipes.push_back(nodes(4, "Ring", ""));
        scene.last_id = 6;
        return first(Timeline::begin({scene, std::move(changes)}).problems);
    };
    MALLOY_CHECK_EQ(begins({{0, 1, Build{4, "a"}}, {0, 1, Build{5, "a"}}}), std::string{});
    for (const Id id : {no_id, Id{1}, Id{3}, Id{6}, Id{7}})
    {
        MALLOY_CHECK_EQ(begins({{0, 1, Build{id, "a"}}, {0, 1, Add{{6, {}, ball(5)}}}}),
                        "Recipe " + std::to_string(id) + ": is built without a number of its own");
    }
    MALLOY_CHECK_EQ(begins({{0, 1, Add{{4, "New", ball(5)}}}}),
                    std::string{"New: is added without a number of its own"});
    MALLOY_CHECK_EQ(begins({{0, 1, Add{{6, "New", ball(5), {7, "a"}}}}}),
                    std::string{"New: comes from a recipe that has no number of its own"});
    return 0;
}

// The oldest edits are forgotten past 64 MB, and never the last one.
int test_forgetting()
{
    Timeline run = begun(two());
    const Id id = run.new_id();
    const auto text = [](int i) {
        std::string out(3U << 20U, '\n'); // 3 MB, so 22 of them are 66
        out.replace(0, 3, std::to_string(100 + i));
        return out;
    };
    run.set_recipe(nodes(id, "Ring", text(0)));
    run.change(Set{1, "mass", {4.0}});
    for (int i = 1; i <= 40; ++i)
    {
        MALLOY_CHECK_TRUE(write(run, id, text(i)).empty());
    }
    int back = 0;
    while (run.undoes_edit())
    {
        run.undo();
        ++back;
        MALLOY_CHECK_TRUE(run.recipe(id)->text == text(40 - back));
    }
    MALLOY_CHECK_EQ(back, 21); // 63 MB, and the 22nd would be past 64
    MALLOY_CHECK_TRUE(run.can_undo() && run.changes().size() == 1);
    run.undo(); // the mass, which was done before those that are forgotten
    MALLOY_CHECK_TRUE(run.changes().empty() && !run.can_undo() && run.unsaved());
    MALLOY_CHECK_TRUE(run.recipe(id)->text == text(19));
    for (; run.can_redo(); --back)
    {
        run.redo();
    }
    MALLOY_CHECK_TRUE(back == -1 && run.recipe(id)->text == text(40));
    MALLOY_CHECK_TRUE(run.changes().size() == 1);
    return 0;
}

// --- Against a model ---

// What a run with recipes is, in the plainest way: every state is kept whole.
struct Model
{
    struct Act // something that undo() takes back
    {
        bool edit{false};
        bool moves{false}; // a group of more than names
        std::vector<std::pair<std::uint64_t, Change>> changes; // with their ticks
        Recipes before, after; // of an edit, without what was built
        std::uint64_t mark_before{0}, mark_after{0};
    };
    std::vector<Act> acts;
    std::vector<Act> undone;
    Recipes recipes; // as edited now
    std::uint64_t mark{0}; // of them
    std::uint64_t tick{0};
    std::string field; // of the last act, when it can be joined
    std::uint64_t marks{0};
    std::pair<std::vector<std::uint64_t>, std::uint64_t> saved{};

    std::vector<std::pair<std::uint64_t, Change>> changes() const
    {
        std::vector<std::pair<std::uint64_t, Change>> out;
        for (const Act& act : acts)
        {
            out.insert(out.end(), act.changes.begin(), act.changes.end());
        }
        return out;
    }
    std::pair<std::vector<std::uint64_t>, std::uint64_t> state() const
    {
        std::vector<std::uint64_t> groups;
        for (const Act& act : acts)
        {
            if (!act.edit)
            {
                groups.push_back(act.mark_after);
                groups.push_back(act.changes.size());
            }
        }
        return {groups, mark};
    }
    Recipes shown() const
    {
        Recipes out = recipes;
        for (Recipe& recipe : out)
        {
            for (const auto& [when, change] : changes())
            {
                const Build* const build = std::get_if<Build>(&change);
                if (build != nullptr && when <= tick && build->recipe == recipe.id)
                {
                    recipe.built = build->text;
                }
            }
        }
        return out;
    }
    void edit(Recipes next, const std::string& name)
    {
        undone.clear();
        if (name.empty() || name != field || !acts.back().edit)
        {
            acts.push_back({true, false, {}, recipes, {}, mark, 0});
        }
        recipes = std::move(next);
        mark = ++marks;
        acts.back().after = recipes;
        acts.back().mark_after = mark;
        field = name;
    }
    void change(std::vector<Change> group)
    {
        undone.clear();
        for (Act& act : acts)
        {
            std::erase_if(act.changes, [&](const auto& c) { return c.first > tick; });
        }
        std::erase_if(acts, [](const Act& act) { return !act.edit && act.changes.empty(); });
        Act act;
        for (Change& change : group)
        {
            act.moves = act.moves || !std::holds_alternative<SetName>(change);
            act.changes.emplace_back(tick, std::move(change));
        }
        act.mark_after = ++marks;
        acts.push_back(std::move(act));
        field.clear();
    }
    void undo()
    {
        field.clear();
        if (acts.empty())
        {
            return;
        }
        undone.push_back(acts.back());
        acts.pop_back();
        const Act& act = undone.back();
        if (act.edit)
        {
            recipes = act.before;
            mark = act.mark_before;
        }
        else if (act.moves)
        {
            tick = std::min(tick, act.changes.front().first);
        }
    }
    void redo()
    {
        field.clear();
        if (undone.empty())
        {
            return;
        }
        acts.push_back(undone.back());
        undone.pop_back();
        const Act& act = acts.back();
        if (act.edit)
        {
            recipes = act.after;
            mark = act.mark_after;
        }
        else if (act.moves)
        {
            tick = act.changes.back().first;
        }
    }
};

int test_random_runs()
{
    std::mt19937_64 random{20270102};
    const auto pick = [&](std::size_t n) { return static_cast<std::size_t>(random() % n); };
    std::size_t dropped = 0;
    std::size_t undos = 0;
    for (int round = 0; round < 60; ++round)
    {
        Scene scene = two();
        scene.recipes.push_back({4, "nodes", "Ring", "text", round % 2 == 0 ? "old" : ""});
        scene.last_id = 4;
        Timeline run = begun(Record{scene, {}}, round % 3 == 0 ? Keep{2, 1} : Keep{});
        Model model;
        model.recipes = scene.recipes;
        model.saved = model.state();
        std::map<Id, Origin> origins;
        const auto some_text = [&] {
            std::string out;
            for (std::size_t n = pick(6); n > 0; --n)
            {
                out += "ab\"\\ \n\t7"[pick(8)];
            }
            return out;
        };
        for (int i = 0; i < 150; ++i)
        {
            Recipes next = model.recipes;
            switch (pick(12))
            {
            case 0: // a new one
                next.push_back(nodes(run.new_id(), some_text().empty() ? "" : "N", some_text()));
                MALLOY_CHECK_TRUE(run.set_recipe(next.back()).empty());
                model.edit(next, {});
                break;
            case 1:
            case 2:
            case 3: // an edit
                if (!next.empty())
                {
                    const std::string field = pick(2) == 0 ? "" : "f";
                    const std::size_t at = field.empty() ? pick(next.size()) : 0;
                    next[at].text = some_text();
                    if (pick(4) == 0)
                    {
                        next[at].name += "!";
                    }
                    const bool real = next[at] != model.recipes[at];
                    MALLOY_CHECK_TRUE(run.set_recipe(next[at], field).empty());
                    if (real)
                    {
                        model.edit(next, field);
                    }
                }
                break;
            case 4:
                if (!next.empty() && pick(3) == 0)
                {
                    const std::size_t at = pick(next.size());
                    MALLOY_CHECK_TRUE(run.remove_recipe(next[at].id).empty());
                    next.erase(next.begin() + static_cast<std::ptrdiff_t>(at));
                    model.edit(next, {});
                }
                break;
            case 5:
            case 6: // a build
                if (!next.empty())
                {
                    const Recipe& from = next[pick(next.size())];
                    const std::string text = pick(2) == 0 ? from.text : some_text();
                    std::vector<Change> group{Build{from.id, text}};
                    for (std::size_t n = pick(3); n > 0; --n)
                    {
                        const Id id = run.new_id();
                        origins[id] = {from.id, std::to_string(n) + "/" + std::to_string(i)};
                        group.emplace_back(
                            Add{{id, {}, ball(5.0 + static_cast<double>(id)), origins[id]}});
                    }
                    const std::size_t before = run.changes().size();
                    MALLOY_CHECK_TRUE(run.change(group).empty());
                    dropped += run.changes().size() < before + group.size() ? 1 : 0;
                    model.change(group);
                }
                break;
            case 7: // another change, or a name
            {
                const Change one = pick(3) == 0
                                       ? Change{SetName{1, "Star " + std::to_string(i)}}
                                       : Change{Set{2, "mass", {0.1 + 0.001 * i}}};
                MALLOY_CHECK_TRUE(run.change(one).empty());
                model.change({one});
                break;
            }
            case 8:
                model.tick = pick(25);
                run.go_to(model.tick);
                break;
            case 9:
            case 10:
                undos += model.acts.empty() ? 0 : 1;
                for (std::size_t n = 1 + pick(4); n > 0; --n)
                {
                    run.undo();
                    model.undo();
                }
                break;
            default:
                if (pick(5) == 0)
                {
                    run.mark_saved();
                    model.saved = model.state();
                    model.field.clear();
                }
                for (std::size_t n = 1 + pick(3); n > 0; --n)
                {
                    run.redo();
                    model.redo();
                }
            }
            MALLOY_CHECK_TRUE(run.recipes() == model.shown());
            MALLOY_CHECK_TRUE(run.start().recipes == model.recipes);
            MALLOY_CHECK_EQ(run.tick(), model.tick);
            const auto changes = model.changes();
            MALLOY_CHECK_TRUE(std::equal(run.changes().begin(), run.changes().end(),
                                         changes.begin(), changes.end(),
                                         [](const TimedChange& a, const auto& b) {
                                             return a.tick == b.first && a.change == b.second;
                                         }));
            MALLOY_CHECK_EQ(run.can_undo(), !model.acts.empty());
            MALLOY_CHECK_EQ(run.can_redo(), !model.undone.empty());
            MALLOY_CHECK_EQ(run.undoes_edit(), !model.acts.empty() && model.acts.back().edit);
            MALLOY_CHECK_EQ(run.redoes_edit(), !model.undone.empty() && model.undone.back().edit);
            MALLOY_CHECK_EQ(run.unsaved(), model.state() != model.saved);
            for (const auto& [id, origin] : origins)
            {
                MALLOY_CHECK_TRUE(run.origin(id) == origin);
            }
        }
        // What it has come to is what its record gives, straight on and from a file.
        Timeline plain = begun(run.record());
        plain.go_to(run.tick());
        MALLOY_CHECK_TRUE(bits(plain.worlds()) == bits(run.worlds()));
        MALLOY_CHECK_TRUE(plain.recipes() == run.recipes());
        const std::string text = write_scene(to_file(run));
        OpenedScene file = opened(text);
        MALLOY_CHECK_TRUE(file.run.has_value() && write_scene(file.file) == text);
        MALLOY_CHECK_TRUE(file.run->changes() == run.changes());
        MALLOY_CHECK_TRUE(file.run->start().recipes == run.start().recipes);
        file.run->go_to(run.tick());
        MALLOY_CHECK_TRUE(file.run->recipes() == run.recipes());
        MALLOY_CHECK_TRUE(file.run->now().things == run.now().things);
        MALLOY_CHECK_FALSE(file.run->refused().has_value() || file.run->differs().has_value());
        for (const Thing& thing : run.now().things)
        {
            const auto from = origins.find(thing.id);
            MALLOY_CHECK_TRUE(thing.origin == (from == origins.end() ? Origin{} : from->second));
        }
        // And the scene of this moment begins as another run.
        const Timeline next = begun(run.now());
        MALLOY_CHECK_TRUE(next.recipes() == run.recipes() && !next.can_undo());
    }
    MALLOY_CHECK_TRUE(dropped > 50 && undos > 500);
    return 0;
}

// --- The file ---

const char* const start_of_file = "malloy_scene 1\nlast_id 12\nscience 1 nbody3d \"\"\n";

int test_reading_by_hand()
{
    const std::string text = std::string{start_of_file} + R"(recipe 9 nodes "Domino ring"
text "node 1 number 0 0"

# A comment between the lines is no part of them.
text ""
text "	say \"a\\b\""
built 9 same
recipe 10 script ""
text "x"
built 10
text "x"
text ""
recipe 11 nodes "Empty"
object 3 in 1 body3 "Domino 1" 1 2 3 4 5 6 7 from 9 "7/12"
object 4 in 1 body3 "" 1 9 3 4 5 6 7 from 8 ""
change 2 1 build 9 same
change 2 1 add 5 in 1 body3 "Domino 2" 1 7 7 7 0 0 0 from 9 "a \"b\""
change 3 2 build 8
text "gone"
text "for good"
change 4 3 build 11 same
change 4 3 build 10
)";
    OpenedScene got = opened(text);
    MALLOY_CHECK_TRUE(got.errors.empty() && got.run.has_value());
    const Scene& scene = got.file.record.start;
    const std::string ring = "node 1 number 0 0\n\n\tsay \"a\\b\"";
    MALLOY_CHECK_TRUE(scene.recipes == (Recipes{{9, "nodes", "Domino ring", ring, ring},
                                                {10, "script", "", "x", "x\n"},
                                                {11, "nodes", "Empty", "", ""}}));
    MALLOY_CHECK_TRUE(scene.things[0].origin == (Origin{9, "7/12"}) &&
                      scene.things[1].origin == (Origin{8, ""}));
    MALLOY_CHECK_TRUE(scene.things[0].object.values == (std::vector<double>{1, 2, 3, 4, 5, 6, 7}));
    const auto& changes = got.file.record.changes;
    MALLOY_CHECK_EQ(changes.size(), std::size_t{5});
    MALLOY_CHECK_TRUE(changes[0].change == Change(Build{9, ring}) &&
                      changes[2].change == Change(Build{8, "gone\nfor good"}) &&
                      changes[3].change == Change(Build{11, ""}) &&
                      changes[4].change == Change(Build{10, ""}));
    MALLOY_CHECK_TRUE(std::get<Add>(changes[1].change).thing.origin == (Origin{9, "a \"b\""}));
    got.run->go_to(3);
    MALLOY_CHECK_EQ(got.run->recipe(10)->built, std::string{"x\n"});
    MALLOY_CHECK_TRUE(got.run->origin(5) == (Origin{9, "a \"b\""}));
    MALLOY_CHECK_EQ(got.run->describe(changes[2].change), std::string{"Build Recipe 8"});
    got.run->go_to(4);
    MALLOY_CHECK_TRUE(got.run->recipe(10)->built.empty() && !got.run->refused());

    // As it is written: the whole of it, word for word.
    const std::string written = write_scene(got.file);
    const std::size_t from = written.find("recipe 9");
    MALLOY_CHECK_EQ(written.substr(from, written.find("\nstood_at") - from),
                    std::string{R"(recipe 9 nodes "Domino ring"
text "node 1 number 0 0"
text ""
text "	say \"a\\b\""
built 9 same
recipe 10 script ""
text "x"
built 10
text "x"
text ""
recipe 11 nodes "Empty"

object 3 in 1 body3 "Domino 1" 1 2 3 4 5 6 7 from 9 "7/12"
object 4 in 1 body3 "" 1 9 3 4 5 6 7 from 8 ""

change 2 1 build 9 same
change 2 1 add 5 in 1 body3 "Domino 2" 1 7 7 7 0 0 0 from 9 "a \"b\""
change 3 2 build 8
text "gone"
text "for good"
change 4 3 build 11 same
change 4 3 build 10)"});
    MALLOY_CHECK_EQ(write_scene(opened(written).file), written);

    // Without last_id it is the highest number that the file has, one that is gone included.
    const OpenedScene bare = opened("malloy_scene 1\nscience 1 nbody3d \"\"\n"
                                    "object 2 in 1 body3 \"\" 1 0 0 0 0 0 0 from 30 \"a\"");
    MALLOY_CHECK_TRUE(bare.run.has_value() && bare.run->start().last_id == 30);
    return 0;
}

// A scene without recipes is written as it always was, to the letter.
int test_old_files()
{
    Timeline run = begun(two());
    run.go_to(3);
    run.change({Push{2, {0.5, 0, 0}, {}}, SetName{1, "Sun"}});
    run.add(ball(9), "New");
    MALLOY_CHECK_EQ(write_scene(to_file(run)), std::string{R"(malloy_scene 1
name ""
units none
last_id 4

science 3 nbody3d ""
setting 3 dt 0.005
setting 3 steps 10000
setting 3 output_every 100
setting 3 g 1
setting 3 softening 0.05

object 1 in 3 body3 "Star" 5 0 0 0 0 0 0
object 2 in 3 body3 "Planet" 0.1 1 0 0 0 2.2 0

change 3 1 push 2 0.5 0 0
change 3 1 name 1 "Sun"
change 3 2 add 4 in 3 body3 "New" 0.001 9 0 0 0 0 0
stood_at 3
print 1 )"} + std::to_string(run.prints()[0].bits) + "\nprint 2 " +
                                       std::to_string(run.prints()[1].bits) + "\nprint 3 " +
                                       std::to_string(run.prints()[2].bits) + "\n");
    return 0;
}

// Every text comes back as it was, in each of its three places.
int test_texts_come_back()
{
    const std::string quotes(32000, '"'); // twice as long in a file, and it fits a line
    for (const std::string& text : std::vector<std::string>{
             "", "\n", "\n\n", "a", "a\n", "a\n\n", "\na", "a\n\nb", " a ", "\t", "\\", "\"",
             "\\\"", "text \"\"", "# no comment", "same", "\xC3\xA9\xE2\x80\xA8\xF0\x9F\x8E\xB2",
             quotes, quotes + '\n' + quotes + '\n'})
    {
        Scene scene = two();
        scene.recipes = {{4, "nodes", "Ring", text, {}}, {5, "nodes", {}, "other", text}};
        scene.last_id = 6;
        const Record record{scene, {{1, 1, Build{4, text}}, {2, 2, Build{5, text}},
                                    {3, 3, Build{6, text}}}};
        const OpenedScene got = opened(write_scene({record, 0, {}, {}}));
        MALLOY_CHECK_TRUE(got.run.has_value());
        MALLOY_CHECK_TRUE(got.file.record.start.recipes == scene.recipes);
        MALLOY_CHECK_TRUE(got.file.record.changes == record.changes);
    }
    return 0;
}

// The example in the guide to the format says what the guide says of it.
int test_the_guide()
{
    std::ifstream file(std::filesystem::path{MALLOY_SCENE_DIR} / ".." / "docs" /
                       "14_SCENE_FILE.md");
    std::stringstream guide;
    guide << file.rdbuf();
    const std::size_t from = guide.str().find("recipe 9 nodes");
    MALLOY_CHECK_TRUE(from != std::string::npos);
    OpenedScene got = opened("malloy_scene 1\nscience 1 rigid3d \"\"\n" +
                             guide.str().substr(from, guide.str().find("```", from) - from));
    MALLOY_CHECK_TRUE(got.errors.empty() && got.run.has_value());
    const std::string text = "node 1 number 0 0\n\nnode 2 ring 120 0";
    MALLOY_CHECK_TRUE(got.run->recipes() == (Recipes{{9, "nodes", "Domino ring", text, text}}));
    MALLOY_CHECK_TRUE(got.run->origin(3) == (Origin{9, "7/12"}));
    got.run->go_to(400);
    MALLOY_CHECK_TRUE(got.run->recipe(9)->built == "node 1 number 0 0" &&
                      !got.run->worlds().has(3) && !got.run->refused());
    return 0;
}

int test_refused_files()
{
    const std::string start = start_of_file;
    const std::string ring = start + "recipe 9 nodes \"Ring\"\ntext \"a\"\n";
    const std::string body = "object 3 in 1 body3 \"Moon\" 1 0 0 0 0 0 0";
    MALLOY_CHECK_EQ(refused(ring + body + " from 9 \"a\"\n"), std::string{"it was opened"});
    MALLOY_CHECK_EQ(refused(ring + "built 9\n"), std::string{"it was opened"});
    struct Case
    {
        std::string text;
        const char* reason;
    };
    const std::string no_text = "line 4: belongs to no recipe and nothing that was built above it";
    for (const Case& c : std::vector<Case>{
             {start + "text \"a\"\n", no_text.c_str()},
             {start + "recipe 9 nodes \"\"\nname \"x\"\ntext \"a\"\n",
              "line 6: belongs to no recipe and nothing that was built above it"},
             {ring + "built 9 same\ntext \"a\"\n",
              "line 7: belongs to no recipe and nothing that was built above it"},
             {ring + "change 1 1 build 9 same\ntext \"a\"\n",
              "line 7: belongs to no recipe and nothing that was built above it"},
             {ring + "text a\n", "line 6: needs the line of the text in quotes"},
             {ring + "text \"a\" \"b\"\n", "line 6: has more than it should, from '\"b\"'"},
             {ring + "text \"\xFF\"\n",
              "line 6: has a text that cannot be used: a text must be valid UTF-8"},
             {ring + "text \"\xC2\x9B\"\n",
              "line 6: has a text that cannot be used: a text must have no control characters but "
              "tabs and line ends"},
             {ring + "text \"\x1B\"\n", "line 6: has a control character"},
             {start + "recipe\n", "line 4: needs the number of the recipe"},
             {start + "recipe 9\n", "line 4: needs its kind"},
             {start + "recipe 9 nodes\n", "line 4: needs its name in quotes"},
             {start + "recipe 9 \"Ring\"\n", "line 4: needs its name in quotes"},
             {start + "recipe 9 Nodes \"Ring\"\n",
              "line 4: is a recipe that cannot be used: its kind must be 1 to 32 lower-case "
              "letters"},
             {start + "recipe 9 nodes \"Ring\" 5\n", "line 4: has more than it should, from '5'"},
             {start + "recipe 9 nodes \"Ring\" same\n",
              "line 4: has more than it should, from 'same'"},
             {start + "recipe 0 nodes \"Ring\"\n", "line 4: needs a number from 1 up"},
             {start + "recipe 1 nodes \"Ring\"\n",
              "line 4: has the number of what is on line 3"},
             {ring + "recipe 9 nodes \"Ring\"\n", "line 6: has the number of what is on line 4"},
             {start + "recipe 13 nodes \"Ring\"\n", "line 4: Recipe 13: has no number of its own"},
             {start + "built 9 same\n", "line 4: is about a recipe that is not above it: 9"},
             {ring + "built 9 same\nbuilt 9 same\n",
              "line 7: says a second time what this recipe built"},
             {ring + "built 9 twice\n", "line 6: has more than it should, from 'twice'"},
             {ring + "change 1 1 build 9 sames\n",
              "line 6: has more than it should, from 'sames'"},
             {ring + "change 1 1 build 8 same\n",
              "line 6: is the same as a recipe that is not above it"},
             {ring + "change 1 1 build 0\n", "line 6: needs the number of a recipe, from 1 up"},
             {ring + "change 1 1 build 9007199254740992\n",
              "line 6: needs the number of a recipe, from 1 up"},
             {ring + "change 1 1 build\n", "line 6: needs the number of a recipe"},
             {ring + "change 1 1 build 13\n", "Recipe 13: is built without a number of its own"},
             {ring + "change 1 1 build 1\n",
              "line 3: Recipe 1: is built without a number of its own"},
             {ring + "change 1 1 set 9 mass 1\n",
              "line 6: is about an object that is not above it: 9"},
             {start + body + " from\n", "line 4: needs the number of a recipe"},
             {start + body + " from 0 \"a\"\n", "line 4: needs the number of a recipe, from 1 up"},
             {start + body + " from 9\n", "line 4: needs its name in the recipe in quotes"},
             {start + body + " from 9 \"a\" b\n", "line 4: has more than it should, from 'b'"},
             {start + body + " of 9 \"a\"\n", "line 4: needs a number, not 'of'"},
             {start + body + " 1 from 9 \"a\"\n",
              "line 4: needs 7 numbers after the name, and has 8"},
             {start + body + " from 9 \"\xC2\x9B\"\n",
              "line 4: has a name that cannot be used: a name must be one line, without control "
              "characters"},
             {start + body + " from 13 \"a\"\n",
              "line 4: Moon: comes from a recipe that has no number of its own"},
             {start + "change 1 1 add" + body.substr(6) + " from 13 \"a\"\n",
              "line 4: Moon: comes from a recipe that has no number of its own"}})
    {
        MALLOY_CHECK_EQ(refused(c.text), std::string{c.reason});
    }

    // Sizes. A line, a text, and all of them, also when a short file says `same` of a long
    // one many times.
    const std::string line = "text \"" + std::string(32000, 'x') + "\"\n"; // 32,001 with its \n
    MALLOY_CHECK_EQ(refused(ring + "text \"" + std::string(32001, 'x') + "\"\n"),
                    std::string{"line 6: has a text that cannot be used: a line of a text can have "
                                "at most 32000 bytes"});
    std::string large = start + "recipe 9 nodes \"\"\n";
    for (int i = 0; i < 131; ++i) // 131 times 32,001 and one less is 4,192,130
    {
        large += line;
    }
    MALLOY_CHECK_EQ(refused(large + "text \"" + std::string(2173, 'x') + "\"\n"),
                    std::string{"it was opened"}); // 4,194,304
    MALLOY_CHECK_EQ(refused(large + "text \"" + std::string(2174, 'x') + "\"\n"),
                    std::string{"line 136: is too much: a text can have at most 4194304 bytes"});
    for (int i = 0; i < 16; ++i) // with the recipe itself this is 17 times 4,192,130
    {
        large += "change 1 1 build 9 same\n";
    }
    MALLOY_CHECK_EQ(refused(large),
                    std::string{"line 151: is too much: the recipes and what they built can have "
                                "at most 67108864 bytes of text"});
    large.erase(large.size() - 24);
    MALLOY_CHECK_EQ(refused(large), std::string{"it was opened"});
    std::string many = "malloy_scene 1\nscience 1 nbody3d \"\"\n";
    for (int i = 2; i < 1003; ++i)
    {
        many += "recipe " + std::to_string(i) + " nodes \"\"\n";
    }
    MALLOY_CHECK_EQ(refused(many),
                    std::string{"line 1003: is one too many: a file has at most 1000 recipes"});
    return 0;
}

int test_saving()
{
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() /
        ("malloy_recipe_tests_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(folder);
    const std::string path = (folder / "a.mscene").string();
    Timeline run = begun(two());
    const Id id = run.new_id();
    run.set_recipe(nodes(id, "Ring", "a\nb\n"));
    run.change({Build{id, "a"}, Add{{run.new_id(), {}, ball(4), {id, "1"}}}});
    const SceneFile file = to_file(run);
    MALLOY_CHECK_EQ(save_scene(path, file, false), std::string{});
    const OpenedScene back = open_scene_file(path);
    MALLOY_CHECK_TRUE(back.run->recipes() == run.recipes() && back.run->now().things ==
                                                                 run.now().things);
    MALLOY_CHECK_FALSE(back.run->unsaved());

    // What would not come back is not saved, rather than saved without it.
    for (const char* const text : {"a\r", "a\x1B" "b", "\xFF"})
    {
        SceneFile bad = file;
        bad.record.start.recipes[0].text = text;
        MALLOY_CHECK_TRUE(save_scene(path, bad, true).find("cannot be written") !=
                          std::string::npos);
        bad = file;
        bad.record.changes[0].change = Build{id, text};
        MALLOY_CHECK_TRUE(save_scene(path, bad, true).find("cannot be written") !=
                          std::string::npos);
    }
    MALLOY_CHECK_EQ(write_scene(open_scene_file(path).file), write_scene(file));
    std::filesystem::remove_all(folder);
    return 0;
}

// Files with something broken in them are refused or opened, and what is opened comes back
// as itself.
int test_broken_files()
{
    Timeline run = begun(two());
    const Id one = run.new_id();
    const Id other = run.new_id();
    run.set_recipe(nodes(one, "Ring", "node 1 number 0 0\n\nlink \"a\\b\"\n"));
    run.set_recipe(nodes(other, "", "x"));
    for (const Id id : {one, other, one})
    {
        run.go_to(run.tick() + 3);
        const Id added = run.new_id();
        run.change({Build{id, run.recipe(id)->text},
                    Add{{added, {}, ball(5.0 + static_cast<double>(added)), {id, "7/1"}}}});
        write(run, id, run.recipe(id)->text + "more\n");
    }
    run.change(Build{other, run.recipe(other)->text});
    const std::string whole = write_scene(to_file(run));
    MALLOY_CHECK_TRUE(whole.find(" same") != std::string::npos);
    std::mt19937_64 random{20270103};
    int taken = 0;
    for (int i = 0; i < 4000; ++i)
    {
        std::string text = whole;
        for (std::uint64_t n = 1 + random() % 3; n > 0; --n)
        {
            const std::size_t at = random() % text.size();
            switch (random() % 5)
            {
            case 0:
                text[at] = static_cast<char>(random() % 256);
                break;
            case 1:
                text.erase(at, random() % 20);
                break;
            case 2:
                text.insert(at, text.substr(random() % text.size(), random() % 40));
                break;
            case 3: // a whole line goes, or comes twice
            {
                const std::size_t from = text.rfind('\n', at) + 1;
                const std::size_t to = std::min(text.find('\n', at), text.size() - 1) + 1;
                const std::string line = text.substr(from, to - from);
                text.replace(from, line.size(), random() % 2 == 0 ? "" : line + line);
                break;
            }
            default:
                text[at] = "0123456789 \"\\-.e\n"[random() % 17];
            }
        }
        OpenedScene got = opened(text);
        MALLOY_CHECK_TRUE(got.run.has_value() == got.errors.empty());
        if (got.run)
        {
            ++taken;
            const std::string again = write_scene(got.file);
            const OpenedScene back = opened(again);
            MALLOY_CHECK_TRUE(back.run.has_value() && write_scene(back.file) == again);
            MALLOY_CHECK_TRUE(back.run->start().recipes == got.run->start().recipes);
            got.run->go_to(12);
        }
    }
    MALLOY_CHECK_TRUE(taken > 200 && taken < 3800);
    return 0;
}
} // namespace

int recipe_tests()
{
    return test_one_undo_for_both() != 0 || test_edits_move_nothing() != 0 || test_fields() != 0 ||
                   test_removing() != 0 || test_unsaved() != 0 || test_problems() != 0 ||
                   test_refused_calls() != 0 || test_forgetting() != 0 ||
                   test_random_runs() != 0 || test_reading_by_hand() != 0 ||
                   test_old_files() != 0 || test_texts_come_back() != 0 ||
                   test_the_guide() != 0 || test_refused_files() != 0 || test_saving() != 0 || test_broken_files() != 0
               ? 1
               : 0;
}
