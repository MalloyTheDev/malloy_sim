#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <set>

#include <malloy/nodes/rebuild.hpp>
#include <malloy/script/for_nodes.hpp>

#include "../nodes/examples.hpp"
#include "../test_check.hpp"

// Nodes that are made of a script: what they make, who may run them, and where they stop.
using namespace node_tests;
namespace script = malloy::script;

namespace
{
constexpr const char* stair = R"(local steps = param("Steps", 3, 1, 50)
local rise = param("Rise", 0.2, 0.05, 1.0)
for i = 1, steps do
  box{name = "step " .. i, size = {1, 0.3, rise}, at = {0, (i - 1) * 0.3, (i - 0.5) * rise}, mass = 2}
end
ball{radius = 0.1, at = {0, 0, steps * rise + 0.1}, mass = 1}
)";

// A script as a node in the graph, wired to "Put in scene".
int add(Document& document, const std::string& text, const Scene& scene, Allowed& allowed,
        std::string& id, const TestIds& ids)
{
    const script::NodePorts ports = script::ports_of(text, scene);
    must(ports.error);
    must(add_script_node(document, "Stair", ports.ports, text, allowed, id, ids));
    const int use = node(document, "", Kind::Mine, id);
    const int put = node(document, "", Kind::Put);
    wire(document, "", use, ports.ports.back().number, put, 1);
    return use;
}
const Port& input(const Document& document, const std::string& id, const std::string& word)
{
    return *std::ranges::find_if(document.definitions.at(id).ports,
                                 [&](const Port& p) { return p.word == word && !p.gone; });
}

int test_making()
{
    const Scene scene = rigid();
    const script::NodePorts ports = script::ports_of(stair, scene);
    NODES_CHECK(ports.error.empty() && ports.ports.size() == 3, ports.error);
    const Port& steps = ports.ports[0];
    MALLOY_CHECK_TRUE(steps.word == "Steps" && steps.start == 3 && steps.lowest == 1 &&
                      steps.highest == 50 && steps.whole);
    MALLOY_CHECK_TRUE(!ports.ports[1].whole && ports.ports[2].out && ports.ports[2].things);
    MALLOY_CHECK_TRUE(script::ports_of("box{", scene).error.find("line 1") != std::string::npos);

    const TestIds ids{.seed = "script"};
    Document document;
    Allowed allowed;
    std::string id;
    const int use = add(document, stair, scene, allowed, id, ids);
    Scripts scripts{script::for_nodes(), allowed};
    const Built built = build(document, scene, scripts);
    NODES_CHECK(built.items.size() == 4, built.error);
    // By hand: step 3 is at (0, 0.6, 0.5), and the ball on top at 0.7.
    MALLOY_CHECK_TRUE(built.items[2].item == "1=step 3" && built.items[2].name == "step 3");
    MALLOY_CHECK_NEAR(distance(vec(built.items[2], "px"), {0, 0.6, 0.5}), 0.0, 1e-15);
    MALLOY_CHECK_NEAR(vec(built.items[2], "hx").z, 0.1, 1e-16);
    MALLOY_CHECK_TRUE(built.items[3].item == "1#4" && built.items[3].name == "Stair 4");
    MALLOY_CHECK_NEAR(vec(built.items[3], "px").z, 0.7, 1e-15);
    must(set_value(document, "", use, steps.number, 5));
    MALLOY_CHECK_EQ(build(document, scene, scripts).items.size(), std::size_t{6});
    MALLOY_CHECK_FALSE(set_value(document, "", use, steps.number, 2.5).empty());

    // The text holds all of it, and somebody else's program does not run it before it may.
    Document again;
    must(read_document(write(document), again));
    MALLOY_CHECK_TRUE(write(again) == write(document) &&
                      again.definitions.at(id).script == stair);
    const Scripts stranger{script::for_nodes(), {}};
    MALLOY_CHECK_EQ(build(again, scene, stranger).error,
                    std::string{"Stair: Its script has not been allowed on this computer yet."});
    MALLOY_CHECK_TRUE(compare({}, again.definitions, {})[0].script_waits);
    MALLOY_CHECK_FALSE(compare({}, again.definitions, allowed)[0].script_waits);
    // One letter more and it is another script.
    again.definitions.at(id).script += " ";
    MALLOY_CHECK_TRUE(build(again, scene, scripts).error.find("not been allowed") !=
                      std::string::npos);

    // The list is kept in a file, and a damaged one allows nothing.
    Allowed read;
    MALLOY_CHECK_TRUE(read_allowed(write_allowed(allowed), read).empty() && read == allowed);
    MALLOY_CHECK_FALSE(read_allowed(write_allowed(allowed) + "zz\n", read).empty());
    MALLOY_CHECK_TRUE(read == allowed && !read_allowed("x", read).empty() &&
                      !read_allowed("", read).empty());
    return 0;
}

// Another text in the same node: what it asks for decides its inputs, by their names.
int test_changing()
{
    const Scene scene = rigid();
    const TestIds ids{.seed = "change"};
    Document document;
    Allowed allowed;
    std::string id;
    const int use = add(document, stair, scene, allowed, id, ids);
    must(rename_port(document, id, 1, "How many", allowed));
    must(set_value(document, "", use, 1, 4));
    must(set_value(document, "", use, 2, 0.5));
    // The same script with the line ends of Windows is the same script.
    Document windows = document;
    std::string lines = stair;
    for (std::size_t at = lines.find('\n'); at != std::string::npos;
         at = lines.find('\n', at + 2))
    {
        lines.insert(at, 1, '\r');
    }
    must(set_script(windows, id, lines, script::ports_of(lines, scene).ports, allowed, ids));
    MALLOY_CHECK_TRUE(windows.definitions.at(id).script == stair && lines != stair);
    MALLOY_CHECK_TRUE(fingerprint(windows.definitions.at(id)) ==
                      fingerprint(document.definitions.at(id)));

    const std::string other =
        "local n = param('Steps', 2, 1, 9)\nlocal wide = param('Wide', 1.5)\n"
        "for i = 1, n do box{name = 's' .. i, size = {wide, 1, 1}, at = {0, 2 * i, 0.5}, mass = "
        "1} end\n";
    must(set_script(document, id, other, script::ports_of(other, scene).ports, allowed, ids));
    MALLOY_CHECK_TRUE(input(document, id, "Steps").number == 1 &&
                      input(document, id, "Steps").label == "How many");
    MALLOY_CHECK_TRUE(input(document, id, "Steps").highest == 9 &&
                      input(document, id, "Wide").number >= 1000);
    MALLOY_CHECK_TRUE((leftovers(document) ==
                       std::vector<std::string>{"Stair: 0.5 is kept for Rise, which is gone."}));
    Built built = build(document, scene, {script::for_nodes(), allowed});
    NODES_CHECK(built.items.size() == 4 && vec(built.items[0], "hx").x == 0.75, built.error);
    // And back: what was typed for it is there again.
    must(set_script(document, id, stair, script::ports_of(stair, scene).ports, allowed, ids));
    built = build(document, scene, {script::for_nodes(), allowed});
    NODES_CHECK(built.items.size() == 5 && vec(built.items[0], "hx").z == 0.25, built.error);
    // A unit that somebody gave an input stays with it when the script changes.
    int length = 0;
    must(change_unit(document, {}, id, 2, "m", 0.3, allowed, &length, ids));
    must(set_script(document, id, std::string{stair} + "-- more\n",
                    script::ports_of(stair, scene).ports, allowed, ids));
    MALLOY_CHECK_TRUE(input(document, id, "Rise").unit == "m" &&
                      input(document, id, "Rise").number == length);
    wire(document, "", number_node(document, "Rise", "m", 0.4), 2, use, length);
    built = build(document, scene, {script::for_nodes(), allowed});
    NODES_CHECK(built.items.size() == 5 && vec(built.items[0], "hx").z == 0.2, built.error);

    // An input that the script does not ask for, and a script that is wrong, by its line.
    must(set_script(document, id, "box{}", script::ports_of(stair, scene).ports, allowed, ids));
    MALLOY_CHECK_TRUE(build(document, scene, {script::for_nodes(), allowed})
                          .error.starts_with("Stair: The script: line 1"));
    must(set_script(document, id, "ball{radius = 1, mass = 1}",
                    script::ports_of(stair, scene).ports, allowed, ids));
    MALLOY_CHECK_EQ(build(document, scene, {script::for_nodes(), allowed}).error,
                    std::string{"Stair: The script does not ask for Steps."});
    return 0;
}

// In a run: a script that makes another kind of thing under the same name takes the old one
// out and puts a new one in. And its springs hold what they say.
int test_building()
{
    malloy::scene::Timeline run = std::move(*malloy::scene::Timeline::begin(rigid()).run);
    const TestIds ids{.seed = "run"};
    Document document;
    Allowed allowed;
    std::string id;
    const std::string shape = "box{name = 'a', size = {1, 1, 1}, at = {0, 0, 0.5}, mass = 1}\n"
                              "box{name = 'b', size = {1, 1, 1}, at = {3, 0, 0.5}, mass = 1}";
    add(document, shape, run.now(), allowed, id, ids);
    const malloy::scene::Id recipe = run.new_id();
    MALLOY_CHECK_TRUE(run.set_recipe({recipe, "nodes", "", write(document), {}}).empty());
    MALLOY_CHECK_TRUE(build_into(run, recipe, {script::for_nodes(), allowed}).ok());
    run.go_to(5);
    must(set_script(document, id,
                    "ball{name = 'a', radius = 0.5, at = {0, 0, 0.5}, mass = 1}\n"
                    "box{name = 'b', size = {1, 1, 1}, at = {3, 0, 0.5}, mass = 2}",
                    {}, allowed, ids));
    MALLOY_CHECK_TRUE(run.set_recipe({recipe, "nodes", "", write(document), {}}).empty());
    const BuiltInto built = build_into(run, recipe, {script::for_nodes(), allowed});
    NODES_CHECK(built.ok() && built.rebuilt.added == 1 && built.rebuilt.removed == 1 &&
                    built.rebuilt.changed == 1,
                built.rebuilt.error);
    // The script that it was built with need not be allowed any more: the run knows what came
    // of it.
    must(set_script(document, id, "ball{name = 'c', radius = 0.5, at = {0, 0, 0.5}, mass = 1}",
                    {}, allowed, ids));
    const Allowed only_new{fingerprint(document.definitions.at(id))};
    MALLOY_CHECK_TRUE(run.set_recipe({recipe, "nodes", "", write(document), {}}).empty());
    BuiltInto again = build_into(run, recipe, {script::for_nodes(), only_new});
    NODES_CHECK(again.ok() && again.rebuilt.added == 1 && again.rebuilt.removed == 2,
                again.rebuilt.error);

    // A run that begins with things from a script that may not run here: nobody can say what
    // it gave them, so they stay as they are, and go when their node goes.
    malloy::scene::Timeline later = std::move(*malloy::scene::Timeline::begin(run.now()).run);
    Document with_ball = document;
    node(with_ball, "", Kind::Ball);
    wire(with_ball, "", 3, 6, 2, 1);
    MALLOY_CHECK_TRUE(later.set_recipe({recipe, "nodes", "", write(with_ball), {}}).empty());
    MALLOY_CHECK_FALSE(
        build_into(later, recipe, {script::for_nodes(), {}}).ok()); // not allowed now
    // Once another script is allowed in its place, values that nobody can compare stay.
    Document heavier = document;
    must(set_script(heavier, id, "ball{name = 'c', radius = 0.5, at = {0, 0, 0.5}, mass = 8}", {},
                    allowed, ids));
    malloy::scene::Timeline third = std::move(*malloy::scene::Timeline::begin(run.now()).run);
    MALLOY_CHECK_TRUE(third.set_recipe({recipe, "nodes", "", write(heavier), {}}).empty());
    again = build_into(third, recipe,
                       {script::for_nodes(), {fingerprint(heavier.definitions.at(id))}});
    NODES_CHECK(again.ok() && again.rebuilt.unsure == 1 && again.rebuilt.changes.size() == 1,
                again.rebuilt.error);
    must(remove_node(with_ball, "", 1));
    MALLOY_CHECK_TRUE(later.set_recipe({recipe, "nodes", "", write(with_ball), {}}).empty());
    again = build_into(later, recipe, {script::for_nodes(), {}});
    NODES_CHECK(again.ok() && again.rebuilt.added == 1 && again.rebuilt.removed == 1,
                again.rebuilt.error);

    // A script may make another kind of thing under one name. That is another thing then, and
    // what the nodes gave it is known from there on.
    const std::string either =
        "local round = param('round', 0, 0, 1)\nlocal m = param('m', 1)\n"
        "if round == 1 then ball{name = 'A', at = {0, 0, 1}, radius = 0.5, mass = m}\n"
        "else box{name = 'A', at = {0, 0, 1}, size = {1, 1, 1}, mass = m} end";
    Document kinds;
    std::string kinds_id;
    const std::vector<Port> asks = script::ports_of(either, rigid()).ports;
    must(add_script_node(kinds, "Either", asks, either, allowed, kinds_id, ids));
    const int use = node(kinds, "", Kind::Mine, kinds_id);
    const int put = make(kinds, Kind::Put, {}, {{use, asks.back().number, 1}});
    malloy::scene::Timeline changing = std::move(*malloy::scene::Timeline::begin(rigid()).run);
    const malloy::scene::Id given = changing.new_id();
    const auto build_kinds = [&]
    {
        MALLOY_CHECK_TRUE(changing.set_recipe({given, "nodes", "", write(kinds), {}}).empty());
        const BuiltInto made = build_into(changing, given, {script::for_nodes(), allowed});
        NODES_CHECK(made.ok(), made.ok() ? "" : describe(made.problems.front()));
        return 0;
    };
    const auto mass = [&](ObjectKind kind)
    {
        for (malloy::scene::Thing& thing : changing.worlds().things())
        {
            if (thing.object.kind == kind)
            {
                return malloy::scenario::values_of(thing.object, "mass")[0];
            }
        }
        return Real{0};
    };
    MALLOY_CHECK_TRUE(build_kinds() == 0);
    must(set_value(kinds, "", use, asks[0].number, 1));
    MALLOY_CHECK_TRUE(build_kinds() == 0 && mass(ObjectKind::Sphere3) == 1);
    must(set_value(kinds, "", use, asks[1].number, 5));
    MALLOY_CHECK_TRUE(build_kinds() == 0 && mass(ObjectKind::Sphere3) == 5);
    must(remove_node(kinds, "", put));
    MALLOY_CHECK_TRUE(build_kinds() == 0 && build_kinds() == 0);

    // The ends of a spring move along, turn round, and never meet on the way.
    malloy::scene::Timeline beads = std::move(
        *malloy::scene::Timeline::begin(malloy::scene::blank_scene(ScenarioType::Springs3D)).run);
    const auto joining = [](const std::string& a, const std::string& b)
    {
        return "local p = {}\nfor i = 1, 4 do p[i] = bead{name = 'p' .. i, mass = 1, at = {i, i "
               "* i, 0}} end\n"
               "spring{name = 's', a = p[" +
               a + "], b = p[" + b + "], length = 1, stiffness = 1}";
    };
    Document moving;
    std::string moving_id;
    add(moving, joining("1", "2"), beads.now(), allowed, moving_id, ids);
    const malloy::scene::Id row = beads.new_id();
    for (const auto& [a, b] : {std::pair{"1", "2"},
                               {"2", "3"},
                               {"1", "2"},
                               {"2", "1"},
                               {"4", "2"},
                               {"2", "4"},
                               {"1", "3"}})
    {
        must(set_script(moving, moving_id, joining(a, b), {}, allowed, ids));
        MALLOY_CHECK_TRUE(beads.set_recipe({row, "nodes", "", write(moving), {}}).empty());
        const BuiltInto made = build_into(beads, row, {script::for_nodes(), allowed});
        NODES_CHECK(made.ok(), made.ok() ? "" : describe(made.problems.front()));
        std::set<std::string> ends;
        for (const malloy::scene::Thing& thing : beads.worlds().things())
        {
            if (thing.object.kind == ObjectKind::Spring)
            {
                for (const char* const end : {"a", "b"})
                {
                    ends.insert(beads
                                    .origin(static_cast<malloy::scene::Id>(
                                        malloy::scenario::values_of(thing.object, end)[0]))
                                    .item);
                }
            }
        }
        MALLOY_CHECK_TRUE(
            (ends == std::set<std::string>{"1=p" + std::string{a}, "1=p" + std::string{b}}));
    }

    // An end that a hand moved stays there when the script only names the two the other way round.
    std::map<std::string, malloy::scene::Id> ids_of;
    malloy::scene::Id spring = malloy::scene::no_id;
    for (const malloy::scene::Thing& thing : beads.worlds().things())
    {
        ids_of[beads.origin(thing.id).item] = thing.id;
        spring = thing.object.kind == ObjectKind::Spring ? thing.id : spring;
    }
    MALLOY_CHECK_TRUE(
        beads.change(malloy::scene::Set{spring, "b", {static_cast<Real>(ids_of.at("1=p4"))}})
            .empty());
    must(set_script(moving, moving_id, joining("3", "1"), {}, allowed, ids));
    MALLOY_CHECK_TRUE(beads.set_recipe({row, "nodes", "", write(moving), {}}).empty());
    MALLOY_CHECK_TRUE(build_into(beads, row, {script::for_nodes(), allowed}).ok());
    // An end that a hand moved stays when the script moves the other one. And once what it held
    // is gone it is the script's again, for good.
    const auto spring_at = [&]
    {
        std::string out;
        for (const malloy::scene::Thing& thing : beads.worlds().things())
        {
            if (thing.object.kind == ObjectKind::Spring)
            {
                for (const char* const end : {"a", "b"})
                {
                    out += beads
                               .origin(static_cast<malloy::scene::Id>(
                                   malloy::scenario::values_of(thing.object, end)[0]))
                               .item.substr(3);
                }
                spring = thing.id;
            }
        }
        return out;
    };
    MALLOY_CHECK_EQ(spring_at(), std::string{"14"});
    const auto give = [&](const std::string& text)
    {
        must(set_script(moving, moving_id, text, {}, allowed, ids));
        return beads.set_recipe({row, "nodes", "", write(moving), {}}).empty() &&
               build_into(beads, row, {script::for_nodes(), allowed}).ok();
    };
    MALLOY_CHECK_TRUE(give(joining("2", "1")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"24"});
    MALLOY_CHECK_TRUE(give(joining("2", "3")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"24"});
    // Turned round in a run that begins so, it is no hand's.
    beads = std::move(
        *malloy::scene::Timeline::begin(malloy::scene::blank_scene(ScenarioType::Springs3D)).run);
    while (beads.new_id() < row)
    {
    }
    MALLOY_CHECK_TRUE(give(joining("1", "2")) && give(joining("2", "1")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"12"});
    beads = std::move(*malloy::scene::Timeline::begin(beads.now()).run);
    const malloy::scene::Record turned = beads.record();
    MALLOY_CHECK_TRUE(give(joining("2", "3")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"23"});
    beads = std::move(*malloy::scene::Timeline::begin(turned).run);
    MALLOY_CHECK_TRUE(give(joining("3", "1")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"31"});
    for (const malloy::scene::Thing& thing : beads.worlds().things())
    {
        ids_of[beads.origin(thing.id).item] = thing.id;
    }
    MALLOY_CHECK_TRUE(
        beads.change(malloy::scene::Set{spring, "a", {static_cast<Real>(ids_of.at("1=p4"))}})
            .empty());
    std::string fewer = joining("3", "1");
    fewer.replace(fewer.find("1, 4"), 4, "1, 3");
    MALLOY_CHECK_TRUE(give(fewer));
    MALLOY_CHECK_EQ(spring_at(), std::string{"31"});
    MALLOY_CHECK_TRUE(give(joining("2", "1")));
    MALLOY_CHECK_EQ(spring_at(), std::string{"21"});

    const Scene soft = malloy::scene::blank_scene(ScenarioType::Springs3D);
    std::ifstream file(std::filesystem::path{MALLOY_SCRIPT_DIR} / "swinging_chain.lua",
                       std::ios::binary);
    const std::string chain{std::istreambuf_iterator<char>{file}, {}};
    Document hanging;
    std::string chain_id;
    add(hanging, chain, soft, allowed, chain_id, ids);
    const Built links = build(hanging, soft, {script::for_nodes(), allowed});
    NODES_CHECK(links.items.size() == 41, links.error);
    std::size_t springs = 0;
    for (const Item& item : links.items)
    {
        if (item.object.kind == ObjectKind::Spring)
        {
            ++springs;
            MALLOY_CHECK_TRUE(item.a != item.b && !item.a.empty());
            MALLOY_CHECK_TRUE(std::ranges::count(links.items, item.a, &Item::item) == 1 &&
                              std::ranges::count(links.items, item.b, &Item::item) == 1);
        }
    }
    MALLOY_CHECK_EQ(springs, std::size_t{20});
    return 0;
}

// The limits are for all scripts of a build together, or a node that is used thirty times
// would get them thirty times.
int test_limits()
{
    const TestIds ids{.seed = "many"};
    Document document;
    Allowed allowed;
    std::string id;
    add(document,
        "local n = param('n', 20000)\nlocal sum = 0\nfor i = 1, n do sum = sum + i end\n"
        "ball{radius = 1, mass = 1}",
        rigid(), allowed, id, ids);
    Limits limits;
    limits.script_instructions = 300'000;
    const Scripts scripts{script::for_nodes(), allowed};
    NODES_CHECK(build(document, rigid(), scripts, limits).ok(),
                build(document, rigid(), scripts, limits).error);
    for (int i = 0; i < 29; ++i)
    {
        wire(document, "", node(document, "", Kind::Mine, id), 2, 2, 1);
    }
    const Built stopped = build(document, rigid(), scripts, limits);
    NODES_CHECK(stopped.error.find("The scripts of these nodes together took too long") !=
                    std::string::npos,
                stopped.error);
    MALLOY_CHECK_TRUE(stopped.items.empty());
    limits.script_instructions = 5'000'000;
    NODES_CHECK(build(document, rigid(), scripts, limits).items.size() == 30,
                build(document, rigid(), scripts, limits).error);

    // A number that the script would move into its own range is refused, and not changed.
    must(set_script(document, id,
                    "for i = 1, param('n', 3, 1, 5) do ball{radius = 1, mass = 1} end",
                    script::ports_of("param('n', 3, 1, 5)", rigid()).ports, allowed, ids));
    must(set_range(document, id, 1, 3, 1, 100, allowed));
    must(set_value(document, "", 1, 1, 50));
    NODES_CHECK(build(document, rigid(), {script::for_nodes(), allowed}).error ==
                    "Stair: The script: it does not take 50 for n. It would use 5.",
                build(document, rigid(), {script::for_nodes(), allowed}).error);

    // One that never ends is stopped, and so is one that nobody waits for.
    Document endless;
    add(endless, "ball{radius = 1, mass = 1}", rigid(), allowed, id, ids);
    must(set_script(endless, id, "while true do end", {}, allowed, ids));
    limits.script_instructions = 1'000'000;
    const Built never = build(endless, rigid(), {script::for_nodes(), allowed}, limits);
    MALLOY_CHECK_TRUE(never.error.starts_with("Stair: The script:"));
    std::atomic<bool> stop{true};
    limits.script_instructions = 50'000'000;
    MALLOY_CHECK_FALSE(build(endless, rigid(), {script::for_nodes(&stop), allowed}, limits).ok());
    return 0;
}
} // namespace

int node_script_tests()
{
    return test_making() != 0 || test_changing() != 0 || test_building() != 0 ||
                   test_limits() != 0
               ? 1
               : 0;
}
