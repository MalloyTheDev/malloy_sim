// Water in tanks, pipes and pumps as the science of a scene (ADR 0026): what its fields change
// and what they refuse, the change "pour", what goes with a tank that is taken out or lifted,
// what the inspector reads, and that a scene runs as the library does.
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/pipes/pipes.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scene/answers.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/scene/ready.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using malloy::pipes::kOutside;
using malloy::pipes::Pipe;
using malloy::pipes::PipeWorld;
using malloy::pipes::Vessel;
using malloy::pipes::VesselKind;
using Values = std::vector<std::pair<const char*, std::vector<double>>>;

Worlds worlds_of(const Scene& scene) { return Worlds::make(scene).value(); }

Object made_of(ObjectKind kind, const Values& values)
{
    Object out = made(kind, {});
    for (const auto& [name, numbers] : values)
    {
        const auto at = malloy::scenario::values_of(out, name);
        std::copy(numbers.begin(), numbers.end(), at.begin());
    }
    return out;
}

// The field and the sentence of the first problem of a scene that has a tank (1), a junction
// (2), a lake (3) and this.
std::string about(ObjectKind kind, const Values& values)
{
    Scene scene = blank_scene(ScenarioType::Pipes);
    add(scene, made(ObjectKind::Tank, {}));
    add(scene, made(ObjectKind::Junction, {}));
    add(scene, made(ObjectKind::Lake, {}));
    number_from_one(scene);
    Object object = made_of(kind, values);
    if (kind == ObjectKind::Pipe &&
        std::none_of(values.begin(), values.end(),
                     [](const auto& v) { return std::string{v.first} == "from"; }))
    {
        malloy::scenario::values_of(object, "from")[0] = 1;
        malloy::scenario::values_of(object, "to")[0] = 0; // as an object of a draft it is -1
    }
    const Id id = add(scene, std::move(object), "It");
    const std::vector<Problem> found = problems(scene);
    if (found.empty())
    {
        return "";
    }
    return (found.front().id == id ? "" : "another: ") + found.front().field + ": " +
           found.front().reason;
}

int test_what_is_refused()
{
    const auto tank = [](const char* field, double value)
    { return about(ObjectKind::Tank, {{field, {value}}}); };
    MALLOY_CHECK_EQ(about(ObjectKind::Tank, {}), std::string{});
    MALLOY_CHECK_EQ(tank("area", 0), "area: ground area must be above 0");
    MALLOY_CHECK_EQ(tank("height", -1), "height: height of the rim must be above 0");
    MALLOY_CHECK_EQ(tank("level", -0.1), "level: water depth must be 0 or more");
    MALLOY_CHECK_EQ(tank("level", 5), ""); // what stands over the rim spills
    MALLOY_CHECK_TRUE(about(ObjectKind::Tank, {{"area", {1e200}}, {"elevation", {1e100}}})
                          .starts_with("elevation: its height and its ground area"));
    MALLOY_CHECK_EQ(about(ObjectKind::Lake, {{"elevation", {-30}}}), "");
    MALLOY_CHECK_EQ(about(ObjectKind::Junction, {{"inflow", {-1}}}), "");

    const auto pipe = [](const char* field, double value)
    { return about(ObjectKind::Pipe, {{field, {value}}}); };
    MALLOY_CHECK_EQ(about(ObjectKind::Pipe, {}), std::string{});
    MALLOY_CHECK_EQ(pipe("length", 0), "length: length must be above 0");
    MALLOY_CHECK_EQ(pipe("diameter", 0), "diameter: inside width must be above 0");
    MALLOY_CHECK_EQ(pipe("diameter", 1e-200),
                    "diameter: inside width is out of the range a number can hold");
    MALLOY_CHECK_EQ(pipe("roughness", 0.1),
                    "roughness: roughness must be from 0 to a twentieth of the inside width");
    MALLOY_CHECK_EQ(pipe("roughness", 0.0025), ""); // a twentieth of the 50 mm
    MALLOY_CHECK_EQ(pipe("wall_friction", -1), "wall_friction: wall friction must be 0 or more");
    MALLOY_CHECK_EQ(pipe("loss", -1), "loss: the loss at bends must be 0 or more");
    MALLOY_CHECK_EQ(pipe("opening", 1.1), "opening: open share must be from 0 to 1");
    MALLOY_CHECK_TRUE(pipe("opening", 1e-200).starts_with("opening: an opening this small"));
    MALLOY_CHECK_EQ(pipe("jet_diameter", 0.06),
                    "jet_diameter: the jet must be from 0 to as wide as the pipe");
    MALLOY_CHECK_EQ(pipe("one_way", 0.5), "one_way: one way must be 0 or 1");
    MALLOY_CHECK_EQ(pipe("pump_head", -1), "pump_head: most lift must be 0 or more");
    MALLOY_CHECK_EQ(pipe("pump_head", 10), "pump_flow: a pump needs a most flow above 0");
    MALLOY_CHECK_EQ(pipe("pump_flow", -1), "pump_flow: most flow must be 0 or more");
    MALLOY_CHECK_EQ(pipe("pump_exponent", 0.5),
                    "pump_exponent: the bend of the pump's curve must be from 1 to 20");
    MALLOY_CHECK_EQ(pipe("pump_exponent", 21),
                    "pump_exponent: the bend of the pump's curve must be from 1 to 20");
    MALLOY_CHECK_EQ(pipe("pump_speed", -1), "pump_speed: pump speed must be 0 or more");
    MALLOY_CHECK_EQ(pipe("pump_efficiency", 0),
                    "pump_efficiency: efficiency must be above 0 and at most 1");
    MALLOY_CHECK_EQ(
        about(ObjectKind::Pipe,
              {{"pump_head", {9}}, {"pump_flow", {1}}, {"pump_best_flow", {0.4}}}),
        "pump_best_flow: the best flow must be 0, or at least half of the most flow");
    MALLOY_CHECK_EQ(pipe("flow", -0.001), "");
    MALLOY_CHECK_TRUE(about(ObjectKind::Pipe, {{"flow", {-0.001}}, {"one_way", {1}}})
                          .starts_with("flow: nothing runs back through a check valve"));
    MALLOY_CHECK_EQ(pipe("flow", 1e200), "flow: the flow is too large");

    // The ends: of a tank (1), a junction (2), a lake (3) and the open air (0).
    const auto ends = [](double from, double from_height, double to, double to_height,
                         double jet = 0) {
        return about(ObjectKind::Pipe, {{"from", {from}},
                                        {"from_height", {from_height}},
                                        {"to", {to}},
                                        {"to_height", {to_height}},
                                        {"jet_diameter", {jet}}});
    };
    MALLOY_CHECK_EQ(ends(1, 0.2, 0, -4), "");
    MALLOY_CHECK_EQ(ends(0, 3, 3, -1), "");
    MALLOY_CHECK_EQ(ends(1, -0.1, 0, 0), "from_height: its end is under the floor of the tank");
    MALLOY_CHECK_EQ(ends(1, 0, 2, 1), "to_height: at a junction the height of its end must be 0");
    MALLOY_CHECK_EQ(ends(0, 0, 0, 0), "to: has both ends in the open air");
    MALLOY_CHECK_EQ(ends(1, 0, 1, 0), "to: joins an object to itself");
    MALLOY_CHECK_EQ(ends(1, 0, 77, 0), "to: joins an object that is not there");
    MALLOY_CHECK_EQ(ends(1.5, 0, 2, 0), "from: joins an object that is not there");
    MALLOY_CHECK_EQ(ends(-1, 0, 2, 0), "from: joins an object that is not there");
    MALLOY_CHECK_TRUE(ends(1, 0, 2, 0, 0.02).starts_with("jet_diameter: a jet needs an end in"));
    MALLOY_CHECK_EQ(ends(2, 0, 1, 0, 0.02), "");

    // The liquid.
    for (const auto& [name, value] : {std::pair{"gravity", 0.0}, std::pair{"density", 0.0},
                                      std::pair{"viscosity", -1.0},
                                      std::pair{"vapor_pressure", -1.0},
                                      std::pair{"air_pressure", -1.0}})
    {
        Worlds w = worlds_of(busy(ScenarioType::Pipes));
        const auto before = bits(w);
        MALLOY_CHECK_EQ(w.apply(setting(w, name, {value})).front().field, std::string{name});
        MALLOY_CHECK_TRUE(bits(w) == before);
        MALLOY_CHECK_TRUE(w.apply(setting(w, name, {1.5})).empty());
    }
    Scene thin = blank_scene(ScenarioType::Pipes);
    thin.science.settings.pipe_settings.density = -1;
    MALLOY_CHECK_EQ(problems(thin).front().field, std::string{"density"});

    // Mouths that draw nothing are pointed out, and do not stop anything.
    const auto warned = [](double from_height, double to_height, double one_way) {
        Scene scene = blank_scene(ScenarioType::Pipes);
        const Id high = add(scene, made(ObjectKind::Lake, {{"elevation", {2}}}));
        const Id low = add(scene, made(ObjectKind::Tank, {}));
        add(scene, made(ObjectKind::Pipe, {{"from", {static_cast<double>(high)}},
                                           {"from_height", {from_height}},
                                           {"to", {static_cast<double>(low)}},
                                           {"to_height", {to_height}},
                                           {"one_way", {one_way}}}));
        const std::vector<Problem> found = warnings(scene);
        return found.empty() ? std::string{} : found.front().field;
    };
    MALLOY_CHECK_EQ(warned(1, 0, 0), "");
    MALLOY_CHECK_EQ(warned(2, 0, 0), "from_height");
    MALLOY_CHECK_EQ(warned(1, 1, 0), "to_height");
    MALLOY_CHECK_EQ(warned(1, 1, 1), ""); // it only fills the tank
    return 0;
}

int test_limits()
{
    Scene scene = blank_scene(ScenarioType::Pipes);
    for (int i = 0; i < 10000; ++i)
    {
        add(scene, made(ObjectKind::Junction, {}));
    }
    MALLOY_CHECK_TRUE(problems(scene).empty());
    Worlds full = worlds_of(scene);
    MALLOY_CHECK_TRUE(first(full.apply(Add{{20000, "", made(ObjectKind::Lake, {})}}))
                          .find("maximum count of pipes") != std::string::npos);
    add(scene, made(ObjectKind::Lake, {}));
    MALLOY_CHECK_TRUE(first(problems(scene)).find("(10000)") != std::string::npos);
    return 0;
}

// Every field of a tank, a junction, a lake and a pipe while it runs, and nothing but that field.
int test_every_field()
{
    Scene scene = busy(ScenarioType::Pipes);
    const Id junction = add(scene, made(ObjectKind::Junction, {{"elevation", {0.1}}}));
    Worlds w = worlds_of(scene);
    for (int i = 0; i < 50; ++i)
    {
        MALLOY_CHECK_TRUE(w.step().ok());
    }
    MALLOY_CHECK_TRUE(w.apply(Set{6, "pump_flow", {0.5}}).empty()); // a lift needs one
    std::vector<Id> all;
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring})
    {
        all.insert(all.end(), w.ids(kind).begin(), w.ids(kind).end());
    }
    double value = 0.51;
    for (const Id id : {Id{1}, Id{3}, junction, Id{6}})
    {
        const ObjectKind kind = w.object(id)->kind;
        for (const malloy::scenario::Field& field : malloy::scenario::fields(kind))
        {
            const std::string name = std::string{field.names}.substr(
                0, std::string{field.names}.find(' '));
            std::map<Id, Object> expected;
            for (const Id other : all)
            {
                expected.emplace(other, *w.object(other));
            }
            const auto tallies = w.pipes()->pipe_tallies();
            value += 0.001;
            std::vector<double> values{value};
            if (field.count == 2)
            {
                values.push_back(-value);
            }
            else if (name == "from" || name == "to")
            {
                values = {2}; // the other end of this one is in tank 3, and then in the air
            }
            else if (name == "roughness")
            {
                values = {0.001};
            }
            else if (name == "jet_diameter")
            {
                values = {0.01};
            }
            else if (name == "one_way")
            {
                values = {1};
            }
            else if (name == "pump_exponent")
            {
                values = {1.5};
            }
            const auto at = malloy::scenario::values_of(expected.at(id), name);
            std::copy(values.begin(), values.end(), at.begin());
            MALLOY_CHECK_EQ(first(w.apply(Set{id, name, values})), std::string{});
            for (const auto& [other, object] : expected)
            {
                MALLOY_CHECK_TRUE(*w.object(other) == object);
            }
            for (std::size_t i = 0; i < tallies.size(); ++i)
            {
                MALLOY_CHECK_EQ(w.pipes()->pipe_tallies()[i].volume, tallies[i].volume);
            }
            if (name == "to")
            {
                MALLOY_CHECK_TRUE(w.apply(Set{id, "to", {0}}).empty());
                MALLOY_CHECK_TRUE(w.apply(Set{id, "from", {3}}).empty());
            }
            else if (name == "from")
            {
                MALLOY_CHECK_EQ(w.pipes()->pipes()[2].from.vessel, std::size_t{1});
                MALLOY_CHECK_TRUE(w.apply(Set{id, "from", {3}}).empty());
            }
        }
    }
    // Each member by its own name.
    const Pipe& p = w.pipes()->pipes()[2];
    MALLOY_CHECK_TRUE(
        w.object(6)->values ==
        std::vector<double>({p.length, p.diameter, 3, p.from.height, 0, p.to.height, p.roughness,
                             p.wall_friction, p.loss, p.opening, p.jet_diameter, 1, p.pump_head,
                             p.pump_flow, p.pump_exponent, p.pump_speed, p.pump_efficiency,
                             p.pump_best_flow, p.flow}));
    MALLOY_CHECK_TRUE(p.one_way && p.to.vessel == kOutside && p.from.vessel == 2);
    const Vessel& v = w.pipes()->vessels()[2];
    MALLOY_CHECK_TRUE(v.kind == VesselKind::Tank);
    const std::vector<double> tank = w.object(3)->values;
    MALLOY_CHECK_TRUE(std::equal(tank.begin(), tank.begin() + 5,
                                 std::vector<double>{v.area, v.height, v.level, v.elevation,
                                                     v.inflow}
                                     .begin()));

    // The place on the ground is kept, and no number of the run has anything to do with it.
    Worlds moved = w;
    MALLOY_CHECK_TRUE(moved.apply(put_at(moved, 3, Vec3{40, -7, 99})).empty());
    MALLOY_CHECK_EQ(motion_of(moved, 3)->position.x, 40.0);
    MALLOY_CHECK_EQ(motion_of(moved, 3)->position.y, -7.0);
    MALLOY_CHECK_EQ(motion_of(moved, 3)->position.z, v.elevation);
    MALLOY_CHECK_TRUE(moved.print() == w.print());
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(moved.step().ok() == w.step().ok());
    }
    MALLOY_CHECK_TRUE(moved.print() == w.print());
    MALLOY_CHECK_TRUE(moved.apply(Remove{2}).front().reason == "is still held by a pipe");
    return 0;
}

// The seventh change.
int test_pouring()
{
    Timeline run = begun(busy(ScenarioType::Pipes));
    run.go_to(30);
    const auto before = bits(run.worlds());
    const double level = run.worlds().pipes()->vessels()[2].level;
    const double water = *measure(run, no_id, "water_balance");
    const double energy = *measure(run, no_id, "energy_balance");
    MALLOY_CHECK_TRUE(run.change(Pour{3, 0.003}).empty());
    MALLOY_CHECK_NEAR(run.worlds().pipes()->vessels()[2].level, level + 0.1, 1e-12);
    MALLOY_CHECK_TRUE(run.change(Pour{3, -0.006}).empty());
    MALLOY_CHECK_NEAR(run.worlds().pipes()->vessels()[2].level, level - 0.1, 1e-12);
    // Both books still add up, which they would not after a Set of the level.
    MALLOY_CHECK_NEAR(*measure(run, no_id, "water_balance"), water, 1e-14);
    MALLOY_CHECK_NEAR(*measure(run, no_id, "energy_balance"), energy, 1e-9);
    MALLOY_CHECK_EQ(run.describe(run.changes()[0].change), "Pour into Tank 3 0.003 L^3");
    MALLOY_CHECK_EQ(run.describe(run.changes()[1].change), "Take out of Tank 3 0.006 L^3");
    MALLOY_CHECK_EQ(run.changes().size(), std::size_t{2}); // neither takes the place of the other
    MALLOY_CHECK_TRUE(subject(run.changes()[0].change) == 3);
    MALLOY_CHECK_FALSE(same_target(Pour{3, 1}, Pour{3, 1}));
    run.undo();
    run.undo();
    MALLOY_CHECK_TRUE(bits(run.worlds()) == before);

    const auto refused = [&](const Change& change) {
        const auto now = bits(run.worlds());
        const std::string why = first(run.change(change));
        return bits(run.worlds()) == now ? why : "it moved something";
    };
    MALLOY_CHECK_EQ(refused(Pour{3, -50}), "Tank 3: does not hold that much water");
    MALLOY_CHECK_EQ(refused(Pour{3, std::nan("")}), "Tank 3: cannot take that much water");
    MALLOY_CHECK_EQ(refused(Pour{1, 1}), "Spring: is not a tank, so nothing is poured into it");
    MALLOY_CHECK_EQ(refused(Pour{5, 1}), "Pipe 5: is not a tank, so nothing is poured into it");
    MALLOY_CHECK_EQ(refused(Pour{99, 1}), "Object 99: is not there");
    MALLOY_CHECK_EQ(refused(Push{3, {1, 0, 0}, {}}),
                    "Tank 3: cannot be pushed. Water can be poured into a tank");
    Timeline solids = begun(busy(ScenarioType::Rigid3D));
    MALLOY_CHECK_FALSE(solids.change(Pour{1, 1}).empty());
    return 0;
}

// What belongs to a tank goes with it, or up with it.
int test_removing_and_lifting()
{
    Timeline run = begun(busy(ScenarioType::Pipes));
    run.go_to(40);
    const std::vector<Change> gone = run.worlds().removal(2);
    MALLOY_CHECK_TRUE(gone == std::vector<Change>({Remove{4}, Remove{5}, Remove{2}}));
    MALLOY_CHECK_TRUE(run.worlds().removal(6) == std::vector<Change>({Remove{6}}));
    MALLOY_CHECK_TRUE(run.remove(2).empty());
    MALLOY_CHECK_TRUE(run.worlds().ids(EntityKind::Body) == std::vector<Id>({1, 3}));
    MALLOY_CHECK_TRUE(run.worlds().ids(EntityKind::Spring) == std::vector<Id>({6}));
    // The hole that stays is still in its own tank.
    MALLOY_CHECK_EQ(malloy::scenario::values_of(*run.worlds().object(6), "from")[0], 3.0);
    MALLOY_CHECK_EQ(malloy::scenario::values_of(*run.worlds().object(3), "px")[0], 3.0);
    run.undo();
    MALLOY_CHECK_EQ(run.worlds().count(EntityKind::Spring), std::size_t{3});

    // A tank that is lifted by 2 m keeps the flow of its hole, and its water only weighs more.
    const double flow = *measure(run, 6, "flow");
    MALLOY_CHECK_TRUE(run.worlds().lifting(3, 2.0) ==
                      std::vector<Change>({Set{3, "elevation", {2}}, Set{6, "to_height", {2}}}));
    run.change(Remove{5});
    const double alone = *measure(run, 6, "flow");
    MALLOY_CHECK_NEAR(alone, flow, 0.05 * flow);
    MALLOY_CHECK_TRUE(run.change(run.worlds().lifting(3, 2.0)).empty());
    MALLOY_CHECK_NEAR(*measure(run, 6, "flow"), alone, 1e-9 * alone);
    MALLOY_CHECK_TRUE(run.worlds().lifting(6, 1).empty() && run.worlds().lifting(77, 1).empty());
    // The other way round as well: a pipe from the air into the tank. It cannot go from the air
    // into the air, which the first of these two would make of it.
    MALLOY_CHECK_TRUE(run.change({Set{6, "from", {0}}, Set{6, "to", {3}}}).size() == 1);
    MALLOY_CHECK_TRUE(run.change({Set{6, "to", {1}}, Set{6, "from", {0}}, Set{6, "to", {3}},
                                  Set{6, "to_height", {0.5}}, Set{6, "from_height", {4}}})
                          .empty());
    MALLOY_CHECK_TRUE(run.worlds().lifting(3, 1.0) ==
                      std::vector<Change>({Set{3, "elevation", {1}}, Set{6, "from_height", {3}}}));

    // Of a lake the mouths in it, which count from height 0, and not the tap that it feeds.
    Scene town = blank_scene(ScenarioType::Pipes, Units::SI);
    const Id mains = add(town, made(ObjectKind::Lake, {{"elevation", {41}}}));
    const Id tap = add(town, made(ObjectKind::Pipe, {{"from", {static_cast<double>(mains)}},
                                                     {"from_height", {40}},
                                                     {"to", {0}},
                                                     {"to_height", {1}}}));
    const Id fill = add(town, made(ObjectKind::Pipe, {{"from", {0}},
                                                      {"from_height", {50}},
                                                      {"to", {static_cast<double>(mains)}},
                                                      {"to_height", {39}}}));
    Timeline street = begun(town);
    street.go_to(600);
    const double slow = *measure(street, tap, "flow");
    const std::vector<Change> higher = street.worlds().lifting(mains, 61);
    MALLOY_CHECK_TRUE(higher == std::vector<Change>({Set{mains, "elevation", {61}},
                                                     Set{tap, "from_height", {60}},
                                                     Set{fill, "to_height", {59}}}));
    MALLOY_CHECK_TRUE(street.change(higher).empty());
    street.go_to(1200);
    // Friction grows a little less than the square of the flow.
    MALLOY_CHECK_NEAR(*measure(street, tap, "flow") / slow, std::sqrt(60.0 / 40.0), 0.02);
    return 0;
}

// Water that is put where it cannot leave stops the run, which then says where.
int test_stuck()
{
    Scene scene = blank_scene(ScenarioType::Pipes, Units::SI);
    const Id tank = add(scene, made(ObjectKind::Tank, {}));
    const Id meter = add(scene, made(ObjectKind::Junction, {{"inflow", {0.001}}}), "Meter");
    const Id valve = add(scene, made(ObjectKind::Pipe, {{"from", {static_cast<double>(meter)}},
                                                        {"to", {static_cast<double>(tank)}}}));
    Timeline run = begun(scene);
    MALLOY_CHECK_TRUE(run.step().ok() && !run.worlds().stuck());
    MALLOY_CHECK_TRUE(run.change(Set{valve, "opening", {0}}).empty());
    const auto before = bits(run.worlds());
    MALLOY_CHECK_FALSE(run.step().ok());
    MALLOY_CHECK_TRUE(bits(run.worlds()) == before);
    const std::optional<Worlds::Stuck> stuck = run.worlds().stuck();
    MALLOY_CHECK_TRUE(stuck && stuck->id == meter);
    MALLOY_CHECK_EQ(run.label(stuck->id) + ' ' + stuck->text,
                    "Meter gets more water than can leave it");
    // The rows are there all the same, and say so.
    for (const Id id : {tank, meter, valve})
    {
        MALLOY_CHECK_TRUE(run.inspect(id).size() >= (id == meter ? 2U : 4U));
    }
    MALLOY_CHECK_FALSE(measure(run, meter, "pressure").has_value());
    MALLOY_CHECK_FALSE(measure(run, meter, "filled_from_outside").has_value());
    MALLOY_CHECK_FALSE(worlds_of(busy(ScenarioType::Rigid3D)).stuck().has_value());
    return 0;
}

// The scene steps the same world that the library makes, bit for bit.
int test_runs_as_the_library_does()
{
    const Scene scene = busy(ScenarioType::Pipes);
    Worlds w = worlds_of(scene);
    Pipe supply;
    supply.length = 5;
    supply.diameter = 0.02;
    supply.from = {0, 2};
    supply.to = {1, 0};
    supply.roughness = 1.5e-6;
    Pipe link = supply;
    link.length = 1;
    link.diameter = 0.03;
    link.from = {1, 0};
    link.to = {2, 0};
    Pipe out = supply;
    out.length = 0.5;
    out.from = {2, 0.1};
    out.to = {kOutside, 0};
    PipeWorld direct{{scene.science.settings.simulation.dt},
                     {},
                     {{VesselKind::Lake, 3},
                      {VesselKind::Tank, 0.5, 0.05, 1, 0.6, 0.001},
                      {VesselKind::Tank, 0, 0.03, 1, 0.2}},
                     {supply, link, out}};
    for (int i = 0; i < 2000; ++i)
    {
        MALLOY_CHECK_TRUE(w.step().ok() && direct.step().ok());
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_EQ(w.pipes()->vessels()[i].level, direct.vessels()[i].level);
        MALLOY_CHECK_EQ(w.pipes()->pipes()[i].flow, direct.pipes()[i].flow);
        MALLOY_CHECK_EQ(w.pipes()->pipe_tallies()[i].wall_heat, direct.pipe_tallies()[i].wall_heat);
    }
    MALLOY_CHECK_TRUE(w.too_far_out().empty());

    // The two books are the known answers of the lab.
    const Worlds start = worlds_of(scene);
    const std::vector<Answer> known = known_answers({start, start.readouts()}, {w, w.readouts()});
    MALLOY_CHECK_EQ(known.size(), std::size_t{2});
    for (const Answer& answer : known)
    {
        MALLOY_CHECK_TRUE(answer.size > 0 && std::abs(answer.apart()) < 1e-11 * answer.size);
    }
    return 0;
}

// What is read of each, against the formulas by hand.
int test_what_is_read()
{
    Scene scene = blank_scene(ScenarioType::Pipes);
    scene.science.settings.pipe_settings = {10, 1000, 0.001, 2000, 100000};
    const Id tank = add(scene, made(ObjectKind::Tank, {{"area", {2}},
                                                       {"height", {2.5}},
                                                       {"level", {3}},
                                                       {"elevation", {1}}}));
    const Id hole = add(scene, made(ObjectKind::Pipe, {{"from", {static_cast<double>(tank)}},
                                                       {"to_height", {1}},
                                                       {"length", {0.01}},
                                                       {"diameter", {0.02}},
                                                       {"jet_diameter", {0.016}},
                                                       {"to", {0}},
                                                       {"wall_friction", {0}}}));
    const Id lake = add(scene, made(ObjectKind::Lake, {{"elevation", {8}}}));
    const Id closed = add(scene, made(ObjectKind::Junction, {{"elevation", {2}}}));
    const Id pump = add(scene, made(ObjectKind::Pipe, {{"from", {static_cast<double>(lake)}},
                                                       {"from_height", {5}},
                                                       {"to", {static_cast<double>(closed)}},
                                                       {"pump_head", {20}},
                                                       {"pump_flow", {0.01}},
                                                       {"pump_efficiency", {0.5}}}));
    const Id lonely = add(scene, made(ObjectKind::Junction, {{"inflow", {-0.001}}}));
    Timeline run = begun(scene);
    const auto reads = [&](Id id, const char* name) {
        const std::optional<double> value = measure(run, id, name);
        return value ? *value : std::nan("");
    };
    const auto said = [&](Id id, const char* label) {
        for (const malloy::scenario::Quantity& row : run.inspect(id))
        {
            if (std::string{row.label} == label)
            {
                return row.text;
            }
        }
        return std::string{"no such row"};
    };
    MALLOY_CHECK_EQ(reads(tank, "water_depth"), 3.0);
    MALLOY_CHECK_EQ(reads(tank, "water_in_it"), 6.0);
    MALLOY_CHECK_EQ(reads(tank, "height_of_the_surface"), 4.0);
    MALLOY_CHECK_NEAR(reads(tank, "pressure_at_the_floor"), 30000.0, 1e-9);
    MALLOY_CHECK_NEAR(reads(tank, "push_on_a_wall"), 45000.0, 1e-8); // rho g h^2 / 2
    MALLOY_CHECK_NEAR(reads(tank, "height_of_that_push"), 1.0, 1e-12);
    MALLOY_CHECK_TRUE(reads(tank, "running_over") > 0); // 0.5 m stand over the rim
    run.go_to(3000);
    MALLOY_CHECK_NEAR(reads(tank, "water_depth") + reads(tank, "water_that_ran_over") / 2 +
                          reads(hole, "water_moved") / 2,
                      3.0, 1e-12);

    // The hole: a free fall, and the part that the jet has of it.
    const double depth = reads(tank, "water_depth");
    const double speed = std::sqrt(2 * 10 * depth);
    const double area = 3.14159265358979 / 4 * 0.016 * 0.016;
    MALLOY_CHECK_NEAR(reads(hole, "speed_of_the_jet"), speed, 1e-4);
    MALLOY_CHECK_NEAR(reads(hole, "flow"), area * speed, 1e-7);
    MALLOY_CHECK_NEAR(reads(hole, "speed"), area * speed / (3.14159265358979 / 4 * 4e-4), 1e-4);
    MALLOY_CHECK_NEAR(reads(hole, "push_of_the_jet"), 1000 * area * speed * speed, 1e-3);
    MALLOY_CHECK_NEAR(reads(hole, "bang_if_shut_at_once"), 1000 * 1480 * reads(hole, "speed"),
                      1e-6);
    MALLOY_CHECK_EQ(said(hole, "Endpoints"), "Tank 2, the open air");

    // The pump against a shut end: it lifts all it can, and takes power for nothing.
    MALLOY_CHECK_NEAR(reads(pump, "flow"), 0.0, 1e-12);
    MALLOY_CHECK_NEAR(reads(closed, "pressure"), 1000 * 10 * (8 + 20 - 2), 1e-5);
    MALLOY_CHECK_NEAR(reads(pump, "pressure_where_it_ends"), reads(closed, "pressure"), 1e-6);
    MALLOY_CHECK_NEAR(reads(pump, "pressure_where_it_starts"), 1000 * 10 * 3.0, 1e-6);
    MALLOY_CHECK_NEAR(reads(pump, "lift_of_the_pump"), 20.0, 1e-9);
    MALLOY_CHECK_NEAR(reads(pump, "power_into_the_water"), 0.0, 1e-9);
    MALLOY_CHECK_EQ(reads(pump, "power_the_pump_takes"),
                    malloy::pipes::pump_power(run.worlds().pipes()->pipe_settings(),
                                              run.worlds().pipes()->pipes()[1], 0));
    MALLOY_CHECK_TRUE(reads(pump, "shaft_work") >= reads(pump, "pump_work"));
    MALLOY_CHECK_EQ(reads(lake, "height_of_the_surface"), 8.0);

    // In words where there is no number.
    MALLOY_CHECK_NEAR(reads(lonely, "pressure"), 0.0, 1e-6); // what is taken dies away with it
    MALLOY_CHECK_TRUE(said(lonely, "Shortage").starts_with("There is not enough water"));
    run.change(Set{closed, "inflow", {-0.002}});
    run.go_to(3100);
    MALLOY_CHECK_TRUE(reads(pump, "flow") > 0.0019);
    MALLOY_CHECK_EQ(said(closed, "Shortage"), "no such row");
    run.change(Set{pump, "opening", {0}});
    MALLOY_CHECK_EQ(said(pump, "Pressure where it ends"), "Not known in this step");
    MALLOY_CHECK_TRUE(run.step().ok());
    MALLOY_CHECK_TRUE(said(closed, "Shortage").starts_with("There is not enough water"));
    run.change(Set{closed, "inflow", {0}});
    MALLOY_CHECK_EQ(said(pump, "Pressure where it ends").substr(0, 4), "None");
    MALLOY_CHECK_TRUE(said(closed, "Pressure").starts_with("None is set here"));

    // The settings as text, and back with one of them changed.
    const malloy::scenario::Scenario s = run.worlds().moment();
    std::vector<malloy::scenario::Setting> texts = malloy::scenario::settings(s);
    MALLOY_CHECK_EQ(texts.size(), std::size_t{8});
    MALLOY_CHECK_TRUE(texts[5].name == "viscosity" && texts[5].values[0].text == "0.001");
    texts[5].values[0].text = "0.1";
    const auto oil = malloy::scenario::with_settings(s, texts);
    MALLOY_CHECK_TRUE(oil.ok() && oil.scenario.pipe_settings.viscosity == 0.1 &&
                      oil.scenario.pipe_list.size() == 2);
    MALLOY_CHECK_EQ(malloy::scenario::unit_label(texts[5].dimension, Units::SI), "Pa s");
    MALLOY_CHECK_EQ(malloy::scenario::unit_label(malloy::scenario::dimension::volume_flow,
                                                 Units::SI),
                    "m^3/s");

    // A draft of all of it, and one object read beside the settings.
    const auto back = malloy::scenario::check(malloy::scenario::make_draft(s));
    MALLOY_CHECK_TRUE(back.can_run() && back.text.empty() && back.scenario->vessels.size() == 4 &&
                      back.scenario->pipe_list[0].to.vessel == kOutside &&
                      back.scenario->pipe_list[1].to.vessel == 2);
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Body), std::size_t{4});
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Spring), std::size_t{2});
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Plane), std::size_t{0});
    MALLOY_CHECK_EQ(malloy::scenario::entity_count(s), std::size_t{6});
    MALLOY_CHECK_TRUE(malloy::scenario::step_work(s) > 600);

    // The words of a list of them.
    const auto plural = [](EntityKind kind)
    { return std::string{malloy::scenario::plural(ScenarioType::Pipes, kind)}; };
    MALLOY_CHECK_EQ(plural(EntityKind::Body), "Tanks and junctions");
    MALLOY_CHECK_EQ(plural(EntityKind::Spring), "Pipes");
    MALLOY_CHECK_EQ(malloy::scenario::name(ScenarioType::Pipes, {EntityKind::Spring, 1}), "Pipe 1");
    MALLOY_CHECK_EQ(malloy::scenario::name(ScenarioType::Pipes, {EntityKind::Body, 0}), "Vessel 0");
    MALLOY_CHECK_EQ(malloy::scenario::summary(s, {EntityKind::Spring, 0}), "0 to air");
    MALLOY_CHECK_EQ(malloy::scenario::summary(s, {EntityKind::Body, 1}), "Lake");
    return 0;
}

// A tank that runs over, one that runs dry, streams that fall, and water that is stopped: both
// books hold all of it.
int test_books_of_everything()
{
    Scene scene = blank_scene(ScenarioType::Pipes, Units::SI);
    const auto number = [](Id id) { return static_cast<double>(id); };
    const Id full = add(scene, made(ObjectKind::Tank, {{"area", {0.1}},
                                                       {"height", {1}},
                                                       {"level", {0.99}},
                                                       {"elevation", {4}},
                                                       {"inflow", {0.004}}}));
    const Id low = add(scene, made(ObjectKind::Tank, {{"area", {0.5}}, {"level", {0.1}}}));
    const Id small = add(scene, made(ObjectKind::Tank, {{"area", {0.01}}, {"level", {0.3}}}));
    const Id lake = add(scene, made(ObjectKind::Lake, {{"elevation", {2}}}));
    const Id falls = add(scene, made(ObjectKind::Pipe, {{"from", {number(full)}},
                                                        {"diameter", {0.03}},
                                                        {"to", {number(low)}},
                                                        {"to_height", {1.4}}}));
    const Id drain = add(scene, made(ObjectKind::Pipe, {{"from", {number(small)}},
                                                        {"from_height", {0.1}},
                                                        {"to", {0}},
                                                        {"to_height", {-1}}}));
    const Id pump = add(scene, made(ObjectKind::Pipe, {{"from", {number(lake)}},
                                                       {"from_height", {1}},
                                                       {"to", {number(full)}},
                                                       {"to_height", {0.5}},
                                                       {"pump_head", {10}},
                                                       {"pump_flow", {0.01}},
                                                       {"pump_efficiency", {0.5}}}));
    Timeline run = begun(scene);
    const Worlds start = run.worlds();
    run.go_to(1200);
    const malloy::scenario::PipeReadout r = malloy::scenario::readout(*run.worlds().pipes());
    const auto& tanks = run.worlds().pipes()->vessel_tallies();
    const auto& lines = run.worlds().pipes()->pipe_tallies();
    MALLOY_CHECK_TRUE(tanks[0].spilled_volume > 0.005 && tanks[0].spilled_energy > 100);
    MALLOY_CHECK_TRUE(lines[0].fall_heat > 50 && lines[1].starved_heat > 0.01);
    MALLOY_CHECK_NEAR(r.water + r.left - r.from_outside,
                      malloy::scenario::readout(*start.pipes()).water, 1e-13);
    run.change(Set{falls, "opening", {0}});
    run.go_to(1300);
    const Worlds& w = run.worlds();
    MALLOY_CHECK_TRUE(w.pipes()->pipe_tallies()[0].stopped_energy > 0);
    for (const Answer& answer : known_answers({start, start.readouts()}, {w, w.readouts()}))
    {
        MALLOY_CHECK_TRUE(std::abs(answer.apart()) < 1e-11 * answer.size);
        if (std::string{answer.label} == "Energy balance")
        {
            const malloy::scenario::PipeReadout now = malloy::scenario::readout(*w.pipes());
            MALLOY_CHECK_NEAR(answer.size,
                              now.kinetic + now.potential + now.pump_work + std::abs(now.brought) +
                                  now.heat + now.stopped + now.step_loss,
                              1e-9);
        }
    }

    // The rows of the pump and the lake at work.
    const Pipe& pipe = w.pipes()->pipes()[2];
    const auto& settings = w.pipes()->pipe_settings();
    const double flow = *measure(run, pump, "flow");
    const double lift = *measure(run, pump, "lift_of_the_pump");
    MALLOY_CHECK_TRUE(flow > 0.005 && lift > 1);
    MALLOY_CHECK_NEAR(lift, malloy::pipes::pump_lift(pipe, flow), 1e-9);
    MALLOY_CHECK_NEAR(*measure(run, pump, "power_into_the_water"),
                      settings.density * settings.gravity * lift * flow, 1e-9);
    const auto& tally = w.pipes()->pipe_tallies()[2];
    MALLOY_CHECK_TRUE(tally.fitting_heat >= 0 && tally.wall_heat > 0);
    MALLOY_CHECK_EQ(*measure(run, pump, "friction_heat"), tally.wall_heat + tally.fitting_heat);
    MALLOY_CHECK_NEAR(*measure(run, lake, "water_it_gave"), *measure(run, pump, "water_moved"), 1e-12);
    MALLOY_CHECK_TRUE(*measure(run, lake, "water_it_gave") > 0.005);
    const auto text_of = [&](Id id, const char* label) {
        for (const malloy::scenario::Quantity& row : run.inspect(id))
        {
            if (std::string{row.label} == label)
            {
                return row.text;
            }
        }
        return std::string{};
    };
    MALLOY_CHECK_EQ(text_of(drain, "Warning"), "Not enough water reaches this pipe");

    // A bend with a K of its own is in the heat.
    run.change(Set{pump, "loss", {20}});
    run.go_to(1400);
    const auto& later = run.worlds().pipes()->pipe_tallies()[2];
    MALLOY_CHECK_TRUE(later.fitting_heat > 1);
    MALLOY_CHECK_EQ(*measure(run, pump, "friction_heat"), later.wall_heat + later.fitting_heat);

    // A siphon that is too high, and a demand that is met in part, but by more than half.
    Scene hose = blank_scene(ScenarioType::Pipes, Units::SI);
    hose.science.settings.simulation.dt = 0.05;
    const Id pond = add(hose, made(ObjectKind::Lake, {{"elevation", {0}}}));
    const Id top = add(hose, made(ObjectKind::Junction, {{"elevation", {10}}}));
    const Id up = add(hose, made(ObjectKind::Pipe, {{"from", {number(pond)}},
                                                    {"from_height", {-1}},
                                                    {"to", {number(top)}}}));
    add(hose, made(ObjectKind::Pipe, {{"from", {number(top)}}, {"to", {0}}, {"to_height", {-9}}}));
    const Id far = add(hose, made(ObjectKind::Junction, {{"elevation", {-1}}, {"inflow", {-0.0015}}}));
    add(hose, made(ObjectKind::Pipe, {{"from", {number(pond)}},
                                      {"from_height", {-1}},
                                      {"to", {number(far)}},
                                      {"length", {100}}}));
    run = begun(hose);
    run.go_to(600);
    MALLOY_CHECK_TRUE(text_of(up, "Warning").starts_with("Real water would tear here"));
    const double got = *measure(run, far, "filled_from_outside");
    MALLOY_CHECK_TRUE(got < -0.0008 && got > -0.0014);
    MALLOY_CHECK_FALSE(text_of(far, "Shortage").empty());
    MALLOY_CHECK_TRUE(run.change(Set{far, "inflow", {0.5 * got}}).empty());
    run.go_to(1200);
    MALLOY_CHECK_TRUE(text_of(far, "Shortage").empty());
    return 0;
}

// What a copy takes, and what makes two states different.
int test_copies()
{
    Scene scene = busy(ScenarioType::Pipes);
    const Worlds few = worlds_of(scene);
    for (int i = 0; i < 100; ++i)
    {
        add(scene, made(ObjectKind::Pipe, {{"from", {2}}, {"to", {0}}}));
    }
    const std::size_t more = worlds_of(scene).bytes() - few.bytes();
    MALLOY_CHECK_TRUE(more > 100 * (sizeof(Pipe) + sizeof(malloy::pipes::PipeTally)));
    Worlds other = few;
    MALLOY_CHECK_TRUE(other.print() == few.print());
    MALLOY_CHECK_TRUE(other.apply(Set{5, "flow", {1e-9}}).empty());
    MALLOY_CHECK_TRUE(other.print() != few.print());

    Timeline run = begun(busy(ScenarioType::Pipes));
    MALLOY_CHECK_TRUE(run.change(Set{5, "to", {0}}).empty());
    MALLOY_CHECK_EQ(run.describe(run.changes()[0].change), "Pipe 5: To the open air");
    return 0;
}

// Ready-made things do what they are for.
int test_ready_things()
{
    const auto put = [](Timeline& run, const char* what, const Spot& spot = {}) {
        const Making making = make_ready(run, what, spot);
        return run.change(making.changes).empty() ? making.first : no_id;
    };
    const auto read = [](const Timeline& run, Id id, const char* name)
    { return *measure(run, id, name); };

    // 4 bar at height 0, by the mains' own rows, and the tower's 20 m and its water.
    Timeline town = begun(blank_scene(ScenarioType::Pipes, Units::SI));
    const Id mains = put(town, "mains", Spot{{1, 2, 0}, true, no_id});
    MALLOY_CHECK_EQ(read(town, mains, "height_of_the_surface"), 41.0);
    const Id tap = put(town, "tap", Spot{{}, false, mains});
    const Id pipe = put(town, "pipe", Spot{{}, false, mains});
    town.go_to(300);
    // Out of the mains, 1 m over the ground: a little over 1 L/s, and into a new tank below.
    MALLOY_CHECK_TRUE(read(town, tap, "flow") > 0.001 && read(town, tap, "flow") < 0.0025);
    MALLOY_CHECK_TRUE(read(town, pipe, "flow") > 0.001);
    const auto value = [](const Timeline& run, Id id, const char* field) {
        return malloy::scenario::values_of(*run.worlds().object(id), field)[0];
    };
    MALLOY_CHECK_EQ(value(town, tap, "from_height"), 0.0); // in the ground
    MALLOY_CHECK_EQ(value(town, tap, "to_height"), 1.0);

    // A high tank beside it makes no lake of the main.
    put(town, "tower", Spot{{9, 0, 15}, true, no_id}); // its floor is at 35 m
    const Id another = put(town, "pipe", Spot{{}, false, mains});
    MALLOY_CHECK_EQ(value(town, another, "from_height"), 0.0);

    // In a town far above the sea everything is counted from its ground.
    Timeline high = begun(blank_scene(ScenarioType::Pipes, Units::SI));
    put(high, "tank", Spot{{0, 0, 100}, true, no_id});
    const Id up_there = put(high, "mains", Spot{{5, 0, 0}, false, no_id});
    MALLOY_CHECK_EQ(read(high, up_there, "height_of_the_surface"), 141.0);
    MALLOY_CHECK_EQ(value(high, put(high, "pipe", Spot{{}, false, up_there}), "from_height"), 100.0);

    // The first pipe goes in under the surface of a lake, and the next ones where that is.
    Timeline hills = begun(blank_scene(ScenarioType::Pipes, Units::SI));
    const Id tarn = put(hills, "lake", Spot{{0, 0, 5}, true, no_id});
    put(hills, "tank", Spot{{9, 0, 0}, true, no_id});
    const Id down = put(hills, "pipe", Spot{{}, false, tarn});
    MALLOY_CHECK_EQ(value(hills, down, "from_height"), 4.0);
    MALLOY_CHECK_TRUE(hills.change(Set{down, "from_height", {3}}).empty());
    MALLOY_CHECK_EQ(value(hills, put(hills, "pipe", Spot{{}, false, tarn}), "from_height"), 3.0);

    // A pump goes into a pipe that is there, once, and a most lift of 0 takes it out.
    const std::vector<Change> put_in = malloy::scene::with_pump(hills.worlds(), down);
    MALLOY_CHECK_EQ(put_in.size(), std::size_t{5});
    MALLOY_CHECK_TRUE(hills.change(put_in).empty());
    MALLOY_CHECK_NEAR(value(hills, down, "pump_head"), 26.7, 1e-12);
    MALLOY_CHECK_TRUE(malloy::scene::with_pump(hills.worlds(), down).empty());
    MALLOY_CHECK_TRUE(malloy::scene::with_pump(hills.worlds(), tarn).empty());
    MALLOY_CHECK_TRUE(hills.change(Set{down, "pump_head", {0}}).empty());
    MALLOY_CHECK_EQ(malloy::scene::with_pump(hills.worlds(), down).size(), std::size_t{5});
    // Also into one that runs the wrong way, which is when somebody wants a pump.
    MALLOY_CHECK_TRUE(hills.change(Set{down, "flow", {-0.002}}).empty());
    MALLOY_CHECK_TRUE(hills.change(malloy::scene::with_pump(hills.worlds(), down)).empty());
    MALLOY_CHECK_EQ(value(hills, down, "flow"), 0.0);
    MALLOY_CHECK_TRUE(hills.change(Set{down, "diameter", {0.08}}).empty());
    MALLOY_CHECK_EQ(hills.describe(hills.changes().back().change),
                    hills.label(down) + ": Inside width 80 mm");

    Timeline farm = begun(blank_scene(ScenarioType::Pipes, Units::SI));
    const Id tower = put(farm, "tower", Spot{{0, 0, 3}, true, no_id});
    MALLOY_CHECK_EQ(read(farm, tower, "height_of_the_surface"), 25.0);
    const Id hole = put(farm, "hole", Spot{{}, false, tower});
    const Id high_tap = put(farm, "tap", Spot{{}, false, tower}); // as high as its tower's floor
    farm.go_to(300);
    MALLOY_CHECK_NEAR(read(farm, hole, "speed_of_the_jet"), std::sqrt(2 * 9.80665 * 2), 0.01);
    MALLOY_CHECK_TRUE(read(farm, high_tap, "speed_of_the_jet") < std::sqrt(2 * 9.80665 * 2));

    Timeline well = begun(blank_scene(ScenarioType::Pipes, Units::SI));
    const Id lake = put(well, "lake");
    const Id pump = put(well, "pump", Spot{{}, false, lake});
    well.go_to(600);
    MALLOY_CHECK_TRUE(read(well, pump, "flow") > 0.003); // it lifts less than its 20 m
    MALLOY_CHECK_TRUE(read(well, pump, "lift_of_the_pump") > 10);
    for (const Timeline* const run : {&town, &farm, &well})
    {
        MALLOY_CHECK_TRUE(warnings(run->now()).empty());
    }
    return 0;
}

// Drafts by hand: a new pipe has both mouths in water, and taking a tank out takes its pipes.
int test_drafts()
{
    namespace sc = malloy::scenario;
    sc::Draft draft = sc::blank_draft(ScenarioType::Pipes);
    MALLOY_CHECK_FALSE(sc::new_object(ObjectKind::Pipe, draft).has_value());
    sc::add(draft, *sc::new_object(ObjectKind::Tank, draft));
    const Object tap = *sc::new_object(ObjectKind::Pipe, draft);
    MALLOY_CHECK_TRUE(sc::values_of(tap, "from")[0] == 0 && sc::values_of(tap, "to")[0] == -1);
    sc::add(draft, tap);
    Object lake = *sc::new_object(ObjectKind::Lake, draft);
    sc::values_of(lake, "elevation")[0] = 6;
    MALLOY_CHECK_TRUE(sc::values_of(lake, "px")[0] > 0.5); // beside the tank
    sc::add(draft, lake);
    const Object pipe = *sc::new_object(ObjectKind::Pipe, draft);
    MALLOY_CHECK_TRUE(sc::values_of(pipe, "to")[0] == 1 && sc::values_of(pipe, "to_height")[0] == 5);
    sc::add(draft, pipe);
    const sc::DraftCheck checked = sc::check(draft);
    MALLOY_CHECK_TRUE(checked.can_run() && checked.warnings.empty());

    // As a scene: from 1, the air is 0, and back again.
    const Scene scene = open_draft(draft, Units::SI);
    MALLOY_CHECK_EQ(sc::values_of(scene.things[2].object, "from")[0], 1.0);
    MALLOY_CHECK_EQ(sc::values_of(scene.things[2].object, "to")[0], 0.0);
    MALLOY_CHECK_TRUE(to_draft(scene).draft.springs == draft.springs);

    sc::Draft fewer = draft;
    MALLOY_CHECK_TRUE(sc::remove(fewer, {EntityKind::Body, 0}));
    MALLOY_CHECK_TRUE(fewer.springs.empty() && fewer.bodies.size() == 1);
    fewer = draft;
    MALLOY_CHECK_TRUE(sc::remove(fewer, {EntityKind::Body, 1}));
    MALLOY_CHECK_TRUE(fewer.springs == std::vector<Object>{tap}); // the air is no vessel before it
    return 0;
}

// No scenario file holds a pipe, and none that says so is read as something else.
int test_no_scenario_file()
{
    std::istringstream text("type pipes\ndt 0.01\n");
    const malloy::scenario::ScenarioParseResult parsed = malloy::scenario::parse_scenario(text);
    MALLOY_CHECK_TRUE(!parsed.ok && parsed.error.find("pipes") != std::string::npos);
    MALLOY_CHECK_TRUE(
        malloy::scenario::write_draft(to_draft(busy(ScenarioType::Pipes)).draft).empty());
    MALLOY_CHECK_TRUE(malloy::scenario::fits_a_scene(ScenarioType::Pipes) &&
                      !malloy::scenario::is_3d(ScenarioType::Pipes));

    // In a scene file a pour needs a tank that stands above it.
    const std::string file = "malloy_scene 1\nscience 1 pipes \"\"\n"
                             "object 2 in 1 tank \"\" 1 1 0.5 0 0 0 0\n"
                             "object 3 in 1 lake \"\" 0 0 0\nchange 5 1 pour ";
    const auto wrong = [&](const std::string& words) {
        std::istringstream in(file + words + '\n');
        return read_scene(in).error;
    };
    MALLOY_CHECK_EQ(wrong("2 0.1"), "");
    MALLOY_CHECK_EQ(wrong("3 0.1"), "line 5: pours into what is not a tank");
    MALLOY_CHECK_TRUE(wrong("4 0.1").find("not above it") != std::string::npos);
    std::istringstream pushed(file.substr(0, file.find("change")) + "change 5 1 push 2 1 0 0\n");
    MALLOY_CHECK_EQ(read_scene(pushed).error, "line 5: pushes what has no mass");
    MALLOY_CHECK_TRUE(wrong("2").find("how much is poured") != std::string::npos);
    MALLOY_CHECK_TRUE(wrong("2 nan").find("how much is poured") != std::string::npos);
    MALLOY_CHECK_TRUE(wrong("2 1 1").find("more than it should") != std::string::npos);
    return 0;
}
} // namespace

int pipe_tests()
{
    return test_what_is_refused() != 0 || test_limits() != 0 || test_every_field() != 0 ||
                   test_pouring() != 0 || test_removing_and_lifting() != 0 || test_stuck() != 0 ||
                   test_runs_as_the_library_does() != 0 || test_what_is_read() != 0 ||
                   test_books_of_everything() != 0 || test_copies() != 0 ||
                   test_ready_things() != 0 ||
                   test_drafts() != 0 || test_no_scenario_file() != 0
               ? 1
               : 0;
}
