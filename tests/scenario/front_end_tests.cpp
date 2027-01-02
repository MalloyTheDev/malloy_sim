#include <test_check.hpp>

#include "scenario_test_tools.hpp"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/scenario/history.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scenario/templates.hpp>

// What the run layer gives a front end that stays open (issue #81): loading,
// the template list, quantities with units, the inspector and the plot
// history.
int front_end_tests(); // called by main() in scenario_tests.cpp

namespace
{
namespace fs = std::filesystem;
using namespace malloy::scenario;
using malloy::math::Real;
using malloy::math::Vec3;

using scenario_test_tools::CommaLocale;
using scenario_test_tools::parsed;
using scenario_test_tools::TestFolder;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;

std::string description_of(const std::string& text)
{
    std::istringstream in(text);
    return describe(in);
}

const Quantity* find(const std::vector<Quantity>& rows, const std::string& label)
{
    for (const Quantity& row : rows)
    {
        if (row.label == label)
        {
            return &row;
        }
    }
    std::cerr << "no row is labelled " << label << '\n';
    return nullptr;
}

std::vector<std::string> labels(const std::vector<Quantity>& rows)
{
    std::vector<std::string> out;
    for (const Quantity& row : rows)
    {
        out.push_back(row.label);
    }
    return out;
}

// The value of a scalar row, or NaN, which no check accepts.
Real value(const std::vector<Quantity>& rows, const std::string& label, std::size_t part = 0)
{
    const Quantity* row = find(rows, label);
    return row != nullptr && part < row->components.size()
               ? row->components[part].value
               : std::numeric_limits<Real>::quiet_NaN();
}

std::string unit(const std::vector<Quantity>& rows, const std::string& label)
{
    const Quantity* row = find(rows, label);
    return row != nullptr && row->has_value() ? unit_label(row->dimension) : "";
}

std::string shown(const std::vector<Quantity>& rows, const std::string& label)
{
    const Quantity* row = find(rows, label);
    return row != nullptr ? row->text : "";
}

int test_numbers()
{
    const Real inf = std::numeric_limits<Real>::infinity();
    struct Case
    {
        Real value;
        const char* text;
    };
    const Case cases[] = {
        {0.0, "0"},
        {-0.0, "0"},
        {1.0, "1"},
        {-1.5, "-1.5"},
        {100.0, "100"}, // the zeros before the point stay
        {123456.0, "123456"},
        {123456.7, "123457"},
        {-12.34567, "-12.3457"},
        {0.1, "0.1"},
        // The lower boundary, on both sides and after rounding onto it.
        {0.001, "0.001"},
        {0.00123456789, "0.00123457"},
        {0.000999, "9.99000e-04"},
        {0.00099999949, "9.99999e-04"},
        {0.00099999951, "0.001"},
        // The upper boundary, the same.
        {999999.0, "999999"},
        {999999.4, "999999"},
        {999999.7, "1.00000e+06"},
        {-999999.7, "-1.00000e+06"},
        {1000000.0, "1.00000e+06"},
        {-5.0e-07, "-5.00000e-07"},
        {1.0e-300, "1.00000e-300"},
        {std::numeric_limits<Real>::max(), "1.79769e+308"},
        {std::numeric_limits<Real>::denorm_min(), "4.94066e-324"},
        {inf, "Non-finite"},
        {-inf, "Non-finite"},
        {std::numeric_limits<Real>::quiet_NaN(), "Non-finite"},
    };
    for (const Case& c : cases)
    {
        MALLOY_CHECK_EQ(format_number(c.value), std::string{c.text});
    }

    // Copied text reads back as the same double, and is never longer than 17
    // digits, a sign, a point and an exponent.
    for (const Real v : {0.1, 1.0 / 3.0, -2.0e-7 / 3.0, 6.02214076e23, 0.0062831853071795865,
                         std::nextafter(1.0, 2.0), std::numeric_limits<Real>::max(),
                         std::numeric_limits<Real>::denorm_min()})
    {
        const std::string text = format_exact(v);
        Real back = 0.0;
        const auto read = std::from_chars(text.data(), text.data() + text.size(), back);
        MALLOY_CHECK_TRUE(read.ec == std::errc{} && read.ptr == text.data() + text.size());
        MALLOY_CHECK_TRUE(back == v);
        MALLOY_CHECK_TRUE(text.size() <= 24);
    }
    MALLOY_CHECK_EQ(format_exact(-inf), std::string{"Non-finite"});

    // A global locale with a decimal comma and digit grouping changes nothing.
    std::string number;
    std::string exact;
    {
        const CommaLocale comma;
        number = format_number(123456.0) + format_number(0.5);
        exact = format_exact(1234.5);
    }
    MALLOY_CHECK_EQ(number, std::string{"1234560.5"});
    MALLOY_CHECK_EQ(exact, std::string{"1234.5"});
    return 0;
}

// Fewer digits for a narrow column, and how far a value is from its start.
int test_changes()
{
    namespace sc = malloy::scenario;
    namespace dim = malloy::scenario::dimension;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double big = std::numeric_limits<double>::max();
    MALLOY_CHECK_EQ(format_number(-4.586254e-4, 4), std::string{"-4.586e-04"});

    // Time as people say it.
    using malloy::scenario::format_clock;
    using malloy::scenario::format_span;
    constexpr double hour = 3600.0;
    constexpr double day = 24.0 * hour;
    constexpr double year = 365.25 * day;
    const auto span = [](double seconds, const char* text) {
        return format_span(seconds) == text;
    };
    MALLOY_CHECK_TRUE(span(0.0, "0 s") && span(0.125, "0.125 s") && span(59.0, "59 s"));
    MALLOY_CHECK_TRUE(span(59.99, "1 min") && span(90.0, "1.5 min") && span(hour, "1 hour"));
    MALLOY_CHECK_TRUE(span(day, "1 day") && span(10 * day, "10 days"));
    MALLOY_CHECK_TRUE(span(2.5 * day, "2.5 days") && span(640 * day, "1.75 years"));
    MALLOY_CHECK_TRUE(span(year, "1 year") && span(1e9 * year, "1.00e+09 years"));
    MALLOY_CHECK_TRUE(span(std::nan(""), "Non-finite s"));
    const auto clock = [](double seconds, const char* text) {
        return format_clock(seconds) == text;
    };
    MALLOY_CHECK_TRUE(clock(0.0, "0 s") && clock(59.5, "59.5 s") && clock(3599.0, "3599 s"));
    MALLOY_CHECK_TRUE(clock(hour, "1 h 00 min") && clock(6 * hour + 300, "6 h 05 min"));
    MALLOY_CHECK_TRUE(clock(day, "1 d 0 h") && clock(109 * day + 6 * hour, "109 d 6 h"));
    MALLOY_CHECK_TRUE(clock(1e-9 * 24 * hour * 1e9 * (1 - 1e-15), "1 d 0 h"));
    MALLOY_CHECK_TRUE(clock(365 * day, "365 d 0 h") && clock(366 * day, "1 y 0 d"));
    MALLOY_CHECK_TRUE(clock(3 * year + 109 * day, "3 y 109 d"));
    MALLOY_CHECK_TRUE(clock(year, "1 y 0 d") && clock(1.5 * year, "1 y 182 d"));
    MALLOY_CHECK_TRUE(clock(year - hour, "365 d 5 h") && clock(2 * year - hour, "1 y 365 d"));
    // An hour, a day and a year that a rounding error ends too early.
    for (const double length : {hour, day, year})
    {
        for (const double many : {1.0, 2.0, 7.0})
        {
            MALLOY_CHECK_EQ(format_clock(many * length * (1 - 1e-12)), format_clock(many * length));
        }
    }
    MALLOY_CHECK_TRUE(clock(1e5 * year, "100000 y 0 d"));
    MALLOY_CHECK_TRUE(clock(1e7 * year, "1.00e+07 years"));
    MALLOY_CHECK_TRUE(clock(-5.0, "-5 s") && clock(std::nan(""), "Non-finite s"));
    const auto counted = [](double seconds, const char* name, double length) {
        const sc::ClockUnit unit = sc::clock_unit(seconds);
        return std::string{unit.name} == name && unit.length == length;
    };
    MALLOY_CHECK_TRUE(counted(20.0, "s", 1.0) && counted(180.0, "min", 60.0));
    MALLOY_CHECK_TRUE(counted(2 * day, "h", hour) && counted(3 * day, "d", day));
    MALLOY_CHECK_TRUE(counted(year, "d", day) && counted(10 * year, "y", year));
    MALLOY_CHECK_TRUE(counted(std::nan(""), "s", 1.0));
    MALLOY_CHECK_EQ(format_number(1.05, 4), std::string{"1.05"});
    MALLOY_CHECK_EQ(format_number(15.2884, 4), std::string{"15.29"});
    MALLOY_CHECK_EQ(format_number(123456.0, 3), std::string{"123456"}); // no digit is made up
    MALLOY_CHECK_EQ(format_number(9.9996, 4), std::string{"10"});
    MALLOY_CHECK_EQ(format_number(0.0, 1), std::string{"0"});
    MALLOY_CHECK_EQ(format_number(2.5e9, 1), format_number(2.5e9, 0)); // at least one digit

    const auto moved = [](double from, double to) {
        const std::vector<sc::Quantity> start{sc::scalar("E", dim::energy, from, {})};
        const std::vector<sc::Quantity> now{sc::scalar("E", dim::energy, to, {})};
        return sc::changes(start, now).at(0);
    };
    MALLOY_CHECK_EQ(moved(2.0, 2.0), std::string{"0 %"});
    MALLOY_CHECK_EQ(moved(2.0, 2.5), std::string{"+25 %"});
    MALLOY_CHECK_EQ(moved(2.0, 1.0), std::string{"-50 %"});
    MALLOY_CHECK_EQ(moved(-2.0, -1.0), std::string{"+50 %"}); // up is up, below zero too
    MALLOY_CHECK_EQ(moved(-4.58611e-4, -4.58636e-4), std::string{"-0.00545 %"});
    MALLOY_CHECK_EQ(moved(0.0, 0.25), std::string{"0.25"}); // nothing to take a part of
    MALLOY_CHECK_EQ(moved(0.0, -0.25), std::string{"0.25"});
    MALLOY_CHECK_EQ(moved(0.0, 0.0), std::string{"0"});
    MALLOY_CHECK_EQ(moved(1.0, nan), std::string{"Non-finite"});
    MALLOY_CHECK_EQ(moved(nan, 1.0), std::string{"Non-finite"});
    MALLOY_CHECK_EQ(moved(-big, big), std::string{"Non-finite"});

    // A vector gives the length of its difference, whichever way it points, and
    // a row without a value gives nothing.
    using malloy::math::Vec3;
    const std::vector<sc::Quantity> start{sc::vector("P", dim::momentum, Vec3{1, 2, 3}, {}),
                                          sc::text("T", "none yet"),
                                          sc::scalar("E", dim::energy, 1.0, {})};
    const std::vector<sc::Quantity> now{sc::vector("P", dim::momentum, Vec3{1, 5, -1}, {}),
                                        sc::scalar("T", dim::energy, 1.0, {}),
                                        sc::text("E", "gone"),
                                        sc::scalar("Q", dim::energy, 1.0, {})};
    const std::vector<std::string> said = sc::changes(start, now);
    MALLOY_CHECK_EQ(said.size(), std::size_t{4});
    MALLOY_CHECK_EQ(said[0], std::string{"5"});
    MALLOY_CHECK_TRUE(said[1].empty() && said[2].empty() && said[3].empty());
    return 0;
}

int test_units()
{
    namespace d = dimension;
    struct Case
    {
        Dimension dimension;
        const char* text;
    };
    // As docs/11 sections 6.4, 7.2 and 7.3 list them.
    const Case cases[] = {
        {d::none, "dimensionless"},
        {d::mass, "M"},
        {d::length, "L"},
        {d::charge, "Q"},
        {d::time, "T"},
        {d::velocity, "L / T"},
        {d::angular_velocity, "rad / T"},
        {d::acceleration, "L / T^2"},
        {d::momentum, "M L / T"},
        {d::angular_momentum, "M L^2 / T"},
        {d::inertia, "M L^2"},
        {d::force, "M L / T^2"},
        {d::energy, "M L^2 / T^2"},
        {d::pressure, "M / (L T^2)"},
        {d::stiffness, "M / T^2"},
        {d::damping, "M / T"},
        {d::gravitational_constant, "L^3 / (M T^2)"},
        {d::coulomb_constant, "M L^3 / (Q^2 T^2)"},
        {d::electric_field, "M L / (Q T^2)"},
        {d::magnetic_field, "M / (Q T)"},
        {d::torque, "M L^2 / T^2"},
        {Dimension{0, 0, 0, -1}, "1 / T"},
    };
    for (const Case& c : cases)
    {
        MALLOY_CHECK_EQ(unit_label(c.dimension), std::string{c.text});
        MALLOY_CHECK_EQ(unit_label(c.dimension, Units::None), std::string{c.text});
    }

    // The same in SI, as docs/11 section 6 lists them.
    const std::vector<Case> si{
        {d::none, "dimensionless"},
        {d::mass, "kg"},
        {d::length, "m"},
        {d::charge, "C"},
        {d::time, "s"},
        {d::velocity, "m/s"},
        {d::angular_velocity, "rad/s"},
        {d::acceleration, "m/s^2"},
        {d::momentum, "kg m/s"},
        {d::angular_momentum, "kg m^2/s"},
        {d::inertia, "kg m^2"},
        {d::force, "N"},
        {d::energy, "J"},
        {d::power, "W"},
        {d::torque, "N m"},
        {d::pressure, "Pa"},
        {d::stiffness, "N/m"},
        {d::damping, "N s/m"},
        {d::gravitational_constant, "m^3 / (kg s^2)"},
        {d::coulomb_constant, "N m^2/C^2"},
        {d::electric_field, "N/C"},
        {d::magnetic_field, "T"},
        {Dimension{0, 0, 0, -1}, "1/s"},
    };
    for (const Case& c : si)
    {
        MALLOY_CHECK_EQ(unit_label(c.dimension, Units::SI), std::string{c.text});
    }
    const std::vector<Quantity> row{scalar("Mass", d::mass, 2.5)};
    MALLOY_CHECK_EQ(copy_text(row, Units::SI), std::string{"Mass: 2.5 kg\n"});
    MALLOY_CHECK_EQ(copy_text(row), std::string{"Mass: 2.5 M\n"});
    return 0;
}

int test_loading()
{
    const TestFolder folder;
    const std::string body = "body3 1.0 0.0 0.0 0.0 0.0 0.0 0.0\n";

    const LoadResult good = load_scenario_file(folder.write("good.scn", "type nbody3d\n" + body));
    MALLOY_CHECK_TRUE(good.ok());
    MALLOY_CHECK_TRUE(good.error.empty());
    MALLOY_CHECK_TRUE(good.scenario.type == ScenarioType::NBody3D);
    MALLOY_CHECK_EQ(good.scenario.bodies3d.size(), std::size_t{1});

    const LoadResult missing = load_scenario_file(folder.path() + "/none.scn");
    MALLOY_CHECK_TRUE(missing.status == LoadStatus::ParseError);
    MALLOY_CHECK_TRUE(missing.error.find("cannot open") != std::string::npos);

    const LoadResult broken =
        load_scenario_file(folder.write("broken.scn", "type nbody3d\nbodi3 1\n"));
    MALLOY_CHECK_TRUE(broken.status == LoadStatus::ParseError);
    MALLOY_CHECK_EQ(broken.error.rfind("line 2: ", 0), std::size_t{0});

    const LoadResult empty = load_scenario_file(folder.write("empty.scn", "# nothing\n"));
    MALLOY_CHECK_TRUE(empty.status == LoadStatus::Empty);
    MALLOY_CHECK_TRUE(empty.error.find("defines nothing to simulate") != std::string::npos);

    // Parsed, but refused by its world: once for a setting, once for a body.
    const LoadResult settings =
        load_scenario_file(folder.write("dt.scn", "type nbody3d\ndt 0\n" + body));
    MALLOY_CHECK_TRUE(settings.status == LoadStatus::InvalidSettings);
    MALLOY_CHECK_TRUE(settings.type == ScenarioType::NBody3D);
    MALLOY_CHECK_EQ(settings.error, std::string{"invalid configuration: dt must be above 0"});
    MALLOY_CHECK_TRUE(settings.reasons == std::vector<std::string>{"dt must be above 0"});
    const LoadResult state = load_scenario_file(
        folder.write("mass.scn", "type nbody3d\nbody3 -1.0 0.0 0.0 0.0 0.0 0.0 0.0\n"));
    MALLOY_CHECK_TRUE(state.status == LoadStatus::InvalidState);
    MALLOY_CHECK_EQ(state.error, std::string{"invalid configuration: line 2: Body 0: "
                                             "mass must be above 0"});
    MALLOY_CHECK_TRUE(state.reasons ==
                      std::vector<std::string>{"line 2: Body 0: mass must be above 0"});

    // Every reason is given, each with the line of its own object, and the error
    // says how many there are beside the first.
    const LoadResult several = load_scenario_file(
        folder.write("several.scn", "type springs3d\n# three nodes\n"
                                    "spring_body3 1 0 0 0 0 0 0\n"
                                    "spring_body3 0 1 0 0 0 0 0\n"
                                    "spring 0 1 1 10 0\n\n"
                                    "spring_body3 1 1e200 0 0 0 0 0\n"));
    MALLOY_CHECK_TRUE(several.status == LoadStatus::InvalidState);
    MALLOY_CHECK_TRUE(several.reasons ==
                      (std::vector<std::string>{"line 4: Node 1: mass must be above 0",
                                                "line 7: Node 2: position is too far out"}));
    MALLOY_CHECK_EQ(several.error, std::string{"invalid configuration: line 4: Node 1: mass "
                                               "must be above 0 (and 1 more)"});
    const LoadResult spring = load_scenario_file(
        folder.write("spring.scn", "type springs\nspring_body 1 0 0 0 0\n"
                                   "spring_body 1 1 0 0 0\nspring 0 1 1 10 0\n"
                                   "spring 1 1 1 10 0\nspring 0 1 -1 10 0\n"));
    MALLOY_CHECK_TRUE(spring.reasons ==
                      (std::vector<std::string>{
                          "line 5: Spring 1: both ends are node 1",
                          "line 6: Spring 2: rest length must be 0 or more"}));
    for (const LoadResult* r : {&good, &missing, &broken, &empty})
    {
        MALLOY_CHECK_TRUE(r->reasons.empty());
    }
    for (const LoadResult* r : {&missing, &broken, &empty, &settings, &state, &several, &spring})
    {
        MALLOY_CHECK_FALSE(r->ok());
        MALLOY_CHECK_EQ(entity_count(r->scenario), std::size_t{0}); // nothing leaks out
    }

    // Each type's own world is the one asked: a dt of zero is refused by all
    // ten, and the name round-trips through the parser.
    struct Kind
    {
        const char* name;
        bool in_3d;
        Domain domain;
        const char* body;
    };
    const Kind kinds[] = {
        {"nbody", false, Domain::Gravity, "body 1 0 0 0 0"},
        {"particles", false, Domain::Particles, "particle 1 0.1 0 0 0 0"},
        {"rigid", false, Domain::Rigid, "rigid_body 1 1 0 0 0 0 0 0 0 0 0"},
        {"springs", false, Domain::Springs, "spring_body 1 0 0 0 0"},
        {"charges", false, Domain::Charges, "charge 1 1 0 0 0 0"},
        {"nbody3d", true, Domain::Gravity, "body3 1 0 0 0 0 0 0"},
        {"particles3d", true, Domain::Particles, "particle3 1 0.1 0 0 0 0 0 0"},
        {"rigid3d", true, Domain::Rigid, "rigid_box3d 1 1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0"},
        {"springs3d", true, Domain::Springs, "spring_body3 1 0 0 0 0 0 0"},
        {"charges3d", true, Domain::Charges, "charge3 1 1 0 0 0 0 0 0"},
    };
    for (const Kind& k : kinds)
    {
        const std::string head = std::string{"type "} + k.name + "\n" + k.body + "\n";
        const Scenario s = parsed(head);
        MALLOY_CHECK_EQ(std::string{type_name(s.type)}, std::string{k.name});
        MALLOY_CHECK_EQ(is_3d(s.type), k.in_3d);
        MALLOY_CHECK_TRUE(domain_of(s.type) == k.domain);
        MALLOY_CHECK_TRUE(validate(s) == malloy::sim_core::StepStatus::Ok);
        MALLOY_CHECK_TRUE(validate(parsed(head + "dt 0\n")) ==
                          malloy::sim_core::StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(malloy::scenario::settings(s).empty(), !k.in_3d);

        // And it is given the bodies: the mass, the first number, made negative.
        std::string line = k.body;
        line.insert(line.find(' ') + 1, "-");
        MALLOY_CHECK_TRUE(validate(parsed(std::string{"type "} + k.name + "\n" + line + "\n")) ==
                          malloy::sim_core::StepStatus::InvalidState);
    }
    return 0;
}

int test_descriptions()
{
    MALLOY_CHECK_EQ(description_of("# MalloySim scenario: two\n#   bodies\tmeet.\n#\n# More.\n"),
                    std::string{"Two bodies meet."});
    MALLOY_CHECK_EQ(description_of("\xEF\xBB\xBF\r\n\r\n#\r\n# A top.\r\ntype rigid3d\r\n"),
                    std::string{"A top."});
    MALLOY_CHECK_EQ(description_of("# One.\n\n# Two.\n"), std::string{"One."});
    MALLOY_CHECK_EQ(description_of("type nbody\n# Not an opening comment.\n"), std::string{});
    MALLOY_CHECK_EQ(description_of(""), std::string{});
    MALLOY_CHECK_EQ(description_of("#"), std::string{});
    MALLOY_CHECK_EQ(description_of("# no newline"), std::string{"No newline"});
    // The prefix is dropped once, at the start only.
    MALLOY_CHECK_EQ(description_of("# About MalloySim scenario: files\n"),
                    std::string{"About MalloySim scenario: files"});
    // An escape sequence loses its escape; UTF-8 passes.
    MALLOY_CHECK_EQ(description_of("# a\x1b[2Kb \xCF\x88\x7f!\n"), std::string{"A [2Kb \xCF\x88 !"});
    // So does one that starts with U+009B, which a terminal may obey too, while
    // U+00A0 is a printable character past it.
    MALLOY_CHECK_EQ(description_of("# a\xC2\x9B[2Kb\xC2\xA0z\xC2\n"),
                    std::string{"A [2Kb\xC2\xA0z\xC2"});
    // The capital is the first character's or nobody's: a number, a mark and a
    // UTF-8 letter are left alone, with the word after them.
    MALLOY_CHECK_EQ(description_of("# MalloySim scenario: 144 balls\n"), std::string{"144 balls"});
    MALLOY_CHECK_EQ(description_of("# (a top)\n"), std::string{"(a top)"});
    MALLOY_CHECK_EQ(description_of("# \xC3\xA9t\xC3\xA9\n"), std::string{"\xC3\xA9t\xC3\xA9"});
    MALLOY_CHECK_EQ(description_of("# Already.\n"), std::string{"Already."});
    MALLOY_CHECK_EQ(description_of("# z\n"), std::string{"Z"});
    MALLOY_CHECK_EQ(description_of("# MalloySim scenario:\n# a top\n"), std::string{"A top"});
    MALLOY_CHECK_EQ(description_of("# MalloySim scenario:\n#\n# More.\n"), std::string{"More."});
    // A hostile file costs 64 KiB and no more.
    MALLOY_CHECK_TRUE(description_of("# " + std::string(5000000, 'x')).size() <= 65536);

    TemplateInfo t;
    t.file_name = "box_stack.scn";
    t.description = "Three boxes STANDING.";
    MALLOY_CHECK_TRUE(matches(t, ""));
    MALLOY_CHECK_TRUE(matches(t, "BOX_s"));
    MALLOY_CHECK_TRUE(matches(t, "standing"));
    MALLOY_CHECK_FALSE(matches(t, "sphere"));
    MALLOY_CHECK_TRUE(matches(t, "BOX stack")); // the title, in neither other text
    MALLOY_CHECK_TRUE(matches(t, "stack.scn"));
    MALLOY_CHECK_FALSE(matches(t, "box  stack"));
    MALLOY_CHECK_TRUE(matches(TemplateInfo{}, ""));
    MALLOY_CHECK_FALSE(matches(TemplateInfo{}, "a"));
    MALLOY_CHECK_EQ(file_name("a/b\\c.scn"), std::string{"c.scn"});
    MALLOY_CHECK_EQ(file_name("c.scn"), std::string{"c.scn"});
    return 0;
}

int test_titles()
{
    struct Case
    {
        const char* file;
        const char* title;
    };
    const Case cases[] = {
        {"box_stack.scn", "Box stack"},
        {"particle_collision3d.scn", "Particle collision 3D"},
        {"box_drop2d.scn", "Box drop 2D"},
        {"gyroscope.scn", "Gyroscope"},
        {"gyroscope", "Gyroscope"},
        {"car_over_a_hill.mscene", "Car over a hill"},
        {"Two_Body.scn", "Two Body"},
        // Runs of underscores and spaces, and both ends.
        {"__a___b _ c__.scn", "A b c"},
        // The dimension: alone, attached, already a capital, and only at the end.
        {"3d.scn", "3D"},
        {"_2d_.scn", "2D"},
        {"box_2d.scn", "Box 2D"},
        {"box2D.scn", "Box 2D"},
        {"box2d_drop.scn", "Box2d drop"},
        {"day_12d.scn", "Day 12d"},
        {"12d.scn", "12d"},
        {"box4d.scn", "Box4d"},
        {"d.scn", "D"},
        // Only the extension goes, once, and only from the end.
        {"a.scn.scn", "A.scn"},
        {"a.scn.txt", "A.scn.txt"},
        {"a.SCN", "A.SCN"},
        {"v1.5.scn", "V1.5"},
        {"100_balls.scn", "100 balls"},
        // UTF-8 is kept, and never given a capital; so are broken UTF-8 and
        // control characters.
        {"\xC3\xA9toile_x.scn", "\xC3\xA9toile x"},
        {"caf\xC3\xA9" "3d.scn", "Caf\xC3\xA9 3D"},
        {"\xFF_\x1b.scn", "\xFF \x1b"},
        // Nothing left: the name comes back.
        {"", ""},
        {".scn", ".scn"},
        {"___.scn", "___.scn"},
        {"_", "_"},
        {" ", " "},
    };
    for (const Case& c : cases)
    {
        MALLOY_CHECK_EQ(title(c.file), std::string{c.title});
    }
    // A byte of zero is a character like any other.
    MALLOY_CHECK_EQ(title(std::string("a\0b.scn", 7)), std::string("A\0b", 3));
    return 0;
}

int test_template_list()
{
    // The shipped folder: all of it, in the order docs/11 section 4 gives.
    const std::vector<TemplateInfo> shipped = list_templates(scenario_dir);
    std::size_t files = 0;
    for (const auto& entry : fs::directory_iterator(scenario_dir))
    {
        files += entry.path().extension() == ".scn" ? 1U : 0U;
    }
    MALLOY_CHECK_TRUE(files >= 33);
    MALLOY_CHECK_EQ(shipped.size(), files);
    for (std::size_t i = 0; i < shipped.size(); ++i)
    {
        const TemplateInfo& t = shipped[i];
        MALLOY_CHECK_TRUE(t.error.empty());
        // Every template says what it shows, in a sentence, without the prefix.
        if (t.description.size() < 20 || t.description.rfind("MalloySim", 0) == 0)
        {
            std::cerr << t.file_name << " is described as: " << t.description << '\n';
            return 1;
        }
        // The 3D ones, which the viewer shows, say it in a few plain sentences:
        // no milestone number, and short enough to read at a glance.
        if (is_3d(t.type) &&
            (t.description.size() > 220 || t.description.find("(M") != std::string::npos))
        {
            std::cerr << t.file_name << " has a long or coded description: " << t.description
                      << '\n';
            return 1;
        }
        MALLOY_CHECK_TRUE(t.entities > 0 && t.steps > 0 && t.dt > 0);
        MALLOY_CHECK_TRUE(load_scenario_file(t.path).ok());
        if (i > 0)
        {
            const TemplateInfo& before = shipped[i - 1];
            MALLOY_CHECK_TRUE(domain_of(before.type) < domain_of(t.type) ||
                              (domain_of(before.type) == domain_of(t.type) &&
                               before.file_name < t.file_name));
        }
        if (t.file_name == "gyroscope.scn")
        {
            MALLOY_CHECK_EQ(t.description.find("A spinning top floats in empty space"),
                            std::size_t{0});
            MALLOY_CHECK_EQ(title(t.file_name), std::string{"Gyroscope"});
            MALLOY_CHECK_EQ(t.seed, std::string{"not used"});
            MALLOY_CHECK_EQ(t.steps, 12000);
            MALLOY_CHECK_NEAR(t.duration, 12.0, 1e-12);
        }
    }

    const TestFolder folder;
    folder.write("z.scn", "# Last.\ntype nbody3d\nbody3 1 0 0 0 0 0 0\n");
    folder.write("a_bad.scn", "# Broken.\ntype nbody3d\nnope\n");
    folder.write("b.scn", "type charges\ncharge 1 1 0 0 0 0\n");
    folder.write("notes.txt", "not a scenario");
    fs::create_directories(fs::path{folder.path()} / "folder.scn");
    const std::vector<TemplateInfo> own = list_templates(folder.path());
    MALLOY_CHECK_EQ(own.size(), std::size_t{3});
    MALLOY_CHECK_EQ(own[0].file_name, std::string{"z.scn"}); // gravity before charges
    MALLOY_CHECK_EQ(own[1].file_name, std::string{"b.scn"});
    MALLOY_CHECK_EQ(own[1].description, std::string{});
    MALLOY_CHECK_EQ(own[2].file_name, std::string{"a_bad.scn"}); // kept, last
    MALLOY_CHECK_EQ(own[2].description, std::string{"Broken."});
    MALLOY_CHECK_EQ(own[2].error.rfind("line 3: ", 0), std::size_t{0});
    MALLOY_CHECK_TRUE(list_templates(folder.path() + "/missing").empty());
    return 0;
}

int test_seed()
{
    const std::string largest = "18446744073709551615";
    const std::string gas = "type particles3d\nparticle3 1 0.1 0 0 0 0 0 0\nseed " + largest + "\n";
    MALLOY_CHECK_EQ(seed_text(parsed(gas)), largest + " (not used: no thermal walls)");
    MALLOY_CHECK_EQ(seed_text(parsed(gas + "wall_temperature max_z 1\n")), largest);
    MALLOY_CHECK_EQ(seed_text(parsed("type particles3d\nwall_temperature min_y 1\n")),
                    std::string{"0"});
    MALLOY_CHECK_EQ(seed_text(parsed("type rigid3d\n")), std::string{"not used"});

    const Scenario s = parsed(gas + "dt 0.0062831853071795865\nsteps 77\n");
    const std::string details = "Scenario: gas.scn\nType: particles3d\nFixed timestep: "
                                "0.006283185307179587 T\nSteps: 77\nSeed: " +
                                largest +
                                " (not used: no thermal walls)\nTick: 12\nUnits: normalized "
                                "(default)\nModified from file: ";
    MALLOY_CHECK_EQ(run_details(s, s, "gas.scn", 12), details + "no\n");
    Scenario file = s;
    file.particle3d_settings.restitution = 0.25;
    file.particle3d_settings.gravity = Vec3{0, 0, -2};
    MALLOY_CHECK_EQ(run_details(s, file, "gas.scn", 12),
                    details + "yes\nGravity (world): X 0, Y 0, Z 0 (file: X 0, Y 0, Z -2)\n"
                              "Restitution: 1 (file: 0.25)\n");
    return 0;
}

int test_readouts()
{
    // Every number of the readout appears once, unchanged, under its own label.
    Rigid3DReadout rigid;
    rigid.energy = 1.25;
    rigid.momentum = Vec3{2, 3, 4};
    rigid.angular_momentum = Vec3{5, 6, 7};
    const std::vector<Quantity> r = quantities(rigid);
    MALLOY_CHECK_TRUE(labels(r) ==
                      (std::vector<std::string>{"Total energy", "Linear momentum (world)",
                                                "Angular momentum (world, about origin)"}));
    MALLOY_CHECK_NEAR(value(r, "Total energy"), 1.25, 0.0);
    MALLOY_CHECK_NEAR(value(r, "Linear momentum (world)", 1), 3.0, 0.0);
    MALLOY_CHECK_NEAR(value(r, "Angular momentum (world, about origin)", 2), 7.0, 0.0);
    MALLOY_CHECK_EQ(unit(r, "Linear momentum (world)"), std::string{"M L / T"});
    MALLOY_CHECK_EQ(unit(r, "Angular momentum (world, about origin)"), std::string{"M L^2 / T"});

    NBody3DReadout nbody;
    nbody.energy = -1.5;
    nbody.momentum = Vec3{1, 2, 3};
    nbody.angular_momentum = Vec3{4, 5, 6};
    const std::vector<Quantity> n = quantities(nbody);
    MALLOY_CHECK_NEAR(value(n, "Total energy"), -1.5, 0.0);
    MALLOY_CHECK_NEAR(value(n, "Linear momentum (world)", 0), 1.0, 0.0);
    MALLOY_CHECK_NEAR(value(n, "Angular momentum (world, about origin)", 0), 4.0, 0.0);

    Spring3DReadout spring;
    spring.kinetic = 1;
    spring.elastic = 2;
    spring.energy = 3;
    spring.momentum = Vec3{4, 5, 6};
    const std::vector<Quantity> s = quantities(spring);
    MALLOY_CHECK_NEAR(value(s, "Kinetic energy"), 1.0, 0.0);
    MALLOY_CHECK_NEAR(value(s, "Elastic energy"), 2.0, 0.0);
    MALLOY_CHECK_NEAR(value(s, "Total energy"), 3.0, 0.0);
    MALLOY_CHECK_NEAR(value(s, "Linear momentum (world)", 2), 6.0, 0.0);

    Charge3DReadout charge;
    charge.energy = 8;
    charge.momentum = Vec3{1, 0, 2};
    MALLOY_CHECK_EQ(shown(quantities(charge), "Speed of charge 0"), std::string{"Not available"});
    charge.first_speed = 0.5;
    MALLOY_CHECK_NEAR(value(quantities(charge), "Linear momentum (world)", 2), 2.0, 0.0);
    MALLOY_CHECK_EQ(unit(quantities(charge), "Linear momentum (world)"), std::string{"M L / T"});
    MALLOY_CHECK_NEAR(value(quantities(charge), "Speed of charge 0"), 0.5, 0.0);
    MALLOY_CHECK_EQ(unit(quantities(charge), "Speed of charge 0"), std::string{"L / T"});

    // A gas: no pressure before the first step, never shown as zero, and a heat
    // row for each thermal wall and for no other.
    const Scenario gas = parsed("type particles3d\ndt 0.01\nbounds3 -1 -1 -1 1 1 1\n"
                                "wall_temperature max_y 2\nwall_temperature min_z 0.5\n"
                                "particle3 2.0 0.1 0.8 0.8 -0.8 30.0 20.0 -10.0\n");
    malloy::particles::ParticleWorld3D world = make_particle3d_world(gas);
    std::vector<Quantity> p = quantities(readout(world));
    const char* const pressure = "Wall pressure (average since start)";
    MALLOY_CHECK_EQ(shown(p, pressure), std::string{"Not available before the first step"});
    MALLOY_CHECK_TRUE(labels(p) ==
                      (std::vector<std::string>{"Total energy", "Linear momentum (world)",
                                                "Gas temperature (k_B = 1)", pressure,
                                                "Heat from wall max_y", "Heat from wall min_z"}));
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    p = quantities(readout(world));
    MALLOY_CHECK_TRUE(value(p, pressure) > 0);
    MALLOY_CHECK_EQ(unit(p, pressure), std::string{"M / (L T^2)"});
    MALLOY_CHECK_EQ(unit(p, "Gas temperature (k_B = 1)"), std::string{"M L^2 / T^2"});
    MALLOY_CHECK_NEAR(value(p, "Heat from wall max_y"), world.wall_heat().max_y, 0.0);
    MALLOY_CHECK_TRUE(world.wall_heat().max_y != world.wall_heat().min_z);

    // Every field of the readout distinct, so no two rows can be swapped.
    Particle3DReadout full;
    full.energy = 1;
    full.momentum = Vec3{2, 3, 4};
    full.temperature = 5;
    full.pressure = 6;
    full.heat = WallHeatReadout3D{7, 8, 9, 10, 11, 12};
    const std::vector<Quantity> f = quantities(full);
    std::vector<Real> numbers;
    for (const Quantity& row : f)
    {
        for (const Component& c : row.components)
        {
            numbers.push_back(c.value);
        }
    }
    MALLOY_CHECK_TRUE(numbers == (std::vector<Real>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}));
    MALLOY_CHECK_EQ(f.at(4).label, std::string{"Heat from wall min_x"});
    MALLOY_CHECK_EQ(f.at(5).label, std::string{"Heat from wall max_x"});
    MALLOY_CHECK_EQ(f.at(6).label, std::string{"Heat from wall min_y"});
    MALLOY_CHECK_EQ(f.at(7).label, std::string{"Heat from wall max_y"});
    MALLOY_CHECK_EQ(f.at(8).label, std::string{"Heat from wall min_z"});
    MALLOY_CHECK_EQ(f.at(9).label, std::string{"Heat from wall max_z"});
    MALLOY_CHECK_EQ(unit(f, "Linear momentum (world)"), std::string{"M L / T"});

    const std::vector<Quantity> w = wall_impulses(world);
    MALLOY_CHECK_EQ(w.size(), std::size_t{6});
    MALLOY_CHECK_NEAR(value(w, "Impulse from wall max_x"), world.wall_impulse().max_x, 0.0);
    MALLOY_CHECK_NEAR(value(w, "Impulse from wall min_z"), world.wall_impulse().min_z, 0.0);
    MALLOY_CHECK_TRUE(world.wall_impulse().max_x > 0);
    MALLOY_CHECK_NEAR(value(w, "Impulse from wall max_y"), world.wall_impulse().max_y, 0.0);
    MALLOY_CHECK_NEAR(value(w, "Impulse from wall min_y"), world.wall_impulse().min_y, 0.0);
    MALLOY_CHECK_TRUE(world.wall_impulse().max_y != world.wall_impulse().min_y);

    const std::string first_lines = "Total energy: 1.25 M L^2 / T^2\n"
                                    "Linear momentum (world) X: 2 M L / T\n"
                                    "Linear momentum (world) Y: 3 M L / T\n";
    MALLOY_CHECK_EQ(copy_text(quantities(rigid)).substr(0, first_lines.size()), first_lines);
    MALLOY_CHECK_EQ(copy_text(std::vector<Quantity>{scalar("x", dimension::length, 1.0 / 3)}),
                    std::string{"x: 0.3333333333333333 L\n"});
    MALLOY_CHECK_EQ(copy_text(std::vector<Quantity>{text("Steps", "12")}),
                    std::string{"Steps: 12\n"});
    return 0;
}

// Fast pairs (issue #90): a warning and a row once one has been missed, nothing
// before, and never a word in the report line.
int test_missed_pairs()
{
    namespace particles = malloy::particles;
    namespace rigid = malloy::rigid;
    MALLOY_CHECK_EQ(missed_pairs_warning(particles::MissedPairs{}), std::string{});
    MALLOY_CHECK_EQ(missed_pairs_warning(rigid::MissedPairs{}), std::string{});
    MALLOY_CHECK_EQ(missed_pairs_warning(particles::MissedPairs{1, 12, 3, 5}),
                    std::string{"warning: fast particles passed through each other 1 time without "
                                "colliding (first: 3 and 5 in step 12). They moved too far in one "
                                "step. Use a smaller dt."});
    MALLOY_CHECK_EQ(missed_pairs_warning(rigid::MissedPairs{2, 12, 3, 5}),
                    std::string{"warning: fast bodies passed through each other 2 times without "
                                "colliding (first: 3 and 5 in step 12). They moved too far in one "
                                "step. Use a smaller dt."});

    // The issue's pair in both 3D worlds, from file to front end.
    const Scenario gas = parsed("type particles3d\ndt 0.01\nbounds3 -5 -5 -5 5 5 5\n"
                                "particle3 1 0.5 -1.5 0 0 200 0 0\n"
                                "particle3 3 0.5 1.5 0.6 0 -200 0 0\n");
    const Scenario bodies = parsed("type rigid3d\ndt 0.01\n"
                                   "rigid_body3d 1 1 1 1 0.5 -1.5 0 0 0 0 1 0 200 0 0 0 0 0\n"
                                   "rigid_body3d 3 1 1 1 0.5 1.5 0.6 0 0 0 1 0 -200 0 0 0 0 0\n");
    const auto check = [](auto world) {
        const std::size_t rows_before = quantities(readout(world)).size();
        MALLOY_CHECK_TRUE(world.step().ok());
        auto r = readout(world);
        const std::vector<Quantity> rows = quantities(r);
        MALLOY_CHECK_EQ(rows.size(), rows_before + 1);
        MALLOY_CHECK_EQ(rows.back().label, std::string{"Missed collisions"});
        MALLOY_CHECK_EQ(rows.back().text, std::string{"1 (first: 0 and 1 in step 1)"});
        MALLOY_CHECK_FALSE(rows.back().has_value()); // text, so the plots offer nothing
        const std::string line = report_line(1, r);
        r.missed = {};
        MALLOY_CHECK_EQ(line, report_line(1, r));
        MALLOY_CHECK_EQ(quantities(r).size(), rows_before);
        return 0;
    };
    MALLOY_CHECK_EQ(check(make_particle3d_world(gas)), 0);
    MALLOY_CHECK_EQ(check(make_rigid3d_world(bodies)), 0);
    return 0;
}

// The text of one value of a setting; "" when there is none of that name.
std::string setting_text(const Scenario& s, const std::string& label, std::size_t which = 0)
{
    for (const Setting& row : settings(s))
    {
        if (row.label == label && which < row.values.size())
        {
            return row.values[which].text;
        }
    }
    return {};
}

// The settings of `s` with one text replaced.
std::vector<Setting> edited(const Scenario& s, const std::string& label, const std::string& text,
                            std::size_t which = 0)
{
    std::vector<Setting> rows = settings(s);
    for (Setting& row : rows)
    {
        if (row.label == label)
        {
            row.values.at(which).text = text;
        }
    }
    return rows;
}

// The report lines of a run from the start to its end.
template <typename World>
std::string lines_of(const Scenario& s, World (*make)(const Scenario&))
{
    World world = make(s);
    std::string out = report_line(0, readout(world)) + '\n';
    for (int i = 1; i <= s.steps; ++i)
    {
        if (!world.step().ok())
        {
            return out + "failed";
        }
        out += report_line(i, readout(world)) + '\n';
    }
    return out;
}

std::string run_lines(const Scenario& s)
{
    switch (s.type)
    {
    case ScenarioType::NBody3D:
        return lines_of(s, make_nbody3d_world);
    case ScenarioType::Rigid3D:
        return lines_of(s, make_rigid3d_world);
    case ScenarioType::Charges3D:
        return lines_of(s, make_charge3d_world);
    case ScenarioType::Springs3D:
        return lines_of(s, make_spring3d_world);
    case ScenarioType::Particles3D:
        return lines_of(s, make_particle3d_world);
    default:
        return "not a 3D type";
    }
}

int test_settings()
{
    // Changing every setting in the window is the same as changing it in the
    // file: one file with the defaults, one with every key set, and the run of
    // the second from the first one's bodies.
    struct Kind
    {
        std::string bodies; // with the type
        std::string keys;
        std::size_t count;
        std::vector<std::string> texts; // of every value, in order
    };
    const std::vector<Kind> kinds{
        {"type nbody3d\nbody3 1 0 0 0 0 0 0\nbody3 2 1 0 0 0 0.5 0\n",
         "dt 0.25\nsteps 9\noutput_every 3\ng 2\nsoftening 0.5\n",
         5,
         {"0.25", "9", "3", "2", "0.5"}},
        {"type rigid3d\nplane3 0 0 1 0\n"
         "rigid_body3d 1 1 1 1 0.5 0 0 0.6 0 0 1 0 1 0 -2 0 0 0\n",
         "dt 0.002\nsteps 200\noutput_every 7\ngravity3 1 2 -3\nforce 4 5 -6\ntorque 7 8 9\n"
         "restitution 0.5\nfriction 0.25\n",
         8,
         {"0.002", "200", "7", "1", "2", "-3", "4", "5", "-6", "7", "8", "9", "0.5", "0.25"}},
        {"type particles3d\nparticle3 1 0.1 0 0 0 3 2 1\nparticle3 1 0.1 0.5 0.5 0.5 -3 2 1\n",
         "dt 0.02\nsteps 300\noutput_every 11\nseed 18446744073709551615\ngravity3 0.5 -0.5 -1\n"
         "restitution 0.75\nfriction 0.125\nbounds3 -1.5 -2 -2.5 1.25 2.25 3.25\n"
         "wall_temperature min_x 1\nwall_temperature max_x 2\nwall_temperature min_y 3\n"
         "wall_temperature max_y 4\nwall_temperature min_z 5\n",
         9,
         {"0.02", "300", "11", "18446744073709551615", "0.5", "-0.5", "-1", "0.75", "0.125",
          "-1.5", "1.25", "-2", "2.25", "-2.5", "3.25", "1", "2", "3", "4", "5", "0"}},
        {"type springs3d\nspring_body3 1 0 0 0 0 0 0\nspring_body3 1 2 0 0 0 1 0\n"
         "spring 0 1 1 3 0.1\n",
         "dt 0.03\nsteps 50\noutput_every 5\n",
         3,
         {"0.03", "50", "5"}},
        {"type charges3d\ncharge3 1 1 0 0 0 0 0 1\ncharge3 2 -1 1 0 0 0 1 0\n",
         "dt 0.004\nsteps 60\noutput_every 6\ncoulomb 2.5\nefield3 1 2 3\nbfield3 4 5 6\n"
         "softening 0.5\n",
         7,
         {"0.004", "60", "6", "2.5", "1", "2", "3", "4", "5", "6", "0.5"}},
    };
    for (const Kind& k : kinds)
    {
        const Scenario plain = parsed(k.bodies);
        const Scenario full = parsed(k.bodies + k.keys);
        const std::vector<Setting> wanted = settings(full);
        MALLOY_CHECK_EQ(wanted.size(), k.count);
        std::vector<std::string> texts;
        for (const Setting& row : wanted)
        {
            MALLOY_CHECK_FALSE(row.rule.empty());
            for (const SettingValue& v : row.values)
            {
                texts.push_back(v.text);
            }
        }
        MALLOY_CHECK_TRUE(texts == k.texts);

        const SettingsResult changed = with_settings(plain, wanted);
        MALLOY_CHECK_TRUE(changed.ok());
        MALLOY_CHECK_TRUE(changed_settings(changed.scenario, full).empty());
        MALLOY_CHECK_FALSE(changed_settings(changed.scenario, plain).empty());
        MALLOY_CHECK_EQ(run_lines(changed.scenario), run_lines(full));
        MALLOY_CHECK_TRUE(run_lines(changed.scenario) != run_lines(plain));
        // Back to the file is the file, and nothing changed is nothing changed.
        const SettingsResult back = with_settings(changed.scenario, settings(plain));
        MALLOY_CHECK_TRUE(back.ok());
        MALLOY_CHECK_TRUE(changed_settings(back.scenario, plain).empty());
    }

    // Units, and every value by its own axis.
    const Scenario gas = parsed("type particles3d\nparticle3 1 0.1 0 0 0 0 0 0\n");
    for (const Setting& row : settings(gas))
    {
        if (row.label == "Box")
        {
            MALLOY_CHECK_EQ(unit_label(row.dimension), std::string{"L"});
            MALLOY_CHECK_EQ(std::string{row.values[3].axis}, std::string{"max_y"});
        }
        MALLOY_CHECK_TRUE(row.kind == (row.label == "Seed" ? SettingKind::Seed
                                       : row.label == "Steps" ||
                                               row.label == "Report interval (steps)"
                                           ? SettingKind::Count
                                           : SettingKind::Real));
    }

    // Numbers as the parser reads them.
    for (const auto& [text, number] :
         std::vector<std::pair<std::string, Real>>{{" 0.5 ", 0.5},
                                                   {"+0.5", 0.5},
                                                   {"5e-1", 0.5},
                                                   {".5", 0.5},
                                                   {"1", 1.0},
                                                   {"0.1", 0.1},
                                                   {"-0", -0.0}})
    {
        const SettingsResult r = with_settings(gas, edited(gas, "Restitution", text));
        MALLOY_CHECK_TRUE(r.ok());
        MALLOY_CHECK_EQ(r.scenario.particle3d_settings.restitution, number);
    }
    const auto refused = [](const Scenario& s, const std::string& label, const std::string& text,
                            const std::string& message, std::size_t which = 0) {
        const SettingsResult r = with_settings(s, edited(s, label, text, which));
        return r.errors.size() == 1 && r.error.empty() && !r.ok() &&
               settings(s).at(r.errors[0].setting).label == label &&
               r.errors[0].message == message;
    };
    for (const char* bad : {"", " ", "abc", "0x1", "0,5", "0.5 1", "inf", "nan", "1e999", "+-1",
                            "++1", "--1", "0.5x", "-0.1", "1.1"})
    {
        MALLOY_CHECK_TRUE(
            refused(gas, "Restitution", bad, "Restitution must be from 0 to 1."));
    }
    for (const char* bad : {"+-1", "inf", "1e999", "nan", ""})
    {
        MALLOY_CHECK_TRUE(refused(gas, "Gravity (world)", bad,
                                  "Gravity (world) must be a finite number.", 1));
    }
    for (const char* bad : {"1.5", "1e3", "-1", "100000001", "99999999999", ""})
    {
        MALLOY_CHECK_TRUE(
            refused(gas, "Steps", bad, "Steps must be a whole number from 0 to 100000000."));
    }
    for (const char* bad : {"-1", "18446744073709551616", "1.0", "+5"})
    {
        MALLOY_CHECK_TRUE(refused(gas, "Seed", bad,
                                  "Seed must be a whole number from 0 to "
                                  "18446744073709551615."));
    }
    MALLOY_CHECK_TRUE(refused(gas, "Report interval (steps)", "-1",
                              "Report interval (steps) must be a whole number from 0 to "
                              "2147483647."));
    MALLOY_CHECK_TRUE(
        refused(gas, "Fixed timestep", "0", "Fixed timestep must be more than 0."));
    MALLOY_CHECK_TRUE(refused(gas, "Friction coefficient", "-1",
                              "Friction coefficient must be 0 or more."));
    MALLOY_CHECK_TRUE(
        refused(gas, "Wall temperature (k_B = 1)", "-1",
                "Wall temperature (k_B = 1) must be 0 or more.", 4));
    const std::string box = "Box must be larger at each maximum than at its minimum, with room "
                            "for every particle.";
    MALLOY_CHECK_TRUE(refused(gas, "Box", "-2", box, 1));
    MALLOY_CHECK_TRUE(refused(gas, "Box", "-0.85", box, 5)); // below one diameter
    const Scenario springs = parsed(kinds[3].bodies);
    MALLOY_CHECK_TRUE(refused(springs, "Fixed timestep", "10",
                              "Fixed timestep must be more than 0, and short enough for these "
                              "springs to stay stable."));
    const Scenario charged = parsed(kinds[4].bodies);
    MALLOY_CHECK_TRUE(refused(charged, "Coulomb constant", "-1",
                              "Coulomb constant must be 0 or more."));
    const Scenario rigid = parsed(kinds[1].bodies);
    MALLOY_CHECK_TRUE(refused(rigid, "Applied force on every body (world)", "1e200",
                              "Applied force on every body (world) must be a number with a "
                              "finite square (below about 1.3e154).",
                              2));

    // Several at once are all named, in order, and only those.
    std::vector<Setting> many = edited(gas, "Fixed timestep", "-1");
    many[4].values[2].text = "x";  // gravity
    many[5].values[0].text = "0.5"; // good
    SettingsResult r = with_settings(gas, many);
    MALLOY_CHECK_EQ(r.errors.size(), std::size_t{2}); // no number, and a refused one
    MALLOY_CHECK_EQ(r.errors[0].setting, std::size_t{0});
    MALLOY_CHECK_EQ(r.errors[1].setting, std::size_t{4});
    many[4].values[2].text = "1";
    many[6].values[0].text = "-3"; // friction
    r = with_settings(gas, many);
    MALLOY_CHECK_EQ(r.errors.size(), std::size_t{2});
    MALLOY_CHECK_EQ(r.errors[0].setting, std::size_t{0});
    MALLOY_CHECK_EQ(r.errors[1].setting, std::size_t{6});
    many = edited(gas, "Steps", "-1");
    many[2].values[0].text = "-1";
    MALLOY_CHECK_EQ(with_settings(gas, many).errors.size(), std::size_t{2});
    // Settings of another type are refused and not written somewhere.
    MALLOY_CHECK_FALSE(with_settings(gas, settings(springs)).ok());
    many = settings(gas);
    many[4].values.pop_back();
    MALLOY_CHECK_FALSE(with_settings(gas, many).ok());

    // The limits of a file hold for an edit: the steps, the reports, and the
    // restitution, which doubles the work of a contact.
    const std::string boxes = "type rigid3d\nrigid_box3d 1 1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0\n"
                              "rigid_box3d 1 1 1 1 9 0 0 0 0 0 0 0 0 0 0 0 0\n";
    const Scenario slow = parsed(boxes + "restitution 0\nsteps 3000000\noutput_every 0\n");
    r = with_settings(slow, settings(slow));
    MALLOY_CHECK_TRUE(r.ok());
    r = with_settings(slow, edited(slow, "Restitution", "0.5"));
    MALLOY_CHECK_TRUE(r.errors.empty());
    MALLOY_CHECK_TRUE(r.error.find("work budget") != std::string::npos);
    std::istringstream same(boxes + "restitution 0.5\nsteps 3000000\noutput_every 0\n");
    MALLOY_CHECK_EQ(parse_scenario(same).error, r.error);
    r = with_settings(slow, edited(slow, "Steps", "5000000"));
    MALLOY_CHECK_TRUE(r.error.find("work budget") != std::string::npos);
    r = with_settings(gas, edited(parsed("type particles3d\nparticle3 1 0.1 0 0 0 0 0 0\n"
                                         "steps 100000\noutput_every 1000\n"),
                                  "Report interval (steps)", "1"));
    MALLOY_CHECK_TRUE(r.error.find("more than 100000 reports") != std::string::npos);

    // The same check over a scenario no parser has seen.
    Scenario own = gas;
    MALLOY_CHECK_TRUE(limit_error(own).empty());
    own.steps = max_scenario_steps + 1;
    MALLOY_CHECK_TRUE(limit_error(own).find("steps") == 0);
    own.steps = -1;
    MALLOY_CHECK_TRUE(limit_error(own).find("steps") == 0);
    own.steps = 1;
    own.output_every = -1;
    MALLOY_CHECK_TRUE(limit_error(own).find("output_every") == 0);
    own.output_every = 1;
    own.particle_list3d.resize(100001);
    MALLOY_CHECK_TRUE(limit_error(own).find("entity count") != std::string::npos);
    own = rigid;
    own.rigid3d_settings.ground.resize(1001);
    MALLOY_CHECK_TRUE(limit_error(own).find("ground plane count") != std::string::npos);
    own.rigid3d_settings.ground.clear();
    own.rigid_bodies3d.resize(2100, own.rigid_bodies3d[0]);
    MALLOY_CHECK_TRUE(limit_error(own).find("contact point count") != std::string::npos);

    // Full precision, in both directions.
    Scenario exact = gas;
    exact.simulation.dt = 1.0 / 3.0 * 1e-9;
    MALLOY_CHECK_EQ(with_settings(gas, settings(exact)).scenario.simulation.dt,
                    exact.simulation.dt);
    MALLOY_CHECK_EQ(setting_text(exact, "Fixed timestep"), format_exact(exact.simulation.dt));
    return 0;
}

int test_inspector()
{
    const Entity first{EntityKind::Body, 0};
    const Entity second{EntityKind::Body, 1};

    const Scenario rigid = parsed(
        "type rigid3d\nplane3 0 0 2 -3\n"
        "rigid_body3d 2 1 1.5 2 0.5 1 2 3 0 0 1 0.5 4 5 6 7 8 9\n"
        "rigid_box3d 3 1 2 3 10 11 12 0 0 0 0 0 0 0 0 0 0\n"
        "rigid_body3d 1 1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n");
    const malloy::rigid::Rigid3DWorld rw = make_rigid3d_world(rigid);
    const std::vector<Quantity> ball = inspect(rw, first);
    MALLOY_CHECK_NEAR(value(ball, "Position (world)", 1), 2.0, 0.0);
    MALLOY_CHECK_NEAR(value(ball, "Velocity (world)", 2), 6.0, 0.0);
    MALLOY_CHECK_NEAR(value(ball, "Speed"), std::sqrt(77.0), 1e-14);
    MALLOY_CHECK_NEAR(value(ball, "Mass"), 2.0, 0.0);
    MALLOY_CHECK_EQ(unit(ball, "Mass"), std::string{"M"});
    MALLOY_CHECK_EQ(unit(ball, "Position (world)"), std::string{"L"});
    MALLOY_CHECK_EQ(unit(ball, "Velocity (world)"), std::string{"L / T"});
    MALLOY_CHECK_NEAR(value(ball, "Orientation quaternion", 0), std::cos(0.25), 1e-15);
    MALLOY_CHECK_NEAR(value(ball, "Orientation quaternion", 3), std::sin(0.25), 1e-15);
    MALLOY_CHECK_NEAR(value(ball, "Angular velocity (body frame)", 0), 7.0, 0.0);
    MALLOY_CHECK_EQ(unit(ball, "Angular velocity (body frame)"), std::string{"rad / T"});
    MALLOY_CHECK_NEAR(value(ball, "Principal moments of inertia (body frame)", 1), 1.5, 0.0);
    // I w turned by half a radian about z: (7, 12) in the plane, 18 along it.
    MALLOY_CHECK_NEAR(value(ball, "Spin angular momentum (world)", 0),
                      7 * std::cos(0.5) - 12 * std::sin(0.5), 1e-13);
    MALLOY_CHECK_NEAR(value(ball, "Spin angular momentum (world)", 2), 18.0, 1e-13);
    MALLOY_CHECK_NEAR(value(ball, "Rotational kinetic energy"),
                      0.5 * (49 + 1.5 * 64 + 2 * 81), 1e-12);
    MALLOY_CHECK_EQ(shown(ball, "Collision shape"), std::string{"Sphere"});
    MALLOY_CHECK_NEAR(value(ball, "Radius"), 0.5, 0.0);
    const std::vector<Quantity> box = inspect(rw, second);
    MALLOY_CHECK_EQ(shown(box, "Collision shape"), std::string{"Box"});
    MALLOY_CHECK_NEAR(value(box, "Half-extents (body frame)", 2), 3.0, 0.0);
    // A box needs all three half-widths, as it does to collide.
    malloy::rigid::RigidBody3D plate;
    plate.half_extents = Vec3{1, 0, 2};
    plate.radius = 0.75;
    const malloy::rigid::Rigid3DWorld flat{{0.1}, {plate}};
    MALLOY_CHECK_EQ(shown(inspect(flat, first), "Collision shape"), std::string{"Sphere"});
    MALLOY_CHECK_EQ(shown(inspect(rw, Entity{EntityKind::Body, 2}), "Collision shape"),
                    std::string{"None. Drawn as a box with the same inertia."});
    const std::vector<Quantity> plane = inspect(rw, Entity{EntityKind::Plane, 0});
    MALLOY_CHECK_NEAR(value(plane, "Normal (world)", 2), 1.0, 0.0);
    MALLOY_CHECK_NEAR(value(plane, "Plane offset"), -3.0, 0.0);
    MALLOY_CHECK_EQ(count(rigid, EntityKind::Body), std::size_t{3});
    MALLOY_CHECK_EQ(count(rigid, EntityKind::Plane), std::size_t{1});
    MALLOY_CHECK_EQ(count(rigid, EntityKind::Spring), std::size_t{0});
    MALLOY_CHECK_EQ(name(rigid.type, second), std::string{"Body 1"});
    MALLOY_CHECK_EQ(std::string{plural(rigid.type, EntityKind::Body)}, std::string{"Bodies"});
    MALLOY_CHECK_EQ(std::string{plural(rigid.type, EntityKind::Plane)},
                    std::string{"Ground planes"});
    MALLOY_CHECK_EQ(summary(rigid, second), std::string{"Box"});
    MALLOY_CHECK_EQ(summary(rigid, Entity{EntityKind::Body, 2}), std::string{"No collider"});
    MALLOY_CHECK_EQ(summary(rigid, Entity{EntityKind::Plane, 0}), std::string{});
    MALLOY_CHECK_EQ(summary(rigid, Entity{EntityKind::Body, 3}), std::string{});
    Scenario plates = rigid;
    plates.rigid_bodies3d = {plate};
    MALLOY_CHECK_EQ(summary(plates, first), std::string{"Sphere"});
    MALLOY_CHECK_EQ(name(rigid.type, Entity{EntityKind::Plane, 0}), std::string{"Plane 0"});

    const Scenario net = parsed("type springs3d\nspring_body3 1 0 0 0 0 0 0\n"
                                "spring_body3 2 0 3 4 1 0 0\nspring 1 0 4.5 10 0.25\n");
    const malloy::springs::SpringWorld3D sw = make_spring3d_world(net);
    const std::vector<Quantity> spring = inspect(sw, Entity{EntityKind::Spring, 0});
    MALLOY_CHECK_EQ(shown(spring, "Endpoints"), std::string{"Node 1, Node 0"});
    MALLOY_CHECK_NEAR(value(spring, "Rest length"), 4.5, 0.0);
    MALLOY_CHECK_NEAR(value(spring, "Current length"), 5.0, 1e-15);
    MALLOY_CHECK_NEAR(value(spring, "Extension"), 0.5, 1e-15);
    MALLOY_CHECK_NEAR(value(spring, "Stiffness"), 10.0, 0.0);
    MALLOY_CHECK_NEAR(value(spring, "Damping"), 0.25, 0.0);
    MALLOY_CHECK_EQ(unit(spring, "Stiffness"), std::string{"M / T^2"});
    MALLOY_CHECK_EQ(unit(spring, "Damping"), std::string{"M / T"});
    MALLOY_CHECK_NEAR(value(inspect(sw, second), "Mass"), 2.0, 0.0);
    MALLOY_CHECK_EQ(name(net.type, second), std::string{"Node 1"});
    MALLOY_CHECK_EQ(std::string{plural(net.type, EntityKind::Body)}, std::string{"Nodes"});
    MALLOY_CHECK_EQ(std::string{plural(net.type, EntityKind::Spring)}, std::string{"Springs"});
    MALLOY_CHECK_EQ(summary(net, second), std::string{});
    MALLOY_CHECK_EQ(summary(net, Entity{EntityKind::Spring, 0}), std::string{"1 to 0"});
    MALLOY_CHECK_EQ(name(net.type, Entity{EntityKind::Spring, 0}), std::string{"Spring 0"});
    MALLOY_CHECK_EQ(count(net, EntityKind::Spring), std::size_t{1});
    MALLOY_CHECK_EQ(count(net, EntityKind::Body), std::size_t{2});

    const Scenario charges = parsed("type charges3d\ncharge3 1 -2 1 2 3 0 0 0\n"
                                    "charge3 1 0 5 2 3 0 0 0\ncharge3 1 2 9 2 3 0 0 0\n");
    const malloy::charges::Charge3DWorld cw = make_charge3d_world(charges);
    MALLOY_CHECK_NEAR(value(inspect(cw, first), "Charge"), -2.0, 0.0);
    MALLOY_CHECK_EQ(unit(inspect(cw, first), "Charge"), std::string{"Q"});
    MALLOY_CHECK_EQ(shown(inspect(cw, first), "Sign of charge"), std::string{"negative"});
    MALLOY_CHECK_EQ(shown(inspect(cw, second), "Sign of charge"), std::string{"neutral"});
    MALLOY_CHECK_EQ(shown(inspect(cw, Entity{EntityKind::Body, 2}), "Sign of charge"),
                    std::string{"positive"});
    MALLOY_CHECK_EQ(name(charges.type, first), std::string{"Charge 0"});
    MALLOY_CHECK_EQ(summary(charges, first), std::string{"negative"});
    MALLOY_CHECK_EQ(summary(charges, second), std::string{"neutral"});

    const Scenario gas = parsed("type particles3d\nparticle3 1 0.25 0 0 0 1 0 0\n"
                                "particle3 1 0 0.5 0.5 0.5 0 0 0\n");
    const malloy::particles::ParticleWorld3D pw = make_particle3d_world(gas);
    MALLOY_CHECK_NEAR(value(inspect(pw, first), "Radius"), 0.25, 0.0);
    MALLOY_CHECK_EQ(shown(inspect(pw, second), "Radius"), std::string{"0 (point particle)"});
    MALLOY_CHECK_EQ(name(gas.type, second), std::string{"Particle 1"});

    const Scenario orbit = parsed("type nbody3d\nbody3 5 1 2 3 0 0 0\n");
    const malloy::nbody::NBody3DWorld nw = make_nbody3d_world(orbit);
    MALLOY_CHECK_NEAR(value(inspect(nw, first), "Mass"), 5.0, 0.0);
    MALLOY_CHECK_EQ(count(orbit, EntityKind::Body), std::size_t{1});

    // An index past the end, or a kind the world does not have, is no row.
    MALLOY_CHECK_TRUE(inspect(nw, second).empty());
    MALLOY_CHECK_TRUE(inspect(nw, Entity{EntityKind::Plane, 0}).empty());
    MALLOY_CHECK_TRUE(inspect(pw, Entity{EntityKind::Body, 2}).empty());
    MALLOY_CHECK_TRUE(inspect(pw, Entity{EntityKind::Spring, 0}).empty());
    MALLOY_CHECK_TRUE(inspect(cw, Entity{EntityKind::Body, 3}).empty());
    MALLOY_CHECK_TRUE(inspect(cw, Entity{EntityKind::Plane, 0}).empty());
    MALLOY_CHECK_TRUE(inspect(rw, Entity{EntityKind::Body, 3}).empty());
    MALLOY_CHECK_TRUE(inspect(rw, Entity{EntityKind::Plane, 1}).empty());
    MALLOY_CHECK_TRUE(inspect(rw, Entity{EntityKind::Spring, 0}).empty());
    MALLOY_CHECK_TRUE(inspect(sw, Entity{EntityKind::Spring, 1}).empty());
    MALLOY_CHECK_TRUE(inspect(sw, Entity{EntityKind::Body, 2}).empty());
    return 0;
}

int test_history()
{
    MALLOY_CHECK_EQ(History(0).interval(), std::uint64_t{1});
    MALLOY_CHECK_EQ(History(2048).interval(), std::uint64_t{1});
    MALLOY_CHECK_EQ(History(2049).interval(), std::uint64_t{2});
    MALLOY_CHECK_EQ(History(100000000).interval(), std::uint64_t{48829});
    MALLOY_CHECK_TRUE(History(12000).due(12));
    MALLOY_CHECK_FALSE(History(12000).due(13));

    // A vector becomes four channels; text becomes none; a value that appears
    // later has a gap before it, and a non-finite one is a gap.
    History h{10};
    const auto rows = [](Real energy, std::optional<Real> late) {
        std::vector<Quantity> out{scalar("E", dimension::energy, energy),
                                  vector("p", dimension::momentum, Vec3{3, 0, energy})};
        out.push_back(late ? scalar("P", dimension::pressure, *late) : text("P", "not yet"));
        return out;
    };
    h.record(0, 0.0, rows(4, {}));
    h.record(1, 0.5, rows(-4, 7.0));
    h.record(1, 0.5, rows(99, 99.0)); // the same tick again changes nothing
    h.record(0, 0.0, rows(99, 99.0)); // nor does an earlier one
    h.record(2, 1.0, rows(std::numeric_limits<Real>::infinity(), {}));
    MALLOY_CHECK_TRUE(h.ticks() == (std::vector<std::uint64_t>{0, 1, 2}));
    MALLOY_CHECK_TRUE(h.times() == (std::vector<Real>{0.0, 0.5, 1.0}));
    std::vector<std::string> names;
    for (const History::Channel& c : h.channels())
    {
        names.push_back(c.label);
        MALLOY_CHECK_EQ(c.values.size(), std::size_t{3});
    }
    MALLOY_CHECK_TRUE(names ==
                      (std::vector<std::string>{"E", "p X", "p Y", "p Z", "p magnitude", "P"}));
    MALLOY_CHECK_NEAR(h.channels()[0].values[1], -4.0, 0.0);
    MALLOY_CHECK_TRUE(std::isnan(h.channels()[0].values[2]));
    MALLOY_CHECK_NEAR(h.channels()[4].values[1], 5.0, 1e-15);
    MALLOY_CHECK_TRUE(h.channels()[4].dimension == dimension::momentum);
    MALLOY_CHECK_TRUE(std::isnan(h.channels()[5].values[0]));
    MALLOY_CHECK_NEAR(h.channels()[5].values[1], 7.0, 0.0);
    MALLOY_CHECK_TRUE(std::isnan(h.channels()[5].values[2]));

    // Thinning: bounded, the first and latest samples kept, still in order, and
    // every sample still the value of its own tick.
    // All of it for another program.
    History table{10};
    table.record(0, 0.0, {malloy::scenario::scalar("Energy, known", malloy::scenario::dimension::energy, 0.1)});
    table.record(1, 0.5, {malloy::scenario::scalar("The \"fast\" share", malloy::scenario::dimension::none, 1e-20)});
    MALLOY_CHECK_EQ(table_text(table, malloy::scenario::Units::SI),
                    std::string{"\"Step\",\"Time (s)\",\"Energy, known (J)\",\"The \"\"fast\"\" share\"\r\n"
                                "0,0,0.1,\r\n1,0.5,,1e-20\r\n"});

    History small{10, 8};
    for (std::uint64_t tick = 0; tick <= 1000; ++tick)
    {
        small.record(tick, 0.25 * static_cast<Real>(tick),
                     {scalar("E", dimension::energy, 2.0 * static_cast<Real>(tick) + 1)});
        MALLOY_CHECK_TRUE(small.size() <= 8);
        MALLOY_CHECK_EQ(small.ticks().front(), std::uint64_t{0});
        MALLOY_CHECK_EQ(small.ticks().back(), tick);
        MALLOY_CHECK_TRUE(tick < 7 || small.size() >= 5);
        if (tick > 0)
        {
            // The sample before the newest survives the thinning that made room.
            MALLOY_CHECK_EQ(small.ticks()[small.size() - 2], tick - 1);
        }
    }
    for (std::size_t i = 0; i < small.size(); ++i)
    {
        const Real tick = static_cast<Real>(small.ticks()[i]);
        MALLOY_CHECK_TRUE(i == 0 || small.ticks()[i - 1] < small.ticks()[i]);
        MALLOY_CHECK_NEAR(small.times()[i], 0.25 * tick, 0.0);
        MALLOY_CHECK_NEAR(small.channels()[0].values[i], 2 * tick + 1, 0.0);
    }
    // A run that was changed has another future.
    small.forget_after(998);
    MALLOY_CHECK_TRUE(small.ticks().back() <= 998 && small.size() >= 3);
    MALLOY_CHECK_EQ(small.times().size(), small.size());
    MALLOY_CHECK_EQ(small.channels()[0].values.size(), small.size());
    small.record(999, 0.25 * 999, {scalar("E", dimension::energy, -5.0)});
    MALLOY_CHECK_NEAR(small.channels()[0].values.back(), -5.0, 0.0);
    small.clear();
    MALLOY_CHECK_EQ(small.size(), std::size_t{0});
    MALLOY_CHECK_TRUE(small.channels().empty());
    small.record(0, 0.0, {});
    MALLOY_CHECK_EQ(small.size(), std::size_t{1});
    return 0;
}
} // namespace

int front_end_tests()
{
    return test_numbers() != 0 || test_changes() != 0 || test_units() != 0 || test_loading() != 0 ||
                   test_descriptions() != 0 || test_titles() != 0 || test_template_list() != 0 ||
                   test_seed() != 0 || test_readouts() != 0 ||
                   test_missed_pairs() != 0 || test_settings() != 0 ||
                   test_inspector() != 0 || test_history() != 0
               ? 1
               : 0;
}
