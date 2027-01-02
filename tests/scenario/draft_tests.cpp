#include <test_check.hpp>

#include "scenario_numbers.hpp"
#include "scenario_test_tools.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/settings.hpp>

// Making scenarios (ADR 0018): the writer against the parser, what can be done
// to a draft, where a draft can start, and undo.
int draft_tests(); // called by main() in scenario_tests.cpp

namespace
{
namespace fs = std::filesystem;
using namespace malloy::scenario;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;
using malloy::sim_core::StepStatus;
using scenario_numbers::difference;
using scenario_test_tools::all_types;
using scenario_test_tools::CommaLocale;
using scenario_test_tools::parsed;
using scenario_test_tools::Random;
using scenario_test_tools::random_scenario;
using scenario_test_tools::TestFolder;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;

using Values = std::vector<Real>;

// How far a turned body's orientation, and the normal of a slanted plane, may be
// from what they were. The file holds an axis and an angle, or a direction, and
// the parser computes the unit quaternion or vector from them, which rounds. So
// not every quaternion has an axis and an angle that give it to the last bit.
constexpr Real turned_by = 1e-15;

// Whether a scenario is written and read back as it was.
bool comes_back(const Scenario& s)
{
    const std::string text = write_scenario(s);
    const std::string differs = difference(s, parsed(text), turned_by);
    if (!differs.empty())
    {
        std::cerr << differs << ", in the scenario written as:\n" << text;
    }
    return differs.empty();
}

// Whether a draft can run with nothing to warn about, or why not.
bool runs_clean(const Draft& draft)
{
    const DraftCheck checked = check(draft);
    for (const std::vector<Problem>* list : {&checked.problems, &checked.warnings})
    {
        for (const Problem& p : *list)
        {
            std::cerr << describe(draft.settings.type, p) << '\n';
        }
    }
    return checked.can_run() && checked.problems.empty() && checked.warnings.empty();
}

// Whether a draft is refused for one reason, about this object.
bool refused_for(const Draft& draft, const std::optional<Entity>& entity,
                 const std::string& reason, const std::string& field = {})
{
    const DraftCheck checked = check(draft);
    const bool as_expected = !checked.can_run() && checked.warnings.empty() &&
                             checked.problems.size() == 1 &&
                             checked.problems[0] == Problem{entity, reason, field};
    if (!as_expected)
    {
        std::cerr << "expected only: " << reason << '\n';
        for (const Problem& p : checked.problems)
        {
            std::cerr << "got: " << describe(draft.settings.type, p) << '\n';
        }
    }
    return as_expected;
}

// Every shipped template, of both dimensions, written and read back.
int test_templates_come_back_exactly()
{
    int count = 0;
    for (const fs::directory_entry& entry : fs::directory_iterator(scenario_dir))
    {
        if (entry.path().extension() != ".scn")
        {
            continue;
        }
        ++count;
        const LoadResult loaded = load_scenario_file(entry.path().string());
        MALLOY_CHECK_TRUE(loaded.ok());
        const std::string text = write_scenario(loaded.scenario, "a copy");
        const Scenario again = parsed(text);
        const std::string differs = difference(loaded.scenario, again);
        if (!differs.empty())
        {
            std::cerr << entry.path().filename() << ": " << differs << '\n' << text;
            return 1;
        }
        // Writing what was read writes the same file.
        MALLOY_CHECK_TRUE(write_scenario(again, "a copy") == text);
        // And a draft of it can run with nothing to warn about.
        const DraftCheck checked = check(make_draft(loaded.scenario));
        MALLOY_CHECK_TRUE(checked.can_run());
        for (const Problem& w : checked.warnings)
        {
            std::cerr << entry.path().filename() << ": " << describe(loaded.type, w) << '\n';
        }
        MALLOY_CHECK_TRUE(checked.warnings.empty());
    }
    MALLOY_CHECK_TRUE(count > 30);
    return 0;
}

// --- The writer ---

int test_random_scenarios_come_back()
{
    Random random{1018};
    for (const ScenarioType type : all_types)
    {
        for (int round = 0; round < 200; ++round)
        {
            Scenario s = random_scenario(type, random);
            for (malloy::rigid::RigidBody3D& b : s.rigid_bodies3d)
            {
                if (b.half_extents.x > 0.0 && random.chance(2)) // with moments of its own
                {
                    b.inertia = Vec3{random.between(1.0, 1.9), random.between(1.0, 1.9),
                                     random.between(1.0, 1.9)};
                }
            }
            MALLOY_CHECK_TRUE(comes_back(s));
            // What a template says about a draft of it holds for these too: a
            // second copy is the same text, unless a turned body moved.
            const Scenario again = parsed(write_scenario(s));
            MALLOY_CHECK_TRUE(comes_back(again));
        }
    }
    return 0;
}

// Numbers at the ends of their range, in every field that is not computed or
// turned. The worlds refuse many of these; the file has to hold them all the same.
int test_extreme_numbers_come_back()
{
    Values edges{1e-300,
                 std::numeric_limits<Real>::max(),
                 -std::numeric_limits<Real>::max(),
                 std::numeric_limits<Real>::min(),
                 -0.0,
                 0.1,
                 -1.0 / 3.0,
                 7.0,
                 100000.0,
                 123456789012345680.0,
                 std::nextafter(1.0, 2.0)};
    // Some standard libraries refuse to read a number too small to have all its
    // digits. The parser then refuses a file that holds one, however it was written.
    std::istringstream subnormal("dt 5e-324\nbody 1 0 0 0 0\n");
    if (parse_scenario(subnormal).ok)
    {
        edges.push_back(std::numeric_limits<Real>::denorm_min());
    }
    Random random{300};
    for (const ScenarioType type : all_types)
    {
        for (int round = 0; round < 100; ++round)
        {
            Scenario s = random_scenario(type, random);
            scenario_numbers::each_number(s, [&](Real& v, scenario_numbers::Kind kind) {
                if (kind == scenario_numbers::Kind::Free)
                {
                    v = edges[random.below(edges.size())];
                }
            });
            scenario_test_tools::compute_box_inertias(s);
            MALLOY_CHECK_TRUE(comes_back(s));
        }
    }

    // A wall at -0 and the largest seed, each of which has its own way out.
    Scenario gas = parsed("type particles3d\nparticle3 1 0.1 0 0 0 0 0 0\n"
                          "seed 18446744073709551615\nwall_temperature min_y -0\n");
    MALLOY_CHECK_TRUE(std::signbit(gas.particle3d_settings.wall_temperature.min_y));
    MALLOY_CHECK_TRUE(comes_back(gas));

    // A node is named by a whole number, which has no exponent.
    for (const char* node : {"100000", "2000000000000000", "9007199254740992",
                             "18446744073709551615"})
    {
        const Scenario s = parsed(std::string{"type springs3d\nspring 3 "} + node + " 1 1 0\n");
        MALLOY_CHECK_TRUE(comes_back(s));
        MALLOY_CHECK_TRUE(write_scenario(s).find(std::string{"\nspring 3 "} + node + " 1 1 0\n") !=
                          std::string::npos);
    }

    // An immovable box has no line, so what is written for one is refused and never
    // read as something else.
    Scenario immovable;
    immovable.type = ScenarioType::Rigid;
    immovable.rigid_bodies.resize(1);
    immovable.rigid_bodies[0].half_extents = Vec2{1.0, 2.0};
    immovable.rigid_bodies[0].mass = std::numeric_limits<Real>::infinity();
    std::istringstream text(write_scenario(immovable));
    MALLOY_CHECK_FALSE(parse_scenario(text).ok);
    return 0;
}

// The text itself, once, so that its layout is a choice and not an accident.
int test_written_text()
{
    Draft draft = blank_draft(ScenarioType::Rigid3D);
    draft.name = "Two bodies";
    draft.notes = "A box and a ball.\n\nBoth fall.";
    draft.settings.simulation.dt = 0.0025;
    draft.bodies = {{ObjectKind::Box3, {2, 0.5, 0.25, 1, 0, 0, 3, 0, 1, 0, 0.5, 0, 0, 0, 0, 0, 0}},
                    {ObjectKind::Sphere3, {5, 2, 4, 0, 3, 0, 0, 1, 0, 1, 0, 0, 0, 0, 6}}};
    const std::string expected =
        "# MalloySim scenario: Two bodies\n"
        "#\n"
        "# A box and a ball.\n"
        "#\n"
        "# Both fall.\n"
        "\n"
        "type rigid3d\n"
        "\n"
        "dt 0.0025\n"
        "steps 10000\n"
        "output_every 100\n"
        "\n"
        "gravity3 0 0 -9.8\n"
        "force 0 0 0\n"
        "torque 0 0 0\n"
        "restitution 0\n"
        "friction 0.5\n"
        "\n"
        "# plane3 <nx> <ny> <nz> <offset>\n"
        "plane3 0 0 1 0\n"
        "\n"
        "# rigid_box3d <mass> <hx> <hy> <hz> <px> <py> <pz> <axisx> <axisy> <axisz> <angle> "
        "<vx> <vy> <vz> <wx> <wy> <wz>\n"
        "rigid_box3d 2 0.5 0.25 1 0 0 3 0 1 0 0.5 0 0 0 0 0 0\n"
        "# rigid_body3d <mass> <Ix> <Iy> <Iz> <radius> <px> <py> <pz> <axisx> <axisy> <axisz> "
        "<angle> <vx> <vy> <vz> <wx> <wy> <wz>\n"
        "rigid_body3d 5 8 8 8 2 4 0 3 0 0 1 0 1 0 0 0 0 6\n";
    SourceLines lines{{99}, {99}, {99}}; // what was in it is gone
    MALLOY_CHECK_EQ(write_draft(draft, &lines), expected);
    MALLOY_CHECK_TRUE(lines.planes == std::vector<std::size_t>{20});
    MALLOY_CHECK_TRUE(lines.bodies == (std::vector<std::size_t>{23, 25}));
    MALLOY_CHECK_TRUE(lines.springs.empty());

    // The explanation of a line is given once, however the kinds are mixed.
    draft.bodies.push_back(draft.bodies[0]);
    draft.bodies.push_back(draft.bodies[1]);
    const std::string mixed = write_draft(draft, &lines);
    MALLOY_CHECK_TRUE(lines.bodies == (std::vector<std::size_t>{23, 25, 26, 27}));
    // The parser agrees on every line.
    std::istringstream in(mixed);
    const ScenarioParseResult read = parse_scenario(in);
    MALLOY_CHECK_TRUE(read.ok && read.lines.bodies == lines.bodies &&
                      read.lines.planes == lines.planes);

    Draft net = blank_draft(ScenarioType::Springs);
    net.bodies = {{ObjectKind::SpringNode, {1, 0, 0, 0, 0}},
                  {ObjectKind::SpringNode, {1, 1, 0, 0, 0}}};
    net.springs = {{ObjectKind::Spring, {1, 0, 1, 10, 0.5}}};
    std::istringstream net_text(write_draft(net, &lines));
    MALLOY_CHECK_TRUE(parse_scenario(net_text).lines.springs == lines.springs);
    MALLOY_CHECK_EQ(lines.springs.size(), std::size_t{1});
    return 0;
}

// The app never changes the global locale, but a program that embeds the library
// may have: nothing that is written or read depends on it.
int test_locale_changes_nothing()
{
    Random random{5};
    for (const ScenarioType type : all_types)
    {
        Draft draft = make_draft(random_scenario(type, random), "12345.5 bodies");
        draft.settings.steps = 12345;
        draft.settings.output_every = 1234;
        const DraftCheck before = check(draft);
        DraftCheck during;
        {
            const CommaLocale comma;
            during = check(draft);
        }
        MALLOY_CHECK_EQ(during.text, before.text);
        MALLOY_CHECK_TRUE(during.problems == before.problems);
        MALLOY_CHECK_TRUE(during.can_run() && before.can_run());
        MALLOY_CHECK_EQ(difference(*during.scenario, *before.scenario), std::string{});
    }
    return 0;
}

// --- The opening comment ---

OpeningComment read_back(const std::string& text)
{
    std::istringstream in(text);
    return read_opening_comment(in);
}

int test_opening_comment()
{
    struct Case
    {
        std::string name;
        std::string notes;
        std::string name_back;
        std::string notes_back;
    };
    const std::string greek = "\xCF\x88"; // a psi
    const std::string word = "abcdefghi "; // ten bytes
    std::string words;
    std::string unbroken;
    for (int i = 0; i < 500; ++i)
    {
        words += word;
        unbroken += greek;
    }
    words.pop_back();
    const Case cases[] = {
        {"", "", "", ""},
        {"A name", "", "A name", ""},
        {"my ring", "", "my ring", ""}, // a list shows it with a capital
        {"  A name\t", " \n\t\n", "A name", ""},
        {"", "Only notes.", "untitled", "Only notes."},
        {"Two\nlines", "", "Two lines", ""},
        {"Psi " + greek, "More " + greek + ".", "Psi " + greek, "More " + greek + "."},
        {"Name", "One.\n\n  Indented.\nThree. \r\n", "Name", "One.\n\n  Indented.\nThree."},
        {"Name", "\n\nLate.\n\n\n", "Name", "Late."},
        {"Bell\x07 and \x1b[2K", "Tab\there.\x7f", "Bell and [2K", "Tab here."},
        {"#hash", "# check is not one.", "#hash", "# check is not one."},
        // A line of notes that says it is a check would be taken for one of the
        // template library's, which the tests evaluate.
        {"Name", "check step 0 energy 1 tol 1\nChecked.\n CHECK\nchecks", "Name",
         "Note: check step 0 energy 1 tol 1\nChecked.\nNote:  CHECK\nchecks"},
        {"check step 0", "", "check step 0", ""},
        // The words of a long line stay whole. Joined again they are the same.
        {words, "", words, ""},
    };
    for (const Case& c : cases)
    {
        Draft draft = blank_draft(ScenarioType::NBody3D);
        draft.bodies.push_back(*new_object(ObjectKind::Body3, draft));
        draft.name = c.name;
        draft.notes = c.notes;
        const std::string text = write_draft(draft);
        const OpeningComment back = read_back(text);
        MALLOY_CHECK_EQ(back.name, c.name_back);
        MALLOY_CHECK_EQ(back.notes, c.notes_back);
        MALLOY_CHECK_TRUE(check(draft).can_run());
        for (const char ch : text)
        {
            MALLOY_CHECK_TRUE(ch == '\n' || (static_cast<unsigned char>(ch) >= 0x20 && ch != 0x7f));
        }
        // What was read is what will be read from a file written from it.
        draft.name = back.name;
        draft.notes = back.notes;
        const OpeningComment settled = read_back(write_draft(draft));
        MALLOY_CHECK_TRUE(settled.name == back.name && settled.notes == back.notes);
    }

    // Notes longer than the parser's line are broken at a space, or between two
    // characters, and no byte of them is lost. A piece that starts with "check"
    // must not become a check either.
    Draft draft = blank_draft(ScenarioType::NBody3D);
    draft.bodies.push_back(*new_object(ObjectKind::Body3, draft));
    std::string trap = words.substr(0, 999) + " check step 0 energy 1 tol 1 " + words;
    for (const std::string& notes : {words, unbroken, "x" + unbroken, trap})
    {
        draft.notes = notes;
        const std::string text = write_draft(draft);
        MALLOY_CHECK_TRUE(check(draft).can_run());
        MALLOY_CHECK_TRUE(text.find("# check") == std::string::npos);
        std::string back = read_back(text).notes;
        std::istringstream lines(back);
        for (std::string line; std::getline(lines, line);)
        {
            MALLOY_CHECK_TRUE(!line.empty() && line.size() <= 1006); // with "Note: "
            MALLOY_CHECK_TRUE((static_cast<unsigned char>(line.front()) & 0xC0) != 0x80);
        }
        const bool spaces = notes.find(' ') != std::string::npos;
        std::replace(back.begin(), back.end(), '\n', spaces ? ' ' : '\x01');
        std::erase(back, '\x01');
        if (const std::size_t at = back.find("Note: "); at != std::string::npos)
        {
            back.erase(at, 6);
        }
        MALLOY_CHECK_EQ(back, notes);
    }

    // Comments this writer did not make.
    MALLOY_CHECK_EQ(read_back("").name, std::string{});
    MALLOY_CHECK_EQ(read_back("type nbody\n# late\n").name, std::string{});
    OpeningComment other = read_back("\xEF\xBB\xBF\n#\n# MalloySim scenario: orbit\n#  of two.\n#\n"
                                     "#   Keep.\n#check step 1 energy 2 tol 3\n# Keep too.\n"
                                     "# check step 1 energy 2 tol 3\n\n# Not this.\n");
    MALLOY_CHECK_EQ(other.name, std::string{"orbit of two."});
    MALLOY_CHECK_EQ(other.notes, std::string{"  Keep.\nKeep too."});
    // Every template's first paragraph is a name, and its checks are left behind.
    for (const fs::directory_entry& entry : fs::directory_iterator(scenario_dir))
    {
        std::ifstream file(entry.path(), std::ios::binary);
        other = read_opening_comment(file);
        MALLOY_CHECK_FALSE(other.name.empty());
        MALLOY_CHECK_TRUE(other.notes.find("check step") == std::string::npos);
    }
    return 0;
}

// --- Saving ---

int test_saving()
{
    const TestFolder folder;
    const std::string path = folder.path() + "/mine.scn";
    const auto contents = [](const fs::path& file) {
        std::ifstream in(file, std::ios::binary);
        return std::string{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
    };
    const auto files = [&] {
        return std::distance(fs::directory_iterator{folder.path()}, fs::directory_iterator{});
    };

    // Line ends are written as they are.
    MALLOY_CHECK_EQ(save_text(path, "one\ntwo\n", false), std::string{});
    MALLOY_CHECK_EQ(contents(path), std::string{"one\ntwo\n"});
    MALLOY_CHECK_EQ(save_text(path, "other", false),
                    "a file with this name already exists: " + path);
    MALLOY_CHECK_EQ(contents(path), std::string{"one\ntwo\n"});
    MALLOY_CHECK_EQ(save_text(path, "3", true), std::string{});
    MALLOY_CHECK_EQ(contents(path), std::string{"3"});
    // To replace a file that is not there is to make it.
    MALLOY_CHECK_EQ(save_text(folder.path() + "/new.scn", "", true), std::string{});
    MALLOY_CHECK_EQ(files(), 2);

    // A folder that is not there, one that is a file, and a name that is a folder.
    for (const char* name : {"/none/mine.scn", "/mine.scn/mine.scn"})
    {
        MALLOY_CHECK_EQ(save_text(folder.path() + name, "x", true),
                        "cannot write the file: " + folder.path() + name);
    }
    fs::create_directory(folder.path() + "/folder.scn");
    MALLOY_CHECK_EQ(save_text(folder.path() + "/folder.scn", "x", true),
                    "this is not a file that can be replaced: " + folder.path() + "/folder.scn");
    MALLOY_CHECK_TRUE(fs::is_directory(folder.path() + "/folder.scn"));
    MALLOY_CHECK_EQ(files(), 3); // nothing half written is left behind

    // A name in UTF-8 is that name on every system, and opens again.
    const std::string psi = "\xCF\x88 \xF0\x9F\x9A\x80.scn";
    Draft draft = blank_draft(ScenarioType::NBody3D);
    draft.bodies.push_back(*new_object(ObjectKind::Body3, draft));
    MALLOY_CHECK_EQ(save_text(folder.path() + "/" + psi, check(draft).text, false), std::string{});
    const fs::path expected =
        fs::path{folder.path()} / fs::path{std::u8string{psi.begin(), psi.end()}};
    MALLOY_CHECK_EQ(contents(expected), check(draft).text);
    MALLOY_CHECK_EQ(files(), 4);

    // What the new file is called on the way is no file that was there.
    MALLOY_CHECK_EQ(save_text(path + ".saving", "kept", false), std::string{});
    MALLOY_CHECK_EQ(save_text(path, "4", true), std::string{});
    MALLOY_CHECK_EQ(contents(path), std::string{"4"});
    MALLOY_CHECK_EQ(contents(path + ".saving"), std::string{"kept"});
    MALLOY_CHECK_EQ(files(), 5);
    return 0;
}

int test_file_names()
{
    const std::pair<const char*, const char*> cases[] = {
        {"Ring of boxes!", "ring_of_boxes.scn"},
        {"  __A--b  ", "a_b.scn"},
        {"Run 42", "run_42.scn"},
        {"", "scenario.scn"},
        {"\xCF\x88", "scenario.scn"},
        {"../../etc/passwd", "etc_passwd.scn"},
        {"CON", "con_scenario.scn"},
        {"nul", "nul_scenario.scn"},
        {"Com1", "com1_scenario.scn"},
        {"lpt9", "lpt9_scenario.scn"},
        {"comet", "comet.scn"},
        {"conic", "conic.scn"},
        {"0123456789012345678901234567890123456789012345678901234567890123456789",
         "012345678901234567890123456789012345678901234567890123456789.scn"},
        {"01234567890123456789012345678901234567890123456789012345678 and more",
         "01234567890123456789012345678901234567890123456789012345678.scn"},
    };
    for (const auto& [name, file] : cases)
    {
        MALLOY_CHECK_EQ(suggested_file_name(name), std::string{file});
    }
    return 0;
}

// --- Where a draft starts ---

int test_blank_drafts()
{
    for (const ScenarioType type : all_types)
    {
        Draft draft = blank_draft(type);
        MALLOY_CHECK_TRUE(draft.settings.type == type);
        MALLOY_CHECK_EQ(draft.settings.steps, 10000);
        MALLOY_CHECK_TRUE(draft.bodies.empty() && draft.springs.empty());
        MALLOY_CHECK_EQ(draft.planes.size(), std::size_t{type == ScenarioType::Rigid3D ? 1U : 0U});
        MALLOY_CHECK_TRUE(refused_for(draft, std::nullopt, "there is nothing to simulate yet"));
    }
    // The box put into a rigid3d one stands on its floor, and stays there.
    Draft draft = blank_draft(ScenarioType::Rigid3D);
    add(draft, *new_object(ObjectKind::Box3, draft));
    auto world = make_rigid3d_world(*check(draft).scenario);
    MALLOY_CHECK_EQ(world.bodies()[0].position.z, 0.5);
    for (int i = 0; i < 200; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    MALLOY_CHECK_NEAR(world.bodies()[0].position.z, 0.5, 1e-4);
    return 0;
}

// The numbers a person typed are the ones a draft of the file shows.
int test_drafts_of_files()
{
    const Draft draft = make_draft(
        parsed("type rigid3d\nplane3 1 2 0 -3\nplane3 0 0 5 1\n"
               "rigid_box3d 1 1 2 3 0 0 0 1 1 0 0.5 0 0 0 0 0 0\n"
               "rigid_box3d 1 1 2 3 0 0 0 0 -2 0 3.25 0 0 0 0 0 0\n"
               "rigid_body3d 5 8 8 8 2 1 2 3 0 0 0 9 4 5 6 7 8 9\n"
               "rigid_body3d 5 8 8 7 2 1 2 3 0 0 1 0 4 5 6 7 8 9\n"
               "rigid_body3d 5 0 0 0 0 1 2 3 0 0 1 0 4 5 6 7 8 9\n"),
        "name", "notes");
    MALLOY_CHECK_TRUE(draft.name == "name" && draft.notes == "notes");
    MALLOY_CHECK_TRUE(draft.settings.rigid3d_settings.ground.empty());
    MALLOY_CHECK_TRUE(draft.planes[0].values == (Values{0.5, 1, 0, -3}));
    MALLOY_CHECK_TRUE(draft.planes[1].values == (Values{0, 0, 1, 1}));
    MALLOY_CHECK_TRUE(draft.bodies[0] == (Object{ObjectKind::Box3, {1, 1, 2, 3, 0, 0, 0, 1, 1, 0,
                                                                    0.5, 0, 0, 0, 0, 0, 0}}));
    MALLOY_CHECK_TRUE(
        draft.bodies[1] ==
        (Object{ObjectKind::Box3, {1, 1, 2, 3, 0, 0, 0, 0, -1, 0, 3.25, 0, 0, 0, 0, 0, 0}}));
    // A solid ball is a sphere. Any other moments are kept as they were typed, and a
    // body without a radius is not a ball.
    MALLOY_CHECK_TRUE(draft.bodies[2] == (Object{ObjectKind::Sphere3, {5, 2, 1, 2, 3, 0, 0, 1, 0,
                                                                       4, 5, 6, 7, 8, 9}}));
    MALLOY_CHECK_TRUE(draft.bodies[3] ==
                      (Object{ObjectKind::RigidBody3,
                              {5, 8, 8, 7, 2, 1, 2, 3, 0, 0, 1, 0, 4, 5, 6, 7, 8, 9}}));
    MALLOY_CHECK_TRUE(draft.bodies[4].kind == ObjectKind::RigidBody3);
    // So are those of a body that touches as a box, unless they are that box's own.
    const Draft shape =
        make_draft(parsed("type rigid3d\nrigid_shape3d 3 1 2 2.5 0.1 0.2 0.3 4 5 6 0 0 1 0.5 7 8 "
                          "9 1 2 3\nrigid_shape3d 48 80 160 208 3 2 1 0 0 0 0 0 1 0 0 0 0 0 0 "
                          "0\n"));
    MALLOY_CHECK_TRUE(shape.bodies[0] ==
                      (Object{ObjectKind::Shape3, {3, 1, 2, 2.5, 0.1, 0.2, 0.3, 4, 5, 6, 0, 0, 1,
                                                   0.5, 7, 8, 9, 1, 2, 3}}));
    MALLOY_CHECK_TRUE(shape.bodies[1].kind == ObjectKind::Box3);
    MALLOY_CHECK_NEAR(ball_inertia(5.0, 2.0), 8.0, 0.0);

    const Draft flat = make_draft(parsed("type rigid\nground 3 0 -3\nrigid_static 0.5 1 2 3\n"
                                         "rigid_body 1 2 3 4 5 6 7 8 9 10 11\n"));
    MALLOY_CHECK_TRUE(flat.planes[0] == (Object{ObjectKind::Ground, {1, 0, -3}}));
    MALLOY_CHECK_TRUE(flat.bodies[0] == (Object{ObjectKind::RigidStatic, {0.5, 1, 2, 3}}));
    MALLOY_CHECK_TRUE(flat.bodies[1] ==
                      (Object{ObjectKind::RigidBody, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}}));
    return 0;
}

// A body that a program put together with moments and half-widths of its own. Until there was
// a kind for it, its draft was a box, and it came back with the moments of one.
int test_moments_of_a_shape_are_kept()
{
    Scenario s;
    s.type = ScenarioType::Rigid3D;
    malloy::rigid::RigidBody3D body;
    body.mass = 3.0;
    body.inertia = Vec3{1.0, 2.0, 2.5};
    body.half_extents = Vec3{0.5, 0.6, 0.7};
    s.rigid_bodies3d = {body};
    const Draft draft = make_draft(s);
    MALLOY_CHECK_TRUE(draft.bodies[0].kind == ObjectKind::Shape3);
    MALLOY_CHECK_TRUE(shape_object(body) == draft.bodies[0]);
    std::istringstream text(write_draft(draft));
    const ScenarioParseResult back = parse_scenario(text);
    MALLOY_CHECK_TRUE(back.ok);
    const malloy::rigid::RigidBody3D& again = back.scenario.rigid_bodies3d[0];
    MALLOY_CHECK_TRUE(again.inertia.x == 1.0 && again.inertia.y == 2.0 && again.inertia.z == 2.5);
    MALLOY_CHECK_TRUE(again.half_extents.x == 0.5 && again.half_extents.y == 0.6 &&
                      again.half_extents.z == 0.7);
    // The box of that size has others, so the two are told apart.
    const Vec3 of_box = malloy::rigid::box_inertia(body.half_extents, body.mass);
    MALLOY_CHECK_TRUE(std::abs(of_box.x - 1.0) > 0.1);
    return 0;
}

// An axis and an angle as a person types them, and as any other program would. The
// plain ones nearly all come back as they were, on the scale of a largest or a
// smallest component of 1. Of the others about two in three find a pair that gives
// the same quaternion to the last bit, and the rest are a few units in the last
// place off.
int test_turns_come_back()
{
    struct Typed
    {
        Vec3 axis;
        Real angle;
        Vec3 back;
    };
    const Typed typed[] = {{{1, 2, 2}, 0.5, {0.5, 1, 1}},
                           {{1, 1, 1}, 2.0, {1, 1, 1}},
                           {{-3, 0, 4}, 0.25, {-0.75, 0, 1}},
                           {{0, 0.5, 0}, 3.0, {0, 1, 0}}};
    const auto draft_of = [](const malloy::math::Quat& q) {
        Scenario s;
        s.type = ScenarioType::Rigid3D;
        s.rigid_bodies3d.resize(1);
        s.rigid_bodies3d[0].orientation = q;
        return make_draft(s);
    };
    const auto axis_at = [](const Draft& draft) {
        const Values& v = draft.bodies[0].values;
        return Values{v[8], v[9], v[10], v[11]};
    };
    for (const Typed& t : typed)
    {
        MALLOY_CHECK_TRUE(axis_at(draft_of(malloy::math::from_axis_angle(t.axis, t.angle))) ==
                          (Values{t.back.x, t.back.y, t.back.z, t.angle}));
    }

    // The same of every direction in small whole numbers, at angles of two digits.
    int turns = 0;
    int normals = 0;
    for (int i = 1; i < 7 * 7 * 7; ++i)
    {
        const Vec3 axis{static_cast<Real>(i % 7), static_cast<Real>(i / 7 % 7),
                        static_cast<Real>(i / 49)};
        const Real typed_angle = static_cast<Real>(i % 60 + 1) / 20;
        const Values v =
            axis_at(draft_of(malloy::math::from_axis_angle(axis, typed_angle)));
        // Scaled by one of its parts rather than to a unit axis, and the angle as
        // short as it was typed.
        turns += std::max({v[0], v[1], v[2]}) >= 1.0 && format_exact(v[3]).size() <= 4 ? 1 : 0;

        Scenario s;
        s.type = ScenarioType::Rigid3D;
        s.rigid3d_settings.ground = {{axis / malloy::math::length(axis), 0.0}};
        const Values n = make_draft(s).planes[0].values;
        normals += std::max({n[0], n[1], n[2]}) >= 1.0 ? 1 : 0;
    }
    MALLOY_CHECK_TRUE(turns > 300);   // of 342; 310 come back plain
    MALLOY_CHECK_TRUE(normals > 300); // and 312 of the normals
    // A whole turn is not the same quaternion as none.
    Scenario whole;
    whole.type = ScenarioType::Rigid3D;
    whole.rigid_bodies3d.resize(1);
    whole.rigid_bodies3d[0].orientation = malloy::math::Quat{-1.0, Vec3{}};
    MALLOY_CHECK_TRUE(comes_back(whole));

    Random random{2027};
    int exact = 0;
    for (int i = 0; i < 1000; ++i)
    {
        const malloy::math::Quat q =
            malloy::math::from_axis_angle(random.vec3(1.0), random.between(-7.0, 7.0));
        const Values v = axis_at(draft_of(q));
        const malloy::math::Quat back =
            malloy::math::from_axis_angle(Vec3{v[0], v[1], v[2]}, v[3]);
        exact += back.w == q.w && back.v.x == q.v.x && back.v.y == q.v.y && back.v.z == q.v.z;
    }
    MALLOY_CHECK_TRUE(exact > 600); // 666 with the seed above
    return 0;
}

// --- A running world as a scenario ---

// Runs `started` for some steps and checks the moment: it is the world's state, and
// taking it and drafting it changed nothing. Returns false when it is not.
template <typename Make>
bool moment_is_the_state(const Scenario& started, Make make, bool continues_exactly)
{
    auto world = make(started);
    auto undisturbed = make(started);
    const auto run = [](auto& w, int steps) {
        bool ok = true;
        for (int i = 0; i < steps; ++i)
        {
            ok = w.step().ok() && ok;
        }
        return ok;
    };
    bool ok = run(world, 300) && run(undisturbed, 300);
    const Scenario now = moment(started, world);
    ok = ok && !difference(started, now).empty(); // it had moved
    const Draft draft = make_draft(now);
    ok = ok && check(draft).can_run();

    // A world made from the moment begins where the other one is.
    auto resumed = make(now);
    ok = ok && difference(moment(now, resumed), now).empty();
    ok = ok && run(world, 300) && run(undisturbed, 300) && run(resumed, 300);
    const Scenario end = moment(started, world);
    ok = ok && difference(moment(started, undisturbed), end).empty();
    if (continues_exactly)
    {
        const std::string differs = difference(moment(now, resumed), end);
        if (!differs.empty())
        {
            std::cerr << "continued from a moment: " << differs << '\n';
        }
        ok = ok && differs.empty();
    }
    return ok;
}

int test_moments()
{
    // The gas draws from its random stream at each thermal wall, so it continues
    // exactly only if the stream does.
    MALLOY_CHECK_TRUE(moment_is_the_state(
        parsed("type particles3d\ndt 0.01\nseed 42\nbounds3 -1 -1 -1 1 1 1\nfriction 0.3\n"
               "wall_temperature min_x 2\nwall_temperature max_x 0.5\nwall_temperature min_z 1\n"
               "particle3 2 0.1 0.5 0 0 1 2 3\nlattice3 3 3 3 1 0.05 1.5\n"),
        make_particle3d_world, true));
    MALLOY_CHECK_TRUE(moment_is_the_state(
        parsed("type nbody3d\ndt 0.01\nsoftening 0.05\nbody3 1 0 0 0 0 0.1 0\n"
               "body3 0.5 1 0 0 0 1 0.2\nbody3 0.25 0 2 1 -0.5 0 0.1\n"),
        make_nbody3d_world, true));
    MALLOY_CHECK_TRUE(moment_is_the_state(
        parsed("type springs3d\ndt 0.01\nspring_body3 1 0 0 0 0 0 0\n"
               "spring_body3 2 1.5 0 0 0 1 0\nspring_body3 3 0 1 1 0 0 1\n"
               "spring 0 1 1 20 0.1\nspring 1 2 1 30 0\n"),
        make_spring3d_world, true));
    MALLOY_CHECK_TRUE(moment_is_the_state(
        parsed("type charges3d\ndt 0.01\nbfield3 0 0.5 2\nefield3 0.1 0 0\nsoftening 0.1\n"
               "charge3 1 1 0 0 0 0 1 0\ncharge3 2 -1 1 0 0.5 0 0 1\n"),
        make_charge3d_world, true));
    // The contact solver starts from the impulses of the step before, which no
    // scenario holds, so here only the state itself is promised.
    MALLOY_CHECK_TRUE(moment_is_the_state(
        parsed("type rigid3d\ndt 0.01\ngravity3 0 0 -9.8\nrestitution 0\nfriction 0.5\n"
               "plane3 0 0 1 0\nrigid_box3d 1 0.5 0.5 0.5 0 0 1 1 1 0 0.7 0.5 0 0 1 2 3\n"
               "rigid_box3d 1 0.5 0.5 0.5 0.2 0 3 0 0 1 0 0 0 0 0 0 0\n"),
        make_rigid3d_world, false));
    return 0;
}

// The moment of a world that was changed while it ran (ADR 0020) has its objects and
// settings, and not those it was started with.
int test_moment_of_a_changed_world()
{
    const Scenario pile = parsed("type rigid3d\ndt 0.01\nrestitution 0\nplane3 0 0 1 0\n"
                                 "rigid_body3d 1 0.4 0.4 0.4 0.5 0 0 0.5 0 0 1 0 0 0 0 0 0 0\n");
    auto rigid = make_rigid3d_world(pile);
    MALLOY_CHECK_TRUE(rigid.step().ok());
    malloy::rigid::Rigid3DSettings settings = rigid.settings();
    settings.friction = 0.25;
    settings.ground.push_back({Vec3{1.0, 0.0, 0.0}, -3.0});
    MALLOY_CHECK_TRUE(rigid.set_settings(settings) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(rigid.add(rigid.bodies()[0]) == StepStatus::Ok);
    Scenario now = moment(pile, rigid);
    MALLOY_CHECK_EQ(now.rigid3d_settings.friction, 0.25);
    MALLOY_CHECK_EQ(now.rigid3d_settings.ground.size(), std::size_t{2});
    MALLOY_CHECK_EQ(now.rigid_bodies3d.size(), std::size_t{2});

    const Scenario net = parsed("type springs3d\ndt 0.01\nspring_body3 1 0 0 0 0 0 0\n"
                                "spring_body3 2 1.5 0 0 0 1 0\nspring 0 1 1 20 0.1\n");
    auto springs = make_spring3d_world(net);
    MALLOY_CHECK_TRUE(springs.remove(0) == StepStatus::Ok);
    now = moment(net, springs);
    MALLOY_CHECK_EQ(now.spring_bodies3d.size(), std::size_t{1});
    MALLOY_CHECK_EQ(now.spring_network3d.size(), std::size_t{0});

    const Scenario gas = parsed("type particles3d\ndt 0.01\nseed 42\nbounds3 -1 -1 -1 1 1 1\n"
                                "wall_temperature min_x 2\nparticle3 2 0.1 0.9 0 0 -9 2 3\n");
    auto particles = make_particle3d_world(gas);
    for (int i = 0; i < 100; ++i)
    {
        MALLOY_CHECK_TRUE(particles.step().ok());
    }
    malloy::particles::ParticleSettings3D walls = particles.particle_settings();
    walls.gravity.z = -1.0;
    MALLOY_CHECK_TRUE(particles.set_particle_settings(walls) == StepStatus::Ok);
    now = moment(gas, particles);
    MALLOY_CHECK_EQ(now.particle3d_settings.gravity.z, -1.0);
    MALLOY_CHECK_EQ(now.particle3d_settings.seed, particles.random_state());
    MALLOY_CHECK_TRUE(now.particle3d_settings.seed != 42);

    const Scenario pair = parsed("type nbody3d\ndt 0.01\nbody3 1 0 0 0 0 0.1 0\n");
    auto bodies = make_nbody3d_world(pair);
    MALLOY_CHECK_TRUE(bodies.set_nbody_settings({2.0, 0.5}) == StepStatus::Ok);
    MALLOY_CHECK_EQ(moment(pair, bodies).nbody_settings.g, 2.0);
    const Scenario field = parsed("type charges3d\ndt 0.01\ncharge3 1 1 0 0 0 0 1 0\n");
    auto charges = make_charge3d_world(field);
    malloy::charges::Charge3DSettings stronger = charges.charge_settings();
    stronger.k = 3.0;
    MALLOY_CHECK_TRUE(charges.set_charge_settings(stronger) == StepStatus::Ok);
    MALLOY_CHECK_EQ(moment(field, charges).charge3d_settings.k, 3.0);
    return 0;
}

// --- Changing a draft ---

int test_kinds_and_fields()
{
    std::size_t seen = 0;
    for (const ScenarioType type : all_types)
    {
        for (const ObjectKind kind : kinds(type))
        {
            ++seen;
            Draft draft = blank_draft(type);
            draft.bodies.resize(2, Object{kinds(type).front(), Values(20, 1.0)});
            const Object made = *new_object(kind, draft);
            MALLOY_CHECK_TRUE(made.kind == kind);
            std::size_t values = 0;
            for (const Field& field : fields(kind))
            {
                const std::string names{field.names};
                MALLOY_CHECK_EQ(static_cast<std::size_t>(
                                    std::count(names.begin(), names.end(), ' ')) +
                                    1,
                                field.count);
                MALLOY_CHECK_FALSE(std::string{field.label}.empty());
                MALLOY_CHECK_EQ(field.index, kind == ObjectKind::Spring && values < 2);
                values += field.count;
            }
            MALLOY_CHECK_EQ(made.values.size(), values);
            MALLOY_CHECK_FALSE(std::string{kind_name(kind)} == "Object");
            MALLOY_CHECK_TRUE(entity_kind(kind) ==
                              (kind == ObjectKind::Spring ? EntityKind::Spring
                               : kind == ObjectKind::Ground || kind == ObjectKind::Plane3
                                   ? EntityKind::Plane
                                   : EntityKind::Body));
        }
    }
    MALLOY_CHECK_EQ(seen, std::size_t{19}); // all 18 kinds, a spring in both dimensions
    return 0;
}

// Whatever is added with the buttons can run at once, with nothing to warn about.
int test_new_objects_run_clean()
{
    for (const ScenarioType type : all_types)
    {
        for (const ObjectKind kind : kinds(type))
        {
            Draft draft = blank_draft(type);
            // A spring needs nodes, and a plane something to hold up.
            const ObjectKind first = kinds(type).front();
            if (kind == ObjectKind::Spring)
            {
                MALLOY_CHECK_FALSE(new_object(kind, draft).has_value());
                add(draft, *new_object(first, draft));
                MALLOY_CHECK_FALSE(new_object(kind, draft).has_value());
            }
            if (entity_kind(kind) != EntityKind::Body)
            {
                add(draft, *new_object(first, draft));
            }
            for (std::size_t i = 0; i < 6; ++i)
            {
                const std::size_t before = objects(draft, entity_kind(kind)).size();
                const Object made = *new_object(kind, draft);
                const Entity at = add(draft, made);
                MALLOY_CHECK_TRUE(at == (Entity{entity_kind(kind), before}));
                MALLOY_CHECK_TRUE(*find(draft, at) == made);
                MALLOY_CHECK_TRUE(runs_clean(draft));
            }
            for (std::size_t i = 0; i < 6; ++i)
            {
                // Of the first one, so that its neighbours are in the way.
                const Entity original{entity_kind(kind), 0};
                const Object copied = *find(draft, original);
                const std::optional<Entity> at = duplicate(draft, original);
                MALLOY_CHECK_TRUE(at.has_value());
                MALLOY_CHECK_EQ(at->index + 1, objects(draft, entity_kind(kind)).size());
                MALLOY_CHECK_TRUE(find(draft, *at)->kind == kind);
                MALLOY_CHECK_EQ(copied == *find(draft, *at), entity_kind(kind) != EntityKind::Body);
                MALLOY_CHECK_TRUE(runs_clean(draft));
            }
        }
    }
    // All the kinds a 3D scenario can mix, one after the other.
    Draft draft = blank_draft(ScenarioType::Rigid3D);
    for (int i = 0; i < 12; ++i)
    {
        const std::vector<ObjectKind> all = kinds(ScenarioType::Rigid3D);
        add(draft, *new_object(all[static_cast<std::size_t>(i) % all.size()], draft));
        MALLOY_CHECK_TRUE(runs_clean(draft));
    }

    // A spring joins the last two nodes, at the distance they are.
    Draft net = blank_draft(ScenarioType::Springs3D);
    for (const Real x : {9.0, 1.0, 4.0})
    {
        add(net, {ObjectKind::SpringNode3, {1, x, 2 * x, 0, 0, 0, 0}});
    }
    net.bodies[2].values[3] = 2.0;
    MALLOY_CHECK_TRUE(new_object(ObjectKind::Spring, net)->values == (Values{1, 2, 7, 10, 0}));

    // Nothing is duplicated, found or removed where there is nothing.
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        const Draft before = net;
        const Entity none{kind, 3};
        MALLOY_CHECK_TRUE(find(net, none) == nullptr);
        MALLOY_CHECK_FALSE(duplicate(net, none).has_value());
        MALLOY_CHECK_FALSE(remove(net, none));
        MALLOY_CHECK_TRUE(net.bodies == before.bodies && net.springs == before.springs);
    }
    return 0;
}

// A new object and a copy overlap nothing in a scenario somebody else made.
int test_new_objects_find_room()
{
    Random random{33};
    for (const ScenarioType type :
         {ScenarioType::Rigid3D, ScenarioType::Particles3D, ScenarioType::Particles})
    {
        for (int round = 0; round < 60; ++round)
        {
            Scenario s = random_scenario(type, random);
            s.rigid3d_settings.ground.clear();
            Draft draft = make_draft(s);
            const std::size_t before = warnings(*check(draft).scenario).size();
            for (const ObjectKind kind : kinds(type))
            {
                if (entity_kind(kind) == EntityKind::Body)
                {
                    add(draft, *new_object(kind, draft));
                }
            }
            duplicate(draft, {EntityKind::Body, random.below(draft.bodies.size())});
            duplicate(draft, {EntityKind::Body, random.below(draft.bodies.size())});
            const DraftCheck checked = check(draft);
            MALLOY_CHECK_TRUE(checked.can_run());
            MALLOY_CHECK_EQ(checked.warnings.size(), before);
            if (type == ScenarioType::Particles)
            {
                // Nothing is said of a 2D scenario, so look at the newest here.
                const auto& list = checked.scenario->particle_list;
                const auto& walls = s.particle_settings.bounds;
                for (std::size_t i = s.particle_list.size(); i < list.size(); ++i)
                {
                    const auto& p = list[i];
                    MALLOY_CHECK_TRUE(p.position.x - p.radius >= walls.min.x &&
                                      p.position.x + p.radius <= walls.max.x &&
                                      p.position.y - p.radius >= walls.min.y &&
                                      p.position.y + p.radius <= walls.max.y);
                    for (std::size_t j = 0; j < i; ++j)
                    {
                        MALLOY_CHECK_TRUE(malloy::math::distance(p.position, list[j].position) >=
                                          p.radius + list[j].radius);
                    }
                }
            }
        }
    }

    // A full box still takes one, in the middle, with a warning.
    Draft full = blank_draft(ScenarioType::Particles3D);
    add(full, {ObjectKind::Particle3, {1, 0.9, 0, 0, 0, 0, 0, 0}});
    add(full, *new_object(ObjectKind::Particle3, full));
    MALLOY_CHECK_TRUE(full.bodies[1].values == (Values{1, 0.1, 0, 0, 0, 0, 0, 0}));
    MALLOY_CHECK_EQ(check(full).warnings.size(), std::size_t{1});
    // Walls that are the wrong way round do not stop an object from being made.
    full.settings.particle3d_settings.bounds.min.x = 5.0;
    MALLOY_CHECK_TRUE(new_object(ObjectKind::Particle3, full).has_value());

    // An object is put on a slanted plane, not in it, and at a plain number beside
    // what is there.
    Draft slope = blank_draft(ScenarioType::Rigid3D);
    slope.planes[0].values = {3, 0, 4, 2};
    for (const ObjectKind kind : {ObjectKind::Box3, ObjectKind::Sphere3})
    {
        add(slope, *new_object(kind, slope));
        MALLOY_CHECK_TRUE(runs_clean(slope));
        const Values& v = slope.bodies.back().values;
        const std::size_t x = kind == ObjectKind::Box3 ? 4 : 2;
        // dot(n, p) = offset + the support of half-widths 0.5, or of the radius.
        MALLOY_CHECK_NEAR(0.6 * v[x] + 0.8 * v[x + 2],
                          2.0 + (kind == ObjectKind::Box3 ? 0.7 : 0.5), 1e-12);
    }
    // Also out of one it would be only a little way into.
    Draft low = blank_draft(ScenarioType::Rigid3D);
    low.planes[0].values = {0, 0, 1, -0.4375};
    MALLOY_CHECK_EQ(new_object(ObjectKind::Box3, low)->values[6], 0.0625);
    Draft row = blank_draft(ScenarioType::NBody3D);
    add(row, {ObjectKind::Body3, {1, 2.03, 0, 0, 0, 0, 0}});
    MALLOY_CHECK_EQ(new_object(ObjectKind::Body3, row)->values[1], 3.08);
    row.bodies[0].values[1] = 1.0 / 3.0;
    MALLOY_CHECK_TRUE(duplicate(row, {EntityKind::Body, 0}).has_value());
    MALLOY_CHECK_EQ(row.bodies[1].values[1], 1.39); // 1/3 + 1.05, in steps of 0.01
    // A size that no power of ten has a tenth of still leaves a number.
    Draft speck = blank_draft(ScenarioType::Rigid3D);
    add(speck, {ObjectKind::Sphere3, {1, 5e-324, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(duplicate(speck, {EntityKind::Body, 0}).has_value());
    MALLOY_CHECK_TRUE(malloy::math::is_finite(speck.bodies[1].values[2]));
    return 0;
}

int test_removing()
{
    Draft draft = blank_draft(ScenarioType::Springs3D);
    for (int i = 0; i < 5; ++i)
    {
        add(draft, {ObjectKind::SpringNode3, {1.0 + i, 2.0 * i, 0, 0, 0, 0, 0}});
    }
    const auto spring = [](Real a, Real b) {
        return Object{ObjectKind::Spring, {a, b, 10 * a + b, 1, 0}};
    };
    draft.springs = {spring(0, 1), spring(1, 2), spring(4, 3), spring(2, 4), spring(0, 3)};
    MALLOY_CHECK_TRUE(remove(draft, {EntityKind::Spring, 4}));
    MALLOY_CHECK_TRUE(draft.springs ==
                      (std::vector<Object>{spring(0, 1), spring(1, 2), spring(4, 3),
                                           spring(2, 4)}));

    // Node 2 takes two springs with it, and 3 and 4 are 2 and 3 from now on. The
    // rest length still tells which spring is which.
    MALLOY_CHECK_TRUE(remove(draft, {EntityKind::Body, 2}));
    MALLOY_CHECK_EQ(draft.bodies.size(), std::size_t{4});
    MALLOY_CHECK_EQ(draft.bodies[2].values[0], 4.0);
    MALLOY_CHECK_TRUE(draft.springs ==
                      (std::vector<Object>{spring(0, 1),
                                           {ObjectKind::Spring, {3, 2, 43, 1, 0}}}));
    MALLOY_CHECK_TRUE(check(draft).can_run());

    Draft planes = blank_draft(ScenarioType::Rigid3D);
    add(planes, {ObjectKind::Plane3, {1, 0, 0, -3}});
    MALLOY_CHECK_TRUE(remove(planes, {EntityKind::Plane, 0}));
    MALLOY_CHECK_TRUE(planes.planes == (std::vector<Object>{{ObjectKind::Plane3, {1, 0, 0, -3}}}));
    return 0;
}

int test_gas()
{
    for (const bool three : {false, true})
    {
        const std::string head = three ? "type particles3d\nbounds3 -1 -2 -3 1 2 3.5\n"
                                       : "type particles\nbounds -1 -2 1 2.5\n";
        const std::string first = three ? "particle3 2 0.1 0.5 0 0 1 2 3\n"
                                        : "particle 2 0.1 0.5 0 1 2\n";
        Draft draft = make_draft(parsed(head + first));
        MALLOY_CHECK_EQ(add_gas(draft, 3, 4, three ? 2 : 1, 1.5, 0.125, 0.75), std::string{});
        const Scenario expected =
            parsed(head + first + (three ? "lattice3 3 4 2 1.5 0.125 0.75\n"
                                         : "lattice 3 4 1.5 0.125 0.75\n"));
        MALLOY_CHECK_EQ(difference(*check(draft).scenario, expected), std::string{});

        // What a file would be refused for, in the same words, with nothing added.
        const std::size_t before = draft.bodies.size();
        const std::string key = three ? "lattice3" : "lattice";
        const int nz = three ? 2 : 1;
        const auto refused = [&](const std::string& why, int nx, int ny, Real mass, Real radius) {
            return add_gas(draft, nx, ny, nz, mass, radius, 1.0) == why &&
                   draft.bodies.size() == before;
        };
        MALLOY_CHECK_TRUE(refused("lattice counts must be at least 1", 0, 1, 1.0, 0.1));
        MALLOY_CHECK_TRUE(refused("lattice counts must be at least 1", 1, -2, 1.0, 0.1));
        MALLOY_CHECK_TRUE(
            refused("lattice exceeds the maximum entity count (100000)", 1000, 101, 1.0, 1e-9));
        MALLOY_CHECK_TRUE(
            refused("lattice spacing is smaller than a particle diameter", 9, 2, 1.0, 0.125));
        MALLOY_CHECK_TRUE(
            refused(key + (three ? " requires: nx ny nz mass radius speed"
                                 : " requires: nx ny mass radius speed"),
                    1, 1, std::numeric_limits<Real>::quiet_NaN(), 0.1));
    }
    // It asks for nothing but the walls: a draft that is not ready takes a gas.
    Draft unready = blank_draft(ScenarioType::Particles);
    unready.settings.simulation.dt = 0.0;
    unready.settings.steps = 100000000;
    unready.settings.output_every = 0;
    MALLOY_CHECK_EQ(add_gas(unready, 10, 10, 1, 1.0, 0.01, 1.0), std::string{});
    MALLOY_CHECK_EQ(unready.bodies.size(), std::size_t{100});

    Draft other = blank_draft(ScenarioType::NBody3D);
    MALLOY_CHECK_EQ(add_gas(other, 1, 1, 1, 1.0, 0.1, 1.0),
                    std::string{"only a particle scenario can hold a gas"});
    return 0;
}

// --- Asking whether it can run ---

// What no file can hold is refused, not changed into something else, and the lists
// of other types are not read.
int test_scenarios_no_file_can_hold()
{
    Scenario disc;
    disc.type = ScenarioType::Rigid;
    disc.rigid_bodies.resize(1);
    malloy::rigid::RigidBody2D& body = disc.rigid_bodies[0];
    body.mass = std::numeric_limits<Real>::infinity();
    body.inertia = std::numeric_limits<Real>::infinity();
    body.radius = 0.25;
    MALLOY_CHECK_TRUE(check(make_draft(disc)).can_run());
    for (Real* const value : {&body.velocity.x, &body.velocity.y, &body.angular_velocity,
                              &body.local_center_of_mass.x, &body.local_center_of_mass.y})
    {
        *value = 2.0;
        MALLOY_CHECK_TRUE(validate(disc) == malloy::sim_core::StepStatus::Ok);
        MALLOY_CHECK_FALSE(check(make_draft(disc)).can_run());
        *value = 0.0;
    }

    Scenario net;
    net.type = ScenarioType::Springs;
    net.spring_bodies.resize(2);
    net.spring_bodies[1].position.x = 3.0;
    net.spring_network.add({0, 1, 2.0, 1.0, 0.0});
    net.spring_bodies3d.resize(1);
    MALLOY_CHECK_EQ(make_draft(net).bodies.size(), std::size_t{2});
    net.type = ScenarioType::Springs3D;
    MALLOY_CHECK_EQ(make_draft(net).bodies.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(make_draft(net).springs.empty());

    // Beside an object whose place is no number, and between walls too far apart to
    // measure, a new one still gets a place.
    Draft odd = blank_draft(ScenarioType::NBody3D);
    add(odd, *new_object(ObjectKind::Body3, odd));
    values_of(odd.bodies[0], "px")[0] = std::numeric_limits<Real>::quiet_NaN();
    MALLOY_CHECK_TRUE(
        malloy::math::is_finite(values_of(*new_object(ObjectKind::Body3, odd), "px")[0]));
    Draft wide = blank_draft(ScenarioType::Particles3D);
    wide.settings.particle3d_settings.bounds = {{-1.7e308, -1.7e308, -1.7e308},
                                                {1.7e308, 1.7e308, 1.7e308}};
    add(wide, *new_object(ObjectKind::Particle3, wide));
    values_of(wide.bodies[0], "radius")[0] = 1e308;
    MALLOY_CHECK_TRUE(duplicate(wide, {EntityKind::Body, 0}).has_value());
    return 0;
}

// One object read by itself, with the settings around it.
int test_reading_one_object()
{
    Draft draft = blank_draft(ScenarioType::Springs3D);
    draft.settings.simulation.dt = 0.25;
    add(draft, *new_object(ObjectKind::SpringNode3, draft));
    add(draft, *new_object(ObjectKind::SpringNode3, draft));
    Object spring = *new_object(ObjectKind::Spring, draft);
    Scenario read;
    const Entity there{EntityKind::Spring, 7};
    MALLOY_CHECK_TRUE(read_object(draft.settings, spring, there, read).empty());
    MALLOY_CHECK_TRUE(read.simulation.dt == 0.25 && read.spring_network3d.size() == 1);
    for (const char* const end : {"a", "b"})
    {
        Object wrong = spring;
        values_of(wrong, end)[0] = -1.0;
        const std::vector<Problem> found = read_object(draft.settings, wrong, there, read);
        MALLOY_CHECK_TRUE(found.size() == 1 && found[0].entity == there && found[0].field == end);
    }
    const std::vector<Problem> found =
        read_object(draft.settings, *new_object(ObjectKind::Sphere3, draft), there, read);
    MALLOY_CHECK_TRUE(found.size() == 1 && found[0].entity == there);
    MALLOY_CHECK_TRUE(found[0].reason.starts_with("a scenario of type springs3d has no "));
    return 0;
}

// An object whose values do not fit its kind, as a caller could build by hand, is
// named and read no further, and nothing else trips over it.
int test_misshapen_objects()
{
    for (const ScenarioType type : all_types)
    {
        for (const ObjectKind kind : kinds(type))
        {
            Draft draft = blank_draft(type);
            for (int i = 0; i < 3 && entity_kind(kind) == EntityKind::Spring; ++i)
            {
                add(draft, *new_object(kinds(type)[0], draft));
            }
            const Object good = *new_object(kind, draft);
            for (const std::size_t count : {std::size_t{0}, std::size_t{1}, good.values.size() + 1})
            {
                Draft bad = draft;
                Object object = good;
                object.values.resize(count, 1.0);
                const Entity at = add(bad, object);
                const DraftCheck checked = check(bad);
                MALLOY_CHECK_EQ(checked.problems.size(), std::size_t{1});
                MALLOY_CHECK_TRUE(checked.problems[0].entity == at);
                MALLOY_CHECK_EQ(checked.problems[0].reason,
                                "has " + std::to_string(count) + " values where its kind has " +
                                    std::to_string(good.values.size()));
                duplicate(bad, at);
                for (const ObjectKind other : kinds(type))
                {
                    new_object(other, bad);
                }
                const Entity first{EntityKind::Body, 0};
                MALLOY_CHECK_EQ(remove(bad, first), entity_kind(kind) != EntityKind::Plane);
            }
        }
    }

    // No more are listed than problems() lists.
    Draft many = blank_draft(ScenarioType::NBody3D);
    many.bodies.resize(250, Object{ObjectKind::Body3, {}});
    MALLOY_CHECK_EQ(check(many).problems.size(), std::size_t{100});
    return 0;
}

// A setting and a problem with it have the same name, for every setting there is.
int test_settings_have_the_names_of_problems()
{
    for (const ScenarioType type : all_types)
    {
        const Draft draft = blank_draft(type);
        for (const Setting& setting : settings(draft.settings))
        {
            // The name is the file's key, but for the 3 of the 3D ones.
            const std::string text = "\n" + write_draft(draft);
            const bool thermal = setting.name == "wall_temperature"; // written when not 0
            MALLOY_CHECK_TRUE(thermal || text.find("\n" + setting.name + ' ') != std::string::npos ||
                              text.find("\n" + setting.name + "3 ") != std::string::npos);
        }
    }
    return 0;
}

// A problem names the field to mend: each bad value, put in a field of each kind
// of object, is reported for that field and no other.
int test_problems_name_their_field()
{
    const std::pair<const char*, Real> bad[] = {
        {"mass", -2.0},       {"radius", -3.0},   {"hx", -0.5},     {"Ix", -1.5},
        {"inertia", -1.5},    {"px", 1e200},      {"vx", 1e200},    {"wx", 1e200},
        {"comx", 1e200},      {"stiffness", -1.0}, {"damping", -1.0}, {"rest_length", -1.0}};
    std::size_t tried = 0;
    for (const ScenarioType type : all_types)
    {
        for (const ObjectKind kind : kinds(type))
        {
            Draft draft = blank_draft(type);
            for (int i = 0; i < 2 && entity_kind(kind) == EntityKind::Spring; ++i)
            {
                add(draft, *new_object(kinds(type)[0], draft));
            }
            const Entity added = add(draft, *new_object(kind, draft));
            for (const auto& [name, value] : bad)
            {
                const std::optional<std::size_t> place = field_of(kind, name);
                if (!place)
                {
                    continue;
                }
                std::size_t at = 0;
                for (std::size_t i = 0; i < *place; ++i)
                {
                    at += fields(kind)[i].count;
                }
                Draft changed = draft;
                find(changed, added)->values[at] = value;
                const DraftCheck checked = check(changed);
                MALLOY_CHECK_EQ(checked.problems.size(), std::size_t{1});
                MALLOY_CHECK_TRUE(checked.problems[0].entity == added);
                MALLOY_CHECK_EQ(checked.problems[0].field, std::string{name});
                ++tried;
            }
        }
    }
    MALLOY_CHECK_EQ(tried, std::size_t{66}); // every pair of a kind and a field above
    MALLOY_CHECK_FALSE(field_of(ObjectKind::Body3, "radius").has_value());
    MALLOY_CHECK_FALSE(field_of(ObjectKind::Body3, "").has_value());
    MALLOY_CHECK_FALSE(field_of(ObjectKind::Body3, "py").has_value());
    return 0;
}

int test_check()
{
    // An axis to read: a tiny one at a length of 1, and one of ordinary numbers as it is.
    const Vec3 tiny = readable_axis({3e-200, 0.0, -4e-200});
    MALLOY_CHECK_NEAR(tiny.x, 0.6, 1e-15);
    MALLOY_CHECK_NEAR(tiny.z, -0.8, 1e-15);
    MALLOY_CHECK_TRUE(tiny.y == 0.0);
    const Vec3 typed = readable_axis({1.0, 2.0, -0.5});
    MALLOY_CHECK_TRUE(typed.x == 1.0 && typed.y == 2.0 && typed.z == -0.5);
    const Vec3 none = readable_axis({});
    MALLOY_CHECK_TRUE(none.x == 0.0 && none.y == 0.0 && none.z == 0.0);

    // A parser's refusal lands on the object whose line it names, whatever the
    // comment above it takes up.
    Draft draft = blank_draft(ScenarioType::Rigid3D);
    draft.name = "Slopes";
    draft.notes = "One\ntwo\nthree";
    add(draft, *new_object(ObjectKind::Box3, draft));
    add(draft, *new_object(ObjectKind::Plane3, draft));
    draft.planes[1].values = {0, 0, 0, 4};
    MALLOY_CHECK_TRUE(refused_for(draft, Entity{EntityKind::Plane, 1},
                                  "plane3 normal must be non-zero and finite", "nx"));
    const Object plane = draft.planes[0]; // a copy: assign() may not be handed its own element
    draft.planes.assign(1002, plane);
    MALLOY_CHECK_TRUE(refused_for(draft, Entity{EntityKind::Plane, 1000},
                                  "scenario exceeds the maximum plane count (1000)"));

    // A limit that no line is to blame for.
    draft.planes.resize(1);
    draft.settings.steps = 100000001;
    draft.settings.output_every = 0;
    const DraftCheck long_run = check(draft);
    MALLOY_CHECK_EQ(long_run.problems.size(), std::size_t{1});
    MALLOY_CHECK_FALSE(long_run.problems[0].entity.has_value());
    MALLOY_CHECK_TRUE(long_run.problems[0].reason.rfind("steps", 0) == 0);
    MALLOY_CHECK_EQ(long_run.problems[0].field, std::string{"steps"});
    draft.settings.steps = 10;
    draft.settings.output_every = -1;
    MALLOY_CHECK_EQ(check(draft).problems.at(0).field, std::string{"output_every"});
    draft.settings.output_every = 0;
    draft.settings.rigid3d_settings.gravity.y = std::numeric_limits<Real>::infinity();
    MALLOY_CHECK_EQ(check(draft).problems.at(0).field, std::string{"gravity"});
    draft.settings.rigid3d_settings.gravity.y = 0.0;
    draft.settings.steps = 10;

    // A box and a disc in 2D: the second kind is the one at fault.
    Draft mixed = blank_draft(ScenarioType::Rigid);
    add(mixed, *new_object(ObjectKind::RigidBox, mixed));
    add(mixed, *new_object(ObjectKind::RigidBody, mixed));
    const DraftCheck both = check(mixed);
    MALLOY_CHECK_EQ(both.problems.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(both.problems[0].entity == (Entity{EntityKind::Body, 1}));
    MALLOY_CHECK_TRUE(both.problems[0].reason.find("would pass through") != std::string::npos);

    // What a file cannot say.
    Draft ball = blank_draft(ScenarioType::Rigid3D);
    add(ball, *new_object(ObjectKind::Sphere3, ball));
    ball.bodies[0].values[1] = 0.0;
    MALLOY_CHECK_TRUE(refused_for(ball, Entity{EntityKind::Body, 0}, "radius must be above 0",
                                  "radius"));
    ball.bodies[0].values[1] = std::numeric_limits<Real>::infinity();
    MALLOY_CHECK_TRUE(
        refused_for(ball, Entity{EntityKind::Body, 0}, "every value must be a finite number",
                    "radius"));
    ball.bodies[0].values[1] = 0.5;
    ball.planes[0].values[3] = std::numeric_limits<Real>::quiet_NaN();
    MALLOY_CHECK_TRUE(
        refused_for(ball, Entity{EntityKind::Plane, 0}, "every value must be a finite number",
                    "offset"));

    // The number of a node.
    Draft net = blank_draft(ScenarioType::Springs3D);
    add(net, *new_object(ObjectKind::SpringNode3, net));
    add(net, *new_object(ObjectKind::SpringNode3, net));
    add(net, *new_object(ObjectKind::Spring, net));
    add(net, *new_object(ObjectKind::Spring, net));
    MALLOY_CHECK_TRUE(runs_clean(net));
    const Entity second{EntityKind::Spring, 1};
    for (const Real node : {-1.0, 0.5})
    {
        net.springs[1].values[1] = node;
        MALLOY_CHECK_TRUE(
            refused_for(net, second, "the number of a node must be a whole number from 0", "b"));
    }
    net.springs[1].values[1] = 100000.0;
    MALLOY_CHECK_TRUE(refused_for(net, second, "there is no node 100000", "b"));
    net.springs[1].values[1] = 1e300;
    MALLOY_CHECK_TRUE(refused_for(net, second, "there is no node 18446744073709551615", "b"));

    // The world's own refusal, and a warning that does not stop a run.
    net.springs[1].values = {0, 1, 1, -1, 0};
    MALLOY_CHECK_TRUE(refused_for(net, second, "stiffness must be 0 or more", "stiffness"));
    net.springs.clear();
    net.settings.simulation.dt = -1.0;
    MALLOY_CHECK_TRUE(refused_for(net, std::nullopt, "dt must be above 0", "dt"));
    Draft coincident = blank_draft(ScenarioType::NBody3D);
    coincident.bodies.resize(2, *new_object(ObjectKind::Body3, coincident));
    const DraftCheck warned = check(coincident);
    MALLOY_CHECK_TRUE(warned.can_run() && warned.problems.empty());
    MALLOY_CHECK_EQ(warned.warnings.size(), std::size_t{1});
    // What runs is what Save writes.
    MALLOY_CHECK_EQ(warned.text, write_draft(coincident));
    MALLOY_CHECK_EQ(difference(*warned.scenario, parsed(warned.text)), std::string{});
    return 0;
}
} // namespace

int draft_tests()
{
    return test_templates_come_back_exactly() != 0 || test_random_scenarios_come_back() != 0 ||
                   test_extreme_numbers_come_back() != 0 || test_written_text() != 0 ||
                   test_locale_changes_nothing() != 0 || test_opening_comment() != 0 ||
                   test_saving() != 0 || test_file_names() != 0 || test_blank_drafts() != 0 ||
                   test_drafts_of_files() != 0 || test_moments_of_a_shape_are_kept() != 0 ||
                   test_turns_come_back() != 0 ||
                   test_moments() != 0 || test_moment_of_a_changed_world() != 0 ||
                   test_kinds_and_fields() != 0 || test_new_objects_run_clean() != 0 ||
                   test_new_objects_find_room() != 0 || test_removing() != 0 || test_gas() != 0 ||
                   test_problems_name_their_field() != 0 || test_misshapen_objects() != 0 || test_reading_one_object() != 0 ||
                   test_scenarios_no_file_can_hold() != 0 ||
                   test_settings_have_the_names_of_problems() != 0 || test_check() != 0
               ? 1
               : 0;
}
