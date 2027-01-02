#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scene/file.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using Bits = std::vector<std::uint64_t>;

SceneRead read(const std::string& text)
{
    std::istringstream input(text);
    return read_scene(input);
}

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

// The names of the three things of a small scene, and everything a line can hold.
const char* const small = R"(# A comment, and an empty line.

malloy_scene 1
name "Two moons"
note "The first line"
note ""
note "	a \"third\" one \\"
units SI
last_id 9
science 4 nbody3d "Pull"
setting 4 dt 0.25
setting 4 g 2
object 1 in 4 body3 "Star" 100 0 0 0 0 0 0
object 2 in 4 body3 "" 1 5 0 0 0 4 0
  object	7   in 4 body3 "M)" "\xC3\xA9" "li" "\xC3\xA8" R"(s" 0.5 -9 0 0 0 -3 0.125
change 3 1 set 2 mass 1.5
change 3 1 name 2 "Io"
change 5 2 add 8 in 4 body3 "New" 1 0 9 0 3 0 0
change 6 4 push 8 0.5 0 -1
change 6 4 push 8 0.5 0 -1 at 1 2 3
change 7 5 setting 4 softening 0.5
change 8 6 remove 7
stood_at 12
print 4 18446744073709551615
check 0 total_energy -3 tol 1e-9
check 12 2 position_x 1.25 tol 0.5
check 12 9 speed 1 tol 0
)";

int test_reading_by_hand()
{
    const SceneRead got = read(small);
    MALLOY_CHECK_EQ(got.error, std::string{});
    const Scene& scene = got.file.record.start;
    MALLOY_CHECK_EQ(scene.name, std::string{"Two moons"});
    MALLOY_CHECK_EQ(scene.notes, std::string{"The first line\n\n\ta \"third\" one \\"});
    MALLOY_CHECK_TRUE(scene.units == Units::SI && scene.last_id == 9);
    MALLOY_CHECK_TRUE(scene.science.id == 4 && scene.science.name == "Pull");
    MALLOY_CHECK_TRUE(scene.science.settings.type == ScenarioType::NBody3D);
    MALLOY_CHECK_TRUE(scene.science.settings.simulation.dt == 0.25);
    MALLOY_CHECK_TRUE(scene.science.settings.nbody_settings.g == 2.0);
    MALLOY_CHECK_EQ(scene.things.size(), std::size_t{3});
    MALLOY_CHECK_TRUE(scene.things[1] ==
                      (Thing{2, "", made(ObjectKind::Body3, {{"mass", {1}}, {"px", {5, 0, 0}},
                                                             {"vx", {0, 4, 0}}})}));
    MALLOY_CHECK_TRUE(scene.things[2].id == 7 && scene.things[2].name == "M\xC3\xA9li\xC3\xA8s");
    const std::vector<TimedChange> changes{
        {3, 1, Set{2, "mass", {1.5}}},
        {3, 1, SetName{2, "Io"}},
        {5, 2, Add{{8, "New", made(ObjectKind::Body3, {{"mass", {1}}, {"px", {0, 9, 0}},
                                                       {"vx", {3, 0, 0}}})}}},
        {6, 4, Push{8, {0.5, 0, -1}, {}}},
        {6, 4, Push{8, {0.5, 0, -1}, Vec3{1, 2, 3}}},
        {7, 5, SetSetting{4, "softening", {0.5}}},
        {8, 6, Remove{7}}};
    MALLOY_CHECK_TRUE(got.file.record.changes == changes);
    MALLOY_CHECK_TRUE(got.file.tick == 12 && got.file.prints ==
                                                 (std::vector<Print>{{4, ~std::uint64_t{0}}}));
    MALLOY_CHECK_TRUE(got.file.checks ==
                      (std::vector<Check>{{0, no_id, "total_energy", -3.0, 1e-9},
                                          {12, 2, "position_x", 1.25, 0.5},
                                          {12, 9, "speed", 1.0, 0.0}}));
    MALLOY_CHECK_TRUE(got.lines.at(4) == 10 && got.lines.at(7) == 15 && got.lines.at(8) == 18);

    // Written and read again, all of it is there.
    const SceneRead again = read(write_scene(got.file));
    MALLOY_CHECK_EQ(again.error, std::string{});
    MALLOY_CHECK_EQ(again.file.record.start.notes, scene.notes);
    MALLOY_CHECK_TRUE(again.file.record.start.name == scene.name &&
                      again.file.record.start.units == Units::SI &&
                      again.file.record.start.last_id == 9);
    MALLOY_CHECK_TRUE(again.file.record.start.science.name == "Pull" &&
                      again.file.record.start.things == scene.things);
    MALLOY_CHECK_TRUE(again.file.record.changes == changes &&
                      again.file.checks == got.file.checks && again.file.tick == 12 &&
                      again.file.prints == got.file.prints);
    Scene quoted = busy(ScenarioType::NBody3D);
    quoted.name = "\"\\\"";
    quoted.things[0].name = "a \"b\" \\c\\";
    const Scene unquoted = read(write_scene({{quoted, {}}, 0, {}, {}})).file.record.start;
    MALLOY_CHECK_TRUE(unquoted.name == quoted.name && unquoted.things == quoted.things);

    // The same with the line ends and the mark that Windows editors leave.
    std::string windows = "\xEF\xBB\xBF";
    for (const char c : std::string{small})
    {
        windows += c == '\n' ? "\r\n" : std::string{c};
    }
    MALLOY_CHECK_EQ(write_scene(read(windows).file), write_scene(got.file));

    // Without the lines that may be left out.
    const SceneRead bare = read("malloy_scene 1\nscience 2 rigid3d \"\"\n"
                                "change 1 1 add 12 in 2 rigid_sphere3d \"\" 1 1 0 0 0 0 0 0");
    MALLOY_CHECK_TRUE(bare.error.find("numbers after the name") != std::string::npos);
    const SceneRead least = read("malloy_scene 1\nscience 3 charges3d \"\"");
    MALLOY_CHECK_TRUE(least.ok() && least.file.record.start.units == Units::None);
    MALLOY_CHECK_EQ(least.file.record.start.last_id, Id{3});
    MALLOY_CHECK_TRUE(opened("malloy_scene 1\nscience 3 charges3d \"\"").run.has_value());
    return 0;
}

// What is written is read back as the same, to the last bit, and runs the same.
int test_there_and_back()
{
    for (const ScenarioType type : sciences)
    {
        Timeline run = changed_run(type);
        run.go_to(70);
        const SceneFile file = to_file(run, {{100, no_id, "total_energy", 0.1, 1e-300}});
        const std::string text = write_scene(file);
        OpenedScene back = opened(text);
        MALLOY_CHECK_TRUE(back.errors.empty() && back.run.has_value());
        MALLOY_CHECK_EQ(write_scene(back.file), text);
        MALLOY_CHECK_TRUE(back.file.record.changes == run.changes());
        MALLOY_CHECK_TRUE(back.file.record.start.things == run.start().things);
        MALLOY_CHECK_TRUE(back.file.checks == file.checks && back.file.tick == 70);
        MALLOY_CHECK_FALSE(back.run->unsaved());
        back.run->go_to(70);
        MALLOY_CHECK_TRUE(bits(back.run->worlds()) == bits(run.worlds()));
        MALLOY_CHECK_TRUE(back.run->names() == run.names());
        back.run->go_to(120);
        run.go_to(120);
        MALLOY_CHECK_TRUE(bits(back.run->worlds()) == bits(run.worlds()));
        MALLOY_CHECK_TRUE(back.run->done() == run.changes().size() && !back.run->refused());
        // A new object gets a number that none has had.
        MALLOY_CHECK_EQ(back.run->new_id(), run.new_id());
    }

    // Every shipped scenario, as a scene.
    for (const auto& file : std::filesystem::directory_iterator{MALLOY_SCENARIO_DIR})
    {
        const malloy::scenario::LoadResult loaded =
            malloy::scenario::load_scenario_file(file.path().string());
        if (!malloy::scenario::is_3d(loaded.type))
        {
            continue;
        }
        Timeline run = begun(open_draft(malloy::scenario::make_draft(loaded.scenario, "A", "B\n")));
        OpenedScene back = opened(write_scene(to_file(run)));
        MALLOY_CHECK_TRUE(back.run.has_value() && back.file.record.start.notes == "B\n");
        run.go_to(40);
        back.run->go_to(40);
        MALLOY_CHECK_TRUE(bits(back.run->worlds()) == bits(run.worlds()));
        MALLOY_CHECK_EQ(back.run->start().science.settings.steps, loaded.scenario.steps);
        MALLOY_CHECK_EQ(back.run->start().science.settings.output_every,
                        loaded.scenario.output_every);
    }

    // Numbers at both ends of what there is.
    Scene scene = busy(ScenarioType::NBody3D);
    const double least = std::numeric_limits<double>::denorm_min();
    malloy::scenario::values_of(scene.things[0].object, "px")[0] = 0.1 + 0.2;
    malloy::scenario::values_of(scene.things[0].object, "px")[1] = -0.0;
    malloy::scenario::values_of(scene.things[0].object, "px")[2] = least;
    malloy::scenario::values_of(scene.things[0].object, "vx")[0] = -1.2345678901234567e150;
    const SceneRead numbers = read(write_scene({{scene, {}}, 0, {}, {}}));
    MALLOY_CHECK_TRUE(numbers.file.record.start.things == scene.things);
    MALLOY_CHECK_TRUE(std::signbit(numbers.file.record.start.things[0].object.values[2]));
    return 0;
}

// Each line that is wrong is refused for what is wrong with it.
int test_refusals()
{
    const std::string start = "malloy_scene 1\nscience 1 nbody3d \"\"\n";
    const std::string body = "object 2 in 1 body3 \"Moon\" 1 0 0 0 0 0 0\n";
    MALLOY_CHECK_EQ(refused(start + body), std::string{"it was opened"});
    MALLOY_CHECK_EQ(refused(start + body + "change 1 1 name 1 \"Pull\"\n"),
                    std::string{"it was opened"});
    MALLOY_CHECK_EQ(refused(start + body + "check 1 azAZ09_ 1 tol 1\n"),
                    std::string{"it was opened"});
    struct Case
    {
        std::string text;
        const char* reason;
    };
    const std::string long_word(70, 'x');
    for (const Case& c : std::vector<Case>{
             {"", "the file is empty"},
             {"# nothing\n\n", "the file is empty"},
             {"type nbody3d\n",
              "line 1: is not the start of a scene file, which is malloy_scene 1"},
             {"malloy_scene 2\n", "line 1: the file has format 2, and this version reads format 1"},
             {"malloy_scene one\n", "line 1: needs the number of the format, not 'one'"},
             {"malloy_scene 1 2\n", "line 1: has more than it should, from '2'"},
             {"malloy_scene 1\n", "the file has no science"},
             {"malloy_scene 1\nscience 1 rates \"Outbreak\"\n",
              "line 2: is a science this version does not have: 'rates'"},
             {"malloy_scene 1\nscience 1 nbody \"\"\n",
              "line 2: is a science this version does not have: 'nbody'"},
             {start + "science 2 rigid3d \"\"\n",
              "line 3: is a second science, and this version runs one in a scene"},
             {start + "trust 3\n", "line 3: has a word this version does not know: 'trust'"},
             {start + "\xC3\xA9\\'\n",
              "line 3: has a word this version does not know: '\\xc3\\xa9\\x5c\\x27'"},
             // Nothing in a file can reach a terminal that would obey it.
             {start + "\x1B[2J\n", "line 3: has a control character"},
             {start + "note \"\x7F\"\n", "line 3: has a control character"},
             {start + "name \"\xC2\x9B\"\n",
              "line 3: has a name that cannot be used: a name must be one line, without control "
              "characters"},
             {start + "object 2 in 1 body3 \"\xFF\" 1 0 0 0 0 0 0\n",
              "line 3: has a name that cannot be used: a name must be valid UTF-8"},
             {start + body + "change 1 1 name 2 \"\xC2\x9B\"\n",
              "line 4: has a name that cannot be used: a name must be one line, without control "
              "characters"},
             {"malloy_scene 1\nscience 1 nbody3d \"\xFF\"\n",
              "line 2: has a name that cannot be used: a name must be valid UTF-8"},
             {start + body + "change 1 1 set 2 \xC2\x9B 1\n",
              "line 4: needs the name of a value, not '\\xc2\\x9b'"},
             {start + body + "change 1 1 setting 1 \xC2\x9B 1\n",
              "line 4: needs the name of a setting, not '\\xc2\\x9b'"},
             {start + body + "check 1 \xC2\x9B 1 tol 1\n",
              "line 4: needs the name of a quantity, not '\\xc2\\x9b'"},
             {start + "\x7E\xC2\xA0\n",
              "line 3: has a word this version does not know: '~\\xc2\\xa0'"},
             {start + long_word.substr(0, 64) + "\n",
              "line 3: has a word this version does not know: "
              "'xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx'"},
             {start + long_word + "\n",
              "line 3: has a word this version does not know: "
              "'xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx'..."},
             {start + "setting 1 wind 3\n",
              "line 3: is a setting this version does not have: 'wind'"},
             {start + "setting 2 g 3\n", "line 3: is for a science that is not above it"},
             {"malloy_scene 1\nsetting 0 g 3\n", "line 2: is for a science that is not above it"},
             {start + "setting 1 g\n", "line 3: needs 1 value, and has 0"},
             {start + "setting 1 g 1\nsetting 1 g 1\n",
              "line 4: gives the setting g a second time"},
             {start + "setting 1 softening 1\nsetting 1 g -1\n", "line 4: g must be 0 or more"},
             {"malloy_scene 1\nscience 1 charges3d \"\"\nsetting 1 coulomb -1\n",
              "line 3: coulomb must be 0 or more"},
             {start + "setting 1 dt 0x1p3\n", "line 3: dt must be more than 0"},
             {start + "setting 1 steps 100000000\nsetting 1 output_every 1\n",
              "the settings of the science: scenario would print more than 100000 reports (raise "
              "output_every)"},
             {start + "units miles\n", "line 3: has units this version does not know: 'miles'"},
             {start + "name Moon\n", "line 3: needs the name in quotes"},
             {start + "name \"Moon\n", "line 3: has no closing quote after the name"},
             {start + "name \"Moon\"x\n", "line 3: has no space after the name"},
             {start + "name \"a\\nb\"\n", "line 3: has a \\ that stands before neither \" nor \\"},
             {start + "name \"Moon\\\n", "line 3: has a \\ that stands before neither \" nor \\"},
             {start + "object 2 on 1 body3 \"\" 1 0 0 0 0 0 0\n",
              "line 3: needs the word in and the number of a science"},
             {start + "object 2 in 9 body3 \"\" 1 0 0 0 0 0 0\n",
              "line 3: is in a science that is not above it"},
             {start + "object 2 in 1 tree \"\" 1\n",
              "line 3: is a kind of object this version does not have: 'tree'"},
             {start + "object 2 in 1 body3 \"\" 1 0 0 0 0 0\n",
              "line 3: needs 7 numbers after the name, and has 6"},
             {start + "object 2 in 1 body3 \"\" 1 0 0 inf 0 0 0\n",
              "line 3: needs a number, not 'inf'"},
             {start + "object 2 in 1 body3 \"\" 1 0 0 1e999 0 0 0\n",
              "line 3: needs a number, not '1e999'"},
             {start + "object -2 in 1 body3 \"\" 1 0 0 0 0 0 0\n",
              "line 3: needs the number of the object, not '-2'"},
             {start + "object 2 in 1 body3 \"\" 1 0 0 0.5x 0 0 0\n",
              "line 3: needs a number, not '0.5x'"},
             {start + "object\n", "line 3: needs the number of the object"},
             {start + body + "change 1 1 explode 2\n",
              "line 4: is a change this version does not have: 'explode'"},
             {start + body + "change 1 1 push 2 1 2\n", "line 4: needs three numbers"},
             {start + body + "change 1 1 push 2 1 2 3 at 1 2\n", "line 4: needs three numbers"},
             {start + body + "change 1 1 push 2 1 2 3 on 1 2 3\n",
              "line 4: has more than it should, from 'on'"},
             {start + body + "change 1 1 remove 2 3\n",
              "line 4: has more than it should, from '3'"},
             {start + body + "check 1 energy 1\n", "line 4: needs the word tol"},
             {start + body + "check 1 energy 1 tol -1\n", "line 4: needs a tolerance of 0 or more"},
             {start + body + "check 1 energy 1 to 1\n",
              "line 4: needs the word tol and how far off the value may be"},
             // What the timeline and the worlds refuse, with its line where it has one.
             {start + "object 2 in 1 body3 \"Moon\" -1 0 0 0 0 0 0\n",
              "line 3: Moon: mass must be above 0"},
             {start + body + "last_id 1\n", "line 3: Moon: has no number of its own"},
             // A number is given once, and what is said of one comes after it.
             {start + body + body, "line 4: has the number of what is on line 3"},
             {start + "object 1 in 1 body3 \"Moon\" 1 0 0 0 0 0 0\n",
              "line 3: has the number of what is on line 2"},
             {start + body + "change 1 1 add 2 in 1 body3 \"Twin\" 1 0 0 0 0 0 0\n",
              "line 4: has the number of what is on line 3"},
             {start + "object 0 in 1 body3 \"Moon\" 1 0 0 0 0 0 0\n",
              "line 3: needs a number from 1 up"},
             {"malloy_scene 1\nscience 0 nbody3d \"\"\n", "line 2: needs a number from 1 up"},
             {start + body + "check 1 0 speed 1 tol 1\n",
              "line 4: needs the number of an object, from 1 up"},
             {start + body + "change 1 1 remove 7\n",
              "line 4: is about an object that is not above it: 7"},
             {start + "change 1 1 name 2 \"Moon\"\n" + body,
              "line 3: is about an object that is not above it: 2"},
             {start + body + "change 1 1 remove 1\n",
              "line 4: is about an object that is not above it: 1"},
             {start + body + "change 1 1 push 7 1 2 3\n",
              "line 4: is about an object that is not above it: 7"},
             {start + body + "change 1 1 set 7 mass 1\n",
              "line 4: is about an object that is not above it: 7"},
             {start + body + "change 2 1 remove 2\nchange 1 1 remove 2\n",
              "line 5: belongs before the change above it"},
             {start + body + "change 1 2 remove 2\nchange 1 1 remove 2\n",
              "line 5: belongs before the change above it"},
             // What a change sets is known by its name, whenever the change is made.
             {start + body + "change 9 1 set 2 colour 5\n",
              "line 4: sets a value this object does not have: 'colour'"},
             {start + body + "change 9 1 set 2 py 5 6 7\n",
              "line 4: sets a value this object does not have: 'py'"},
             {start + body + "change 9 1 set 2 mass 5 6\n", "line 4: needs 1 value, and has 2"},
             {start + body + "change 9 1 set 2 px 5\n", "line 4: needs 3 values, and has 1"},
             {start + body + "change 9 1 set 2 turn 0 0 1 2\n",
              "line 4: sets a value this object does not have: 'turn'"},
             {start + body + "change 9 1 setting 1 wind 5\n",
              "line 4: is a setting this version does not have: 'wind'"},
             {start + body + "change 9 1 setting 1 g\n", "line 4: needs 1 value, and has 0"},
             {start + body + "change 9 1 setting 9 g 5\n",
              "line 4: is for a science that is not above it"},
             {"malloy_scene 1\nscience 1 rigid3d \"\"\nobject 2 in 1 rigid_sphere3d \"\" 1 1 0 0 0 "
              "0 0 1 0 0 0 0 0 0 0\nchange 9 1 set 2 turn 0 0 1\n",
              "line 4: needs 4 values, and has 3"},
             {"malloy_scene 1\nscience 1 rigid3d \"\"\nobject 2 in 1 rigid_sphere3d \"\" 1 1 0 0 0 "
              "0 0 1 0 0 0 0 0 0 0\nchange 9 1 set 2 angle 1\n",
              "line 4: sets the axis or the angle alone, and both are set together as turn"},
             {"malloy_scene 1\nscience 1 rigid3d \"\"\nobject 2 in 1 plane3 \"\" 0 0 1 0\n"
              "change 9 1 push 2 1 2 3\n",
              "line 4: pushes what has no mass"},
             // One of two would be lost when the file is saved.
             {start + "name \"A\"\nname \"B\"\n", "line 4: is a second name, and a file has one"},
             {start + "units SI\nunits SI\n", "line 4: is a second units, and a file has one"},
             {start + "last_id 2\nlast_id 2\n", "line 4: is a second last_id, and a file has one"},
             {start + "stood_at 2\nstood_at 2\n",
              "line 4: is a second stood_at, and a file has one"},
             {start + "print 0 5\n",
              "line 3: needs a step from 1 up, as the file holds the start itself"},
             {start + "print 2 5\nprint 2 5\n", "line 4: is a second print of step 2"}})
    {
        MALLOY_CHECK_EQ(refused(c.text), std::string{c.reason});
    }
    MALLOY_CHECK_EQ(refused(start + std::string(70000, ' ') + "name \"\"\n"),
                    std::string{"line 3: is longer than 65536 characters"});

    // A great many of anything is refused before it is kept.
    std::string many = start;
    for (int i = 0; i < 10001; ++i)
    {
        many += "note \"\"\n";
    }
    MALLOY_CHECK_EQ(refused(many),
                    std::string{"line 10003: is one too many: a file has at most 10000 lines of "
                                "notes"});
    // And so are errors: a hundred are enough.
    std::string wrong = start;
    for (int i = 2; i < 300; ++i)
    {
        wrong += "object " + std::to_string(i) + " in 1 body3 \"\" -1 0 0 0 0 0 0\n";
    }
    MALLOY_CHECK_TRUE(opened(wrong).errors.size() == 100);
    MALLOY_CHECK_EQ(open_scene_file("/no/such/folder/a.mscene").errors.front(),
                    std::string{"the file could not be opened"});
    return 0;
}

// Saving and opening a file on disk.
int test_saving()
{
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() /
        ("malloy_scene_tests_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(folder);
    const std::string path = (folder / "a.mscene").string();
    Timeline run = changed_run(ScenarioType::Rigid3D);
    const SceneFile file = to_file(run);
    MALLOY_CHECK_EQ(save_scene(path, file, false), std::string{});
    MALLOY_CHECK_TRUE(is_scene_file(path));
    MALLOY_CHECK_FALSE(save_scene(path, file, false).empty()); // it is there already
    MALLOY_CHECK_EQ(save_scene(path, file, true), std::string{});
    MALLOY_CHECK_EQ(write_scene(open_scene_file(path).file), write_scene(file));

    // What could not be opened again is not saved over what is there.
    SceneFile bad = file;
    bad.record.start.science.settings.steps = -5;
    MALLOY_CHECK_TRUE(save_scene(path, bad, true).find("cannot be written") != std::string::npos);
    bad = file;
    bad.record.changes.push_back({200, 99, Set{2, "two words", {1}}});
    MALLOY_CHECK_FALSE(save_scene(path, bad, true).empty());
    bad = file;
    bad.record.start.things[1].object.values[0] = -1.0;
    MALLOY_CHECK_TRUE(save_scene(path, bad, true).find("cannot be written") != std::string::npos);
    bad = file;
    bad.record.start.name = "two\nlines";
    MALLOY_CHECK_TRUE(save_scene(path, bad, true).find("under its name") != std::string::npos);
    MALLOY_CHECK_EQ(write_scene(open_scene_file(path).file), write_scene(file));

    // The line ends of Windows leave the notes, and nothing else of them changes.
    SceneFile noted = file;
    noted.record.start.notes = "a\r\n\r\n\tb \x1B" "c\r\n";
    MALLOY_CHECK_EQ(save_scene(path, noted, true), std::string{});
    MALLOY_CHECK_EQ(open_scene_file(path).file.record.start.notes, std::string{"a\n\n\tb  c\n"});

    noted.record.start.notes = "\r";
    MALLOY_CHECK_EQ(save_scene(path, noted, true), std::string{});
    MALLOY_CHECK_EQ(open_scene_file(path).file.record.start.notes, std::string{});

    // A file named as a scene is one, whatever is in it, so that what is wrong is said of a
    // scene.
    malloy::scenario::save_text(path, "nothing known\n", true);
    MALLOY_CHECK_TRUE(is_scene_file(path));

    const std::string other = (folder / "b.scn").string();
    malloy::scenario::save_text(other, "type nbody3d\n", false);
    MALLOY_CHECK_FALSE(is_scene_file(other));
    malloy::scenario::save_text(other, "# malloy_scene 1\n\n  # more\ntype nbody3d\n", true);
    MALLOY_CHECK_FALSE(is_scene_file(other));
    malloy::scenario::save_text(other, "# a comment\r\n\r\n \t malloy_scene 1\r\n", true);
    MALLOY_CHECK_TRUE(is_scene_file(other));
    malloy::scenario::save_text(other, "\xEF\xBB\xBFmalloy_scene 1\n", true);
    MALLOY_CHECK_TRUE(is_scene_file(other));
    malloy::scenario::save_text(other, "# nothing else", true);
    MALLOY_CHECK_FALSE(is_scene_file(other));
    MALLOY_CHECK_FALSE(is_scene_file((folder / "none").string()));
    std::filesystem::remove_all(folder);
    return 0;
}

// Prints tell a run that is computed differently from one that is not.
int test_prints()
{
    for (const ScenarioType type : sciences)
    {
        Timeline run = changed_run(type);
        const Change nudge = type == ScenarioType::Pipes ? Change{Pour{3, 0.001}}
                                                         : Change{Push{3, {0.25, 0, 0}, {}}};
        run.go_to(3000);
        const std::vector<Print> prints = run.prints();
        MALLOY_CHECK_TRUE(prints.size() >= 4 && prints.size() <= 16);
        MALLOY_CHECK_TRUE(prints.front().tick > 0 && prints.back().tick > 1500);

        Timeline again = begun(run.record());
        again.expect(prints);
        MALLOY_CHECK_TRUE(again.prints() == prints); // none has been reached
        again.go_to(3000);
        MALLOY_CHECK_FALSE(again.differs().has_value());

        // A nudge of one number is seen at the first print after it.
        Record nudged = run.record();
        malloy::scenario::values_of(nudged.start.things[1].object, place_of(type))[0] += 1e-12;
        Timeline other = begun(nudged);
        other.expect(prints);
        other.go_to(prints[1].tick);
        MALLOY_CHECK_TRUE(other.differs() == prints[0].tick);
        // Part of a run that is opened, run on and saved again and again has no more of
        // them, and they still hold.
        std::vector<Print> kept = prints;
        for (std::uint64_t at = 100; at < 3000; at += 400)
        {
            Timeline part = begun(run.record());
            part.expect(kept);
            part.go_to(at);
            kept = part.prints();
            MALLOY_CHECK_TRUE(kept.size() > 8 && kept.size() <= 16 && !part.differs());
            MALLOY_CHECK_TRUE(std::is_sorted(kept.begin(), kept.end(),
                                             [](const Print& a, const Print& b) {
                                                 return a.tick < b.tick;
                                             }));
        }
        MALLOY_CHECK_TRUE(kept.back().tick > 1500);
        // Looking at the start of a long run and saving it there costs none of them.
        for (int i = 0; i < 4; ++i)
        {
            Timeline part = begun(run.record());
            part.expect(i == 0 ? prints : kept);
            part.go_to(64);
            kept = part.prints();
        }
        MALLOY_CHECK_TRUE(std::equal(prints.begin() + 1, prints.end(), kept.end() -
                                     static_cast<std::ptrdiff_t>(prints.size() - 1)));

        // And what is saved from then on is what this run is.
        for (const Print& print : other.prints())
        {
            MALLOY_CHECK_TRUE(print.tick <= prints[1].tick && print != prints[0]);
        }

        // A file says the same once it is opened, and keeps what it was told.
        SceneFile file = to_file(run);
        OpenedScene good = opened(write_scene(file));
        MALLOY_CHECK_TRUE(good.run->prints() == prints);
        file.prints[0].bits ^= 1;
        OpenedScene wrong = opened(write_scene(file));
        wrong.run->go_to(prints[1].tick);
        MALLOY_CHECK_TRUE(wrong.run->differs() == prints[0].tick);

        // A change drops what was expected after it, and a difference after it.
        Timeline changed = begun(run.record());
        changed.expect(prints);
        changed.go_to(prints[0].tick + 1);
        changed.change(nudge);
        changed.go_to(3000);
        MALLOY_CHECK_FALSE(changed.differs().has_value());
        other.go_to(prints[0].tick);
        other.change(nudge);
        MALLOY_CHECK_TRUE(other.differs() == prints[0].tick); // it was different on arrival
        other.go_to(prints[0].tick - 1);
        other.change(nudge);
        MALLOY_CHECK_FALSE(other.differs().has_value());
        // Giving a name drops nothing.
        Timeline named = begun(Record{run.start(), {}});
        named.expect({{50, 1}});
        named.change(SetName{2, "Ann"});
        named.go_to(50);
        MALLOY_CHECK_TRUE(named.differs() == std::uint64_t{50});
    }
    return 0;
}

int test_checks()
{
    Timeline run = begun(busy(ScenarioType::Rigid3D));
    run.go_to(10);
    const auto& body = run.worlds().rigid()->bodies()[0];
    MALLOY_CHECK_TRUE(measure(run, 2, "position_z") == body.position.z);
    MALLOY_CHECK_TRUE(measure(run, 2, "mass") == body.mass);
    MALLOY_CHECK_TRUE(measure(run, no_id, "total_energy").has_value());
    MALLOY_CHECK_TRUE(measure(run, no_id, "linear_momentum_x").has_value());
    MALLOY_CHECK_FALSE(measure(run, no_id, "position_z").has_value());
    MALLOY_CHECK_FALSE(measure(run, 77, "position_z").has_value());
    MALLOY_CHECK_FALSE(measure(run, 2, "position").has_value());
    const double z = body.position.z;
    MALLOY_CHECK_TRUE(check_now(run, {10, 2, "position_z", z + 0.5, 0.5000001}).ok);
    MALLOY_CHECK_TRUE(check_now(run, {10, 2, "position_z", z, 0.0}).ok);
    MALLOY_CHECK_FALSE(check_now(run, {10, 2, "position_z", z - 0.5, 0.4}).ok);
    MALLOY_CHECK_TRUE(check_now(run, {10, 2, "position_z", z - 0.5, 0.4}).value == z);
    MALLOY_CHECK_FALSE(check_now(run, {10, 2, "height", 0.0, 1e300}).ok);

    // These names stand in files, so a label of a row cannot be reworded without giving
    // measure() the old name as well.
    const auto names_of = [](ScenarioType type, Id id) {
        std::string out;
        for (const std::string& name : measurable(begun(busy(type)), id))
        {
            out += (out.empty() ? "" : " ") + name;
        }
        return out;
    };
    const std::string momentum = " linear_momentum_x linear_momentum_y linear_momentum_z";
    const std::string angular = " angular_momentum_x angular_momentum_y angular_momentum_z";
    const std::string point = "position_x position_y position_z velocity_x velocity_y velocity_z "
                              "speed mass";
    const std::string lost = " lost_to_rounding";
    MALLOY_CHECK_EQ(names_of(ScenarioType::NBody3D, no_id), "total_energy" + momentum + angular);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Rigid3D, no_id), "total_energy" + momentum + angular);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Particles3D, no_id),
                    "total_energy" + momentum + " gas_temperature heat_from_wall_min_x");
    MALLOY_CHECK_EQ(names_of(ScenarioType::Springs3D, no_id),
                    "total_energy kinetic_energy elastic_energy" + momentum);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Charges3D, no_id),
                    "total_energy" + momentum + " speed_of_proton");
    MALLOY_CHECK_EQ(names_of(ScenarioType::Cars, no_id),
                    std::string{"total_energy kinetic_energy potential_energy drive_work road_heat "
                                "brake_heat energy_balance"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Cars, 1),
                    std::string{"length grade start height_at_the_start"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Cars, 2),
                    std::string{"position velocity speed mass height grade kinetic_energy "
                                "drive_force hill_force road_load brake_force net_force "
                                "stopping_distance distance_driven drive_work road_heat "
                                "brake_heat lost_to_rounding"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Pipes, no_id),
                    std::string{"water_in_tanks water_from_outside water_that_left water_balance "
                                "total_energy kinetic_energy potential_energy pump_work "
                                "energy_brought friction_heat stopped_water lost_by_the_step "
                                "energy_balance"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Pipes, 1),
                    std::string{"height_of_the_surface water_it_gave"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Pipes, 2),
                    std::string{"water_depth water_in_it height_of_the_surface "
                                "pressure_at_the_floor push_on_a_wall height_of_that_push "
                                "running_over water_that_ran_over filled_from_outside"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Pipes, 6),
                    std::string{"flow speed pressure_where_it_starts pressure_where_it_ends "
                                "reynolds_number friction_factor lost_to_the_wall "
                                "lost_to_bends_and_valve speed_of_the_jet push_of_the_jet "
                                "bang_if_shut_at_once water_moved friction_heat "
                                "lost_by_the_step"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::NBody3D, 1), point + lost);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Particles3D, 1), point + " radius" + lost);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Charges3D, 1), point + " charge" + lost);
    MALLOY_CHECK_EQ(names_of(ScenarioType::Springs3D, 4),
                    std::string{"rest_length current_length extension stiffness damping"});
    MALLOY_CHECK_EQ(names_of(ScenarioType::Rigid3D, 1),
                    std::string{"normal_x normal_y normal_z plane_offset"});
    MALLOY_CHECK_EQ(
        names_of(ScenarioType::Rigid3D, 2),
        point +
            " orientation_quaternion_w orientation_quaternion_x orientation_quaternion_y "
            "orientation_quaternion_z angular_velocity_x angular_velocity_y angular_velocity_z "
            "principal_moments_of_inertia_x principal_moments_of_inertia_y "
            "principal_moments_of_inertia_z spin_angular_momentum_x spin_angular_momentum_y "
            "spin_angular_momentum_z rotational_kinetic_energy half_extents_x half_extents_y "
            "half_extents_z" +
            lost);

    // Every name is of letters, digits and _, and no row has the name of another.
    for (const ScenarioType type : sciences)
    {
        const Timeline each = begun(busy(type));
        for (const Id id : {no_id, Id{1}, Id{2}, Id{4}})
        {
            std::vector<std::string> names = measurable(each, id);
            MALLOY_CHECK_TRUE(!names.empty() || !each.worlds().has(id));
            for (const std::string& name : names)
            {
                MALLOY_CHECK_TRUE(name.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") ==
                                  std::string::npos);
                MALLOY_CHECK_TRUE(!name.empty() && name.front() != '_' && name.back() != '_');
                MALLOY_CHECK_TRUE(measure(each, id, name).has_value());
            }
            std::sort(names.begin(), names.end());
            MALLOY_CHECK_TRUE(std::adjacent_find(names.begin(), names.end()) == names.end());
        }
    }
    return 0;
}

// The guide to the format lists the values of every kind as they are read, and its
// example runs as it says.
int test_the_guide()
{
    std::ifstream file(std::filesystem::path{MALLOY_SCENE_DIR} / ".." / "docs" /
                       "14_SCENE_FILE.md");
    std::stringstream guide;
    guide << file.rdbuf();
    const std::string fence = "```text\n";
    const std::size_t from = guide.str().find(fence) + fence.size();
    OpenedScene example = opened(guide.str().substr(from, guide.str().find("```", from) - from));
    MALLOY_CHECK_TRUE(example.errors.empty() && example.run.has_value());
    MALLOY_CHECK_TRUE(example.file.prints.size() == 1 && example.file.checks.size() == 1);
    example.run->go_to(example.file.checks[0].tick);
    MALLOY_CHECK_TRUE(check_now(*example.run, example.file.checks[0]).ok);
    MALLOY_CHECK_TRUE(!example.run->refused() && example.run->tick() == example.file.tick);
    for (const ScenarioType type : sciences)
    {
        Scene scene = busy(type);
        for (const ObjectKind kind : malloy::scenario::kinds(type))
        {
            scene.things = {{1, "", made(kind, {})}};
            const std::string text = write_scene({{scene, {}}, 0, {}, {}});
            const std::size_t at = text.find("object 1 in ");
            std::istringstream words(text.substr(at));
            std::string word;
            words >> word >> word >> word >> word >> word;
            std::string row = "| `" + word + "` |";
            for (const malloy::scenario::Field& field : malloy::scenario::fields(kind))
            {
                row += std::string{row.ends_with('|') ? " " : ", "} + field.names;
            }
            MALLOY_CHECK_TRUE(guide.str().find(row + " |") != std::string::npos);
        }
        MALLOY_CHECK_TRUE(guide.str().find(std::string{"`"} + malloy::scenario::type_name(type) +
                                           "`") != std::string::npos);
    }
    return 0;
}

// The shipped scenes say what is expected of them, and keep to it.
int test_shipped_scenes()
{
    int count = 0;
    for (const auto& file : std::filesystem::directory_iterator{MALLOY_SCENE_DIR})
    {
        ++count;
        OpenedScene scene = open_scene_file(file.path().string());
        MALLOY_CHECK_TRUE(scene.run.has_value() && !scene.file.checks.empty());
        MALLOY_CHECK_TRUE(scene.file.record.start.notes.find("# Expected") != std::string::npos);
        MALLOY_CHECK_FALSE(scene.file.record.start.name.empty());
        std::size_t done = 0;
        while (scene.run->tick() <= static_cast<std::uint64_t>(
                                        scene.run->start().science.settings.steps))
        {
            for (const Check& check : scene.file.checks)
            {
                if (check.tick == scene.run->tick())
                {
                    ++done;
                    MALLOY_CHECK_TRUE(check_now(*scene.run, check).ok);
                }
            }
            MALLOY_CHECK_TRUE(scene.run->step().ok());
        }
        MALLOY_CHECK_EQ(done, scene.file.checks.size());
        MALLOY_CHECK_TRUE(!scene.run->refused() && !scene.run->differs());
    }
    MALLOY_CHECK_TRUE(count >= 1);
    return 0;
}

// Files with something broken in them are refused or opened, and nothing else. Whatever
// is opened is written and read back as itself.
int test_broken_files()
{
    std::mt19937_64 random{20270101};
    int taken = 0;
    for (const ScenarioType type : sciences)
    {
        Timeline run = changed_run(type);
        const std::string whole = write_scene(to_file(run, {{5, 2, "position_x", 1, 2}}));
        for (int i = 0; i < 400; ++i)
        {
            std::string text = whole;
            for (std::uint64_t n = 1 + random() % 3; n > 0; --n)
            {
                const std::size_t at = random() % text.size();
                switch (random() % 4)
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
                default:
                    text[at] = "0123456789 \"\\-.e\n"[random() % 17];
                }
            }
            OpenedScene got = opened(text);
            MALLOY_CHECK_TRUE(got.run.has_value() == got.errors.empty());
            for (const std::string& error : got.errors)
            {
                MALLOY_CHECK_FALSE(error.empty());
            }
            if (got.run)
            {
                ++taken;
                const std::string again = write_scene(got.file);
                MALLOY_CHECK_EQ(write_scene(read(again).file), again);
                got.run->go_to(30);
            }
        }
    }
    MALLOY_CHECK_TRUE(taken > 100 && taken < 1900);
    return 0;
}
} // namespace

int file_tests()
{
    return test_reading_by_hand() != 0 || test_there_and_back() != 0 || test_refusals() != 0 ||
                   test_saving() != 0 || test_prints() != 0 || test_checks() != 0 ||
                   test_the_guide() != 0 || test_shipped_scenes() != 0 || test_broken_files() != 0
               ? 1
               : 0;
}
