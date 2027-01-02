#include <atomic>
#include <chrono>
#include <clocale>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/script/script.hpp>

#include <test_check.hpp>

namespace
{
using malloy::scenario::ObjectKind;
using malloy::scenario::ScenarioType;
using malloy::scene::Scene;
using malloy::scene::Timeline;
using malloy::scene::Units;
using malloy::script::add_to;
using malloy::script::Added;
using malloy::script::Chosen;
using malloy::script::describe;
using malloy::script::Limits;
using malloy::script::Result;
using malloy::script::run_script;

Scene blank(ScenarioType type = ScenarioType::Rigid3D)
{
    Scene scene = malloy::scene::blank_scene(type);
    scene.things.clear();
    return scene;
}

// The usual limits, with time for a Debug build on a busy computer: a list of a million
// values takes one close to the five seconds.
Limits patient()
{
    Limits limits;
    limits.seconds = 60.0;
    return limits;
}

// What a script is refused for, or "it ran".
std::string refused(const std::string& source, const Scene& scene = blank(),
                    const Limits& limits = patient())
{
    const Result result = run_script(source, scene, {}, limits);
    return result.ok() ? "it ran" : describe(result.errors.front());
}

// The one line that a script prints, or why it failed.
std::string printed(const std::string& source, const Scene& scene = blank())
{
    const Result result = run_script(source, scene);
    return !result.ok()                  ? describe(result.errors.front())
           : result.output.size() != 1U ? std::to_string(result.output.size()) + " lines"
                                         : result.output.front();
}

std::vector<double> numbers(const Result& result, std::size_t place = 0)
{
    return result.made.at(place).object.values;
}

// Each word goes to the value it says, in what it says.
int test_objects()
{
    const Result nbody =
        run_script("body{name = 'Sun', mass = 5}\n\nbody{mass = 1, at = {1, 2, 3}, velocity = "
                   "{4, 5, 6}}",
                   blank(ScenarioType::NBody3D));
    MALLOY_CHECK_TRUE(nbody.ok() && nbody.made.size() == 2);
    MALLOY_CHECK_TRUE(nbody.made[0].name == "Sun" && nbody.made[1].name.empty());
    MALLOY_CHECK_TRUE(nbody.made[0].line == 1 && nbody.made[1].line == 3);
    MALLOY_CHECK_TRUE(numbers(nbody) == (std::vector<double>{5, 0, 0, 0, 0, 0, 0}));
    MALLOY_CHECK_TRUE(numbers(nbody, 1) == (std::vector<double>{1, 1, 2, 3, 4, 5, 6}));
    MALLOY_CHECK_TRUE(nbody.made[0].object.kind == ObjectKind::Body3);

    const Result rigid = run_script(
        "box{mass = 2, size = {1, 2, 3}, at = {4, 5, 6}, axis = {1, 0, 0}, angle = 180, "
        "velocity = {7, 8, 9}, spin = {10, 11, 12}}\n"
        "ball{mass = 2, radius = 0.5}\n"
        "body{mass = 2, inertia = {1, 2, 2.5}, spin = {0, 0, 1}}\n"
        "plane{normal = {0, 0, 1}, offset = -2}",
        blank());
    MALLOY_CHECK_TRUE(rigid.ok() && rigid.made.size() == 4);
    const double half_turn = 180 * (3.14159265358979323846 / 180);
    MALLOY_CHECK_TRUE(numbers(rigid) == (std::vector<double>{2, 0.5, 1, 1.5, 4, 5, 6, 1, 0, 0,
                                                             half_turn, 7, 8, 9, 10, 11, 12}));
    MALLOY_CHECK_TRUE(numbers(rigid, 1) == (std::vector<double>{2, 0.5, 0, 0, 0, 0, 0, 1, 0, 0, 0,
                                                                0, 0, 0, 0}));
    MALLOY_CHECK_TRUE(numbers(rigid, 2) == (std::vector<double>{2, 1, 2, 2.5, 0, 0, 0, 0, 0, 0, 1,
                                                                0, 0, 0, 0, 0, 0, 1}));
    MALLOY_CHECK_TRUE(numbers(rigid, 3) == (std::vector<double>{0, 0, 1, -2}));
    MALLOY_CHECK_TRUE(rigid.made[0].object.kind == ObjectKind::Box3 &&
                      rigid.made[1].object.kind == ObjectKind::Sphere3 &&
                      rigid.made[2].object.kind == ObjectKind::RigidBody3 &&
                      rigid.made[3].object.kind == ObjectKind::Plane3);

    const Result gas = run_script("particle{mass = 1, radius = 0.1, at = {0.5, 0, 0}}",
                                  blank(ScenarioType::Particles3D));
    MALLOY_CHECK_TRUE(gas.ok() &&
                      numbers(gas) == (std::vector<double>{1, 0.1, 0.5, 0, 0, 0, 0, 0}));
    const Result charges = run_script("charge{mass = 1, charge = -2, velocity = {0, 1, 0}}",
                                      blank(ScenarioType::Charges3D));
    MALLOY_CHECK_TRUE(charges.ok() &&
                      numbers(charges) == (std::vector<double>{1, -2, 0, 0, 0, 0, 1, 0}));

    const Result road = run_script(
        "stretch{length = 100, grade = 0.05}\nstretch{length = 50}\n"
        "car{mass = 1000, turning_mass = 40, drag_constant = 150, drag_linear = 1, drag_square = "
        "0.4, drive_force = 5000, power = 9e4, speed_limit = 30, grip = 0.8, throttle = 0.5, brake "
        "= 0.1, at = 20, velocity = 10}\nlocal c = car{mass = 1}\nprint(c.grip, c.at)",
        blank(ScenarioType::Cars));
    MALLOY_CHECK_TRUE(road.ok() && road.made.size() == 4);
    MALLOY_CHECK_TRUE(numbers(road) == (std::vector<double>{100, 0.05}));
    MALLOY_CHECK_TRUE(numbers(road, 1) == (std::vector<double>{50, 0}));
    MALLOY_CHECK_TRUE(numbers(road, 2) == (std::vector<double>{1000, 40, 150, 1, 0.4, 5000, 9e4, 30,
                                                              0.8, 0.5, 0.1, 20, 10}));
    MALLOY_CHECK_TRUE(numbers(road, 3) ==
                      (std::vector<double>{1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0}));
    MALLOY_CHECK_TRUE(road.made[0].object.kind == ObjectKind::Stretch &&
                      road.made[2].object.kind == ObjectKind::Car);
    MALLOY_CHECK_EQ(road.output[0], std::string{"1.0  0.0"});
    Timeline drive =
        std::move(*Timeline::begin(malloy::scene::blank_scene(ScenarioType::Cars)).run);
    MALLOY_CHECK_TRUE(add_to(drive, road.made).ok());
    MALLOY_CHECK_TRUE(drive.go_to(100) == malloy::sim_core::StepStatus::Ok);

    // More road and another car while it runs, taken back in one go. A refused one has its
    // line, and nothing is added with it.
    const auto cars = [&] { return drive.worlds().cars()->cars().size(); };
    const auto stretches = [&] { return drive.worlds().cars()->road_settings().stretches.size(); };
    const Result more = run_script("car{mass = 1, at = 120}\nstretch{length = 5, grade = -0.1}",
                                   drive.now());
    MALLOY_CHECK_TRUE(add_to(drive, more.made).ok() && cars() == 3 && stretches() == 3);
    MALLOY_CHECK_TRUE(drive.undo() == malloy::sim_core::StepStatus::Ok && cars() == 2 &&
                      stretches() == 2);
    for (const char* const wrong :
         {"car{mass = 0}", "car{mass = 1, brake = 2}", "stretch{length = 0}"})
    {
        const Result made =
            run_script("car{mass = 1}\n" + std::string{wrong}, drive.now());
        const malloy::script::Added added = add_to(drive, made.made);
        MALLOY_CHECK_TRUE(!added.ok() && added.errors[0].line == 2);
        MALLOY_CHECK_TRUE(cars() == 2 && stretches() == 2);
    }

    // A spring takes what bead gives, and is as long as its ends are apart.
    const Result chain = run_script("local a = bead{mass = 1}\nlocal b = bead{mass = 2, at = {3, "
                                    "0, 4}}\nspring{a = a, b = b, stiffness = 7}\n"
                                    "spring{a = b, b = a, stiffness = 7, length = 1, damping = 2}",
                                    blank(ScenarioType::Springs3D));
    MALLOY_CHECK_TRUE(chain.ok() && chain.made.size() == 4);
    MALLOY_CHECK_TRUE(numbers(chain, 2) == (std::vector<double>{1, 2, 5, 7, 0}));
    MALLOY_CHECK_TRUE(numbers(chain, 3) == (std::vector<double>{2, 1, 1, 7, 2}));
    return 0;
}

// What was made can be read again, in the words it was made with.
int test_reading_back()
{
    MALLOY_CHECK_EQ(printed("local b = box{name = 'B', mass = 2, size = {1, 2, 3}, at = {4, 5, "
                            "6}, angle = 90}\nprint(b.name, b.mass, b.size[3], b.at[2], b.angle, "
                            "b.axis[3], #b.at, type(b), b)"),
                    std::string{"B  2.0  3.0  5.0  90.0  1.0  3  object  object"});
    MALLOY_CHECK_EQ(printed("local a = bead{name = 'A', mass = 1}\nlocal b = bead{mass = 1, at = "
                            "{2, 0, 0}}\nlocal s = spring{a = a, b = b, stiffness = 1}\n"
                            "print(s.a.name, s.b.at[1], s.length)",
                            blank(ScenarioType::Springs3D)),
                    std::string{"A  2.0  2.0"});
    // An object that is read back is the same one, also as the key of a table.
    MALLOY_CHECK_EQ(printed("local a, b = bead{mass = 1}, bead{mass = 1, at = {2, 0, 0}}\n"
                            "local s = spring{a = a, b = b, stiffness = 1}\nlocal t = {[a] = 5}\n"
                            "print(s.a == a, s.b == a, t[s.a], t[s.b])",
                            blank(ScenarioType::Springs3D)),
                    std::string{"true  false  5  nil"});
    const std::string box = "local b = box{mass = 1, size = {1, 1, 1}}\n";
    MALLOY_CHECK_EQ(refused(box + "print(b.height)"),
                    std::string{"line 2: box: there is no 'height'. There is name, mass, size, at, "
                                "axis, angle, velocity, spin"});
    MALLOY_CHECK_EQ(refused(box + "b.mass = 3"),
                    std::string{"line 2: an object is made with all its values in the braces, and "
                                "not changed after"});

    // The scene can be read, and only read.
    Scene scene = blank(ScenarioType::Particles3D);
    scene.science.settings.particle3d_settings.gravity = {0, 0, -9.8};
    scene.science.settings.particle3d_settings.bounds.max.y = 7.5;
    MALLOY_CHECK_EQ(printed("print(scene.science, scene.units, scene.gravity[3], "
                            "scene.bounds.max_y, scene.restitution)",
                            scene),
                    std::string{"particles3d  SI  -9.8  7.5  1.0"});
    MALLOY_CHECK_EQ(printed("print(scene.g)", blank(ScenarioType::NBody3D)),
                    std::string{"6.6743e-11"});
    MALLOY_CHECK_EQ(refused("print(scene.seed)", scene),
                    std::string{"line 1: scene: there is no 'seed'. There is bounds, dt, friction, "
                                "gravity, restitution, science, units, wall_temperature"});
    MALLOY_CHECK_EQ(refused("scene.dt = 1", scene),
                    std::string{"line 1: a script cannot change the scene, only add to it. Its "
                                "settings are in the scene itself"});
    return 0;
}

int test_parameters()
{
    const std::string source = "local n = param('Boxes', 12, 3, 30)\nlocal r = param('Radius', "
                               "3.0, 1)\nprint(n, r, param('Free', -1))";
    const Scene scene = blank();
    Result result = run_script(source, scene);
    MALLOY_CHECK_TRUE(result.ok() && result.output[0] == "12  3.0  -1");
    MALLOY_CHECK_EQ(result.parameters.size(), std::size_t{3});
    const auto& boxes = result.parameters[0];
    MALLOY_CHECK_TRUE(boxes.name == "Boxes" && boxes.value == 12 && boxes.start == 12 &&
                      boxes.low == 3.0 && boxes.high == 30.0 && boxes.whole);
    MALLOY_CHECK_TRUE(!result.parameters[1].whole && !result.parameters[1].high);
    MALLOY_CHECK_TRUE(result.parameters[2].whole && !result.parameters[2].low);

    const std::vector<Chosen> chosen{{"Boxes", 4.6}, {"Radius", 0.5}, {"Free", 1e300}, {"No", 1}};
    result = run_script(source, scene, chosen);
    MALLOY_CHECK_TRUE(result.ok() && result.output[0] == "5  1.0  1e+300");
    const std::vector<Chosen> far{{"Boxes", 1e9}, {"Radius", std::nan("")}};
    result = run_script(source, scene, far);
    MALLOY_CHECK_TRUE(result.ok() && result.parameters[0].value == 30);
    MALLOY_CHECK_TRUE(result.parameters[1].value == 3.0);

    // Those it came to are there also when it fails after them.
    result = run_script("param('A', 1)\nerror('no')\nparam('B', 1)", scene);
    MALLOY_CHECK_TRUE(!result.ok() && result.parameters.size() == 1);
    return 0;
}

// Every mistake is said in plain words, with its line.
int test_mistakes()
{
    struct Case
    {
        std::string source;
        const char* message;
    };
    for (const Case& c : std::vector<Case>{
             {"", "it ran"},
             {"\xEF\xBB\xBF-- nothing", "it ran"},
             {"\nbox{mass = 1}", "line 2: box: size is missing"},
             {"box{size = {1, 1, 1}}", "line 1: box: mass is missing"},
             {"box{mass = 1, sise = {1, 1, 1}}",
              "line 1: box: there is no 'sise', did you mean 'size'?"},
             {"box{mass = 1, size = 2}", "line 1: box: size must be 3 numbers, as in {0, 0, 1}"},
             {"box{mass = 1, size = {1, 2}}",
              "line 1: box: size must be 3 numbers, as in {0, 0, 1}"},
             {"box{mass = 1, size = {1, 2, 'x'}}",
              "line 1: box: size must be a number, not string"},
             {"box{mass = '1', size = {1, 2, 3}}",
              "line 1: box: mass must be a number, not string"},
             {"box{mass = 0/0, size = {1, 2, 3}}",
              "line 1: box: mass is nan, which is not a number to use"},
             {"box{mass = 1/0, size = {1, 2, 3}}",
              "line 1: box: mass is inf, which is not a number to use"},
             {"box{1, size = {1, 2, 3}}",
              "line 1: box: every value needs its word, as in mass = 1"},
             {"box(1)", "line 1: box: its values go in braces, as in box{mass = 1}"},
             {"plane(1)",
              "line 1: plane: its values go in braces, as in plane{normal = {0, 0, 1}}"},
             {"plane{1}", "line 1: plane: every value needs its word, as in normal = {0, 0, 1}"},
             {"box{mass = 1, size = {1, 1, 1}, name = 5}",
              "line 1: box: name must be text in quotes"},
             {"box{mass = 1, size = {1, 1, 1}, name = '\\n'}",
              "line 1: box: a name must be one line, without control characters"},
             {"for i = 1, 2 do\nball{mass = 1, radius = 1, name = 'b'}\nend",
              "line 2: ball: there is already one named 'b'. In a loop, name = \"box \" .. i gives "
              "each its own"},
             {"charge{mass = 1}",
              "line 1: this scene has no science for a charge. It takes: box, ball, body, plane"},
             {"print(bxo)", "line 1: there is nothing called 'bxo'"},
             {"count = 5\nprint(count)", "it ran"},
             {"x = = 1", "line 1: unexpected symbol near '='"},
             {"for i = 1, 3 do", "line 1: 'end' expected near <eof>"},
             {"local a = nil\nprint(a.b)", "line 2: attempt to index a nil value (local 'a')"},
             {"error('too few')", "line 1: too few"},
             {"error()", "line 1: the script stopped here"},
             {"assert(1 == 2, 'sums are off')", "line 1: sums are off"},
             {"assert(false)", "line 1: an assert is false"},
             {"print(math.sin('x'))",
              "line 1: bad argument #1 to 'sin' (number expected, got string)"},
             {"print('\\27[2J')", "it ran"},
             {"error('\\27[2J')", "line 1:  [2J"},
             {"param('A', 5, 6, 7)", "line 1: param: 'A' starts outside its own range"},
             {"param('A', 1) param('A', 2)", "line 1: param: there is already one named 'A'"},
             {"param(1)", "line 1: param: its name comes first, as in param(\"Boxes\", 12, 3, 30)"},
             {"param('A')",
              "line 1: param: the value it starts with must be a number, not no value"},
             {"random()", "line 1: random: it needs a whole number to start from, as in local r = "
                          "random(7). The same number gives the same values every time"},
             // What is left out says so, whichever way it is asked for.
             {"print(string.rep('x', 9))", "line 1: there is no string.rep in a script"},
             {"print(('x'):rep(9))", "line 1: attempt to index a string value"},
             {"table.sort({})", "line 1: there is no table.sort in a script"},
             {"print(math.random())", "line 1: there is no math.random in a script"},
             {"math.pi = 3", "line 1: math, string and table stay as they are. Use a name of your "
                             "own"},
             {"os.exit()", "line 1: there is nothing called 'os'"},
             {"io.open('x')", "line 1: there is nothing called 'io'"},
             {"require('x')", "line 1: there is nothing called 'require'"},
             {"load('x')", "line 1: there is nothing called 'load'"},
             {"pcall(print)", "line 1: there is nothing called 'pcall'"},
             {"setmetatable({}, {})", "line 1: there is nothing called 'setmetatable'"},
             {"string.format('%p', 'x')", "line 1: format: there is no %p"},
             {"string.format('%5.2p', 'x')", "line 1: format: there is no %p"},
             {"string.format('%%p %s', {})", "line 1: format: value 1 is a table"},
             {"string.format('%d', 1.5)",
              "line 1: format: bad argument #2 (number has no integer representation)"},
             {"for k in pairs({[{}] = 1}) do end",
              "line 1: pairs: a key is a table, and those come in another order every time"},
             {"box{mass = 1, size = {1, 1, 1}, axis = {0, 0, 0}, angle = 90}",
              "line 1: box: axis is {0, 0, 0}, which is no direction"},
             {"random(1)(-1e308, 1e308)", "line 1: random: the two values are too far apart"},
             {"table.insert({}, 5, 1)",
              "line 1: insert: the place must be a whole number from 1 to 1"},
             {"table.insert({})", "line 1: insert: it takes a list and a value"},
             {"table.remove({1}, 0)",
              "line 1: remove: the place must be a whole number from 1 to 1"},
             {"table.concat({1, {}})", "line 1: concat: value 2 is a table"},
             {"table.concat(5)", "line 1: concat: the first value must be a list, not number"},
             {"local t = {} for i = 1, 201 do t[i] = i end print(table.unpack(t))",
              "line 1: unpack: at most 200 values"},
             {"ipairs(5)", "line 1: ipairs: it goes through a list, not number"},
             {"local t = {} for i = 1, 200 do t[i] = i end table.unpack(t)", "it ran"},
             {"local t = {} for i = 1, 1000001 do t[i] = 1 end for k in pairs(t) do end",
              "line 1: pairs: a table with more than a million values is too long"},
             {"local t = {} for i = 1, 1000001 do t[i] = 1 end for k in ipairs(t) do end",
              "line 1: ipairs: a list with more than a million values is too long"},
             {"local t = {} for i = 1, 1000000 do t[i] = 1 end for k in ipairs(t) do end for k in "
              "pairs(t) do end print(#table.concat({}))",
              "it ran"},
             {"for i = 1, 100 do param('n' .. i, 1) end", "it ran"},
             {"for i = 1, 101 do param('n' .. i, 1) end",
              "line 1: param: a script can have at most 100"},
             {"param('a', 3, 1, 3) param('b', 1, 1, 3)", "it ran"},
             {"pairs(5)", "line 1: pairs: it goes through a table, not number"},
             // The functions that go through a table can be called by a script as well, with
             // what is no table.
             {"ipairs({})(5, 0)", "line 1: bad argument #1"},
             {"local f = ipairs({}) f(0x414141414141, 0)", "line 1: bad argument #1"},
             {"print(pairs({7})(0x414141414141))", "it ran"},
             {"math.max(1, {})", "line 1: attempt to compare"},
             {"local t = {} t.x = math.min(1, '2')", "line 1: attempt to compare"},
             {"table.concat({1, 2}, {})",
              "line 1: concat: it takes a list and the text to put between its values"},
             {"table.concat({1, 2, 3}, ',', 2, 3)",
              "line 1: concat: it takes a list and the text to put between its values"},
             {"table.unpack({1, 2}, 2)", "line 1: unpack: it takes a list and nothing else"},
             {"pairs(scene)",
              "line 1: pairs: scene, math, string and table cannot be gone through"},
             {"table.insert({1}, '1', 5)",
              "line 1: insert: the place must be a whole number from 1 to 2"},
             {"string.format('%a', 0.5)", "line 1: format: there is no %a"},
             {"string.format('%q', 0.1)", "line 1: format: there is no %q"},
             // A zero in the text hides nothing.
             {"string.format('\\0%p', 'x')", "line 1: format: there is no %p"}})
    {
        const std::string got = refused(c.source);
        // Lua adds the name of what was nil in some places, and not in others.
        MALLOY_CHECK_EQ(got.substr(0, std::string{c.message}.size()), std::string{c.message});
    }
    const Scene springs = blank(ScenarioType::Springs3D);
    MALLOY_CHECK_EQ(refused("local a = bead{mass = 1}\nspring{a = a, b = a, stiffness = 1}",
                            springs),
                    std::string{"line 2: spring: its ends are in one place, so it needs a length"});
    MALLOY_CHECK_EQ(refused("spring{a = 1, b = 2, stiffness = 1}", springs),
                    std::string{"line 1: spring: a must be a bead: keep what bead{...} gives, as "
                                "in local b = bead{...}"});
    return 0;
}

// The words of the language that are there do what they say.
int test_language()
{
    for (const auto& [source, output] : std::vector<std::pair<std::string, std::string>>{
             {"print(1, 2.5, 1e100, 1/3, true, nil, 'x', {}, print)",
              "1  2.5  1e+100  0.33333333333333331  true  nil  x  table  function"},
             {"print(3 // 2, 7 % 4, 2 ^ 10, 3 / 2, -0.0)", "1  3  1024.0  1.5  -0.0"},
             {"print(math.floor(2.7), math.max(1, 5, 3), math.pi)", "2  5  3.1415926535897931"},
             {"local t = {} for i = 1, 5 do table.insert(t, i * i) end print(#t, t[5], "
              "table.concat(t, ' '))",
              "5  25  1 4 9 16 25"},
             {"local s = 0 for i, v in ipairs({4, 5, nil, 6}) do s = s + i * v end print(s)", "14"},
             {"local s = '' for k, v in pairs({10, 20, x = 30}) do s = s .. k .. '=' .. v .. ' ' "
              "end print(s)",
              "1=10 2=20 x=30 "},
             // pairs goes by the numbers and then by the letters, whatever was there before.
             {"local t = {b = 1, a = 2, [2.5] = 3, [-1] = 4, [true] = 5} t.b = nil t.c = 6 local "
              "s = '' for k in pairs(t) do s = s .. tostring(k) .. ' ' end print(s)",
              "true -1 2.5 a c "},
             {"local s = '' for k, v in pairs({1, 2, 3}, 7) do s = s .. v end print(s)", "123"},
             {"local t = {1, 2, 3} for k in pairs(t) do t[3] = nil print(k) end", "2 lines"},
             {"local t = {1, 2, 3} table.insert(t, 2, 9) print(table.concat(t, '-'), "
              "table.remove(t, 1), table.remove(t), table.concat(t, '-'), table.remove({}))",
              "1-9-2-3  1  3  9-2  nil"},
             {"print(table.unpack({4, 5, 6}))", "4  5  6"},
             {"local f = ipairs({}) print(f({5}, 0))", "1  5"},
             {"local f = ipairs({}) print(f({5}, 2^62), f({5}, -2))", "nil  nil"},
             {"print(tostring(10 / 2), 'x' .. 10 / 2, 2^53, 0.1)",
              "5.0  x5.0  9007199254740992.0  0.1"},
             {"local t = {1, 2} table.insert(t, 2.0, 7) print(table.concat(t, 0.5))", "10.570.52"},
             // What is not a number is written the same on every system.
             {"print((0/0) .. '', -(0/0) .. '', math.sqrt(-1), 1/0 .. '', -1/0 .. '')",
              "nan  nan  nan  inf  -inf"},
             {"print(string.format('%5.1f|%-6g|%+05.1f|%s|%5.2f|%d', 0/0, -1/0, 1/0, 0/0, -1.5, "
              "7))",
              "  nan|-inf  |  inf|nan|-1.50|7"},
             {"scene.gravity[3] = 77 print(scene.gravity[3] == 77, #scene.gravity)", "false  3"},
             // What # gives for a list with holes does not hang on where its keys are kept.
             {"local t = {} local b = ball{mass = 1, radius = 1} for i = 1, 10 do t[i] = i end "
              "t[b] = 1 t[{}] = 2 t[print] = 3 t[5] = nil print(#t)",
              "10"},
             {"local t = {1, 2, 3, 4} t[2] = nil print(#t, #{}, #{1}, #{1, 2, 3})", "1  0  1  3"},
             {"print(string.format('%E|%.0E|%G|%g|%#.0e|%#-6.0f|', 1.5, 1e10, 1e-7, 1e20, 3e5, 3))",
              "1.500000E+00|1E+10|1E-07|1e+20|3.e+05|3.    |"},
             {"local a, b = ball{mass = 1, radius = 1}, ball{mass = 1, radius = 1} print(a == a, a "
              "== b, a ~= b)",
              "true  false  true"},
             {"print(string.format('%5.2f|%d|%s', 3.14159, 42, 'hi'))", " 3.14|42|hi"},
             {"print(tostring(5) .. '!', type(5), type('x'), type(nil))",
              "5!  number  string  nil"},
             {"print('a\\27[2Jb\\tc')", "a [2Jb c"},
             {"print(select and 1 or 2)", "line 1: there is nothing called 'select'"}})
    {
        MALLOY_CHECK_EQ(printed(source), output);
    }

    // Random numbers are the same on every computer: these are the first of the generator
    // mt19937_64, whose 10,000th number from the seed 5489 the standard gives.
    std::mt19937_64 stream{7};
    std::ostringstream expected;
    expected << static_cast<double>(stream() >> 11U) * 0x1p-53 * 4 - 1;
    const Result random = run_script(
        "local r, s = random(7), random(7)\nlocal x = r(-1, 3)\nassert(x == s(-1, 3))\n"
        "assert(r() ~= x)\nfor i = 1, 1000 do local y = r(5, 6) assert(y >= 5 and y < 6) end\n"
        "print(string.format('%.6g', x))",
        blank());
    MALLOY_CHECK_TRUE(random.ok() && random.output[0] == expected.str());

    // A great deal of output is cut.
    const Result much = run_script("for i = 1, 1000 do print(i) end", blank());
    MALLOY_CHECK_TRUE(much.ok() && much.output.size() == 201 && much.output[199] == "200");
    MALLOY_CHECK_EQ(much.output[200], std::string{"(what it prints after this is left out)"});
    return 0;
}

// Nothing a script does goes on for ever or takes all memory.
int test_limits()
{
    Limits limits;
    limits.instructions = 200'000;
    const std::string endless =
        "the script does not come to an end. Is there a loop that never stops?";
    for (const char* const source :
         {"while true do end", "local function f() return f() end f()",
          "for i = 1, 0/0, -1 do end", "repeat until false", "::a:: goto a",
          "local t = {} while true do t[1] = {} end"})
    {
        MALLOY_CHECK_EQ(refused(source, blank(), limits), "line 1: " + endless);
    }
    MALLOY_CHECK_EQ(refused("local x = 0\nfor i = 1, 11e4 do x = x + 1 end", blank(), limits),
                    "line 2: " + endless);
    MALLOY_CHECK_EQ(refused("local x = 0\nfor i = 1, 9e4 do x = x + 1 end", blank(), limits),
                    std::string{"it ran"});

    // What one instruction can do is bounded by the time.
    limits = Limits{};
    limits.seconds = 0.05;
    MALLOY_CHECK_EQ(refused("local t = {}\nfor i = 1, 1e9 do table.insert(t, 1, i) end", blank(),
                            limits),
                    std::string{"line 2: the script takes too long"});

    limits = Limits{};
    limits.memory = std::size_t{4} << 20U;
    for (const char* const source :
         {"local t = {}\nfor i = 1, 1e9 do t[i] = i end",
          "local t = {}\nwhile true do t = {t, {}, {}, {}} end",
          "local t = {}\nlocal i = 0 while true do i = i + 1 t['k' .. i] = i end"})
    {
        MALLOY_CHECK_EQ(refused(source, blank(), limits),
                        std::string{"near line 2: the script needs more than 4 MB of memory"});
    }
    MALLOY_CHECK_EQ(refused("local s = 'x'\nfor i = 1, 99 do s = s .. s end"),
                    std::string{"a piece of text is longer than 64 KB"});
    MALLOY_CHECK_EQ(refused("local function f() return 1 + f() end\nf()"),
                    std::string{"line 1: a function calls itself without end"});
    MALLOY_CHECK_EQ(refused("x = " + std::string(300, '(') + "1" + std::string(300, ')')),
                    std::string{"too many brackets, .. or blocks inside each other, 200 at most"});
    for (const char* const source :
         {"local t = {} for i = 1, 1000 do t[i] = string.format('%099d', 1) end "
          "table.concat(t, 'x')",
          "local s = '' for i = 1, 600 do s = s .. string.format('%099d', 1) end "
          "string.format('%s%s', s, s)"})
    {
        MALLOY_CHECK_EQ(refused(source),
                        std::string{"line 1: a piece of text is longer than 64 KB"});
    }
    MALLOY_CHECK_EQ(refused(std::string((std::size_t{256} << 10U) + 1, ' ')),
                    std::string{"the script is longer than 256 KB"});

    // A list with holes can be taken for one of any length, and is not gone through then.
    const std::string border = "local t = {}\nfor i = 0, 61 do t[1 << i] = 1 end\n";
    for (const std::string call : {"insert(t, 1, 7)", "remove(t, 1)", "concat(t)", "unpack(t)"})
    {
        MALLOY_CHECK_EQ(refused(border + "table." + call),
                        "line 3: " + call.substr(0, call.find('(')) +
                            ": a list with more than a million values is too long");
    }

    // The time holds as well where no instruction is counted: each call of this function goes
    // through all the keys that are gone.
    limits = Limits{};
    limits.seconds = 0.05;
    MALLOY_CHECK_EQ(refused("local t = {}\nfor i = 1, 1000 do t[i] = 1 end\nlocal f = pairs(t)\n"
                            "for i = 1, 1000 do t[i] = nil end\nwhile true do f() end",
                            blank(), limits),
                    std::string{"line 5: the script takes too long"});

    // What is thrown away can be used again: this makes 200 MB in all.
    limits = Limits{};
    limits.seconds = 60.0; // a debug build takes its time over each piece
    MALLOY_CHECK_EQ(refused("local t\nfor i = 1, 2e6 do t = {i} end", blank(), limits),
                    std::string{"it ran"});
    // So can what a list leaves behind when it moves to a larger place.
    MALLOY_CHECK_EQ(refused("local t = {}\nfor i = 1, 3e6 do t[i] = i end", blank(), limits),
                    std::string{"it ran"});

    // With the memory nearly full, each new piece can set off a search through all of it for
    // what can go. 100 instructions of that take many seconds, and only the allocator sees
    // the clock in between.
    limits.seconds = 2.0;
    const auto before = std::chrono::steady_clock::now();
    const std::string slow =
        refused("local n, s, head = 780000, 'x'\nfor i = 1, 15 do s = s .. s end\ndo\n"
                "  local t, p = {}, 1\n  for i = 1, n do t[i] = {0} end\n  head = t[1]\n"
                "  for i = 1, n - 1 do\n    local q = (p + 482066) % n + 1\n"
                "    if q == 1 then break end\n    t[p][1] = t[q] p = q\n  end\nend\n"
                "local last\nfor i = 1, 838000 do last = {last} end\ntostring(s)\n"
                "for _ in tostring, s do end",
                blank(), limits);
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - before;
    // On a system whose tables are larger it may run out of memory first.
    MALLOY_CHECK_TRUE(slow.ends_with("the script takes too long") ||
                      slow.ends_with("the script needs more than 64 MB of memory"));
    MALLOY_CHECK_TRUE(took.count() < 3.0 * limits.seconds);

    // Reading a script takes time as well: that of a long chain grows with its square.
    limits = Limits{};
    limits.seconds = 0.02;
    std::string chain = "local a local b = a";
    while (chain.size() < 250'000)
    {
        chain += " or a";
    }
    MALLOY_CHECK_EQ(refused(chain, blank(), limits), std::string{"the script takes too long"});
    MALLOY_CHECK_EQ(refused("\x1BLua"), std::string{"attempt to load a binary chunk (mode is "
                                                    "'t')"});

    limits = Limits{};
    limits.objects = 3;
    MALLOY_CHECK_EQ(refused("for i = 1, 4 do ball{mass = 1, radius = 1} end", blank(), limits),
                    std::string{"line 1: a script can make at most 3 objects"});
    const Result failed = run_script("ball{mass = 1, radius = 1}\nerror('x')", blank());
    MALLOY_CHECK_TRUE(failed.made.empty());

    // Refusing memory at any moment gives an error, and never a crash or a leak.
    const std::string whole = "local r = random(1)\nlocal t = {}\nfor i = 1, 20 do\n"
                              "t[i] = box{name = 'b' .. i, mass = param('p' .. i, 1), size = {1, "
                              "1, 1}, at = {r(), r(), i}}\nprint(string.format('%g', t[i].at[1]), "
                              "tostring(i))\nend";
    limits = Limits{};
    int ran = 0;
    for (limits.memory = 1000; limits.memory < 120'000; limits.memory += 211)
    {
        ran += run_script(whole, blank(), {}, limits).ok() ? 1 : 0;
    }
    MALLOY_CHECK_TRUE(ran > 50 && ran < 500);
    return 0;
}

// What a script made goes into a run as one change, or not at all.
int test_adding()
{
    Scene scene = malloy::scene::blank_scene(ScenarioType::Springs3D, Units::None);
    Timeline run = std::move(*Timeline::begin(scene).run);
    run.add({ObjectKind::SpringNode3, {1, 9, 9, 9, 0, 0, 0}}, "mine");
    run.go_to(5);
    const Result chain = run_script("local a = bead{name = 'a', mass = 1}\nlocal b = bead{mass = "
                                    "1, at = {1, 0, 0}}\nspring{a = a, b = b, stiffness = 2}",
                                    run.now());
    const Added added = add_to(run, chain.made);
    MALLOY_CHECK_TRUE(added.ok() && added.ids.size() == 3);
    MALLOY_CHECK_TRUE(run.label(added.ids[0]) == "a" && run.worlds().has(added.ids[2]));
    const auto spring = run.worlds().object(added.ids[2]);
    MALLOY_CHECK_TRUE(spring->values[0] == static_cast<double>(added.ids[0]) &&
                      spring->values[1] == static_cast<double>(added.ids[1]));
    run.go_to(10);
    run.undo();
    MALLOY_CHECK_TRUE(run.tick() == 5 && !run.worlds().has(added.ids[0]) &&
                      run.changes().size() == 1);
    run.redo();
    MALLOY_CHECK_TRUE(run.worlds().has(added.ids[2]));

    // What the world refuses has the line of the object it is about, and none is added.
    Timeline rigid = std::move(*Timeline::begin(malloy::scene::blank_scene(
                                                     ScenarioType::Rigid3D)).run);
    const std::size_t before = rigid.now().things.size();
    const Result bad = run_script("ball{mass = 1, radius = 1}\n\nball{name = 'light', mass = -1, "
                                  "radius = 1}",
                                  rigid.now());
    const Added none = add_to(rigid, bad.made);
    MALLOY_CHECK_TRUE(!none.ok() && none.ids.empty());
    MALLOY_CHECK_EQ(describe(none.errors[0]), std::string{"line 3: light: mass must be above 0"});
    MALLOY_CHECK_TRUE(rigid.now().things.size() == before && rigid.changes().empty());
    MALLOY_CHECK_TRUE(add_to(rigid, {}).ok() && rigid.changes().empty());
    return 0;
}

// The shipped scripts run in a scene of their science, with their own values and at both
// ends of every parameter, the same each time, and what they make can be stepped.
int test_shipped_scripts()
{
    const auto read = [](const std::string& name) {
        std::ifstream file(std::filesystem::path{MALLOY_SCRIPT_DIR} / name, std::ios::binary);
        return std::string{std::istreambuf_iterator<char>{file}, {}};
    };
    struct Shipped
    {
        const char* name;
        ScenarioType science;
        std::size_t objects;
    };
    const std::vector<Shipped> all{{"domino_ring.lua", ScenarioType::Rigid3D, 24},
                                   {"planets.lua", ScenarioType::NBody3D, 5},
                                   {"swinging_chain.lua", ScenarioType::Springs3D, 41},
                                   {"gas.lua", ScenarioType::Particles3D, 216}};
    std::size_t files = 0;
    for (const auto& entry : std::filesystem::directory_iterator{MALLOY_SCRIPT_DIR})
    {
        files += entry.path().extension() == ".lua" ? 1 : 0;
    }
    MALLOY_CHECK_EQ(files, all.size());
    for (const Shipped& shipped : all)
    {
        const std::string source = read(shipped.name);
        MALLOY_CHECK_FALSE(source.empty());
        Timeline run = std::move(
            *Timeline::begin(malloy::scene::blank_scene(shipped.science, Units::None)).run);
        const Result result = run_script(source, run.now());
        MALLOY_CHECK_TRUE(result.ok() && result.made.size() == shipped.objects);
        const Result again = run_script(source, run.now());
        for (std::size_t i = 0; i < result.made.size(); ++i)
        {
            MALLOY_CHECK_TRUE(result.made[i].object == again.made[i].object);
        }
        MALLOY_CHECK_TRUE(add_to(run, result.made).ok());
        MALLOY_CHECK_TRUE(run.go_to(50) == malloy::sim_core::StepStatus::Ok);
        for (const auto& parameter : result.parameters)
        {
            MALLOY_CHECK_TRUE(parameter.low && parameter.high);
            for (const double end : {*parameter.low, *parameter.high})
            {
                const std::vector<Chosen> chosen{{parameter.name, end}};
                Timeline other = std::move(
                    *Timeline::begin(malloy::scene::blank_scene(shipped.science, Units::None)).run);
                const Result edge = run_script(source, other.now(), chosen);
                if (!edge.ok()) // it says itself when its numbers do not go together
                {
                    const std::string& why = edge.errors[0].message;
                    MALLOY_CHECK_TRUE(why.find("do not fit") != std::string::npos ||
                                      why.find("goes round too fast") != std::string::npos);
                    continue;
                }
                MALLOY_CHECK_TRUE(add_to(other, edge.made).ok());
                MALLOY_CHECK_TRUE(malloy::scene::warnings(other.now()).empty()); // none overlap
                MALLOY_CHECK_TRUE(other.go_to(10) == malloy::sim_core::StepStatus::Ok);
            }
        }
    }

    // The planets go round: after the time it prints, each is back where it was.
    Scene scene = malloy::scene::blank_scene(ScenarioType::NBody3D, Units::None);
    const std::vector<Chosen> one{{"Planets", 1}};
    const Result star = run_script(read("planets.lua"), scene, one);
    MALLOY_CHECK_TRUE(star.ok() && star.made.size() == 2);
    const double period = 2 * 3.14159265358979323846 * std::sqrt(64.0 / 1000.001);
    scene.science.settings.simulation.dt = period / 4000;
    Timeline run = std::move(*Timeline::begin(scene).run);
    const Added added = add_to(run, star.made);
    run.go_to(4000);
    const auto planet = run.worlds().object(added.ids[1]);
    MALLOY_CHECK_TRUE(std::abs(planet->values[1] - 4.0) < 1e-4 &&
                      std::abs(planet->values[2]) < 1e-3);
    return 0;
}

// The guide's scripts run, and its table has every object with every word.
int test_the_guide()
{
    std::ifstream file(std::filesystem::path{MALLOY_SCRIPT_DIR} / ".." / "docs" /
                       "16_SCRIPTS.md");
    const std::string guide{std::istreambuf_iterator<char>{file}, {}};
    const std::string fence = "```lua\n";
    int scripts = 0;
    for (std::size_t at = guide.find(fence); at != std::string::npos; at = guide.find(fence, at))
    {
        at += fence.size();
        const Result result = run_script(guide.substr(at, guide.find("```", at) - at), blank());
        MALLOY_CHECK_TRUE(result.ok() && result.made.size() == 12);
        ++scripts;
    }
    MALLOY_CHECK_TRUE(scripts >= 1);

    int rows = 0;
    std::istringstream lines(guide.substr(guide.find("| Science | Object |")));
    std::string line;
    std::getline(lines, line);
    std::getline(lines, line);
    while (std::getline(lines, line) && !line.empty())
    {
        // | `rigid3d` | `box` | mass, size | at, axis |
        std::vector<std::string> cells;
        std::istringstream row(line.substr(2));
        for (std::string cell; std::getline(row, cell, '|');)
        {
            const std::size_t first = cell.find_first_not_of(" `");
            const std::size_t last = cell.find_last_not_of(" `");
            if (first != std::string::npos)
            {
                cells.push_back(cell.substr(first, last - first + 1));
            }
        }
        MALLOY_CHECK_EQ(cells.size(), std::size_t{4});
        int found = 0;
        for (const ScenarioType type :
             {ScenarioType::NBody3D, ScenarioType::Particles3D, ScenarioType::Rigid3D,
              ScenarioType::Springs3D, ScenarioType::Charges3D, ScenarioType::Cars})
        {
            if (cells[0] != malloy::scenario::type_name(type))
            {
                continue;
            }
            ++found;
            const std::string said = refused(cells[1] + "{zzzzzzzz = 1}", blank(type));
            std::string words = said.substr(said.find("There is name, ") + 15);
            for (const std::string& cell : {cells[2], cells[3]})
            {
                std::istringstream each(cell);
                for (std::string word; std::getline(each, word, ',');)
                {
                    word = word.substr(word.find_first_not_of(' '));
                    const std::size_t at = (", " + words + ",").find(", " + word + ",");
                    MALLOY_CHECK_TRUE(at != std::string::npos);
                    words.erase(at, word.size());
                }
            }
            MALLOY_CHECK_EQ(words.find_first_not_of(", "), std::string::npos); // none is left
        }
        MALLOY_CHECK_EQ(found, 1);
        ++rows;
    }
    MALLOY_CHECK_EQ(rows, 11);
    return 0;
}

// Damaged scripts give an error or objects, and nothing else.
int test_broken_scripts()
{
    std::vector<std::string> sources;
    for (const auto& entry : std::filesystem::directory_iterator{MALLOY_SCRIPT_DIR})
    {
        std::ifstream file(entry.path(), std::ios::binary);
        sources.emplace_back(std::istreambuf_iterator<char>{file},
                             std::istreambuf_iterator<char>{});
    }
    Limits limits;
    limits.instructions = 20'000;
    limits.memory = std::size_t{2} << 20U;
    std::mt19937_64 random{20270102};
    int ran = 0;
    for (int i = 0; i < 2000; ++i)
    {
        std::string text = sources[random() % sources.size()];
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
                text[at] = "0123456789(){}[],.=\"-+*/^#~ "[random() % 28];
            }
        }
        for (const ScenarioType science : {ScenarioType::NBody3D, ScenarioType::Springs3D})
        {
            const Result result = run_script(text, blank(science), {}, limits);
            ran += result.ok() ? 1 : 0;
            MALLOY_CHECK_TRUE(result.errors.size() <= 1);
            for (const auto& error : result.errors)
            {
                MALLOY_CHECK_FALSE(error.message.empty());
                for (const char c : error.message)
                {
                    MALLOY_CHECK_TRUE(static_cast<unsigned char>(c) >= 0x20 && c != 0x7F);
                }
            }
        }
    }
    MALLOY_CHECK_TRUE(ran > 20);
    return 0;
}
// A program that sets a country where a number has a comma changes nothing.
int test_countries()
{
    const std::string source =
        "print(tostring(1.5), 2.0 .. '', 0.1, string.format('%.2f|%g|%E|%#.0e|%#-6.0f|', 1.25, "
        "1e-7, 1.5, 3e5, 3), 1e300 * 1.5, "
        "2.5)\nlocal b = ball{mass = 0.25, radius = 1}\nprint(b.mass)\nprint('1,5' + 1)";
    const auto run = [&]
    {
        const Result result = run_script(source, blank());
        std::string out;
        for (const std::string& line : result.output)
        {
            out += line + '\n';
        }
        return out + (result.ok() ? "" : describe(result.errors[0]));
    };
    const std::string expected = run();
    MALLOY_CHECK_TRUE(expected.starts_with(
        "1.5  2.0  0.1  1.25|1e-07|1.500000E+00|3.e+05|3.    |  1.5e+300  2.5\n0.25\nline 4: "));
    for (const char* const country : {"de_DE.UTF-8", "de-DE", "fr_FR.UTF-8", "fr-FR"})
    {
        if (std::setlocale(LC_ALL, country) != nullptr) // not every system has them
        {
            const std::string there = run();
            std::setlocale(LC_ALL, "C");
            MALLOY_CHECK_EQ(there, expected);
        }
    }
    return 0;
}

// A run that nobody waits for any more ends soon, and says that it did not get to its end.
int test_stopping()
{
    std::atomic<bool> stop{false};
    malloy::script::Limits limits;
    limits.seconds = 30.0;
    limits.stop = &stop;
    const std::string source =
        "local s = 'x'\nfor i = 1, 15 do s = s .. s end\nlocal t\nwhile true do t = s .. 'y' end";
    MALLOY_CHECK_TRUE(run_script("ball{mass = 1, radius = 1}", blank(), {}, limits).ok());
    stop = true; // as another thread would
    const auto begun = std::chrono::steady_clock::now();
    const Result result = run_script(source, blank(), {}, limits);
    const std::chrono::duration<double> taken = std::chrono::steady_clock::now() - begun;
    MALLOY_CHECK_TRUE(!result.ok());
    MALLOY_CHECK_TRUE(taken.count() < 10.0);
    return 0;
}

} // namespace

int node_script_tests();

int main()
{
    if (test_objects() != 0 || test_reading_back() != 0 || test_parameters() != 0 ||
        test_mistakes() != 0 || test_language() != 0 || test_countries() != 0 ||
        test_limits() != 0 || test_adding() != 0 || test_shipped_scripts() != 0 ||
        test_the_guide() != 0 || test_broken_scripts() != 0 || test_stopping() != 0 ||
        node_script_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_script_tests passed\n";
    return 0;
}
