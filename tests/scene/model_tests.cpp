// Models from files (ADR 0031): what a scene keeps of one, what is drawn as it, the files
// beside the scene, and a body that is made from one.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/rigid/mass_properties3d.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/model_files.hpp>
#include <malloy/scene/sizes.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
namespace fs = std::filesystem;
using namespace scene_tests;
using malloy::math::Quat;
using malloy::scenario::values_of;
using Bytes = std::vector<std::uint8_t>;

constexpr double inf = std::numeric_limits<double>::infinity();

std::string hash_of(char digit) { return std::string(64, digit); }

ModelFile ship(char digit = '3', double scale = 1.0)
{
    return {no_id, "Ship",          std::string{"Ship-"} + digit + ".glb", hash_of(digit), 1234,
            scale, "Ann, CC BY 4.0"};
}

// What the scene of this moment says that an object is drawn as.
Shown shown_now(const Timeline& run, Id id)
{
    const Scene now = run.now();
    const Thing* const thing = find(now, id);
    return thing == nullptr ? Shown{} : thing->shown;
}

// The one thing that is wrong with a model, as "field: reason".
std::string wrong(const ModelFile& model)
{
    const std::vector<Problem> found = problems(model);
    return found.empty()       ? "nothing"
           : found.size() == 1 ? found[0].field + ": " + found[0].reason
                               : "more than one thing";
}

OpenedScene opened(const std::string& text)
{
    std::istringstream input(text);
    return open_scene(input);
}

std::string refused(const std::string& text)
{
    const OpenedScene scene = opened(text);
    return scene.run ? "it was opened" : scene.errors.front();
}

std::string replaced(std::string text, const std::string& what, const std::string& with)
{
    const std::size_t at = text.find(what);
    return at == std::string::npos ? "there is no " + what : text.replace(at, what.size(), with);
}

Object shape(double x = 0.0)
{
    return made(ObjectKind::Shape3,
                {{"mass", {2}}, {"Ix", {1, 2, 2.5}}, {"hx", {0.5, 0.6, 0.7}}, {"px", {x, 0, 3}}});
}

// --- What a scene keeps ---

// Put together one by one, since GCC 15 takes the empty origin in a braced list for one that
// was never set.
Thing drawn(Id id, std::string name, Object object, Shown shown)
{
    Thing out;
    out.id = id;
    out.name = std::move(name);
    out.object = std::move(object);
    out.shown = std::move(shown);
    return out;
}

int test_names_of_files()
{
    for (const char* const good :
         {"a.glb", "Space ship-3f2a9c01.glb", "Raumschiff \xC3\xBC.glb", "con-1.glb",
          "company.glb", "com10.glb", "..glb.glb", " a.glb", "nulls.glb", "a.b.c.glb"})
    {
        MALLOY_CHECK_EQ(file_name_error(good), std::string{});
    }
    MALLOY_CHECK_EQ(file_name_error(std::string(196, 'a') + ".glb"), std::string{});

    const std::string ending =
        "the name of its file must end in .glb, with something before that";
    for (const char* const bad :
         {"", ".glb", "a", "a.gltf", "a.GLB", "a.glb.", "a.glb ", ".", ".."})
    {
        MALLOY_CHECK_EQ(file_name_error(bad), ending);
    }
    MALLOY_CHECK_EQ(file_name_error(std::string(197, 'a') + ".glb"),
                    std::string{"the name of its file can have at most 200 bytes"});
    // Names that would lead out of the folder, or to something else than a file.
    for (const char* const bad :
         {"../a.glb", "..\\a.glb", "/etc/a.glb", "C:a.glb", "C:\\a.glb", "\\\\server\\a.glb",
          "sub/a.glb", "a:b.glb", "a*.glb", "a?.glb", "\"a\".glb", "<a.glb", "a>.glb", "a|b.glb"})
    {
        MALLOY_CHECK_EQ(
            file_name_error(bad),
            std::string{"the name of its file cannot have any of / \\ : * ? \" < > | in it"});
    }
    for (const char* const bad :
         {"con.glb", "CON.glb", "Con.old.glb", "nul .glb", "PRN.glb", "aux.glb", "com1.glb",
          "LPT9.glb", "COM0.glb", "com\xC2\xB2.glb", "conin$.glb", "CONOUT$.glb"})
    {
        MALLOY_CHECK_EQ(file_name_error(bad),
                        std::string{"the name of its file is one that Windows keeps for itself"});
    }
    for (const char* const bad :
         {"a\n.glb", "a\x7F.glb", "a\xC2\x85.glb", "a\xFF.glb", "\xE2\x80\xA8.glb"})
    {
        MALLOY_CHECK_TRUE(file_name_error(bad).find("valid UTF-8") != std::string::npos);
    }

    // A name that is made for a file can be used, whatever was picked.
    const std::string hash = "3f2a9c01" + std::string(56, '0');
    const auto named = [&](const std::string& picked) { return file_name_for(picked, hash); };
    MALLOY_CHECK_EQ(named("Space ship.glb"), std::string{"Space ship-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named("C:\\My models\\Ship.GLB"), std::string{"Ship-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named("/home/ann/a.b/Ship"), std::string{"Ship-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named("a<b>:c?.glb"), std::string{"a_b__c_-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named("\xC3\xBC\n\xFF.glb"), std::string{"\xC3\xBC__-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named(" . .Ship. ..glb"), std::string{"Ship-3f2a9c01.glb"});
    MALLOY_CHECK_EQ(named("con.old.glb"), std::string{"Model-3f2a9c01.glb"});
    for (const char* const nothing : {"", ".glb", "...", "models/", "   .glb"})
    {
        MALLOY_CHECK_EQ(named(nothing), std::string{"Model-3f2a9c01.glb"});
    }
    std::string wide;
    for (int i = 0; i < 100; ++i)
    {
        wide += "\xE2\x82\xAC"; // three bytes that stay together
    }
    MALLOY_CHECK_EQ(named(wide), wide.substr(0, 62 * 3) + "-3f2a9c01.glb");
    MALLOY_CHECK_EQ(named(std::string(300, 'a')), std::string(187, 'a') + "-3f2a9c01.glb");
    std::mt19937_64 random{31};
    for (int i = 0; i < 2000; ++i)
    {
        std::string picked;
        for (std::uint64_t n = random() % 260; n > 0; --n)
        {
            picked += static_cast<char>(random() % 256);
        }
        MALLOY_CHECK_EQ(file_name_error(named(picked)), std::string{});
    }
    MALLOY_CHECK_FALSE(file_name_for("a.glb", hash_of('1')) ==
                       file_name_for("a.glb", hash_of('2')));
    return 0;
}

int test_what_is_kept_of_a_model()
{
    MALLOY_CHECK_EQ(wrong(ship()), std::string{"nothing"});
    ModelFile model = ship();
    model.name.clear(), model.credit.clear();
    MALLOY_CHECK_EQ(wrong(model), std::string{"nothing"});
    model.id = 9;
    MALLOY_CHECK_EQ(label(model), std::string{"Model file 9"});
    MALLOY_CHECK_EQ(label(ship()), std::string{"Ship"});

    const auto with = [](auto member, auto value)
    {
        ModelFile out = ship();
        out.*member = value;
        return wrong(out);
    };
    MALLOY_CHECK_EQ(with(&ModelFile::name, "two\nlines"),
                    std::string{"name: a name must be one line, without control characters"});
    MALLOY_CHECK_EQ(with(&ModelFile::file, "../a.glb"), "file: " + file_name_error("../a.glb"));
    const std::string digits = "hash: its hash must be 64 digits from 0 to 9 and a to f";
    MALLOY_CHECK_EQ(with(&ModelFile::hash, ""), digits);
    MALLOY_CHECK_EQ(with(&ModelFile::hash, std::string(63, 'a')), digits);
    MALLOY_CHECK_EQ(with(&ModelFile::hash, std::string(64, 'A')), digits);
    MALLOY_CHECK_EQ(with(&ModelFile::hash, std::string(64, 'g')), digits);
    const std::string size = "bytes: its file must have from 1 to 268435456 bytes";
    MALLOY_CHECK_EQ(with(&ModelFile::bytes, 0), size);
    MALLOY_CHECK_EQ(with(&ModelFile::bytes, max_model_bytes), std::string{"nothing"});
    MALLOY_CHECK_EQ(with(&ModelFile::bytes, max_model_bytes + 1), size);
    for (const double bad : {0.0, -1.0, inf, std::nan("")})
    {
        MALLOY_CHECK_EQ(with(&ModelFile::scale, bad),
                        std::string{"scale: its scale must be a number above 0"});
    }
    MALLOY_CHECK_EQ(with(&ModelFile::credit, std::string(2000, 'x')), std::string{"nothing"});
    MALLOY_CHECK_EQ(with(&ModelFile::credit, std::string(2001, 'x')),
                    std::string{"credit: its credit can have at most 2000 bytes"});
    MALLOY_CHECK_EQ(
        with(&ModelFile::credit, "a\nb"),
        std::string{"credit: its credit must be one line, without control characters"});
    MALLOY_CHECK_EQ(with(&ModelFile::credit, "\xC3"),
                    std::string{"credit: its credit must be valid UTF-8"});
    MALLOY_CHECK_EQ(problems(ModelFile{}).size(), std::size_t{3}); // no file, hash or bytes

    // In a scene: numbers of their own, no two files of one name, and not too many.
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    const auto keep = [&](ModelFile one)
    {
        one.id = ++scene.last_id;
        scene.models.push_back(std::move(one));
    };
    keep(ship('3'));
    keep(ship('3', 0.01)); // the same file at another size
    keep(ship('4'));
    MALLOY_CHECK_TRUE(problems(scene).empty());
    MALLOY_CHECK_TRUE(find_model(scene, scene.last_id)->hash == hash_of('4'));
    MALLOY_CHECK_TRUE(find_model(scene, 99) == nullptr);
    Scene bad = scene;
    bad.models[1].id = bad.models[0].id;
    MALLOY_CHECK_EQ(first(problems(bad)),
                    std::string{"Model file 3: has the number of something else"});
    bad.models[1].id = bad.science.id;
    MALLOY_CHECK_TRUE(problems(bad)[0].reason == "has the number of something else");
    bad.recipes.push_back({bad.models[0].id, "nodes", "", "", ""});
    bad.models[1].id = scene.models[1].id;
    MALLOY_CHECK_TRUE(!problems(bad).empty() &&
                      problems(bad)[0].reason == "has the number of something else");
    bad = scene;
    MALLOY_CHECK_TRUE(clash(ship('3'), ship('3', 0.01)).empty());
    ModelFile longer = ship('3');
    ++longer.bytes;
    MALLOY_CHECK_FALSE(clash(ship('3'), longer).empty());
    bad.models[1].id = 99;
    MALLOY_CHECK_EQ(first(problems(bad)), std::string{"Model file 99: has no number of its own"});
    bad = scene;
    bad.models[2].file = "SHIP-3.glb";
    MALLOY_CHECK_EQ(first(problems(bad)),
                    std::string{"Model file 5: its file has the name of the file of another "
                                "model"});
    MALLOY_CHECK_TRUE(problems(bad)[0].id == 5 && problems(bad)[0].field == "file");
    bad = scene;
    bad.models[2].file = "nul.glb";
    MALLOY_CHECK_TRUE(problems(bad)[0].id == 5 && problems(bad)[0].who == "Ship");
    bad = scene;
    while (bad.models.size() <= max_models)
    {
        bad.models.push_back(bad.models[0]);
        bad.models.back().id = ++bad.last_id;
    }
    MALLOY_CHECK_EQ(first(problems(bad)),
                    std::string{"a scene can have at most 1000 models from files"});
    bad.models.pop_back();
    MALLOY_CHECK_TRUE(problems(bad).empty());
    return 0;
}

int test_what_is_drawn_as_a_model()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    scene.models.push_back(ship());
    scene.models[0].id = ++scene.last_id;
    const Id model = scene.last_id;
    const auto said = [&](const Shown& shown, ObjectKind kind = ObjectKind::Shape3)
    { return shown_error(Thing{1, "", made(kind, {}), {}, shown}, scene); };
    MALLOY_CHECK_TRUE(Shown{} == Shown{});
    MALLOY_CHECK_FALSE((Shown{1, {}, {}, {}} == Shown{}));
    MALLOY_CHECK_FALSE((Shown{1, {2}, {}, {}} == Shown{1, {}, {}, {}}));
    MALLOY_CHECK_FALSE((Shown{1, {}, {0, 0, 1}, {}} == Shown{1, {}, {}, {}}));
    MALLOY_CHECK_FALSE((Shown{1, {}, {}, {0, 1, 0, 0}} == Shown{1, {}, {}, {}}));

    const Quat turned = malloy::math::from_axis_angle({1, 2, 3}, 0.5);
    MALLOY_CHECK_EQ(said({model, {0, 1, 9999}, {1, 2, 3}, turned}), std::string{});
    for (const ObjectKind kind : {ObjectKind::Shape3, ObjectKind::Box3, ObjectKind::Sphere3})
    {
        MALLOY_CHECK_EQ(said({model, {}, {}, {}}, kind), std::string{});
    }
    for (const ObjectKind kind : {ObjectKind::RigidBody3, ObjectKind::Plane3, ObjectKind::Body3,
                                  ObjectKind::Spring, ObjectKind::Car, ObjectKind::Tank})
    {
        MALLOY_CHECK_EQ(said({}, kind), std::string{});
        MALLOY_CHECK_EQ(
            said({model, {}, {}, {}}, kind),
            std::string{
                "cannot be drawn as a model, which is for a solid body, a box or a ball"});
    }
    const std::string missing = "is drawn as a model that is not in the scene";
    MALLOY_CHECK_EQ(said({77, {}, {}, {}}), missing);
    MALLOY_CHECK_EQ(said({no_id, {1}, {}, {}}), missing);
    MALLOY_CHECK_EQ(said({scene.science.id, {}, {}, {}}), missing);
    const std::string parts =
        "is drawn as parts that must go up from 0 to at most 9999, with none of them twice";
    MALLOY_CHECK_EQ(said({model, {1, 1}, {}, {}}), parts);
    MALLOY_CHECK_EQ(said({model, {2, 1}, {}, {}}), parts);
    MALLOY_CHECK_EQ(said({model, {10000}, {}, {}}), parts);
    std::vector<std::uint32_t> all(max_model_parts);
    for (std::uint32_t i = 0; i < all.size(); ++i)
    {
        all[i] = i;
    }
    MALLOY_CHECK_EQ(said({model, all, {}, {}}), std::string{});
    MALLOY_CHECK_EQ(said({model, {}, {0, inf, 0}, {}}),
                    std::string{"is drawn from a point that is not a finite one"});
    for (const Quat& bad : {Quat{0, 0, 0, 0}, Quat{1, 1, 0, 0}, Quat{std::nan(""), 0, 0, 0}})
    {
        MALLOY_CHECK_EQ(said({model, {}, {}, bad}),
                        std::string{"is drawn with a turn that is not one"});
    }

    // The scene says it of its object.
    scene.things.push_back({++scene.last_id, "Hull", shape(), {}, {77, {}, {}, {}}});
    const std::vector<Problem> found = problems(scene);
    MALLOY_CHECK_TRUE(found.size() == 1 && found[0].id == scene.last_id &&
                      found[0].field == "shown");
    MALLOY_CHECK_EQ(describe(found[0]), "Hull: " + missing);

    // The longest list of parts there can be fits a line of a file, with the longest names.
    scene.things.back().shown = {model, all, {-1.0 / 3.0, 1e-300 / 3.0, 1e300 / 3.0}, turned};
    scene.things.back().name = std::string(200, '"');
    scene.things.back().origin = {model, std::string(200, '\\')};
    const std::string text = write_scene({{scene, {}}, 0, {}, {}});
    const OpenedScene back = opened(text);
    MALLOY_CHECK_TRUE(back.run.has_value() && back.run->start().things == scene.things);
    return 0;
}

// --- In a run ---

int test_models_in_a_run()
{
    Timeline run = begun(blank_scene(ScenarioType::Rigid3D, Units::SI));
    const auto refusal = [&](const ModelFile& model)
    {
        const Timeline::Kept kept = run.keep_model(model);
        return kept.ok() ? "it was kept" : first(kept.problems);
    };
    // A bad one is refused and takes no number.
    ModelFile bad = ship();
    bad.scale = 0.0;
    MALLOY_CHECK_EQ(refusal(bad), std::string{"Ship: its scale must be a number above 0"});
    bad.name = "\n";
    MALLOY_CHECK_FALSE(run.keep_model(bad).ok());
    MALLOY_CHECK_TRUE(run.models().empty() && run.start().last_id == 2);

    const Id one = run.keep_model(ship('3')).id;
    MALLOY_CHECK_EQ(one, Id{3});
    MALLOY_CHECK_TRUE(run.model(one)->hash == hash_of('3') && run.model(99) == nullptr);
    MALLOY_CHECK_EQ(run.label(one), std::string{"Ship"});
    // The same again is the one that is there, whatever it is called now.
    ModelFile again = ship('3');
    again.name = "Other", again.file = "other.glb", again.id = 77;
    MALLOY_CHECK_EQ(run.keep_model(again).id, one);
    again.file = "../out.glb"; // which is then not looked at
    MALLOY_CHECK_EQ(run.keep_model(again).id, one);
    // At another scale it is another model of the same file.
    again.scale = 0.01;
    const Id small = run.keep_model(again).id;
    MALLOY_CHECK_TRUE(small == 4 && run.model(small)->file == "Ship-3.glb");
    ModelFile clashing = ship('5');
    clashing.file = "ship-3.glb";
    MALLOY_CHECK_EQ(refusal(clashing),
                    std::string{"Ship: its file has the name of the file of another model"});
    // None of this is a change, and nothing is left to undo or to save.
    MALLOY_CHECK_TRUE(run.changes().empty() && !run.can_undo() && !run.unsaved());

    // An object is drawn as one from step 10 on.
    run.go_to(5);
    const Id hull = run.new_id();
    const Shown shown{one, {0, 2}, {0.1, 0.2, 0.3}, malloy::math::from_axis_angle({0, 0, 1}, 1)};
    const Thing thing = drawn(hull, "Hull", shape(), shown);
    Thing lost = thing;
    lost.shown.model = 99;
    const std::vector<Problem> found = run.change(Add{lost});
    MALLOY_CHECK_TRUE(found.size() == 1 && found[0].field == "shown" && found[0].id == hull);
    MALLOY_CHECK_EQ(first(found),
                    std::string{"Hull: is drawn as a model that is not in the scene"});
    MALLOY_CHECK_TRUE(run.changes().empty() && !run.worlds().has(hull));
    run.go_to(10);
    MALLOY_CHECK_TRUE(run.change(Add{thing}).empty());
    MALLOY_CHECK_TRUE(run.shown(hull) == shown && run.shown(1) == Shown{});
    MALLOY_CHECK_TRUE(shown_now(run, hull) == shown && run.now().models == run.models());

    // Going back takes the object away and leaves the models, and so does undo.
    run.go_to(3);
    MALLOY_CHECK_TRUE(!run.worlds().has(hull) && run.models().size() == 2);
    MALLOY_CHECK_TRUE(run.now().models.size() == 2 && run.shown(hull) == shown);
    const Id third = run.keep_model(ship('6')).id; // also in the past, and drops nothing
    MALLOY_CHECK_TRUE(third != no_id && run.changes().size() == 1);
    run.go_to(12);
    MALLOY_CHECK_TRUE(shown_now(run, hull) == shown);
    run.undo();
    MALLOY_CHECK_TRUE(!run.worlds().has(hull) && run.models().size() == 3 && run.can_redo());
    run.keep_model(ship('7')); // what was undone can still come back
    run.redo();
    MALLOY_CHECK_TRUE(run.worlds().has(hull) && shown_now(run, hull) == shown);
    MALLOY_CHECK_TRUE(run.models().size() == 4);

    // A new run from this moment has them, and its object is drawn as before.
    Timeline next = begun(run.now());
    MALLOY_CHECK_TRUE(next.shown(hull) == shown && next.models() == run.models());

    // What it is drawn as alters no number.
    Record plain = run.record();
    std::get<Add>(plain.changes[0].change).thing.shown = {};
    Timeline other = begun(plain);
    run.go_to(200), other.go_to(200);
    MALLOY_CHECK_TRUE(bits(run.worlds()) == bits(other.worlds()));
    MALLOY_CHECK_TRUE(run.worlds().print() == other.worlds().print());

    // A record that speaks of a model that is not there, or has given its number away.
    Record record = run.record();
    record.start.models.erase(record.start.models.begin());
    const Timeline::Begun none = Timeline::begin(record);
    MALLOY_CHECK_TRUE(!none.run && none.problems[0].id == hull);
    record = run.record();
    std::get<Add>(record.changes[0].change).thing.id = small;
    MALLOY_CHECK_EQ(first(Timeline::begin(record).problems),
                    std::string{"Hull: is added without a number of its own"});
    record = run.record();
    record.changes.push_back({12, 9, Build{small, "x"}});
    MALLOY_CHECK_FALSE(Timeline::begin(record).run.has_value());

    // At most a thousand, and no number past the last.
    for (int i = 0; run.models().size() < max_models; ++i)
    {
        ModelFile many = ship();
        many.scale = 2.0 + i;
        MALLOY_CHECK_TRUE(run.keep_model(many).ok());
    }
    ModelFile many = ship('8');
    MALLOY_CHECK_EQ(refusal(many), std::string{"Ship: is one too many: a scene can have at most "
                                               "1000 models from files"});
    MALLOY_CHECK_EQ(run.keep_model(ship('3')).id, one);
    Scene last = blank_scene(ScenarioType::Rigid3D, Units::SI);
    last.last_id = max_id;
    Timeline full = begun(last);
    MALLOY_CHECK_TRUE(first(full.keep_model(ship()).problems).find("have run out") !=
                      std::string::npos);
    return 0;
}

// --- The scene file ---

int test_models_in_a_file()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    Timeline run = begun(scene);
    const std::string before = write_scene(to_file(run));
    ModelFile quoted = ship('3', 1.0 / 3.0);
    quoted.name = "A \"ship\" \\";
    const Id one = run.keep_model(quoted).id;
    const Id two = run.keep_model(ship('4')).id;
    // What nothing is drawn as is not written, so the file is what it was, but for the numbers
    // that were given.
    MALLOY_CHECK_EQ(write_scene(to_file(run)), replaced(before, "last_id 2", "last_id 4"));
    MALLOY_CHECK_TRUE(models_in_use(run.record()).empty());

    const Quat turned = malloy::math::from_axis_angle({1, 2, 3}, 0.5);
    run.go_to(3);
    const Id hull = run.new_id();
    MALLOY_CHECK_TRUE(
        run
            .change(Add{
                {hull, "Hull", shape(), {7, "1/2"}, {one, {0, 2, 11}, {1, -0.5, 1e-9}, turned}}})
            .empty() == false); // no recipe has the number 7 yet
    run.change(
        Add{{hull, "Hull", shape(), {2, "1/2"}, {one, {0, 2, 11}, {1, -0.5, 1e-9}, turned}}});
    MALLOY_CHECK_TRUE(run.worlds().has(hull));
    MALLOY_CHECK_EQ(models_in_use(run.record()).size(), std::size_t{1});
    run.change(Remove{hull}); // it is still drawn in the past
    run.go_to(6);
    const std::string text = write_scene(to_file(run));
    MALLOY_CHECK_TRUE(text.find("\nmodel 3 glb \"A \\\"ship\\\" \\\\\" \"Ship-3.glb\" " +
                                hash_of('3') + " 1234 0.3333333333333333 \"Ann, CC BY 4.0\"\n") !=
                      std::string::npos);
    MALLOY_CHECK_TRUE(text.find("\nmodel 4 ") == std::string::npos);
    MALLOY_CHECK_TRUE(text.find(" from 2 \"1/2\" shown 3 at 1 -0.5 1e-09 axes ") !=
                      std::string::npos);
    MALLOY_CHECK_TRUE(text.find(" parts 0 2 11\n") != std::string::npos);

    OpenedScene back = opened(text);
    MALLOY_CHECK_TRUE(back.run.has_value());
    MALLOY_CHECK_EQ(write_scene(to_file(begun(back.run->record()))),
                    write_scene({run.record(), 0, {}, {}}));
    MALLOY_CHECK_TRUE(back.run->changes() == run.changes());
    MALLOY_CHECK_TRUE(back.run->models() == std::vector<ModelFile>{run.models()[0]});
    MALLOY_CHECK_TRUE(back.run->shown(hull) == run.shown(hull));
    MALLOY_CHECK_TRUE(back.run->start().last_id == run.start().last_id && two == 4);

    // An object of the start, and "make this the new start".
    Timeline started = begun(run.now());
    started.add(shape(5));
    run.go_to(3);
    run.undo();
    Timeline from_here = begun(run.now());
    MALLOY_CHECK_TRUE(from_here.shown(hull) == run.shown(hull));
    const std::string standing = write_scene(to_file(from_here));
    MALLOY_CHECK_TRUE(standing.find("\nobject 5 in 2 rigid_shape3d \"Hull\" ") !=
                      std::string::npos);
    MALLOY_CHECK_EQ(write_scene(to_file(*opened(standing).run)), standing);

    // Damaged lines. Each says its line and what is wrong there.
    const std::string head = "malloy_scene 1\nlast_id 9\nscience 1 rigid3d \"\"\n";
    const std::string model =
        "model 2 glb \"Ship\" \"Ship.glb\" " + hash_of('a') + " 10 1 \"\"\n";
    const std::string body =
        "object 3 in 1 rigid_shape3d \"\" 2 1 2 2.5 1 1 1 0 0 0 0 0 1 0 0 0 0 0 0 0";
    const std::string drawn = " shown 2 at 0 0 0 axes 1 0 0 0";
    MALLOY_CHECK_EQ(refused(head + model + body + drawn + "\n"), std::string{"it was opened"});
    MALLOY_CHECK_EQ(refused(head + model + body + drawn + " parts 1\n"),
                    std::string{"it was opened"});
    const auto damaged = [&](const std::string& what, const std::string& with)
    { return refused(replaced(head + model + body + drawn + " parts 1 2\n", what, with)); };
    MALLOY_CHECK_EQ(damaged("2 glb", "2 obj"),
                    std::string{"line 4: is a kind of model this version does not have: 'obj'"});
    MALLOY_CHECK_EQ(damaged("Ship.glb", "../Ship.glb"),
                    "line 4: is a model that cannot be used: " + file_name_error("../Ship.glb"));
    MALLOY_CHECK_TRUE(
        damaged("aaa", "aAa").starts_with("line 4: is a model that cannot be used"));
    MALLOY_CHECK_TRUE(damaged(" 10 1 ", " 0 1 ").starts_with("line 4: is a model that cannot"));
    MALLOY_CHECK_TRUE(damaged(" 10 1 ", " -1 1 ").starts_with("line 4: needs how many bytes"));
    MALLOY_CHECK_TRUE(damaged(" 10 1 ", " 10 0 ").starts_with("line 4: is a model that cannot"));
    MALLOY_CHECK_TRUE(damaged(" 10 1 ", " 10 inf ").starts_with("line 4: needs its scale"));
    MALLOY_CHECK_EQ(damaged(" 1 \"\"\nobject", " 1\nobject"),
                    std::string{"line 4: needs its credit in quotes"});
    MALLOY_CHECK_EQ(damaged("model 2", "model 1"),
                    std::string{"line 4: has the number of what is on line 3"});
    MALLOY_CHECK_EQ(damaged("shown 2", "shown 4"),
                    std::string{"line 5: is drawn as a model that is not above it: 4"});
    MALLOY_CHECK_EQ(damaged("shown 2 at", "shown 2"), std::string{"line 5: needs the word at"});
    MALLOY_CHECK_EQ(damaged("axes", "turn"), std::string{"line 5: needs the word axes"});
    MALLOY_CHECK_EQ(damaged("axes 1", "axes 2"),
                    std::string{"line 5: is drawn with a turn that is not one"});
    MALLOY_CHECK_EQ(damaged("parts 1 2", "parts"),
                    std::string{"line 5: needs the number of a part"});
    MALLOY_CHECK_TRUE(damaged("parts 1 2", "parts 2 1").starts_with("line 5: is drawn as parts"));
    MALLOY_CHECK_TRUE(
        damaged("parts 1 2", "parts -1").starts_with("line 5: needs the number of"));
    MALLOY_CHECK_EQ(damaged("parts 1 2", "pieces 1"),
                    std::string{"line 5: needs the word parts"});
    // The model stands above what is drawn as it, in the list of changes as well.
    MALLOY_CHECK_EQ(refused(head + body + drawn + "\n" + model),
                    std::string{"line 4: is drawn as a model that is not above it: 2"});
    MALLOY_CHECK_EQ(refused(head + "\nchange 5 1 add" + body.substr(6) + drawn + "\n"),
                    std::string{"line 5: is drawn as a model that is not above it: 2"});
    MALLOY_CHECK_EQ(refused(head + model + "change 5 1 add" + body.substr(6) + drawn + "\n"),
                    std::string{"it was opened"});
    MALLOY_CHECK_EQ(refused(head + model + model),
                    std::string{"line 5: has the number of what is on line 4"});
    MALLOY_CHECK_TRUE(
        refused(head + model + replaced(replaced(model, "2 glb", "4 glb"), "aaa", "bbb"))
            .starts_with("line 5: Model file 4: its file has the name of the file"));

    // The lines of the guide are read as it says.
    std::ifstream guide_file(fs::path{MALLOY_SCENE_DIR} / ".." / "docs" / "14_SCENE_FILE.md");
    std::stringstream guide;
    guide << guide_file.rdbuf();
    const std::size_t from = guide.str().find("model 4 glb ");
    const std::string lines = guide.str().substr(from, guide.str().find("```", from) - from);
    const OpenedScene example = opened("malloy_scene 1\nscience 1 rigid3d \"\"\n" + lines);
    MALLOY_CHECK_TRUE(example.run.has_value() &&
                      example.run->shown(5).parts == (std::vector<std::uint32_t>{0, 2, 5}));
    MALLOY_CHECK_EQ(example.run->model(4)->name, std::string{"Space ship"});

    // Broken at random it is refused or opened, and what is opened is written as it is read.
    std::mt19937_64 random{1031};
    int taken = 0;
    for (int i = 0; i < 1500; ++i)
    {
        std::string broken = text;
        const std::size_t start = broken.find("\nmodel");
        for (std::uint64_t n = 1 + random() % 2; n > 0; --n)
        {
            const std::size_t at = start + random() % (broken.size() - start);
            broken[at] = "0123456789 \"\\-.e\nshown"[random() % 22];
        }
        OpenedScene got = opened(broken);
        MALLOY_CHECK_TRUE(got.run.has_value() == got.errors.empty());
        if (got.run)
        {
            ++taken;
            const std::string written = write_scene(got.file);
            std::istringstream input(written);
            MALLOY_CHECK_EQ(write_scene(read_scene(input).file), written);
        }
    }
    MALLOY_CHECK_TRUE(taken > 100 && taken < 1400);
    return 0;
}

// --- SHA-256 ---

std::string sha(const std::string& text) { return sha256(Bytes{text.begin(), text.end()}); }

int test_sha256()
{
    // Published by NIST: FIPS 180-4, its examples and the one of a million letters.
    MALLOY_CHECK_EQ(sha(""), std::string{"e3b0c44298fc1c149afbf4c8996fb924"
                                         "27ae41e4649b934ca495991b7852b855"});
    MALLOY_CHECK_EQ(sha("abc"), std::string{"ba7816bf8f01cfea414140de5dae2223"
                                            "b00361a396177a9cb410ff61f20015ad"});
    MALLOY_CHECK_EQ(sha("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
                    std::string{"248d6a61d20638b8e5c026930c3e6039"
                                "a33ce45964ff2167f6ecedd419db06c1"});
    MALLOY_CHECK_EQ(sha(std::string(1000000, 'a')),
                    std::string{"cdc76e5c9914fb9281a1c7e284d73e67"
                                "f1809a48a497200e046d39ccc7112cd0"});
    // Where the padding takes one block more, as coreutils' sha256sum has them.
    for (const auto& [length, answer] :
         {std::pair{55, "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318"},
          std::pair{56, "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a"},
          std::pair{63, "7d3e74a05d7db15bce4ad9ec0658ea98e3f06eeecf16b4c6fff2da457ddc2f34"},
          std::pair{64, "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb"},
          std::pair{65, "635361c48bb9eab14198e76ea8ab7f1a41685d6ad62aa9146d301d4f17eb0ae0"},
          std::pair{119, "31eba51c313a5c08226adf18d4a359cfdfd8d2e816b13f4af952f7ea6584dcfb"},
          std::pair{120, "2f3d335432c70b580af0e8e1b3674a7c020d683aa5f73aaaedfdc55af904c21c"}})
    {
        MALLOY_CHECK_EQ(sha(std::string(static_cast<std::size_t>(length), 'a')),
                        std::string{answer});
    }
    return 0;
}

// --- The files beside the scene ---

class Folder
{
public:
    Folder()
        : path_{fs::temp_directory_path() /
                ("malloy_model_tests_" + std::to_string(std::random_device{}()))}
    {
        fs::create_directories(path_);
    }
    ~Folder()
    {
        std::error_code ignored;
        fs::remove_all(path_, ignored);
    }
    Folder(const Folder&) = delete;
    Folder& operator=(const Folder&) = delete;

    fs::path operator/(const char* name) const { return path_ / name; }

private:
    fs::path path_;
};

Bytes contents(const fs::path& path)
{
    std::ifstream input(path, std::ios::binary);
    std::stringstream out;
    out << input.rdbuf();
    const std::string text = out.str();
    return {text.begin(), text.end()};
}

void put(const fs::path& path, const Bytes& bytes)
{
    std::ofstream(path, std::ios::binary)
        .write(reinterpret_cast<const char*>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
}

std::size_t count_in(const fs::path& folder)
{
    return static_cast<std::size_t>(
        std::distance(fs::directory_iterator{folder}, fs::directory_iterator{}));
}

ModelFile model_of(const std::string& name, const Bytes& bytes)
{
    const std::string hash = sha256(bytes);
    return {1, name, file_name_for(name, hash), hash, bytes.size(), 1.0, ""};
}

int test_files_beside_the_scene()
{
    const Folder folder;
    const std::string scene = (folder / "a.mscene").string();
    Bytes ship_bytes(5000);
    for (std::size_t i = 0; i < ship_bytes.size(); ++i)
    {
        ship_bytes[i] = static_cast<std::uint8_t>(i * 7 % 256);
    }
    const Bytes car_bytes{1, 2, 3, 0, 13, 10, 26};
    const ModelFile hull = model_of("Ship \xC3\xBC.glb", ship_bytes);
    const ModelFile car = model_of("Car.glb", car_bytes);
    ModelFile small = hull; // the same file at another size
    small.id = 2, small.scale = 0.5;
    const fs::path models = folder / "models";
    const auto file_of = [&](const ModelFile& m)
    { return models / fs::path{std::u8string{m.file.begin(), m.file.end()}}; };

    // Nothing to do makes no folder, and what is nowhere is named, and then nothing is written.
    MALLOY_CHECK_EQ(save_models(scene, {}, {}), std::string{});
    MALLOY_CHECK_EQ(save_models(scene, {hull, car}, {{car.hash, car_bytes}}),
                    "These files of models are not beside the scene and not open: " + hull.file +
                        ".");
    MALLOY_CHECK_FALSE(fs::exists(models));
    MALLOY_CHECK_EQ(open_model(scene, hull).problem,
                    "The file of this model is not there: models/" + hull.file +
                        ". It belongs beside the scene file.");

    const ModelBytes open{{hull.hash, ship_bytes}, {car.hash, car_bytes}};
    MALLOY_CHECK_EQ(save_models(scene, {hull, small, car}, open), std::string{});
    MALLOY_CHECK_TRUE(contents(file_of(hull)) == ship_bytes &&
                      contents(file_of(car)) == car_bytes);
    MALLOY_CHECK_EQ(count_in(models), std::size_t{2}); // no temporary file is left
    for (const ModelFile& each : {hull, small, car})
    {
        const OpenedModel got = open_model(scene, each);
        MALLOY_CHECK_TRUE(got.ok() &&
                          got.bytes == (each.hash == car.hash ? car_bytes : ship_bytes));
    }
    // They are there now, so nobody needs them open, and they are not written again.
    const auto written = fs::last_write_time(file_of(hull));
    MALLOY_CHECK_EQ(save_models(scene, {hull, car}, {}), std::string{});
    MALLOY_CHECK_TRUE(fs::last_write_time(file_of(hull)) == written);

    // Save as, into another folder.
    fs::create_directory(folder / "other");
    const std::string other = (folder / "other" / "b.mscene").string();
    MALLOY_CHECK_FALSE(save_models(other, {hull}, {}).empty());
    MALLOY_CHECK_EQ(save_models(other, {hull}, open), std::string{});
    MALLOY_CHECK_TRUE(open_model(other, hull).ok() && !open_model(other, car).ok());

    // What is handed in has to be that file.
    const Folder fresh;
    const std::string third = (fresh / "c.mscene").string();
    MALLOY_CHECK_EQ(save_models(third, {hull}, {{hull.hash, car_bytes}}),
                    "What is open as " + hull.file + " is not the file of that model.");
    Bytes one_off = ship_bytes;
    one_off[17] ^= 1U;
    MALLOY_CHECK_EQ(save_models(third, {hull}, {{hull.hash, one_off}}),
                    "What is open as " + hull.file + " is not the file of that model.");
    // Two different files that want one name.
    ModelFile other_car = car;
    other_car.file = hull.file;
    MALLOY_CHECK_EQ(save_models(third, {hull, other_car}, open),
                    "Two models have different files of one name: models/" + hull.file + ".");
    MALLOY_CHECK_FALSE(fs::exists(fresh / "models"));
    // And there has to be a folder to put it in.
    MALLOY_CHECK_FALSE(save_models((fresh / "none" / "c.mscene").string(), {hull}, open).empty());

    // A changed byte, a file cut short, one that is longer: none is the file of the scene, and
    // none is written over.
    const std::string differs = "models/" + hull.file +
                                " is not the file that the scene was made with. It was changed "
                                "or cut short, or another one has its name.";
    Bytes changed = ship_bytes;
    changed[4321] ^= 1U;
    Bytes longer = ship_bytes;
    longer.push_back(0);
    for (const Bytes& bad :
         {changed, Bytes(ship_bytes.begin(), ship_bytes.end() - 1), longer, Bytes{}})
    {
        put(file_of(hull), bad);
        const OpenedModel got = open_model(scene, hull);
        MALLOY_CHECK_EQ(got.problem, differs);
        MALLOY_CHECK_TRUE(got.bytes.empty());
        MALLOY_CHECK_EQ(save_models(scene, {hull}, open),
                        "models/" + hull.file +
                            " is there already with other contents, and is left as it is. Move "
                            "it away and save again.");
        MALLOY_CHECK_TRUE(contents(file_of(hull)) == bad);
    }

    // No name leads out of the folder, whatever lies there.
    put(folder / "secret.glb", car_bytes);
    ModelFile leading = car;
    for (const char* const name : {"../secret.glb", "..\\secret.glb", "sub/../../secret.glb"})
    {
        leading.file = name;
        MALLOY_CHECK_TRUE(
            open_model(scene, leading).problem.starts_with("A model cannot be used"));
        MALLOY_CHECK_TRUE(
            save_models(scene, {leading}, open).starts_with("A model cannot be used"));
    }
    leading.file = (folder / "secret.glb").string();
    MALLOY_CHECK_FALSE(open_model(scene, leading).ok());

    // Nor does a folder or a link in place of the file, or a link in place of the folder.
    fs::remove(file_of(hull));
    fs::create_directory(file_of(hull));
    MALLOY_CHECK_EQ(open_model(scene, hull).problem, "models/" + hull.file + " cannot be read.");
    MALLOY_CHECK_FALSE(save_models(scene, {hull}, open).empty());
    std::error_code no_links; // Windows lets only some people make one
    ModelFile linked = car;
    linked.file = "linked.glb";
    fs::create_symlink(folder / "secret.glb", models / "linked.glb", no_links);
    if (!no_links)
    {
        MALLOY_CHECK_EQ(open_model(scene, linked).problem,
                        std::string{"models/linked.glb cannot be read."});
        MALLOY_CHECK_FALSE(save_models(scene, {linked}, open).empty());
        fs::create_directory(folder / "outside");
        fs::create_directory_symlink(folder / "outside", fresh / "models", no_links);
        MALLOY_CHECK_TRUE(save_models(third, {car}, open).starts_with("What is called models"));
        MALLOY_CHECK_TRUE(open_model(third, car).problem.starts_with("What is called models"));
        MALLOY_CHECK_EQ(count_in(folder / "outside"), std::size_t{0});
    }
    return 0;
}

// --- From a model to a body ---

using Matrix = std::array<std::array<double, 3>, 3>;

Vec3 times(const Matrix& m, const Vec3& v)
{
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}
Vec3 times_turned_over(const Matrix& m, const Vec3& v)
{
    return {m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
            m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
            m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z};
}

// The inverse of a symmetric one, by its cofactors.
Matrix inverse(const Matrix& m)
{
    const auto minor = [&](int r, int c)
    {
        const int r1 = (r + 1) % 3, r2 = (r + 2) % 3, c1 = (c + 1) % 3, c2 = (c + 2) % 3;
        return m[r1][c1] * m[r2][c2] - m[r1][c2] * m[r2][c1];
    };
    const double det = m[0][0] * minor(0, 0) + m[0][1] * minor(0, 1) + m[0][2] * minor(0, 2);
    Matrix out{};
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            out[r][c] = minor(c, r) / det;
        }
    }
    return out;
}

// A hammer of two boxes: a head across the end of a slanted handle, so that neither its balance
// point nor its axes are those it was drawn with.
struct Hammer
{
    std::array<malloy::rigid::SolidBox, 2> boxes{
        malloy::rigid::SolidBox{{0.4, 0.1, 0.2}, {0.5, 0.05, 0.04}, {}, 600.0},
        malloy::rigid::SolidBox{{0.9, 0.15, 0.35},
                                {0.06, 0.2, 0.08},
                                malloy::math::from_axis_angle({1, 1, 0.3}, 0.7),
                                7800.0}};
    malloy::rigid::MassProperties3D properties = malloy::rigid::combine(
        malloy::rigid::mass_properties_3d(boxes[0]), malloy::rigid::mass_properties_3d(boxes[1]));

    std::vector<Vec3> corners() const
    {
        std::vector<Vec3> out;
        for (const auto& box : boxes)
        {
            for (int i = 0; i < 8; ++i)
            {
                const Vec3& h = box.half_extents;
                out.push_back(box.center +
                              malloy::math::rotate(box.orientation, {(i & 1) != 0 ? h.x : -h.x,
                                                                     (i & 2) != 0 ? h.y : -h.y,
                                                                     (i & 4) != 0 ? h.z : -h.z}));
            }
        }
        return out;
    }

    // Worked out here on its own: the balance point, and the moments about it along the axes of
    // the drawing.
    std::pair<Vec3, Matrix> by_hand() const
    {
        std::array<double, 2> mass{};
        Vec3 middle{};
        for (std::size_t i = 0; i < 2; ++i)
        {
            const Vec3& h = boxes[i].half_extents;
            mass[i] = 8.0 * h.x * h.y * h.z * boxes[i].density;
            middle += boxes[i].center * mass[i];
        }
        middle = middle / (mass[0] + mass[1]);
        Matrix sum{};
        for (std::size_t i = 0; i < 2; ++i)
        {
            const Vec3& h = boxes[i].half_extents;
            const Vec3 d = boxes[i].center - middle;
            const std::array<Vec3, 3> along{
                malloy::math::rotate(boxes[i].orientation, {1, 0, 0}),
                malloy::math::rotate(boxes[i].orientation, {0, 1, 0}),
                malloy::math::rotate(boxes[i].orientation, {0, 0, 1})};
            // The mean of x_r x_c over the box, and from it the moments.
            const std::array<double, 3> spread{h.x * h.x / 3, h.y * h.y / 3, h.z * h.z / 3};
            const auto part = [](const Vec3& v, int k) {
                return k == 0 ? v.x : k == 1 ? v.y : v.z;
            };
            Matrix mean{};
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    mean[r][c] = part(d, r) * part(d, c);
                    for (std::size_t k = 0; k < 3; ++k)
                    {
                        mean[r][c] += spread[k] * part(along[k], r) * part(along[k], c);
                    }
                }
            }
            const double trace = mean[0][0] + mean[1][1] + mean[2][2];
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    sum[r][c] += mass[i] * ((r == c ? trace : 0.0) - mean[r][c]);
                }
            }
        }
        return {middle, sum};
    }
};

// How the drawing is turned after a time, when nothing but its own spin turns it: its angular
// momentum stays, and the turn follows by the rule of Runge and Kutta in small steps.
Matrix turned_freely(const Matrix& moments, const Vec3& momentum, double time, int steps)
{
    const Matrix back = inverse(moments);
    const auto rate = [&](const Matrix& r)
    {
        const Vec3 w = times(r, times(back, times_turned_over(r, momentum)));
        Matrix out{};
        for (int c = 0; c < 3; ++c)
        {
            out[0][c] = w.y * r[2][c] - w.z * r[1][c];
            out[1][c] = w.z * r[0][c] - w.x * r[2][c];
            out[2][c] = w.x * r[1][c] - w.y * r[0][c];
        }
        return out;
    };
    const auto moved = [](Matrix a, const Matrix& b, double by)
    {
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                a[r][c] += b[r][c] * by;
            }
        }
        return a;
    };
    Matrix r{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const double h = time / steps;
    for (int i = 0; i < steps; ++i)
    {
        const Matrix a = rate(r);
        const Matrix b = rate(moved(r, a, h / 2));
        const Matrix c = rate(moved(r, b, h / 2));
        const Matrix d = rate(moved(r, c, h));
        r = moved(moved(moved(moved(r, a, h / 6), b, h / 3), c, h / 3), d, h / 6);
    }
    return r;
}

double apart(const Vec3& a, const Vec3& b) { return malloy::math::distance(a, b); }

// A lopsided body is thrown, and each corner of its drawing is where it has to be.
int test_a_thrown_hammer()
{
    const Hammer hammer;
    const std::vector<Vec3> corners = hammer.corners();
    const auto [middle, moments] = hammer.by_hand();
    MALLOY_CHECK_TRUE(apart(middle, hammer.properties.center_of_mass) < 1e-12);

    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    scene.science.settings.simulation.dt = 0.001;
    Timeline run = begun(scene);
    const Id model = run.keep_model(ship()).id;
    const Vec3 place{3, -2, 20};
    const ModelBody made_body = make_body(hammer.properties, corners, model, {1}, place);
    MALLOY_CHECK_EQ(made_body.problem, std::string{});
    MALLOY_CHECK_TRUE(made_body.object.kind == ObjectKind::Shape3);
    MALLOY_CHECK_TRUE(made_body.shown.model == model &&
                      made_body.shown.parts == std::vector<std::uint32_t>{1});
    // Its axes are others than those of the drawing, or this would show little.
    MALLOY_CHECK_TRUE(std::abs(hammer.properties.orientation.w) < 0.99);

    const Id id = run.new_id();
    MALLOY_CHECK_TRUE(
        run.change(Add{drawn(id, "Hammer", made_body.object, made_body.shown)}).empty());
    const auto body = [&]() -> const malloy::rigid::RigidBody3D&
    { return run.worlds().rigid()->bodies()[0]; };
    for (const Vec3& corner : corners)
    {
        MALLOY_CHECK_TRUE(apart(point_of_model(body(), run.shown(id), corner), place + corner) <
                          1e-12);
    }
    // The box holds each corner, and one of them on each of three sides.
    Vec3 most{};
    for (const Vec3& corner : corners)
    {
        const Vec3 in_body = malloy::math::rotate(malloy::math::conjugate(body().orientation),
                                                  place + corner - body().position);
        most = {std::max(most.x, std::abs(in_body.x)), std::max(most.y, std::abs(in_body.y)),
                std::max(most.z, std::abs(in_body.z))};
    }
    MALLOY_CHECK_TRUE(apart(most, body().half_extents) < 1e-12);

    // Thrown with a spin, which is given about the body's own axes.
    const Vec3 velocity{2, 1, 3};
    const Vec3 spin{4, -3, 5};
    MALLOY_CHECK_TRUE(run.change({Set{id, "vx", {velocity.x, velocity.y, velocity.z}},
                                  Set{id, "wx", {spin.x, spin.y, spin.z}}})
                          .empty());
    const Vec3 about = malloy::math::rotate(body().orientation, spin); // now in the scene
    const Matrix turn = turned_freely(moments, times(moments, about), 1.0, 20000);
    run.go_to(1000);
    const double g = scene.science.settings.rigid3d_settings.gravity.z;
    // The engine sets the speed first and then the place, so it falls a step's worth further.
    const Vec3 at = place + middle + velocity + Vec3{0, 0, g * 0.5 * (1.0 + 0.001)};
    MALLOY_CHECK_TRUE(apart(body().position, at) < 1e-10);
    double most_off = 0.0;
    double least_moved = inf;
    for (const Vec3& corner : corners)
    {
        const Vec3 is = point_of_model(body(), run.shown(id), corner);
        most_off = std::max(most_off, apart(is, at + times(turn, corner - middle)));
        least_moved = std::min(least_moved, apart(is - at, corner - middle));
    }
    MALLOY_CHECK_TRUE(most_off < 1e-6);
    MALLOY_CHECK_TRUE(least_moved > 1e-2); // so it has turned
    return 0;
}

int test_bodies_of_models()
{
    // By hand: a quarter turn about z takes x to y, and the body's own x is the drawing's y.
    const Quat quarter = malloy::math::from_axis_angle({0, 0, 1}, std::acos(0.0));
    malloy::rigid::RigidBody3D body;
    body.position = {10, 20, 30};
    const Shown shown{1, {}, {1, 1, 1}, quarter};
    MALLOY_CHECK_TRUE(apart(point_of_model(body, shown, {1, 1, 1}), {10, 20, 30}) < 1e-15);
    MALLOY_CHECK_TRUE(apart(point_of_model(body, shown, {1, 3, 1}), {12, 20, 30}) < 1e-14);
    body.orientation = quarter;
    MALLOY_CHECK_TRUE(apart(point_of_model(body, shown, {1, 3, 2}), {10, 22, 31}) < 1e-14);

    // A flat square has a box all the same.
    malloy::rigid::MassProperties3D flat{6.0, {0, 0, 0}, {2, 2, 4}, {}};
    const std::vector<Vec3> square{{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
    const ModelBody plate = make_body(flat, square, 1, {}, {0, 0, 5});
    MALLOY_CHECK_TRUE(plate.ok());
    MALLOY_CHECK_TRUE(plate.object ==
                      (Object{ObjectKind::Shape3,
                              {6, 2, 2, 4, 1, 1, 0.001, 0, 0, 5, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0}}));

    // And so has one that is flat in another direction.
    const std::vector<Vec3> wall{{-1, 0, -1}, {1, 0, -1}, {1, 0, 1}, {-1, 0, 1}};
    const std::vector<Vec3> side{{0, -1, -1}, {0, 1, -1}, {0, 1, 1}, {0, -1, 1}};
    flat.inertia = {2, 4, 2};
    MALLOY_CHECK_EQ(make_body(flat, wall, 1, {}, {}).object.values.at(5), 0.001);
    flat.inertia = {4, 2, 2};
    MALLOY_CHECK_EQ(make_body(flat, side, 1, {}, {}).object.values.at(4), 0.001);
    flat.inertia = {2, 2, 4};
    MALLOY_CHECK_FALSE((Shown{1, {}, {}, {1, 0, 0, 0}} == Shown{1, {}, {}, {0, 0, 0, 1}}) ||
                       (Shown{1, {}, {}, {0.5, 0, 0, 0}} == Shown{1, {}, {}, {1, 0, 0, 0}}));

    const auto problem =
        [&](const malloy::rigid::MassProperties3D& of, const std::vector<Vec3>& points)
    {
        const ModelBody none = make_body(of, points, 1, {}, {});
        return none.ok() || !none.object.values.empty() ? "it was made" : none.problem;
    };
    const std::string no_mass = "This model has no mass, so it cannot be a body.";
    MALLOY_CHECK_EQ(problem({}, square), no_mass);
    malloy::rigid::MassProperties3D bad = flat;
    bad.mass = std::nan("");
    MALLOY_CHECK_EQ(problem(bad, square), no_mass);
    bad = flat, bad.orientation = {0, 0, 0, 0};
    const std::string no_middle = "Where this model balances is not known, so it cannot be a body.";
    MALLOY_CHECK_EQ(problem(bad, square), no_middle);
    bad = flat, bad.center_of_mass.y = inf;
    MALLOY_CHECK_EQ(problem(bad, square), no_middle);
    bad = flat, bad.mass = inf;
    MALLOY_CHECK_TRUE(problem(bad, square).starts_with("This model cannot be a body: "));
    bad = flat, bad.inertia = {1, 1, 3};
    MALLOY_CHECK_TRUE(problem(bad, square).find("larger than the other two together") !=
                      std::string::npos);
    const std::string no_size = "This model has no size, so it cannot be a body.";
    MALLOY_CHECK_EQ(problem(flat, {}), no_size);
    MALLOY_CHECK_EQ(problem(flat, {{0, 0, 0}}), no_size);
    MALLOY_CHECK_EQ(
        problem(flat, {{0, inf, 0}}),
        std::string{"This model has a point that is nowhere, so it cannot be a body."});
    return 0;
}

// --- The kind of body ---

int test_a_shape_in_a_run()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    Timeline run = begun(scene);
    Id id = no_id;
    MALLOY_CHECK_TRUE(run.add(shape(), {}, &id).empty());
    MALLOY_CHECK_EQ(run.label(id), "Model " + std::to_string(id));
    MALLOY_CHECK_TRUE(run.worlds().body_kind(id) == ObjectKind::Shape3);
    MALLOY_CHECK_TRUE(!run.worlds().body_kind(1) && !run.worlds().body_kind(99));
    const auto value = [&](const char* field)
    {
        const Object now = *run.worlds().object(id);
        const auto at = values_of(now, field);
        return std::vector<double>{at.begin(), at.end()};
    };
    using Values = std::vector<double>;

    // Another mass is the same shape of another density.
    MALLOY_CHECK_TRUE(run.change(Set{id, "mass", {4}}).empty());
    MALLOY_CHECK_TRUE(value("Ix") == (Values{2, 4, 5}) && value("hx") == (Values{0.5, 0.6, 0.7}));
    MALLOY_CHECK_TRUE(run.change(Set{id, "mass", {0.3}}).empty());
    const Values light = value("Ix");
    MALLOY_CHECK_NEAR(light[1] / light[0], 2.0, 1e-15);
    MALLOY_CHECK_NEAR(light[2] / light[0], 2.5, 1e-15);
    MALLOY_CHECK_NEAR(light[0], 0.15, 1e-16);
    // The box it touches with is another matter.
    MALLOY_CHECK_TRUE(run.change(Set{id, "hx", {1, 2, 3}}).empty());
    MALLOY_CHECK_TRUE(value("Ix") == light && value("mass") == Values{0.3});
    // The moments can be set, and a solid body has to be able to have them.
    MALLOY_CHECK_TRUE(run.change(Set{id, "Ix", {3, 4, 5}}).empty());
    MALLOY_CHECK_TRUE(value("Ix") == (Values{3, 4, 5}) && value("hx") == (Values{1, 2, 3}));
    const auto refusal = [&](const Set& set)
    {
        const std::vector<Problem> found = run.change(set);
        return found.empty() ? "it was taken" : found[0].field + ": " + found[0].reason;
    };
    MALLOY_CHECK_TRUE(refusal({id, "Ix", {1, 1, 3}}).starts_with("Ix: one moment of inertia is"));
    MALLOY_CHECK_EQ(refusal({id, "Ix", {1, 1, 0}}),
                    std::string{"Ix: moments of inertia must be above 0"});
    for (const double none : {0.0, -1.0})
    {
        MALLOY_CHECK_EQ(refusal({id, "hx", {1, none, 1}}),
                        std::string{"hx: half-widths must be above 0"});
        MALLOY_CHECK_EQ(refusal({id, "mass", {none}}), std::string{"mass: mass must be above 0"});
    }
    MALLOY_CHECK_TRUE(refusal({id, "mass", {1e308}}).starts_with("mass: "));
    // A box keeps to its own rule.
    Id box = no_id;
    run.add(made(ObjectKind::Box3, {{"mass", {3}}, {"hx", {1, 2, 3}}, {"px", {9, 0, 4}}}), {},
            &box);
    run.change(Set{box, "mass", {6}});
    MALLOY_CHECK_NEAR(run.worlds().rigid()->bodies()[1].inertia.x, 26.0, 1e-12);

    // One that comes to have the moments of its box is still what it was made as.
    const Vec3 of_box = malloy::rigid::box_inertia({1, 2, 3}, 0.3);
    MALLOY_CHECK_TRUE(run.change(Set{id, "Ix", {of_box.x, of_box.y, of_box.z}}).empty());
    MALLOY_CHECK_TRUE(run.worlds().object(id)->kind == ObjectKind::Shape3);
    MALLOY_CHECK_TRUE(run.now().things[0].object.kind == ObjectKind::Shape3);
    MALLOY_CHECK_TRUE(run.now().things[1].object.kind == ObjectKind::Box3);

    // The inspector says what it touches with, and of a box it says what it always did.
    const auto touches = [&](Id of)
    {
        for (const auto& row : run.inspect(of))
        {
            if (row.label == "Collision shape")
            {
                return row.text;
            }
        }
        return std::string{};
    };
    MALLOY_CHECK_EQ(touches(id), std::string{"One box around its balance point"});
    MALLOY_CHECK_EQ(touches(box), std::string{"Box"});
    // Nobody makes it larger by hand, since its picture would stay as it is.
    MALLOY_CHECK_TRUE(!size_of(run.worlds(), id) && size_of(run.worlds(), box));

    // It lands on its box: the lowest corner of that, and not anything of its shape.
    Timeline landing = begun(scene);
    landing.add(
        made(ObjectKind::Shape3,
             {{"mass", {2}}, {"Ix", {1, 1, 1}}, {"hx", {0.5, 0.6, 0.7}}, {"px", {0, 0, 1}}}));
    landing.go_to(static_cast<std::uint64_t>(5.0 / landing.worlds().dt()));
    MALLOY_CHECK_NEAR(landing.worlds().rigid()->bodies()[0].position.z, 0.7, 1e-3);

    // A scenario in memory that had such a body came out as a box and lost its moments.
    malloy::scenario::Scenario s;
    s.type = ScenarioType::Rigid3D;
    s.rigid_bodies3d = {landing.worlds().rigid()->bodies()[0]};
    const Scene from_memory = open_draft(malloy::scenario::make_draft(s));
    MALLOY_CHECK_TRUE(from_memory.things[0].object.kind == ObjectKind::Shape3);
    const Timeline again = begun(from_memory);
    MALLOY_CHECK_TRUE(again.worlds().rigid()->bodies()[0].inertia.x == 1.0);
    return 0;
}
} // namespace

int model_tests()
{
    return test_names_of_files() != 0 || test_what_is_kept_of_a_model() != 0 ||
                   test_what_is_drawn_as_a_model() != 0 || test_models_in_a_run() != 0 ||
                   test_models_in_a_file() != 0 || test_sha256() != 0 ||
                   test_files_beside_the_scene() != 0 || test_a_thrown_hammer() != 0 ||
                   test_bodies_of_models() != 0 || test_a_shape_in_a_run() != 0
               ? 1
               : 0;
}
