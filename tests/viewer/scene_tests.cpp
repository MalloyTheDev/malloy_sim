// Scenes in the viewer: the two kinds of file it opens, what is still to be saved, and a road
// with its land and its cars (docs/12, section 11).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/draft.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/view3d/road.hpp>

#include <test_check.hpp>

#include "hands.hpp"
#include "land.hpp"
#include "playback.hpp"
#include "scenes.hpp"

int run_scene_tests();

namespace
{
namespace fs = std::filesystem;
namespace scenario = malloy::scenario;
namespace scene = malloy::scene;
namespace view3d = malloy::view3d;
using malloy::math::Vec2;
using malloy::math::Vec3;
using scene::Id;
using viewer::Playback;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;
const std::string scene_dir = MALLOY_SCENE_DIR;

Playback opened(const std::string& path)
{
    const viewer::LoadedFile file = viewer::load_file(path);
    return std::move(Playback::begin(file.start.value(), std::nullopt, 0.0).run).value();
}

int test_both_kinds_of_file()
{
    const viewer::LoadedFile old = viewer::load_file(scenario_dir + "/box_stack.scn");
    MALLOY_CHECK_TRUE(old.status == scenario::LoadStatus::Ok && old.start.has_value());
    MALLOY_CHECK_TRUE(old.type == scenario::ScenarioType::Rigid3D);
    MALLOY_CHECK_TRUE(old.start->file.record.changes.empty() && old.start->file.tick == 0);
    MALLOY_CHECK_FALSE(viewer::first_paragraph(old.start->file.record.start.notes).empty());

    const viewer::LoadedFile road = viewer::load_file(scene_dir + "/car_braking.mscene");
    MALLOY_CHECK_TRUE(road.status == scenario::LoadStatus::Ok && road.start.has_value());
    MALLOY_CHECK_TRUE(road.type == scenario::ScenarioType::Cars);
    MALLOY_CHECK_EQ(road.start->file.record.changes.size(), std::size_t{2});
    MALLOY_CHECK_FALSE(road.start->file.checks.empty());
    MALLOY_CHECK_TRUE(road.start->scenario.steps > 0);

    // A 2D file says what it is, and has nothing for the viewer to begin with.
    const viewer::LoadedFile flat = viewer::load_file(scenario_dir + "/two_body.scn");
    MALLOY_CHECK_TRUE(flat.status == scenario::LoadStatus::Ok && !flat.start);
    MALLOY_CHECK_TRUE(flat.type == scenario::ScenarioType::NBody);
    for (const char* missing : {"/none.scn", "/none.mscene"})
    {
        const viewer::LoadedFile none = viewer::load_file(scene_dir + missing);
        MALLOY_CHECK_TRUE(!none.start && !none.error.empty());
        MALLOY_CHECK_TRUE(none.status == scenario::LoadStatus::ParseError);
    }

    const std::vector<scenario::TemplateInfo> all = viewer::list_scene_files(scene_dir);
    MALLOY_CHECK_TRUE(all.size() >= 7);
    for (const scenario::TemplateInfo& info : all)
    {
        MALLOY_CHECK_EQ(info.error, std::string{});
        MALLOY_CHECK_FALSE(info.description.empty());
        MALLOY_CHECK_TRUE(info.entities > 0 && info.dt > 0.0 && info.duration > 0.0);
        const viewer::LoadedFile read = viewer::load_file(info.path);
        MALLOY_CHECK_TRUE(read.start.has_value() == viewer::has_picture(info.type));
        MALLOY_CHECK_TRUE(read.start || read.error.find("no picture here yet") != std::string::npos);
    }
    MALLOY_CHECK_TRUE(viewer::list_scene_files(scene_dir + "/no/such").empty());

    MALLOY_CHECK_EQ(viewer::first_paragraph("\n  \nOne\ntwo.\n\nThree"), std::string{"One two."});
    MALLOY_CHECK_EQ(viewer::first_paragraph(""), std::string{});
    return 0;
}

// What is opened runs as the scene does, its changes included, and a change or other settings
// are unsaved until somebody saves them.
int test_what_is_unsaved()
{
    Playback run = opened(scene_dir + "/car_braking.mscene");
    MALLOY_CHECK_FALSE(run.unsaved());
    run.go_to(300, 0.0);
    run.advance(0.0, std::nullopt);
    MALLOY_CHECK_EQ(run.tick(), std::uint64_t{300});
    const auto file = scene::open_scene_file(scene_dir + "/car_braking.mscene");
    scene::Timeline plain = file.run.value();
    plain.go_to(300);
    MALLOY_CHECK_EQ(run.worlds().print(), plain.worlds().print());
    MALLOY_CHECK_FALSE(run.scene().differs().has_value());

    const Id car = run.worlds().ids(scenario::EntityKind::Body).front();
    MALLOY_CHECK_TRUE(run.change({scene::Set{car, "throttle", {1.0}}}, {}).empty());
    MALLOY_CHECK_TRUE(run.unsaved());
    MALLOY_CHECK_EQ(run.new_edits(), std::size_t{1}); // and not those the file has
    run.mark_saved();
    MALLOY_CHECK_EQ(run.new_edits(), std::size_t{0});
    MALLOY_CHECK_FALSE(run.unsaved());
    run.undo(0.0);
    MALLOY_CHECK_TRUE(run.unsaved());
    run.redo(0.0);
    run.advance(0.0, std::nullopt);
    MALLOY_CHECK_FALSE(run.unsaved());

    // Begun again with another timestep it is another run, which no file has.
    scenario::Scenario finer = run.scenario();
    finer.simulation.dt *= 0.5;
    Playback again = std::move(run.again(finer, std::nullopt, 0.0).run).value();
    MALLOY_CHECK_TRUE(again.unsaved());
    MALLOY_CHECK_EQ(run.same_moment(100, finer), std::uint64_t{200});
    // With the old one put back it is the run that the file has.
    MALLOY_CHECK_FALSE(again.again(run.scenario(), std::nullopt, 0.0).run->unsaved());
    again.mark_saved();
    MALLOY_CHECK_FALSE(again.unsaved());

    // So is a copy that is gone back to.
    Playback other = opened(scene_dir + "/car_braking.mscene");
    other.change({scene::Set{car, "mass", {1500.0}}}, {});
    other.mark_saved();
    other.go_to(0, 0.0);
    other.step(0.0);
    other.go_to(0, 0.0);
    other.change({scene::Set{car, "mass", {1600.0}}}, {});
    MALLOY_CHECK_FALSE(other.copies().empty());
    other.mark_saved();
    other.open_copy(0, 0.0);
    MALLOY_CHECK_TRUE(other.unsaved());
    return 0;
}

// A hand on a car: along the road in round numbers, on the slope too, and no other way.
int test_a_hand_on_a_car()
{
    using view3d::Handle;
    using viewer::Grip;
    using viewer::Hands;
    using viewer::Tool;
    Playback run = opened(scene_dir + "/car_over_a_hill.mscene");
    const Id car = run.worlds().ids(scenario::EntityKind::Body).front();
    MALLOY_CHECK_TRUE(run.change({scene::Set{car, "position", {250.0}}}, {}).empty());
    const auto number = [&](const scene::Worlds& worlds, const char* field) {
        return scenario::values_of(worlds.object(car).value(), field)[0];
    };
    const Vec3 middle = view3d::car_center(*run.worlds().cars(), 0);
    view3d::PickView view;
    view.camera.target = middle;
    view.camera.position = middle + Vec3{6.0, -14.0, 5.0};
    view.camera.near_plane = 0.1;
    view.camera.far_plane = 1000.0;
    view.viewport_height_pixels = 700.0;
    const auto seen = [&view](const Vec3& p) {
        const Vec3 at = view3d::project(view.camera, view.aspect, p);
        return Vec2{at.x, at.y};
    };

    Hands hands;
    const viewer::ToolMarks marks = hands.marks(Tool::Move, run, car, view);
    MALLOY_CHECK_EQ(marks.handles.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(marks.handles[0].part == Handle::X);
    // The handle is on the car as it is drawn, in its lane.
    MALLOY_CHECK_NEAR(marks.handles[0].points.front().y, seen(middle).y, 0.05);

    hands.take({Grip::Act::Take, Handle::X, seen(middle), false}, Tool::Move, run, car, view);
    hands.take({Grip::Act::Hold, Handle::None, seen(middle + Vec3{3.0, 0.0, 0.0}), false},
               Tool::Move, run, car, view);
    const double moved = number(hands.shown(run), "position");
    MALLOY_CHECK_NEAR(moved, 250.0 + 3.0 * std::sqrt(1.0036), 0.02);
    MALLOY_CHECK_NEAR(std::remainder(moved, 0.005), 0.0, 1e-9); // a number to read
    MALLOY_CHECK_TRUE(hands.marks(Tool::Move, run, car, view).words.ends_with(" m along the road"));
    MALLOY_CHECK_EQ(number(run.worlds(), "position"), 250.0);
    const auto change = hands.take({Grip::Act::LetGo, Handle::None,
                                    seen(middle + Vec3{3.0, 0.0, 0.0}), false},
                                   Tool::Move, run, car, view);
    MALLOY_CHECK_TRUE(!change.empty() && run.change(change, {}).empty());
    MALLOY_CHECK_EQ(number(run.worlds(), "position"), moved);

    // How fast: the arrow goes along the slope, and only its length counts.
    const double before = number(run.worlds(), "velocity");
    const viewer::ToolMarks arrow = hands.marks(Tool::Throw, run, car, view);
    const Vec2 tip = arrow.handles.front().points.back();
    hands.take({Grip::Act::Take, Handle::Free, tip, false}, Tool::Throw, run, car, view);
    hands.take({Grip::Act::Hold, Handle::None, Vec2{tip.x - 0.1, tip.y + 0.2}, false}, Tool::Throw,
               run, car, view);
    MALLOY_CHECK_TRUE(number(hands.shown(run), "velocity") < before);
    MALLOY_CHECK_TRUE(number(hands.shown(run), "position") == moved);
    hands.look_ahead(Tool::Throw, run, car, std::nullopt);
    MALLOY_CHECK_FALSE(hands.marks(Tool::Throw, run, car, view).path.empty());
    return 0;
}

// --- the land ---

int whole(const viewer::Shape& shape, bool marked)
{
    const std::size_t count = shape.places.size() / 3;
    MALLOY_CHECK_TRUE(count > 0 && count <= 65536);
    MALLOY_CHECK_EQ(shape.places.size(), 3 * count);
    MALLOY_CHECK_EQ(shape.normals.size(), 3 * count);
    MALLOY_CHECK_TRUE(!marked || shape.marks.size() == 2 * count);
    MALLOY_CHECK_TRUE(!shape.indices.empty() && shape.indices.size() % 3 == 0);
    MALLOY_CHECK_TRUE(*std::max_element(shape.indices.begin(), shape.indices.end()) < count);
    for (std::size_t i = 0; i < count; ++i)
    {
        const double x = shape.normals[3 * i];
        const double y = shape.normals[3 * i + 1];
        const double z = shape.normals[3 * i + 2];
        MALLOY_CHECK_NEAR(std::sqrt(x * x + y * y + z * z), 1.0, 1e-4);
        MALLOY_CHECK_TRUE(std::isfinite(shape.places[3 * i]) &&
                          std::isfinite(shape.places[3 * i + 1]) &&
                          std::isfinite(shape.places[3 * i + 2]));
    }
    return 0;
}

// Six times the volume inside, which is above 0 when every triangle faces outward.
double volume(const viewer::Shape& shape)
{
    double sum = 0.0;
    const auto place = [&](std::size_t i) {
        return Vec3{shape.places[3 * i], shape.places[3 * i + 1], shape.places[3 * i + 2]};
    };
    for (std::size_t t = 0; t < shape.indices.size(); t += 3)
    {
        sum += malloy::math::dot(place(shape.indices[t]),
                                 malloy::math::cross(place(shape.indices[t + 1]),
                                                     place(shape.indices[t + 2])));
    }
    return sum;
}

int test_shapes()
{
    for (const auto& [shape, marked] :
         {std::pair{viewer::car_shape(), true}, std::pair{viewer::wheel_shape(), false},
          std::pair{viewer::crown_shape(true), false}, std::pair{viewer::crown_shape(false), false},
          std::pair{viewer::trunk_shape(), false}})
    {
        MALLOY_CHECK_EQ(whole(shape, marked), 0);
        MALLOY_CHECK_TRUE(volume(shape) > 0.0);
    }
    // The car fills the box that a click is measured against, but for its mirrors.
    const viewer::Shape car = viewer::car_shape();
    double length = 0.0;
    double height = 0.0;
    double width = 0.0;
    for (std::size_t i = 0; i < car.places.size(); i += 3)
    {
        length = std::max(length, std::abs(static_cast<double>(car.places[i])));
        width = std::max(width, std::abs(static_cast<double>(car.places[i + 1])));
        height = std::max(height, static_cast<double>(car.places[i + 2]));
    }
    MALLOY_CHECK_NEAR(length, view3d::shown_car.x, 0.01);
    MALLOY_CHECK_NEAR(height, 2.0 * view3d::shown_car.z, 0.02);
    MALLOY_CHECK_TRUE(width >= view3d::shown_car.y - 0.02 && width < view3d::shown_car.y + 0.15);
    return 0;
}

view3d::Camera looking_at(const Vec3& target, double away = 12.0)
{
    view3d::Camera camera;
    camera.target = target;
    camera.position = target + Vec3{0.0, -away, 0.0};
    return camera;
}

int test_names()
{
    MALLOY_CHECK_TRUE(viewer::is_scene_path("a.mscene") && viewer::is_scene_path("x/A.MScene"));
    MALLOY_CHECK_FALSE(viewer::is_scene_path(".mscene") || viewer::is_scene_path("a.scn") ||
                       viewer::is_scene_path(""));
    return 0;
}

int test_land()
{
    const Playback run = opened(scene_dir + "/car_over_a_hill.mscene");
    const malloy::cars::CarWorld& world = *run.worlds().cars();
    viewer::Landscape landscape;
    const viewer::Land first = landscape.round(world, looking_at({300.0, 0.0, 12.0}));
    for (const viewer::Shape* shape : {&first.ground, &first.road, &first.fittings})
    {
        MALLOY_CHECK_EQ(whole(*shape, true), 0);
    }
    MALLOY_CHECK_FALSE(first.trees.empty());

    // The road that is drawn is the road of the run, to what a float can say.
    for (std::size_t i = 0; i < first.road.places.size(); i += 3)
    {
        const double x = first.base.x + static_cast<double>(first.road.places[i]);
        const double z = first.base.z + static_cast<double>(first.road.places[i + 2]);
        MALLOY_CHECK_NEAR(z, world.road().height(world.road().position(x)), 2e-3);
        MALLOY_CHECK_NEAR(std::abs(static_cast<double>(first.road.places[i + 1])),
                          view3d::road_half_width(1), 1e-5);
    }
    // No part of the land and no tree is on it.
    for (std::size_t i = 0; i < first.ground.places.size(); i += 3)
    {
        MALLOY_CHECK_TRUE(std::abs(static_cast<double>(first.ground.places[i + 1])) >
                          first.half_width - 0.1);
    }
    for (const viewer::Tree& tree : first.trees)
    {
        MALLOY_CHECK_TRUE(std::abs(static_cast<double>(tree.y)) > first.half_width + 5.0);
    }

    // A tree stands in the land as it is drawn, and not over it.
    for (const viewer::Tree& tree : first.trees)
    {
        double least = 1e9;
        for (std::size_t t = 0; t < first.ground.indices.size(); t += 3)
        {
            const auto corner = [&](std::size_t k) {
                const std::size_t v = 3 * static_cast<std::size_t>(first.ground.indices[t + k]);
                return Vec3{first.ground.places[v], first.ground.places[v + 1],
                            first.ground.places[v + 2]};
            };
            const Vec3 a = corner(0);
            const Vec3 b = corner(1) - a;
            const Vec3 c = corner(2) - a;
            const double whole_area = b.x * c.y - b.y * c.x;
            const double px = static_cast<double>(tree.x) - a.x;
            const double py = static_cast<double>(tree.y) - a.y;
            const double u = (px * c.y - py * c.x) / whole_area;
            const double v = (b.x * py - b.y * px) / whole_area;
            if (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
            {
                least = std::min(least, a.z + b.z * u + c.z * v - static_cast<double>(tree.z));
            }
        }
        MALLOY_CHECK_TRUE(least < 0.5 && least > 0.05);
    }

    // It is made again only when the view has gone on a little, and then the same trees
    // stand in the same places.
    MALLOY_CHECK_EQ(landscape.round(world, looking_at({303.0, 5.0, 12.0})).made, first.made);
    const viewer::Land& next = landscape.round(world, looking_at({330.0, 0.0, 12.0}));
    MALLOY_CHECK_TRUE(next.made != first.made);
    std::size_t again = 0;
    for (const viewer::Tree& tree : first.trees)
    {
        again += std::any_of(next.trees.begin(), next.trees.end(), [&](const viewer::Tree& t) {
            return std::abs(t.x - tree.x) < 0.01F && std::abs(t.y - tree.y) < 0.01F &&
                   t.height == tree.height;
        });
    }
    MALLOY_CHECK_TRUE(again * 10 > first.trees.size() * 8);
    MALLOY_CHECK_NEAR(landscape.height(world, 330.0, 0.0),
                      world.road().height(world.road().position(330.0)), 1e-9);

    // Other stretches make another land at once.
    malloy::cars::CarWorld flat{{0.01}, {}, world.cars()};
    const std::uint64_t hilly = next.made;
    const viewer::Land level = landscape.round(flat, looking_at({330.0, 0.0, 0.0}));
    MALLOY_CHECK_TRUE(level.made != hilly);
    // And so does another scene, whose first land is not taken for the one before.
    viewer::Landscape other;
    MALLOY_CHECK_TRUE(other.round(world, looking_at({330.0, 0.0, 12.0})).made != level.made);

    // At the limit of two sizes it is not made again and again.
    const std::uint64_t at_limit = landscape.round(world, looking_at({330.0, 0.0, 12.0}, 641.0)).made;
    MALLOY_CHECK_EQ(landscape.round(world, looking_at({330.0, 0.0, 12.0}, 639.0)).made, at_limit);

    // An eye that is over the land is over the land as it is drawn.
    viewer::Landscape there;
    there.round(world, looking_at({300.0, 0.0, 12.0}));
    for (std::size_t t = 0; t < first.ground.indices.size(); t += 3)
    {
        Vec3 middle;
        for (const std::size_t k : {t, t + 1, t + 2})
        {
            const std::size_t v = 3 * static_cast<std::size_t>(first.ground.indices[k]);
            middle += Vec3{first.ground.places[v], first.ground.places[v + 1],
                           first.ground.places[v + 2]} /
                      3.0;
        }
        middle += first.base;
        MALLOY_CHECK_TRUE(there.height(world, middle.x, middle.y) > middle.z - 0.1);
    }

    // From far away there is more of it, and a car that got lost has none, in good time.
    const viewer::Land wide = landscape.round(world, looking_at({300.0, 0.0, 12.0}, 8000.0));
    MALLOY_CHECK_TRUE(wide.reach >= 20000.0 && first.reach < 2000.0);
    for (const double x : {5000.0, -1e6, 1e13, 1e21, -1e300})
    {
        for (const double away : {12.0, 1e9})
        {
            const viewer::Land land = landscape.round(world, looking_at({x, 0.0, 0.0}, away));
            MALLOY_CHECK_EQ(whole(land.ground, true), 0);
            MALLOY_CHECK_EQ(whole(land.road, true), 0);
            MALLOY_CHECK_TRUE(land.fittings.places.size() > 0 && land.trees.size() < 3000);
        }
    }
    return 0;
}
} // namespace

int run_scene_tests()
{
    return test_both_kinds_of_file() != 0 || test_what_is_unsaved() != 0 ||
                   test_a_hand_on_a_car() != 0 || test_shapes() != 0 || test_names() != 0 || test_land() != 0
               ? 1
               : 0;
}
