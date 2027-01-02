#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/model/check.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/model_files.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// The whole way from the bytes of a file to a body in a run, by the two libraries that do not
// know each other (ADR 0031).
namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;

// What one of them may take, the other may keep.
static_assert(gltf::max_bytes == scene::max_model_bytes);
static_assert(gltf::max_parts == scene::max_model_parts);

// The scene file of a run with its models beside it, in a folder that is gone afterwards.
struct Folder
{
    std::filesystem::path path = std::filesystem::temp_directory_path() /
                                 ("malloy_gltf_tests_" + std::to_string(std::random_device{}()));
    Folder() { std::filesystem::create_directories(path); }
    ~Folder()
    {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    Folder(const Folder&) = delete;
    Folder& operator=(const Folder&) = delete;
    std::string scene() const { return (path / "crate.mscene").string(); }
};

int from_a_file_to_a_run()
{
    // A crate of 1 by 2 by 3 m, drawn at half its size and off the middle of its file.
    const Bytes file = box_file(0.5F, 1.0F, 1.5F, ",\"translation\":[4,5,6]").glb();
    gltf::Read read = gltf::read(file);
    MALLOY_CHECK_TRUE(read.ok());
    const std::string nothing = gltf::resize(read.model, 2.0);
    MALLOY_CHECK_EQ(nothing, std::string{});
    const gltf::Solid solid = gltf::solid(read.model, std::vector<std::size_t>{0});
    const model::Weight weight =
        model::weigh(solid.mesh, solid.trouble, std::vector<Real>{100.0});
    MALLOY_CHECK_TRUE(solid.ok() && weight.known);

    scene::Scene start = scene::blank_scene(scenario::ScenarioType::Rigid3D, scenario::Units::SI);
    scene::Timeline run = scene::Timeline::begin(start).run.value();
    const std::string hash = scene::sha256(file);
    const scene::Timeline::Kept kept =
        run.keep_model({0, "Crate", scene::file_name_for("Crate.glb", hash), hash, file.size(),
                        2.0, read.model.copyright});
    MALLOY_CHECK_TRUE(kept.ok());

    // Its lowest face comes to stand on the floor, and its middle over 0, 0.
    const model::Box& box = read.model.box;
    const Vec3 place{-(box.low.x + box.high.x) / 2, -(box.low.y + box.high.y) / 2, -box.low.z};
    const std::vector<Vec3>& points = read.model.parts[0].points;
    const scene::ModelBody made = scene::make_body(weight.total, points, kept.id, {0}, place);
    MALLOY_CHECK_EQ(made.problem, std::string{});
    const scene::Id id = run.new_id();
    // One by one: GCC 15 takes the empty origin in a braced list for one that was never set.
    scene::Thing crate;
    crate.id = id;
    crate.name = "Crate";
    crate.object = made.object;
    crate.shown = made.shown;
    MALLOY_CHECK_TRUE(run.change(scene::Add{crate}).empty());

    // 600 kg, and the moments and half-widths of that box, each at its own axis.
    const rigid::RigidBody3D body = run.worlds().rigid()->bodies()[0];
    MALLOY_CHECK_NEAR(body.mass, 600.0, 1e-3);
    std::array<Real, 3> half{body.half_extents.x, body.half_extents.y, body.half_extents.z};
    const Vec3 of_box = rigid::box_inertia(body.half_extents, body.mass);
    MALLOY_CHECK_NEAR(body.inertia.x, of_box.x, 1e-3);
    MALLOY_CHECK_NEAR(body.inertia.y, of_box.y, 1e-3);
    MALLOY_CHECK_NEAR(body.inertia.z, of_box.z, 1e-3);
    std::sort(half.begin(), half.end());
    MALLOY_CHECK_NEAR(half[0], 0.5, 1e-6);
    MALLOY_CHECK_NEAR(half[1], 1.0, 1e-6);
    MALLOY_CHECK_NEAR(half[2], 1.5, 1e-6);

    // Every point stands where it was drawn, and still does when it has stood there a while.
    const auto furthest_off = [&](const scene::Timeline& of)
    {
        Real most = 0.0;
        for (const Vec3& point : points)
        {
            most = std::max(most,
                            math::distance(scene::point_of_model(of.worlds().rigid()->bodies()[0],
                                                                 of.shown(id), point),
                                           place + point));
        }
        return most;
    };
    MALLOY_CHECK_TRUE(furthest_off(run) < 1e-12);
    MALLOY_CHECK_TRUE(run.go_to(500) == sim_core::StepStatus::Ok);
    MALLOY_CHECK_TRUE(furthest_off(run) < 1e-4);

    // Saved and opened it is the same run, and the file beside it gives the same model.
    const Folder folder;
    const scene::SceneFile saved = scene::to_file(run);
    MALLOY_CHECK_EQ(
        scene::save_models(folder.scene(), scene::models_in_use(saved.record), {{hash, file}}),
        std::string{});
    MALLOY_CHECK_EQ(scene::save_scene(folder.scene(), saved, false), std::string{});
    scene::OpenedScene opened = scene::open_scene_file(folder.scene());
    MALLOY_CHECK_TRUE(opened.run.has_value());
    opened.run->go_to(500);
    MALLOY_CHECK_TRUE(opened.run->worlds().print() == run.worlds().print());
    const scene::OpenedModel there =
        scene::open_model(folder.scene(), opened.run->models().front());
    MALLOY_CHECK_TRUE(there.ok() && there.bytes == file);
    MALLOY_CHECK_EQ(opened.run->models().front().scale, 2.0);
    return 0;
}
} // namespace

int in_a_scene() { return from_a_file_to_a_run(); }
} // namespace gltf_test
