// Making a thing larger and smaller by hand: what stays where it is, and what stays as it is.
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <malloy/rigid/rigid3d_world.hpp>
#include <malloy/scene/sizes.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using malloy::math::length;

Timeline opened(const char* file)
{
    const malloy::scenario::LoadResult loaded =
        malloy::scenario::load_scenario_file(std::string{MALLOY_SCENARIO_DIR} + "/" + file);
    return begun(open_draft(malloy::scenario::make_draft(loaded.scenario, {}, {})));
}

Vec3 side_at(const Size& size, std::size_t side, double outward)
{
    return size.center + size.sides[side] * (outward * size.across[side] * 0.5);
}

double lowest(const Size& size) // worked out on its own, and not from foot()
{
    double down = 0.0;
    for (std::size_t i = 0; i < 3; ++i)
    {
        down += std::abs(size.sides[i].z) * size.across[i] * 0.5;
    }
    return size.center.z - (size.round ? size.across[0] * 0.5 : down);
}

// A box that is turned about a slanted axis, and both sides of each of its directions.
int test_sides_of_a_box()
{
    Timeline run = opened("box_stack.scn");
    const Id box = run.worlds().ids(EntityKind::Body).front();
    MALLOY_CHECK_TRUE(run.change(Set{box, "turn", {1.0, 2.0, -0.5, 0.8}}).empty());
    const double mass = run.worlds().rigid()->bodies()[0].mass;
    const Size before = size_of(run.worlds(), box).value();
    MALLOY_CHECK_FALSE(before.round);
    MALLOY_CHECK_NEAR(before.across[0], 0.8, 1e-15);
    MALLOY_CHECK_TRUE(std::abs(before.sides[0].z) > 0.1); // it does slant
    for (std::size_t side = 0; side < 3; ++side)
    {
        for (const double outward : {-1.0, 1.0})
        {
            for (const double across : {0.05, 2.5})
            {
                const std::vector<Change> group = with_side(before, box, side, outward, across);
                MALLOY_CHECK_EQ(group.size(), std::size_t{2});
                MALLOY_CHECK_TRUE(run.change(group).empty());
                const Size after = size_of(run.worlds(), box).value();
                MALLOY_CHECK_NEAR(after.across[side], across, 1e-15);
                MALLOY_CHECK_TRUE(length(side_at(after, side, -outward) -
                                         side_at(before, side, -outward)) < 1e-12);
                for (const std::size_t other : {(side + 1) % 3, (side + 2) % 3})
                {
                    MALLOY_CHECK_TRUE(after.across[other] == before.across[other]);
                }
                const auto& body = run.worlds().rigid()->bodies()[0];
                MALLOY_CHECK_TRUE(body.mass == mass);
                // m/3 (b^2 + c^2) with its half-widths: the same mass, spread otherwise.
                const Vec3& half = body.half_extents;
                MALLOY_CHECK_NEAR(body.inertia.x,
                                  mass / 3.0 * (half.y * half.y + half.z * half.z), 1e-9);
                MALLOY_CHECK_TRUE(run.undo() == malloy::sim_core::StepStatus::Ok); // both in one step
                MALLOY_CHECK_TRUE(size_of(run.worlds(), box)->across == before.across);
                MALLOY_CHECK_TRUE(length(size_of(run.worlds(), box)->center - before.center) ==
                                  0.0);
            }
        }
    }

    // All of it, which still stands where it stood.
    for (const double factor : {0.25, 3.0})
    {
        MALLOY_CHECK_TRUE(run.change(scaled(before, box, factor)).empty());
        const Size after = size_of(run.worlds(), box).value();
        for (std::size_t i = 0; i < 3; ++i)
        {
            MALLOY_CHECK_NEAR(after.across[i], before.across[i] * factor, 1e-12);
        }
        MALLOY_CHECK_NEAR(lowest(after), lowest(before), 1e-12);
        MALLOY_CHECK_TRUE(length(foot(after) - foot(before)) < 1e-12);
        MALLOY_CHECK_TRUE(after.center.x == before.center.x && after.center.y == before.center.y);
        MALLOY_CHECK_TRUE(run.undo() == malloy::sim_core::StepStatus::Ok);
    }
    return 0;
}

// Balls: of a rigid world, and of a gas. A solid one has 2/5 m r^2, and its mass stays.
int test_balls()
{
    for (const char* const file : {"rolling_sphere.scn", "hard_sphere_gas.scn"})
    {
        Timeline run = opened(file);
        const Id ball = run.worlds().ids(EntityKind::Body).front();
        const Size before = size_of(run.worlds(), ball).value();
        MALLOY_CHECK_TRUE(before.round && before.across[0] > 0.0);
        MALLOY_CHECK_TRUE(before.across[1] == before.across[0]);
        const double across = before.across[0] * 0.5;
        MALLOY_CHECK_TRUE(run.change(with_side(before, ball, 1, -1.0, across)).empty());
        const Size after = size_of(run.worlds(), ball).value();
        MALLOY_CHECK_NEAR(after.across[2], across, 1e-15);
        MALLOY_CHECK_TRUE(length(side_at(after, 1, 1.0) - side_at(before, 1, 1.0)) < 1e-12);
        if (const auto* const world = run.worlds().rigid())
        {
            const auto& body = world->bodies()[0];
            MALLOY_CHECK_NEAR(body.inertia.y, 0.4 * body.mass * across * across * 0.25, 1e-12);
            MALLOY_CHECK_TRUE(body.mass == 1.0);
        }
        MALLOY_CHECK_TRUE(run.undo() == malloy::sim_core::StepStatus::Ok);
        MALLOY_CHECK_TRUE(run.change(scaled(before, ball, 0.5)).empty());
        MALLOY_CHECK_NEAR(lowest(size_of(run.worlds(), ball).value()), lowest(before), 1e-12);
    }
    return 0;
}

// What has no size that could be changed, and a size that cannot be.
int test_without_a_size()
{
    for (const char* const file :
         {"inclined_orbits.scn", "spring_tetrahedron.scn", "magnetic_helix.scn"})
    {
        const Timeline run = opened(file);
        for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring})
        {
            for (const Id id : run.worlds().ids(kind))
            {
                MALLOY_CHECK_FALSE(size_of(run.worlds(), id).has_value());
            }
        }
    }
    Timeline run = opened("box_stack.scn");
    MALLOY_CHECK_FALSE(size_of(run.worlds(), run.worlds().ids(EntityKind::Plane).front()));
    MALLOY_CHECK_FALSE(size_of(run.worlds(), no_id));
    const Id box = run.worlds().ids(EntityKind::Body).front();
    const Size size = size_of(run.worlds(), box).value();
    for (const double across : {0.0, -1.0, std::nan("")})
    {
        MALLOY_CHECK_FALSE(run.change(with_side(size, box, 0, 1.0, across)).empty());
    }
    MALLOY_CHECK_TRUE(run.changes().empty());
    return 0;
}
} // namespace

int sizes_tests();
int sizes_tests()
{
    return test_sides_of_a_box() != 0 || test_balls() != 0 || test_without_a_size() != 0 ? 1 : 0;
}
