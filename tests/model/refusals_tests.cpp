#include "helpers.hpp"

#include <test_check.hpp>

#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

// What a tool or a modifier can't do on a mesh that is sound: it has to say so in the words
// meant for it, and the mesh has to stay as it was to the last bit. Numbers and names that
// are wrong by themselves are in judging_tests.cpp.
namespace
{
using namespace model_tests;

bool says(const Mesh& mesh, const Step& step, const char* words)
{
    Mesh work = mesh;
    const std::string problem = apply(work, step);
    if (problem.find(words) == std::string::npos)
    {
        std::cerr << tool_name(step.tool) << " said \"" << problem << "\", not \"" << words
                  << "\"\n";
        return false;
    }
    return same_bits(work, mesh);
}

bool says(const Mesh& mesh, const Modifier& modifier, const char* words)
{
    const Made made = apply(mesh, modifier);
    if (made.problem.find(words) == std::string::npos)
    {
        std::cerr << "said \"" << made.problem << "\", not \"" << words << "\"\n";
        return false;
    }
    return same_bits(made.mesh, mesh);
}

// A plate of four squares, 2 by 2 m and 1 m thick.
Mesh plate()
{
    Mesh mesh = box(2, 2, 1);
    act(mesh, {Tool::RingCut, {}, {edge_near(mesh, {0, 1, 0.5})}, {}, {1, 0.5}});
    act(mesh, {Tool::RingCut, {}, {edge_near(mesh, {1, 0, 0.5})}, {}, {1, 0.5}});
    return mesh;
}

// The half of a box that Mirror would make whole at x = 0.
Mesh half_box()
{
    Mesh mesh = box(1, 1, 1, {0.5, 0, 0});
    act(mesh, {Tool::Delete, facing(mesh, {-1, 0, 0}), {}, {}, {}});
    return mesh;
}

int shapes_and_sizes()
{
    const Mesh mesh = box();
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Cylinder, {}, {}, {}, {0, 1, 8, 0, 0, 0}}, "radius and a"));
    MALLOY_CHECK_TRUE(
        says(mesh, {Tool::Cylinder, {}, {}, {}, {1, -1, 8, 0, 0, 0}}, "radius and a"));
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Ball, {}, {}, {}, {0, 4, 8, 0, 0, 0}}, "radius above 0"));
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Delete, all_faces(mesh), {}, {}, {}}, "whole model"));
    const std::vector<Id> across{facing(mesh, {1, 0, 0})[0], facing(mesh, {-1, 0, 0})[0]};
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Between, across, {}, {}, {0}}, "above 0"));
    const std::vector<Id> beside = facing(plate(), {0, 0, 1});
    MALLOY_CHECK_TRUE(
        says(plate(), {Tool::Between, {beside[0], beside[1]}, {}, {}, {0.5}}, "in one plane"));
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Join, {}, {}, all_points(mesh), {0, 0, 0, 0}}, "nothing"));
    return 0;
}

int pulls_and_insets()
{
    const Mesh mesh = box();
    std::vector<Id> lids = facing(mesh, {0, 0, 1});
    lids.push_back(facing(mesh, {0, 0, -1})[0]);
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Pull, lids, {}, {}, {0.1, 0, 0, 0, 0}}, "opposite"));
    const Mesh half = half_box();
    const std::vector<Id> top = facing(half, {0, 0, 1});
    MALLOY_CHECK_TRUE(says(half, {Tool::Pull, top, {}, {}, {0.1, 1, 0, 1, 1}}, "along it"));
    MALLOY_CHECK_TRUE(
        says(half, {Tool::Pull, all_faces(half), {}, {}, {0.1, 0, 0, 1, 1}}, "Use Move"));
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Inset, lids, {}, {}, {0, 0}}, "width"));
    MALLOY_CHECK_TRUE(says(mesh, {Tool::Inset, all_faces(mesh), {}, {}, {0.1, 0}}, "no rim"));
    return 0;
}

// A rounding as wide as the strip beside it leaves a triangle that lies flat on its neighbor.
int roundings()
{
    const auto cylinder = [](int sides) {
        Mesh mesh;
        act(mesh, {Tool::Cylinder, {}, {}, {}, {0.6, 1, static_cast<Real>(sides), 0, 0, 0}});
        act(mesh, {Tool::Inset, facing(mesh, {0, 0, 1}), {}, {}, {0.03, 0}});
        return mesh;
    };
    for (const int sides : {5, 6, 8})
    {
        const Mesh mesh = cylinder(sides);
        for (Id e = 0; e < mesh.marks().size(); ++e)
        {
            Mesh work = mesh;
            const std::string why = apply(work, {Tool::Round, {}, {e}, {}, {0.02, 2}});
            const Trouble trouble = look_for_trouble(work);
            MALLOY_CHECK_TRUE(why.empty() ? trouble.inside_out.empty() : same_bits(work, mesh));
        }
    }
    return 0;
}

int cuts()
{
    const Mesh mesh = box();
    MALLOY_CHECK_TRUE(says(mesh,
                           {Tool::PlaneCut, facing(mesh, {0, 0, 1}), {}, {}, {0, 0, 0, 1, 0, 0, 1}},
                           "no faces"));
    MALLOY_CHECK_TRUE(
        says(mesh, {Tool::PlaneCut, {}, {}, {}, {-5, 0, 0, 1, 0, 0, 1}}, "everything away"));
    const Mesh hull = made_with(mesh, {Rule::Hollow, {0.1}, true});
    MALLOY_CHECK_TRUE(
        says(hull, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 1}}, "before Hollow"));
    // Without a piece cut off, or with the hole left open, a hollow model can be cut.
    Mesh split = hull;
    act(split, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(split), volume_of(hull), 1e-15);
    act(split, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 2}});
    return 0;
}

int modifiers()
{
    // Two squares gone that meet at one point.
    Mesh pinched = plate();
    act(pinched, {Tool::Delete,
                  facing(pinched, {0, 0, 1}, [](Vec3 v) { return v.x * v.y > 0; }),
                  {},
                  {},
                  {}});
    MALLOY_CHECK_TRUE(says(pinched, {Rule::Hollow, {0.05}, true}, "touches itself"));
    const Mesh hull = made_with(box(), {Rule::Hollow, {0.1}, true});
    MALLOY_CHECK_TRUE(says(hull, {Rule::Hollow, {0.01}, true}, "already"));
    // Also when nothing is left of its walls but that it has some.
    MALLOY_CHECK_TRUE(says(made_with(hull, {Rule::Smooth, {1}, true}),
                           {Rule::Hollow, {0.01}, true}, "already"));
    MALLOY_CHECK_TRUE(apply(box(), {Rule::Repeat, {1, 0, 0, 0}, true}).ok());
    return 0;
}

int weights()
{
    const Mesh mesh = box(2, 2, 2);
    const std::vector<Real> heavy{1.7e308};
    const Weight w = weigh(mesh, look_for_trouble(mesh), heavy);
    MALLOY_CHECK_TRUE(!w.known && w.reason.find("too large") != std::string::npos);
    return 0;
}
} // namespace

int refusals_tests(); // called by main() in model_tests.cpp

int refusals_tests()
{
    return shapes_and_sizes() != 0 || pulls_and_insets() != 0 || roundings() != 0 ||
                   cuts() != 0 || modifiers() != 0 || weights() != 0
             ? 1
             : 0;
}
