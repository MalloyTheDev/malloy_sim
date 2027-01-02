#include "helpers.hpp"

#include <test_check.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/detail/editing.hpp>

// Steps and modifiers come from files and scripts too, so anything may be in them. What is
// wrong is refused with a sentence, and nothing has changed.
namespace
{
using namespace model_tests;
constexpr Real endless = std::numeric_limits<Real>::infinity();
constexpr Real not_a_number = std::numeric_limits<Real>::quiet_NaN();

// Refused, by one sentence, and not one bit has changed.
bool refuses(const Mesh& mesh, const Step& step)
{
    Mesh work = mesh;
    const std::string problem = apply(work, step);
    return !problem.empty() && problem.back() == '.' && same_bits(work, mesh);
}

bool refuses(const Mesh& mesh, const Modifier& modifier)
{
    const Made made = apply(mesh, modifier);
    return !made.ok() && made.problem.back() == '.' && same_bits(made.mesh, mesh);
}

// What every list of numbers has to stand: each one replaced by each of these.
constexpr std::array<Real, 6> never{not_a_number, endless, -endless, 1e300, -1e300, 1.0001e9};

struct Example
{
    Step step;
    std::vector<std::size_t> whole; // which numbers are whole ones
};

// One step of every tool that works on a box with an opening at the top.
std::vector<Example> one_of_each(const Mesh& mesh)
{
    const Id front = facing(mesh, {1, 0, 0})[0];
    const Id back = facing(mesh, {-1, 0, 0})[0];
    const Id under = edge_near(mesh, {0.5, 0, -0.5});
    const Id rim = edge_near(mesh, {0.5, 0, 0.5});
    return {
        {{Tool::Box, {}, {}, {}, {1, 1, 1, 5, 0, 0}}, {}},
        {{Tool::Cylinder, {}, {}, {}, {1, 1, 8, 5, 0, 0}}, {2}},
        {{Tool::Ball, {}, {}, {}, {1, 4, 8, 5, 0, 0}}, {1, 2}},
        {{Tool::Move, {}, {}, {0}, {0.1, 0, 0}}, {}},
        {{Tool::Turn, {front}, {}, {}, {0, 0, 0, 0, 0, 1, 5}}, {}},
        {{Tool::Size, {}, {under}, {}, {0, 0, 0, 1, 1.1, 1}}, {}},
        {{Tool::Pull, {front}, {}, {}, {0.1, 0, 0, 0, 0}}, {4}},
        {{Tool::Inset, {front}, {}, {}, {0.1, 0}}, {1}},
        {{Tool::RingCut, {}, {under}, {}, {2, 0.3, 0.6}}, {0}},
        {{Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 0}}, {6}},
        {{Tool::Round, {}, {under}, {}, {0.1, 3}}, {1}},
        {{Tool::Join, {}, {under}, {}, {0, 0, 0, 0}}, {3}},
        {{Tool::Bridge, {front, back}, {}, {}, {}}, {}},
        {{Tool::Delete, {front}, {}, {}, {}}, {}},
        {{Tool::Fill, {}, {rim}, {}, {}}, {}},
        {{Tool::Paint, {front}, {}, {}, {3}}, {0}},
        {{Tool::SetMark, {}, {under}, {}, {1, 1}}, {0, 1}},
        {{Tool::Between, {back, front}, {}, {}, {0.5}}, {}},
    };
}

int steps()
{
    Mesh mesh = box();
    const Id lid = facing(mesh, {0, 0, 1})[0];
    act(mesh, {Tool::Delete, {lid}, {}, {}, {}});
    const std::vector<Example> examples = one_of_each(mesh);
    MALLOY_CHECK_EQ(examples.size(), tool_count);
    for (std::size_t i = 0; i < examples.size(); ++i)
    {
        const auto& [step, whole] = examples[i];
        MALLOY_CHECK_EQ(static_cast<std::size_t>(step.tool), i);
        MALLOY_CHECK_TRUE(std::string{tool_name(step.tool)} != "Unknown");
        Mesh work = mesh;
        if (step.tool == Tool::Bridge) // the two faces touch nothing but each other's edges
        {
            act(work, {Tool::Inset, {step.faces[0]}, {}, {}, {0.1, 0}});
            act(work, {Tool::Inset, {step.faces[1]}, {}, {}, {0.1, 0}});
        }
        act(work, step);

        for (std::size_t n = 0; n < step.numbers.size(); ++n)
        {
            for (const Real bad : never)
            {
                Step wrong = step;
                wrong.numbers[n] = bad;
                MALLOY_CHECK_TRUE(refuses(mesh, wrong));
            }
        }
        for (const std::size_t n : whole)
        {
            for (const Real bad : {-1.0, 0.5, 2.5, 1025.0, 5e8})
            {
                Step wrong = step;
                wrong.numbers[n] = bad;
                MALLOY_CHECK_TRUE(refuses(mesh, wrong));
            }
        }
        Step longer = step;
        longer.numbers.push_back(0.9);
        MALLOY_CHECK_TRUE(refuses(mesh, longer));
        if (!step.numbers.empty())
        {
            Step shorter = step;
            shorter.numbers.pop_back();
            MALLOY_CHECK_TRUE(refuses(mesh, shorter));
        }
        // Ids that are gone, that never were, and that come twice.
        for (const Id bad : {lid, Id{6}, Id{1000}, none, none - 1})
        {
            Step wrong = step;
            wrong.faces.push_back(bad);
            MALLOY_CHECK_TRUE(refuses(mesh, wrong));
        }
        for (const Id bad : {Id{12}, Id{1000}, none, none / 2, none / 2 + 1})
        {
            Step wrong = step;
            wrong.edges.push_back(bad);
            MALLOY_CHECK_TRUE(refuses(mesh, wrong));
            wrong = step;
            wrong.points.push_back(bad);
            MALLOY_CHECK_TRUE(refuses(mesh, wrong));
        }
        for (const auto list : {&Step::faces, &Step::edges, &Step::points})
        {
            if (!(step.*list).empty())
            {
                Step twice = step;
                (twice.*list).push_back((step.*list).front());
                MALLOY_CHECK_TRUE(refuses(mesh, twice));
            }
        }
    }
    // A list that the tool has no use for.
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Box, {0}, {}, {}, {1, 1, 1, 0, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Paint, {0}, {1}, {}, {1}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Round, {}, {0}, {1}, {0.1, 1}}));
    // Nothing chosen where something has to be.
    for (const Tool tool : {Tool::Delete, Tool::Fill, Tool::Bridge})
    {
        MALLOY_CHECK_TRUE(refuses(mesh, Step{tool, {}, {}, {}, {}}));
    }
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Move, {}, {}, {}, {1, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Pull, {}, {}, {}, {1, 0, 0, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Inset, {}, {}, {}, {1, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Round, {}, {}, {}, {0.1, 1}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::RingCut, {}, {}, {}, {1, 0.5}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Between, {0}, {}, {}, {1}}));
    // Too many cuts, and places that are not on the edge.
    MALLOY_CHECK_TRUE(
        refuses(mesh, Step{Tool::RingCut, {}, {0}, {}, {7, .1, .2, .3, .4, .5, .6, .7}}));
    for (const Real bad : {0.0, 1.0, -0.5, 1.5})
    {
        MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::RingCut, {}, {0}, {}, {1, bad}}));
    }
    // A direction that is none, or too short to have one.
    for (const Real size : {0.0, 1e-10, 1e-170})
    {
        MALLOY_CHECK_TRUE(
            refuses(mesh, Step{Tool::Turn, {0}, {}, {}, {0, 0, 0, 0, size, 0, 9}}));
        MALLOY_CHECK_TRUE(
            refuses(mesh, Step{Tool::PlaneCut, {}, {}, {}, {0, 0, 0, size, 0, 0, 0}}));
        MALLOY_CHECK_EQ(refuses(mesh, Step{Tool::Pull, {0}, {}, {}, {0.1, 0, 0, size, 0}}),
                        size != 0.0); // zeros are straight out
    }
    for (const int bad : {18, 19, 127, 255})
    {
        const auto tool = static_cast<Tool>(bad);
        MALLOY_CHECK_TRUE(refuses(mesh, Step{tool, {}, {}, {}, {}}));
        MALLOY_CHECK_TRUE(std::string{tool_name(tool)} == "Unknown");
    }
    return 0;
}

int modifiers()
{
    const Mesh mesh = box();
    struct Case
    {
        Modifier modifier;
        std::vector<std::size_t> whole;
    };
    const std::vector<Case> cases{{{Rule::Mirror, {1, 1}, true}, {0, 1}},
                                  {{Rule::Round, {0.1, 2, 30}, true}, {1}},
                                  {{Rule::Repeat, {2, 3, 0, 0}, true}, {0}},
                                  {{Rule::Smooth, {2}, true}, {0}},
                                  {{Rule::Hollow, {0.1}, true}, {}}};
    MALLOY_CHECK_EQ(cases.size(), rule_count);
    for (const auto& [modifier, whole] : cases)
    {
        MALLOY_CHECK_TRUE(made_with(mesh, modifier).is_sound());
        for (std::size_t n = 0; n < modifier.numbers.size(); ++n)
        {
            for (const Real bad : never)
            {
                Modifier wrong = modifier;
                wrong.numbers[n] = bad;
                MALLOY_CHECK_TRUE(refuses(mesh, wrong));
            }
        }
        for (const std::size_t n : whole)
        {
            for (const Real bad : {0.0, 0.5, 1.5, -2.0, 1001.0, 5e8})
            {
                Modifier wrong = modifier;
                wrong.numbers[n] = bad;
                MALLOY_CHECK_TRUE(refuses(mesh, wrong));
            }
        }
        Modifier wrong = modifier;
        wrong.numbers.push_back(1);
        MALLOY_CHECK_TRUE(refuses(mesh, wrong));
        wrong.numbers.clear();
        MALLOY_CHECK_TRUE(refuses(mesh, wrong));
    }
    for (const Real bad : {-1.0, 181.0})
    {
        MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Round, {0.1, 2, bad}, true}));
    }
    MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Round, {0.1, 33, 30}, true}));
    MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Mirror, {4, 1}, true}));
    MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Smooth, {11}, true}));
    for (const Real bad : {0.0, -0.1})
    {
        MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Hollow, {bad}, true}));
        MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Round, {bad, 2, 30}, true}));
    }
    for (const int bad : {5, 6, 255})
    {
        MALLOY_CHECK_TRUE(refuses(mesh, Modifier{static_cast<Rule>(bad), {1}, true}));
    }
    return 0;
}

// No part of a model gets further out than max_number, however often it is moved.
int far_out()
{
    const Mesh mesh = box();
    const std::vector<Id> top = facing(mesh, {0, 0, 1});
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Box, {}, {}, {}, {1, 1, 1, 1e9, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Cylinder, {}, {}, {}, {5, 1, 8, 0, 1e9, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Ball, {}, {}, {}, {5, 4, 8, 0, 0, -1e9}}));
    Mesh out = mesh;
    act(out, {Tool::Move, top, {}, {}, {9e8, 0, 0}});
    MALLOY_CHECK_TRUE(refuses(out, Step{Tool::Move, top, {}, {}, {9e8, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(out, Step{Tool::Size, top, {}, {}, {0, 0, 0, 2, 1, 1}}));
    MALLOY_CHECK_TRUE(refuses(out, Step{Tool::Turn, top, {}, {}, {-9e8, 0, 0, 0, 1, 0, 180}}));
    MALLOY_CHECK_TRUE(refuses(out, Step{Tool::Pull, top, {}, {}, {9e8, 1, 0, 0, 0}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Step{Tool::Between, {top[0], 0}, {}, {}, {1e9}}) &&
                      refuses(box(1, 1, 1, {9e8, 0, 0}),
                              Step{Tool::Between,
                                   {facing(mesh, {-1, 0, 0})[0], facing(mesh, {1, 0, 0})[0]},
                                   {},
                                   {},
                                   {9e8}}));
    MALLOY_CHECK_TRUE(refuses(mesh, Modifier{Rule::Repeat, {3, 9e8, 0, 0}, true}));
    MALLOY_CHECK_TRUE(made_with(mesh, {Rule::Repeat, {2, 9e8, 0, 0}, true}).is_sound());
    return 0;
}

// Everything that grows a mesh asks first. A mesh at the limit takes gigabytes, so the count
// itself is tried here, and then what would go far past it from a mesh that is small.
int too_large()
{
    const Mesh mesh = box();
    const std::size_t edges = max_edges - 12;
    const std::size_t faces = max_faces - 6;
    MALLOY_CHECK_TRUE(detail::has_room(mesh, edges, faces));
    MALLOY_CHECK_FALSE(detail::has_room(mesh, edges + 1, 0));
    MALLOY_CHECK_FALSE(detail::has_room(mesh, 0, faces + 1));
    MALLOY_CHECK_FALSE(detail::has_room(mesh, static_cast<std::size_t>(-1), 0));
    MALLOY_CHECK_FALSE(detail::has_room(mesh, 0, static_cast<std::size_t>(-1)));

    Mesh ball;
    act(ball, {Tool::Ball, {}, {}, {}, {1, 150, 150, 0, 0, 0}});
    const Made repeated = apply(ball, {Rule::Repeat, {1000, 3, 0, 0}, true});
    MALLOY_CHECK_TRUE(repeated.problem.find("4 million") != std::string::npos);
    const Made smoothed = apply(ball, {Rule::Smooth, {7}, true});
    MALLOY_CHECK_TRUE(smoothed.problem.find("4 million") != std::string::npos);

    // A face with more corners than can be cut into triangles in a reasonable time. Around
    // the rim of a cone without a bottom, filled, cut and flattened.
    for (const std::uint32_t sides : {4096U, 4097U})
    {
        Loose cone;
        cone.points.push_back({0, 0, 1});
        for (std::uint32_t i = 0; i < sides; ++i)
        {
            const Real a = 2.0 * detail::pi * i / sides;
            cone.points.push_back({std::cos(a), std::sin(a), 0});
            cone.faces.push_back({0, 1 + i, 1 + (i + 1) % sides});
        }
        const Mesh open = tidy(cone, 0.0).mesh;
        const Id rim = edge_near(open, {1, 0, 0});
        const bool fits = sides <= max_corners;
        MALLOY_CHECK_EQ(refuses(open, Step{Tool::Fill, {}, {rim}, {}, {}}), !fits);
        MALLOY_CHECK_EQ(
            refuses(open, Step{Tool::PlaneCut, {}, {}, {}, {0, 0, 0.5, 0, 0, -1, 1}}), !fits);
        for (Vec3& v : cone.points)
        {
            v.z = 0;
        }
        Mesh disc = tidy(cone, 0.0).mesh;
        MALLOY_CHECK_EQ(merge_flat(disc, 0.1), fits ? std::size_t{sides} - 1 : std::size_t{0});
    }
    Mesh column;
    act(column, {Tool::Cylinder, {}, {}, {}, {1, 1, 1024, 0, 0, 0}});
    for (const Real many : {4.0, 3.0})
    {
        Step uprights{Tool::Round, {}, {}, {}, {1e-4, many}};
        for (Id e = 0; e < column.marks().size(); ++e)
        {
            const Vec3 a = column.at(column.halves()[2 * e].point);
            const Vec3 b = column.at(column.halves()[2 * e + 1].point);
            if (a.x == b.x && a.y == b.y)
            {
                uprights.edges.push_back(e);
            }
        }
        MALLOY_CHECK_EQ(uprights.edges.size(), std::size_t{1024});
        // Every corner of the lid becomes one more than there are steps.
        MALLOY_CHECK_EQ(refuses(column, uprights), many > 3.0);
    }
    return 0;
}
} // namespace

int judging_tests(); // called by main() in model_tests.cpp

int judging_tests()
{
    return steps() != 0 || modifiers() != 0 || far_out() != 0 || too_large() != 0 ? 1 : 0;
}
