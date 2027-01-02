#include "helpers.hpp"
#include "shuttle.hpp"

#include <test_check.hpp>

#include <cstddef>
#include <iostream>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Recorded steps: done again they give the same mesh, whichever point they start from, and
// an old one can have another size only when nothing else changes.
namespace
{
using namespace model_tests;

// The steps with other numbers for one of them.
std::vector<Step> with_numbers(std::vector<Step> steps, std::size_t which,
                               std::vector<Real> numbers)
{
    steps[which].numbers = std::move(numbers);
    return steps;
}

int the_shuttle_again()
{
    const Shuttle shuttle = make_shuttle();
    MALLOY_CHECK_TRUE(shuttle.problem.empty());
    std::vector<Mesh> after{Mesh{}};
    for (const Step& step : shuttle.steps)
    {
        after.push_back(after.back());
        act(after.back(), step);
    }
    // Going back to a step is doing those before it again, and going ahead from there is
    // doing the rest.
    const std::span<const Step> all{shuttle.steps};
    for (std::size_t i = 0; i <= all.size(); ++i)
    {
        const Replayed back = replay({}, all.first(i));
        MALLOY_CHECK_TRUE(back.ok() && back.done == i && same_bits(back.mesh, after[i]));
        const Replayed ahead = replay(after[i], all.subspan(i));
        MALLOY_CHECK_TRUE(ahead.ok() && same_bits(ahead.mesh, after.back()));
    }
    // The modifiers leave what they are given alone.
    const Mesh half = after.back();
    const Made one = evaluate(half, shuttle.stack);
    MALLOY_CHECK_TRUE(one.ok() && one.mesh.is_sound() && same_bits(half, after.back()));
    MALLOY_CHECK_TRUE(same_bits(one.mesh, evaluate(half, shuttle.stack).mesh));
    return 0;
}

int stopping()
{
    const Step first{Tool::Box, {}, {}, {}, {1, 1, 1, 0, 0, 0}};
    const Step wrong{Tool::Pull, {99}, {}, {}, {1, 0, 0, 0, 0}};
    const Step last{Tool::Box, {}, {}, {}, {1, 1, 1, 5, 0, 0}};
    const std::vector<Step> steps{first, wrong, last};
    const Replayed out = replay({}, steps);
    MALLOY_CHECK_TRUE(!out.ok() && out.done == 1 && same_bits(out.mesh, box()));
    Mesh mesh = box();
    MALLOY_CHECK_TRUE(out.problem == apply(mesh, wrong));
    const Replayed nothing = replay(mesh, {});
    MALLOY_CHECK_TRUE(nothing.ok() && nothing.done == 0 && same_bits(nothing.mesh, mesh));
    return 0;
}

int new_sizes()
{
    const std::vector<Id> top = facing(box(), {0, 0, 1});
    const std::vector<Step> steps{{Tool::Box, {}, {}, {}, {1, 1, 1, 0, 0, 0}},
                                  {Tool::Inset, top, {}, {}, {0.2, 0}},
                                  {Tool::Pull, top, {}, {}, {0.3, 0, 0, 0, 0}},
                                  {Tool::Move, top, {}, {}, {0.1, 0, 0}}};
    // Fine while the same faces come out.
    const std::vector<Real> higher{0.5, 0, 0, 0, 0};
    MALLOY_CHECK_TRUE(check_new_size({}, steps, 2, higher).empty());
    MALLOY_CHECK_NEAR(volume_of(replay({}, with_numbers(steps, 2, higher)).mesh),
                      1.0 + 0.36 * 0.5, 1e-13);
    const std::vector<Real> taller{1, 1, 2, 0, 0, 0};
    MALLOY_CHECK_TRUE(check_new_size({}, steps, 0, taller).empty());
    MALLOY_CHECK_NEAR(volume_of(replay({}, with_numbers(steps, 0, taller)).mesh),
                      2.0 + 0.36 * 0.3, 1e-13);
    // The same numbers are always fine, and for the last step too.
    for (std::size_t i = 0; i < steps.size(); ++i)
    {
        MALLOY_CHECK_TRUE(check_new_size({}, steps, i, steps[i].numbers).empty());
    }
    // Refused when the step itself can't have it, when a later one can't be done, and when
    // there is no such step or it takes another count of numbers.
    const std::string itself = check_new_size({}, steps, 1, std::vector<Real>{0.7, 0});
    MALLOY_CHECK_TRUE(itself.rfind("This step can't have that size", 0) == 0);
    const std::string later =
        check_new_size({}, steps, 0, std::vector<Real>{0.3, 1, 1, 0, 0, 0});
    MALLOY_CHECK_TRUE(later.find("a later step can't be done") != std::string::npos);
    MALLOY_CHECK_FALSE(check_new_size({}, steps, 4, higher).empty());
    MALLOY_CHECK_FALSE(check_new_size({}, steps, 2, std::vector<Real>{0.5}).empty());
    MALLOY_CHECK_FALSE(check_new_size({}, {}, 0, {}).empty());
    std::vector<Step> broken = steps;
    broken[3].points = {99};
    MALLOY_CHECK_TRUE(check_new_size({}, broken, 2, higher).find("as they are") !=
                      std::string::npos);

    // A face pushed in beside one that lies flush makes other faces than one pulled out.
    std::vector<Step> ledge{{Tool::Box, {}, {}, {}, {2, 2, 1, 0, 0, 0}}};
    ledge.push_back(
        {Tool::RingCut, {}, {edge_near(replay({}, ledge).mesh, {0, 1, 0.5})}, {}, {1, 0.5}});
    const std::vector<Id> right =
        facing(replay({}, ledge).mesh, {0, 0, 1}, [](const Vec3& at) { return at.x > 0; });
    ledge.push_back({Tool::Pull, right, {}, {}, {0.2, 0, 0, 0, 0}});
    const std::vector<Real> inwards{-0.2, 0, 0, 0, 0};
    MALLOY_CHECK_TRUE(replay({}, with_numbers(ledge, 2, inwards)).ok());
    MALLOY_CHECK_TRUE(check_new_size({}, ledge, 2, inwards).find("other faces") !=
                      std::string::npos);
    return 0;
}
} // namespace

int replay_tests(); // called by main() in model_tests.cpp

int replay_tests()
{
    return the_shuttle_again() != 0 || stopping() != 0 || new_sizes() != 0 ? 1 : 0;
}
