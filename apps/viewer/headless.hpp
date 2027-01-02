#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ostream>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/view3d/view3d.hpp>

#include "program.hpp"

// The viewer without a window (docs/11, section 2): the scenario's own world, never a
// scene made from it, stepped on a synthetic clock, with the report lines of the
// terminal app. ctest compares the two byte for byte.
namespace viewer
{
// Returns the exit code: 1 when a step fails.
template <typename World>
int run_headless(const Options& options, const malloy::scenario::Scenario& scenario,
                 World (*make)(const malloy::scenario::Scenario&), std::ostream& out,
                 std::ostream& errors)
{
    World world = make(scenario);
    const double frame_time = options.frame_time.value_or(1.0 / 60.0);
    const double dt = scenario.simulation.dt;
    const auto steps = static_cast<std::uint64_t>(std::max(scenario.steps, 0));
    const std::uint64_t end = std::min(steps, options.stop_at.value_or(steps));
    const auto every = static_cast<std::uint64_t>(std::max(scenario.output_every, 0));
    // At most a quarter of a second in one frame, as in the window.
    const double quarter = std::floor(0.25 / dt);
    const std::uint64_t cap = !std::isfinite(quarter) || quarter < 1.0
                                  ? 1
                                  : static_cast<std::uint64_t>(std::min(quarter, 1e15));
    malloy::view3d::Pacer pacer{dt, cap, end};
    std::uint64_t tick = 0;
    const auto report = [&] {
        out << malloy::scenario::report_line(static_cast<std::int64_t>(tick),
                                             malloy::scenario::readout(world))
            << '\n';
    };
    report();
    malloy::view3d::Bounds bounds = malloy::view3d::fit_bounds(
        malloy::view3d::build_frame(world, malloy::view3d::Bounds{}));
    std::uint64_t frames = 0;
    while (!options.paused && tick < end && !(options.frames && frames >= *options.frames))
    {
        ++frames;
        const double now = static_cast<double>(frames) * frame_time;
        for (std::uint64_t due = pacer.due(now, tick); due > 0; --due)
        {
            if (!world.step().ok())
            {
                errors << options.path << ": step " << (tick + 1) << " failed\n";
                return 1;
            }
            ++tick;
            if (every > 0 && tick % every == 0)
            {
                report();
            }
        }
        // The same frame work as a windowed run, minus the drawing, so a headless
        // line also says that building frames changes nothing.
        const malloy::view3d::Frame frame = malloy::view3d::build_frame(world, bounds);
        bounds = malloy::view3d::merge(bounds, malloy::view3d::fit_bounds(frame));
    }
    return 0;
}
} // namespace viewer
