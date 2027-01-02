#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/scenario/quantity.hpp>

namespace malloy::scenario
{
// A run's readouts over time, for a plot (issue #81, docs/11 section 6.6). The
// stepping loop hands it the quantities of the current tick between steps; it
// never sees a world, so recording cannot change a result.
//
// Every number of the readout is kept as a channel of its own: a scalar as it
// is, a vector as its three components and its magnitude. Keeping them all costs
// memory and no physics, because one readout() computes them together, so a
// quantity chosen halfway through a run already has its past.
class History
{
public:
    struct Channel
    {
        std::string label; // "Total energy", "Linear momentum (world) magnitude"
        Dimension dimension{};
        // One per sample; NaN where the quantity had no value, which a plot
        // leaves as a gap.
        std::vector<math::Real> values;
    };

    // `steps` is the length of the run: samples are due every ceil(steps /
    // 2048) ticks, the interval the viewer's trails use. At most `capacity`
    // samples are kept (at least 4).
    explicit History(std::uint64_t steps, std::size_t capacity = 4096);

    void clear();

    // Whether the loop should record at this tick. Single steps and the last
    // tick are recorded whether due or not.
    bool due(std::uint64_t tick) const { return tick % interval_ == 0; }
    std::uint64_t interval() const { return interval_; }

    // Adds a sample. A tick not after the last one is ignored, so recording the
    // final tick twice is harmless. At capacity the history is thinned first:
    // every other sample is dropped, but never the first or the latest.
    void record(std::uint64_t tick, math::Real time, const std::vector<Quantity>& rows);

    // Drops the samples after a tick: the run was changed there, and what came later
    // will be different. A channel that is left without a value goes too.
    void forget_after(std::uint64_t tick);

    std::size_t size() const { return ticks_.size(); }
    const std::vector<std::uint64_t>& ticks() const { return ticks_; }
    const std::vector<math::Real>& times() const { return times_; }
    const std::vector<Channel>& channels() const { return channels_; }

private:
    void thin();

    std::uint64_t interval_;
    std::size_t capacity_;
    std::vector<std::uint64_t> ticks_;
    std::vector<math::Real> times_;
    std::vector<Channel> channels_;
};

// All of it as a table for another program, in CSV (RFC 4180): a line for each sample, with
// the step, the time and every channel. The first line has their names and units. A number
// reads back as the same double, and a cell is empty where there was no value.
// `name_of` can give a channel another name than its label.
std::string table_text(const History& history, Units units,
                       const std::function<std::string(const std::string&)>& name_of = {});
} // namespace malloy::scenario
