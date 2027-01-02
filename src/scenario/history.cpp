#include <malloy/scenario/history.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace malloy::scenario
{
namespace
{
// Keeps the even positions, which include the first, and the latest.
template <typename T>
void keep_every_other(std::vector<T>& values)
{
    std::size_t kept = 0;
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i % 2 == 0 || i + 1 == values.size())
        {
            values[kept++] = values[i];
        }
    }
    values.resize(kept);
}
} // namespace

History::History(std::uint64_t steps, std::size_t capacity)
    : interval_{std::max<std::uint64_t>(1, steps / 2048 + (steps % 2048 != 0 ? 1 : 0))},
      capacity_{std::max<std::size_t>(4, capacity)}
{
}

void History::clear()
{
    ticks_.clear();
    times_.clear();
    channels_.clear();
}

void History::thin()
{
    keep_every_other(ticks_);
    keep_every_other(times_);
    for (Channel& channel : channels_)
    {
        keep_every_other(channel.values);
    }
}

void History::forget_after(std::uint64_t tick)
{
    const auto kept = static_cast<std::size_t>(
        std::upper_bound(ticks_.begin(), ticks_.end(), tick) - ticks_.begin());
    ticks_.resize(kept);
    times_.resize(kept);
    for (Channel& channel : channels_)
    {
        channel.values.resize(kept);
    }
}

void History::record(std::uint64_t tick, math::Real time, const std::vector<Quantity>& rows)
{
    if (!ticks_.empty() && tick <= ticks_.back())
    {
        return;
    }
    if (ticks_.size() >= capacity_)
    {
        thin();
    }

    const math::Real missing = std::numeric_limits<math::Real>::quiet_NaN();
    const std::size_t before = ticks_.size();
    ticks_.push_back(tick);
    times_.push_back(time);

    // A channel is found by its label, and made the first time it has a value:
    // the pressure has none at tick 0.
    const auto add = [&](const std::string& label, const Dimension& dimension,
                         math::Real value) {
        auto channel = std::find_if(channels_.begin(), channels_.end(),
                                    [&label](const Channel& c) { return c.label == label; });
        if (channel == channels_.end())
        {
            channels_.push_back(
                Channel{label, dimension, std::vector<math::Real>(before, missing)});
            channel = channels_.end() - 1;
        }
        channel->values.push_back(std::isfinite(value) ? value : missing);
    };
    for (const Quantity& row : rows)
    {
        if (row.components.size() == 1)
        {
            add(row.label, row.dimension, row.components[0].value);
        }
        else if (row.components.size() == 3)
        {
            for (const Component& c : row.components)
            {
                add(row.label + ' ' + c.axis, row.dimension, c.value);
            }
            add(row.label + " magnitude", row.dimension,
                math::length(math::Vec3{row.components[0].value, row.components[1].value,
                                        row.components[2].value}));
        }
    }
    for (Channel& channel : channels_)
    {
        channel.values.resize(ticks_.size(), missing); // no value this time
    }
}
} // namespace malloy::scenario
