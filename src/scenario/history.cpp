#include <malloy/scenario/history.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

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
    std::erase_if(channels_, [](const Channel& channel) {
        return std::none_of(channel.values.begin(), channel.values.end(),
                            [](math::Real v) { return std::isfinite(v); });
    });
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

std::string table_text(const History& history, Units units,
                       const std::function<std::string(const std::string&)>& name_of)
{
    // Every name is in quotes, since some hold a comma, and a quote in one is written twice.
    const auto name = [units](const std::string& label, const Dimension& dimension) {
        const bool plain = dimension == dimension::none;
        std::string safe;
        for (const char c : label)
        {
            safe += c == '"' ? "\"\"" : std::string{c};
        }
        return '"' + safe + (plain ? "" : " (" + unit_label(dimension, units) + ')') + '"';
    };
    std::string out = "\"Step\"," + name("Time", dimension::time);
    for (const History::Channel& channel : history.channels())
    {
        out += ',' + name(name_of ? name_of(channel.label) : channel.label, channel.dimension);
    }
    out += "\r\n";
    for (std::size_t i = 0; i < history.size(); ++i)
    {
        out += std::to_string(history.ticks()[i]) + ',' + format_exact(history.times()[i]);
        for (const History::Channel& channel : history.channels())
        {
            out += ',';
            out += std::isfinite(channel.values[i]) ? format_exact(channel.values[i]) : "";
        }
        out += "\r\n";
    }
    return out;
}
} // namespace malloy::scenario
