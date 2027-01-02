#include "plot.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace viewer
{
AxisRange axis_range(const std::vector<double>& values, double of)
{
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (const double v : values)
    {
        if (std::isfinite(v))
        {
            low = std::min(low, v);
            high = std::max(high, v);
        }
    }
    if (low > high)
    {
        return AxisRange{}; // nothing finite to show
    }
    // Halves, so that a range as wide as double itself stays finite.
    const double middle = low / 2 + high / 2;
    const double half = high / 2 - low / 2;
    const double size = std::max({std::abs(low), std::abs(high), of});
    const double least = size > 0 ? size * 0.5e-4 : 1.0;
    if (!(half > least))
    {
        // `least` can vanish against a middle only when size is subnormal.
        const double wide = std::max(least, std::numeric_limits<double>::min());
        low = middle - wide;
        high = middle + wide;
    }
    const double most = std::numeric_limits<double>::max();
    low = std::max(low, -most);
    high = std::min(high, most);
    if (!std::isfinite(high - low)) // wider than a double can say
    {
        low = std::max(low, -most / 2);
        high = std::min(high, most / 2);
    }
    return AxisRange{low, high};
}

std::vector<double> axis_marks(const AxisRange& range, int most)
{
    std::vector<double> marks;
    const double span = range.high - range.low;
    if (most < 1 || !std::isfinite(span) || !(span > 0))
    {
        return marks;
    }
    // The smallest round interval that gives no more than `most` marks.
    const double decade = std::floor(std::log10(span / most));
    for (int k = 0; k < 12; ++k)
    {
        constexpr double digits[3] = {1.0, 2.0, 5.0};
        const double interval = digits[k % 3] * std::pow(10.0, decade + k / 3);
        if (!(interval > 0) || !std::isfinite(interval))
        {
            continue;
        }
        const double first = std::ceil(range.low / interval);
        const double last = std::floor(range.high / interval);
        if (last - first + 1 > most)
        {
            continue;
        }
        for (double i = first; i <= last; i += 1.0)
        {
            marks.push_back(i == 0.0 ? 0.0 : i * interval);
        }
        break;
    }
    return marks;
}

std::vector<Piece> line_pieces(const std::vector<double>& values)
{
    std::vector<Piece> pieces;
    std::size_t i = 0;
    while (i < values.size())
    {
        if (!std::isfinite(values[i]))
        {
            ++i;
            continue;
        }
        Piece piece{i, i};
        while (i < values.size() && std::isfinite(values[i]))
        {
            ++i;
        }
        piece.last = i;
        pieces.push_back(piece);
    }
    return pieces;
}

std::size_t nearest_sample(const std::vector<double>& times, double time)
{
    const auto after = std::lower_bound(times.begin(), times.end(), time);
    if (after == times.begin())
    {
        return 0;
    }
    const auto before = after - 1;
    const bool take_after = after != times.end() && *after - time < time - *before;
    return static_cast<std::size_t>((take_after ? after : before) - times.begin());
}
} // namespace viewer
