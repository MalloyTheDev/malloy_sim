#pragma once

#include <cstddef>
#include <vector>

// The arithmetic of a line plot (docs/11, section 6.6), in doubles and without
// a toolkit: the range each axis spans, where its marks go, and which samples a
// line joins.
namespace viewer
{
struct AxisRange
{
    double low{0.0};
    double high{1.0};

    double fraction(double value) const { return (value - low) / (high - low); }
};

// The range that holds every finite value. One that is all but constant is
// widened to a ten-thousandth of its size, so the rounding noise of a conserved
// quantity is drawn as the flat line it is, not blown up to fill the plot; one
// that is all zeros spans -1 to 1. Always finite, with low < high. `of` is the size of what
// the values are the small rest of, where they are one.
AxisRange axis_range(const std::vector<double>& values, double of = 0.0);

// Round numbers (1, 2 or 5 times a power of ten apart) inside the range, in
// increasing order: at most `most` of them, and at least two when `most` is 5
// or more.
std::vector<double> axis_marks(const AxisRange& range, int most);

// The unbroken pieces of the line: each is a run of samples whose value is
// finite, as [first, last). A sample that stands alone is a piece of one.
struct Piece
{
    std::size_t first{0};
    std::size_t last{0};
};
std::vector<Piece> line_pieces(const std::vector<double>& values);

// The sample nearest to `time`; the times increase. 0 when there is none.
std::size_t nearest_sample(const std::vector<double>& times, double time);
} // namespace viewer
