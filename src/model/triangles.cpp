#include <malloy/model/check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/detail/exact_side.hpp>

// From faces to triangles, and questions about many triangles at once.
namespace malloy::model
{
namespace
{
using detail::side;
using Corners = std::array<Vec3, 3>;
using Cut = std::vector<std::array<std::uint32_t, 3>>; // one polygon, by places of corners

// On which side of the plane of a triangle each corner of another one lies.
using Sides = std::array<int, 3>;

Sides sides_of(const Corners& of, const Corners& plane)
{
    Sides out{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        out[i] = side(plane[0], plane[1], plane[2], of[i]);
    }
    return out;
}

// Devillers and Guigue 2002, "Faster Triangle-Triangle Intersection Tests": what two
// triangles do is told by signs of determinants alone. This one is for two whose planes
// cross: whether the insides of both hold a common piece of the line where they do, longer
// than a point. Two shapes that only touch have none.
bool go_through(const Corners& a, const Sides& a_sides, const Corners& b, const Sides& b_sides)
{
    const auto on_both = [](const Sides& s) {
        return std::max({s[0], s[1], s[2]}) > 0 && std::min({s[0], s[1], s[2]}) < 0;
    };
    if (!on_both(a_sides) || !on_both(b_sides))
    {
        return false;
    }
    // The corner that has its side to itself. The line cuts the two edges that start there.
    const auto alone = [](const Sides& s) {
        return s[0] != 0 && s[1] != s[0] && s[2] != s[0]   ? std::size_t{0}
               : s[1] != 0 && s[0] != s[1] && s[2] != s[1] ? std::size_t{1}
                                                           : std::size_t{2};
    };
    const std::size_t i = alone(a_sides);
    const std::size_t j = alone(b_sides);
    Corners p{a[i], a[(i + 1) % 3], a[(i + 2) % 3]};
    Corners q{b[j], b[(j + 1) % 3], b[(j + 2) % 3]};
    // Turned so that each of the two corners is on the same side of the other's plane.
    if (a_sides[i] < 0)
    {
        std::swap(q[1], q[2]);
    }
    if (b_sides[j] < 0)
    {
        std::swap(p[1], p[2]);
    }
    return side(p[0], p[1], q[0], q[1]) < 0 && side(p[0], p[2], q[2], q[0]) < 0;
}

// How long the piece of a line is that two triangles go_through() have in common, m. Not exact.
Real common_length(const Corners& a, const Corners& b)
{
    const Vec3 a_up = math::cross(a[1] - a[0], a[2] - a[0]);
    const Vec3 b_up = math::cross(b[1] - b[0], b[2] - b[0]);
    const Vec3 line = math::cross(a_up, b_up);
    const Real size = math::length(line);
    const Vec3 along = size > 0.0 ? line / size : Vec3{};
    // From where to where one of them goes along the line, from the first corner of `a`.
    const auto reach = [&](const Corners& t, const Vec3& up, const Vec3& on) {
        std::pair<Real, Real> out{std::numeric_limits<Real>::infinity(),
                                  -std::numeric_limits<Real>::infinity()};
        for (std::size_t i = 0; i < 3; ++i)
        {
            const Vec3 p = t[i];
            const Vec3 q = t[(i + 1) % 3];
            const Real from = math::dot(p - on, up);
            const Real to = math::dot(q - on, up);
            if (from != to && std::min(from, to) <= 0.0 && std::max(from, to) >= 0.0)
            {
                const Real at = math::dot(p + (q - p) * (from / (from - to)) - a[0], along);
                out = {std::min(out.first, at), std::max(out.second, at)};
            }
        }
        return out;
    };
    const auto [a_low, a_high] = reach(a, b_up, b[0]);
    const auto [b_low, b_high] = reach(b, a_up, a[0]);
    return std::min(a_high, b_high) - std::max(a_low, b_low);
}

// Whether the edge from p to q, whose ends are on different sides of a triangle, goes through
// it. One that hits exactly on a side of the triangle counts only where that side is a fold
// inside one face (bit i of `folds` for the side from corner i). On a real edge of the
// model it is two shapes that touch, like a box that sticks out over the one below.
bool pierces(const Vec3& p, const Vec3& q, const Corners& t, std::uint8_t folds)
{
    const int a = side(p, q, t[0], t[1]);
    const int b = side(p, q, t[1], t[2]);
    const int c = side(p, q, t[2], t[0]);
    const int most = a != 0 ? a : b != 0 ? b : c;
    return most != 0 && (a == most || (a == 0 && (folds & 1U) != 0)) &&
           (b == most || (b == 0 && (folds & 2U) != 0)) &&
           (c == most || (c == 0 && (folds & 4U) != 0));
}

bool apart(const Box& a, const Box& b)
{
    return a.high.x < b.low.x || b.high.x < a.low.x || a.high.y < b.low.y ||
           b.high.y < a.low.y || a.high.z < b.low.z || b.high.z < a.low.z;
}

// Squared, to a segment, a triangle and a box (Ericson 2005, "Real-Time Collision Detection",
// ch. 5).
Real segment_distance2(const Vec3& p, const Vec3& a, const Vec3& b)
{
    const Vec3 along = b - a;
    const Real size = math::length_squared(along);
    const Real t = size > 0.0 ? std::clamp(math::dot(p - a, along) / size, 0.0, 1.0) : 0.0;
    return math::distance_squared(p, a + along * t);
}

Real triangle_distance2(const Vec3& p, const Corners& t)
{
    const Vec3 n = math::cross(t[1] - t[0], t[2] - t[0]);
    const Real size = math::length_squared(n);
    bool over = size > 0.0;
    for (std::size_t i = 0; i < 3 && over; ++i)
    {
        over = math::dot(math::cross(t[(i + 1) % 3] - t[i], p - t[i]), n) >= 0.0;
    }
    if (over)
    {
        const Real off = math::dot(p - t[0], n);
        return off * off / size;
    }
    return std::min({segment_distance2(p, t[0], t[1]), segment_distance2(p, t[1], t[2]),
                     segment_distance2(p, t[2], t[0])});
}

Real box_distance2(const Box& b, const Vec3& p)
{
    const Vec3 gap{std::max({b.low.x - p.x, p.x - b.high.x, 0.0}),
                   std::max({b.low.y - p.y, p.y - b.high.y, 0.0}),
                   std::max({b.low.z - p.z, p.z - b.high.z, 0.0})};
    return math::length_squared(gap);
}

// Whether the line from `from` to `to` comes as close to a box as `pad`.
bool line_meets(const Box& b, const Vec3& from, const Vec3& to, Real pad)
{
    Real low = 0.0;
    Real high = 1.0;
    const auto slab = [&](Real side_low, Real side_high, Real at, Real way) {
        if (way == 0.0) // it runs along this side and never leaves the slab
        {
            high = at >= side_low - pad && at <= side_high + pad ? high : -1.0;
            return;
        }
        const Real enter = (side_low - pad - at) / way;
        const Real leave = (side_high + pad - at) / way;
        low = std::max(low, std::min(enter, leave));
        high = std::min(high, std::max(enter, leave));
    };
    slab(b.low.x, b.high.x, from.x, to.x - from.x);
    slab(b.low.y, b.high.y, from.y, to.y - from.y);
    slab(b.low.z, b.high.z, from.z, to.z - from.z);
    return low <= high;
}

// How a line goes through a triangle: 1 out through its front, -1 in, 0 not at all. Nothing
// when it hits a side, a corner or has an end on it, which can't be counted.
std::optional<int> passes(const Corners& t, const Vec3& from, const Vec3& to)
{
    const int start = side(t[0], t[1], t[2], from);
    const int end = side(t[0], t[1], t[2], to);
    if (start * end > 0)
    {
        return 0;
    }
    const int a = side(from, to, t[0], t[1]);
    const int b = side(from, to, t[1], t[2]);
    const int c = side(from, to, t[2], t[0]);
    if (std::max({a, b, c}) > 0 && std::min({a, b, c}) < 0)
    {
        return 0;
    }
    if (a == 0 || b == 0 || c == 0 || start == 0 || end == 0)
    {
        return std::nullopt;
    }
    return start > 0 ? 1 : -1;
}
} // namespace

std::vector<std::array<std::uint32_t, 3>> triangulate(std::span<const Vec3> corners,
                                                      const Vec3& normal)
{
    Cut out;
    const auto n = static_cast<std::uint32_t>(corners.size());
    const auto turn = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
        return math::dot(math::cross(corners[b] - corners[a], corners[c] - corners[a]), normal);
    };
    if (n < 3)
    {
        return out;
    }
    if (n == 3)
    {
        return {{0, 1, 2}};
    }
    if (n == 4)
    {
        // A diagonal has to leave both halves facing out. When either would do and the corners
        // are not in one plane, take the one that lies further out, and of two equal ones the
        // shorter: a mirrored face is then folded the same way.
        const Real first = std::min(turn(0, 1, 2), turn(0, 2, 3));
        const Real second = std::min(turn(0, 1, 3), turn(1, 2, 3));
        const Real most = std::max(std::abs(first), std::abs(second));
        bool take_first = first >= second;
        if (first > 1e-6 * most && second > 1e-6 * most)
        {
            const Real a = math::distance(corners[0], corners[2]);
            const Real b = math::distance(corners[1], corners[3]);
            const Real out_by =
                math::dot((corners[0] + corners[2]) - (corners[1] + corners[3]), normal);
            take_first =
                std::abs(out_by) > 1e-9 * (a + b) ? out_by > 0.0 : a <= b * (1.0 + 1e-9);
        }
        if (take_first)
        {
            return {{0, 1, 2}, {0, 2, 3}};
        }
        return {{0, 1, 3}, {1, 2, 3}};
    }
    // Cut off ears (Meisters 1975), the roundest first.
    std::vector<std::uint32_t> left(n);
    std::iota(left.begin(), left.end(), 0U);
    while (left.size() > 3)
    {
        // Corners can lie so close together that no length is left and no score is a number.
        // Any of them will do then. Of ears that are equal but for rounding the first is taken,
        // so a model that is turned keeps its folds.
        constexpr Real even = 1e-9;
        std::size_t best = 0;
        Real score = -std::numeric_limits<Real>::infinity();
        for (std::size_t i = 0; i < left.size(); ++i)
        {
            const std::uint32_t a = left[(i + left.size() - 1) % left.size()];
            const std::uint32_t b = left[i];
            const std::uint32_t c = left[(i + 1) % left.size()];
            const Real area = turn(a, b, c);
            const Real longest = std::max({math::distance_squared(corners[a], corners[b]),
                                           math::distance_squared(corners[b], corners[c]),
                                           math::distance_squared(corners[a], corners[c])});
            Real s = area / longest;
            if (s <= score + even)
            {
                continue;
            }
            if (area > 0.0)
            {
                // A corner on the side of an ear counts as in it, also when it is there by
                // rounding only. Cut off all the same, the ear would leave a side that goes
                // past that corner on the wrong side.
                const Real near = -1e-9 * longest;
                bool empty = true;
                for (const std::uint32_t p : left)
                {
                    if (p != a && p != b && p != c && turn(a, b, p) >= near &&
                        turn(b, c, p) >= near && turn(c, a, p) >= near)
                    {
                        empty = false;
                        break;
                    }
                }
                s = empty ? s : s - 1e3;
            }
            else
            {
                s -= 1e2; // a straight corner, or one that turns in
            }
            if (s > score + even)
            {
                score = s;
                best = i;
            }
        }
        out.push_back({left[(best + left.size() - 1) % left.size()], left[best],
                       left[(best + 1) % left.size()]});
        left.erase(left.begin() + static_cast<std::ptrdiff_t>(best));
    }
    out.push_back({left[0], left[1], left[2]});
    return out;
}

Triangles triangulate(const Mesh& mesh)
{
    Triangles out;
    std::vector<std::size_t> place(mesh.points().size(), 0);
    out.points.reserve(mesh.point_count());
    for (Id p = 0; p < place.size(); ++p)
    {
        if (mesh.points()[p].alive)
        {
            place[p] = out.points.size();
            out.points.push_back(mesh.at(p));
        }
    }
    std::vector<Vec3> at;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        const Face& face = mesh.faces()[f];
        if (!face.alive)
        {
            continue;
        }
        if (face.partner != none && face.partner < f)
        {
            // The inner side of a wall is cut the same way as the outer side, so the wall
            // can be taken apart into blocks that fit.
            const auto outer = mesh.corners(face.partner);
            const auto inner = mesh.corners(f);
            at.clear();
            for (const Id p : outer)
            {
                at.push_back(mesh.at(p));
            }
            const std::size_t n = inner.size();
            for (const auto& t : triangulate(at, mesh.normal(face.partner)))
            {
                out.triangles.push_back({place[inner[(n - t[0]) % n]],
                                         place[inner[(n - t[2]) % n]],
                                         place[inner[(n - t[1]) % n]]});
                out.face.push_back(f);
            }
            continue;
        }
        const auto c = mesh.corners(f);
        at.clear();
        for (const Id p : c)
        {
            at.push_back(mesh.at(p));
        }
        auto cut = triangulate(at, mesh.normal(f));
        if (face.rim && c.size() == 4)
        {
            // The same diagonal as the block of wall behind it.
            cut = c[0] < c[1] ? Cut{{0, 1, 2}, {0, 2, 3}} : Cut{{0, 1, 3}, {1, 2, 3}};
        }
        for (const auto& t : cut)
        {
            out.triangles.push_back({place[c[t[0]]], place[c[t[1]]], place[c[t[2]]]});
            out.face.push_back(f);
        }
    }
    return out;
}

Tree::Tree(const Triangles& all)
{
    corners_.reserve(all.triangles.size());
    index_.reserve(all.triangles.size());
    for (const auto& i : all.triangles)
    {
        corners_.push_back({all.points[i.v0], all.points[i.v1], all.points[i.v2]});
        index_.push_back({i.v0, i.v1, i.v2});
    }
    // Sides between two triangles of the same face. Triangles of one face follow each other.
    folds_.assign(corners_.size(), 0);
    for (std::size_t from = 0; from < corners_.size() && all.face.size() == corners_.size();)
    {
        std::size_t to = from + 1;
        while (to < corners_.size() && all.face[to] == all.face[from])
        {
            ++to;
        }
        if (to - from > 1)
        {
            std::map<std::pair<std::size_t, std::size_t>, std::pair<std::size_t, std::size_t>>
                sides;
            for (std::size_t i = from; i < to; ++i)
            {
                for (std::size_t c = 0; c < 3; ++c)
                {
                    const std::size_t a = index_[i][c];
                    const std::size_t b = index_[i][(c + 1) % 3];
                    const auto other = sides.find({b, a});
                    if (other == sides.end())
                    {
                        sides[{a, b}] = {i, c};
                        continue;
                    }
                    const auto [beside, its_side] = other->second;
                    folds_[i] = static_cast<std::uint8_t>(folds_[i] | (1U << c));
                    folds_[beside] =
                        static_cast<std::uint8_t>(folds_[beside] | (1U << its_side));
                }
            }
        }
        from = to;
    }
    number_.resize(corners_.size());
    std::iota(number_.begin(), number_.end(), 0U);
    branches_.reserve(corners_.size());
    branches_.emplace_back();
    split(0, 0, static_cast<std::uint32_t>(corners_.size()));
}

void Tree::split(std::uint32_t at, std::uint32_t first, std::uint32_t count)
{
    constexpr Real endless = std::numeric_limits<Real>::infinity();
    Branch b{{{endless, endless, endless}, {-endless, -endless, -endless}}, first, count};
    for (std::uint32_t i = first; i < first + count; ++i)
    {
        for (const Vec3& v : corners_[number_[i]])
        {
            b.box.low = Vec3{std::min(b.box.low.x, v.x), std::min(b.box.low.y, v.y),
                             std::min(b.box.low.z, v.z)};
            b.box.high = Vec3{std::max(b.box.high.x, v.x), std::max(b.box.high.y, v.y),
                              std::max(b.box.high.z, v.z)};
        }
    }
    if (count <= 4)
    {
        branches_[at] = b;
        return;
    }
    // Two halves with the same number of triangles, across the longest side.
    const Vec3 size = b.box.high - b.box.low;
    const auto key = [&](std::uint32_t i) {
        const auto& t = corners_[i];
        return size.x >= size.y && size.x >= size.z ? t[0].x + t[1].x + t[2].x
             : size.y >= size.z                     ? t[0].y + t[1].y + t[2].y
                                                    : t[0].z + t[1].z + t[2].z;
    };
    const std::uint32_t half = count / 2;
    const auto begin = number_.begin() + first;
    std::nth_element(begin, begin + half, begin + count, [&](std::uint32_t x, std::uint32_t y) {
        const Real a = key(x);
        const Real c = key(y);
        return a != c ? a < c : x < y;
    });
    const auto child = static_cast<std::uint32_t>(branches_.size());
    b.first = child;
    b.count = 0;
    branches_[at] = b;
    branches_.emplace_back();
    branches_.emplace_back();
    split(child, first, half);
    split(child + 1, first + half, count - half);
}

std::optional<int> Tree::winding(const Vec3& point) const
{
    Steps steps;
    return winding(point, steps);
}

std::optional<int> Tree::winding(const Vec3& point, Steps& steps) const
{
    if (corners_.empty())
    {
        return 0;
    }
    const Box& all = branches_.front().box;
    Real reach = 0.0;
    for (const Real c : {all.low.x, all.low.y, all.low.z, all.high.x, all.high.y, all.high.z,
                         point.x, point.y, point.z})
    {
        reach = std::max(reach, std::abs(c));
    }
    // Odd directions, and the first that can be counted. The signs are exact, so a line that
    // misses a side by however little is counted on one of the two triangles there.
    constexpr std::array<std::array<Real, 3>, 5> ways{{{0.5377, 0.2923, 0.7909},
                                                       {-0.6133, 0.7431, 0.2677},
                                                       {0.3719, -0.8219, -0.4313},
                                                       {-0.7121, -0.1987, 0.6733},
                                                       {0.2339, 0.8887, -0.3943}}};
    for (const auto& way : ways)
    {
        const Vec3 to = point + Vec3{way[0], way[1], way[2]} * (8.0 * reach);
        bool countable = true;
        int found = 0;
        std::array<std::uint32_t, 128> waiting{};
        std::size_t count = 1;
        while (count > 0 && countable)
        {
            const Branch& b = branches_[waiting[--count]];
            steps.done += 1 + b.count;
            if (steps.too_many())
            {
                return std::nullopt;
            }
            if (!line_meets(b.box, point, to, Real{0x1p-48} * reach))
            {
                continue;
            }
            for (std::uint32_t i = 0; i < b.count; ++i)
            {
                const std::optional<int> out =
                    passes(corners_[number_[b.first + i]], point, to);
                countable = countable && out.has_value();
                found += out.value_or(0);
            }
            if (b.count == 0)
            {
                waiting[count++] = b.first;
                waiting[count++] = b.first + 1;
            }
        }
        if (countable)
        {
            return found;
        }
    }
    return std::nullopt;
}

Real Tree::distance(const Vec3& point) const
{
    Real best = std::numeric_limits<Real>::infinity();
    std::array<std::uint32_t, 128> waiting{};
    std::size_t count = corners_.empty() ? 0 : 1;
    while (count > 0)
    {
        const Branch& b = branches_[waiting[--count]];
        if (box_distance2(b.box, point) >= best)
        {
            continue;
        }
        for (std::uint32_t i = 0; i < b.count; ++i)
        {
            best = std::min(best, triangle_distance2(point, corners_[number_[b.first + i]]));
        }
        if (b.count == 0)
        {
            const Real left = box_distance2(branches_[b.first].box, point);
            const Real right = box_distance2(branches_[b.first + 1].box, point);
            waiting[count++] = b.first + (left < right ? 1U : 0U);
            waiting[count++] = b.first + (left < right ? 0U : 1U);
        }
    }
    return std::sqrt(best);
}

Tree::Meetings Tree::meetings(std::size_t limit) const
{
    Steps steps;
    return meetings(limit, steps);
}

Tree::Meetings Tree::meetings(std::size_t limit, Steps& steps) const
{
    Meetings out;
    out.touching.assign(corners_.size(), 0);
    if (corners_.empty())
    {
        return out;
    }
    Real reach = 0.0;
    for (const Real c :
         {branches_.front().box.low.x, branches_.front().box.low.y, branches_.front().box.low.z,
          branches_.front().box.high.x, branches_.front().box.high.y,
          branches_.front().box.high.z})
    {
        reach = std::max(reach, std::abs(c));
    }
    // By how much rounding can move the corners of two triangles against each other.
    const auto slack = [&](const Corners& a, const Corners& b) {
        const Real wide = std::max({math::distance(a[0], a[1]), math::distance(a[1], a[2]),
                                    math::distance(a[2], a[0]), math::distance(b[0], b[1]),
                                    math::distance(b[1], b[2]), math::distance(b[2], b[0])});
        return std::max(1e-12 * wide, Real{0x1p-49} * reach);
    };
    // Whether a triangle reaches through the plane of another by more than that. Two boxes
    // that stand on each other can cross by 1e-17 m, and that is still touching.
    const auto deep = [&](const Corners& of, const Corners& plane) {
        const Vec3 n = math::cross(plane[1] - plane[0], plane[2] - plane[0]);
        const Real size = math::length(n);
        Real above = 0.0;
        Real below = 0.0;
        for (const Vec3& p : of)
        {
            const Real off = math::dot(p - plane[0], n);
            above = std::max(above, off);
            below = std::max(below, -off);
        }
        return std::min(above, below) > slack(of, plane) * size;
    };
    const auto test = [&](std::uint32_t x, std::uint32_t y) {
        std::array<bool, 3> shared_x{};
        std::array<bool, 3> shared_y{};
        int shared = 0;
        for (std::size_t i = 0; i < 3; ++i)
        {
            for (std::size_t j = 0; j < 3; ++j)
            {
                if (index_[x][i] == index_[y][j])
                {
                    shared_x[i] = true;
                    shared_y[j] = true;
                    ++shared;
                }
            }
        }
        if (shared >= 2)
        {
            // They hang together at an edge. Folded flat they show up as a wrong side later.
            return false;
        }
        // All on one side, but for a shared corner: they can't meet anywhere else.
        const auto on_one_side = [](const Sides& s, const std::array<bool, 3>& is_shared) {
            bool above = true;
            bool below = true;
            for (std::size_t i = 0; i < 3; ++i)
            {
                above = above && (is_shared[i] || s[i] > 0);
                below = below && (is_shared[i] || s[i] < 0);
            }
            return above || below;
        };
        const Sides of_x = sides_of(corners_[x], corners_[y]);
        if (on_one_side(of_x, shared_x))
        {
            return false;
        }
        const Sides of_y = sides_of(corners_[y], corners_[x]);
        if (on_one_side(of_y, shared_y))
        {
            return false;
        }
        out.touching[x] = 1;
        out.touching[y] = 1;
        if (!deep(corners_[x], corners_[y]) || !deep(corners_[y], corners_[x]))
        {
            return false;
        }
        if (go_through(corners_[x], of_x, corners_[y], of_y))
        {
            return common_length(corners_[x], corners_[y]) > slack(corners_[x], corners_[y]);
        }
        for (std::size_t i = 0; i < 3; ++i)
        {
            const std::size_t j = (i + 1) % 3;
            // An edge that starts at the shared point can only touch there.
            if (!shared_x[i] && !shared_x[j] && of_x[i] * of_x[j] < 0 &&
                pierces(corners_[x][i], corners_[x][j], corners_[y], folds_[y]))
            {
                return true;
            }
            if (!shared_y[i] && !shared_y[j] && of_y[i] * of_y[j] < 0 &&
                pierces(corners_[y][i], corners_[y][j], corners_[x], folds_[x]))
            {
                return true;
            }
        }
        return false;
    };
    constexpr std::uint64_t pair_steps = 4; // since two take longer than one and a line
    std::vector<std::pair<std::uint32_t, std::uint32_t>> waiting{{0, 0}};
    while (!waiting.empty() && out.crossing.size() < limit && !steps.too_many())
    {
        const auto [a, b] = waiting.back();
        waiting.pop_back();
        const Branch& p = branches_[a];
        const Branch& q = branches_[b];
        steps.done += pair_steps;
        if (a != b && apart(p.box, q.box))
        {
            continue;
        }
        steps.done += pair_steps * p.count * q.count;
        if (p.count > 0 && q.count > 0)
        {
            for (std::uint32_t i = 0; i < p.count; ++i)
            {
                for (std::uint32_t j = a == b ? i + 1 : 0; j < q.count; ++j)
                {
                    const std::uint32_t x = number_[p.first + i];
                    const std::uint32_t y = number_[q.first + j];
                    if (test(x, y))
                    {
                        out.crossing.emplace_back(std::min(x, y), std::max(x, y));
                    }
                }
            }
        }
        else if (a == b)
        {
            waiting.emplace_back(p.first, p.first);
            waiting.emplace_back(p.first + 1, p.first + 1);
            waiting.emplace_back(p.first, p.first + 1);
        }
        else if (q.count > 0 || (p.count == 0 && p.box.size() >= q.box.size()))
        {
            waiting.emplace_back(p.first, b);
            waiting.emplace_back(p.first + 1, b);
        }
        else
        {
            waiting.emplace_back(a, q.first);
            waiting.emplace_back(a, q.first + 1);
        }
    }
    std::sort(out.crossing.begin(), out.crossing.end());
    return out;
}
} // namespace malloy::model
