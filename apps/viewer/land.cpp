#include "land.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>
#include <utility>

#include <malloy/view3d/road.hpp>

namespace viewer
{
namespace cars = malloy::cars;
namespace view3d = malloy::view3d;
using malloy::math::Vec3;

namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double made_every = 16.0;  // m: the land is made again when one has gone so far
constexpr double least_reach = 1600.0; // from the middle, each way
constexpr int most_doublings = 10;     // of that, when the eye is far away
constexpr double base_every = 8192.0; // the base moves rarely, since the patterns go by it
constexpr double last_place = 1e12;   // m: farther out there is no land, since a car gets lost
constexpr std::size_t most_joints = 200;
constexpr double dash_period = 12.0; // of the lines between lanes: 3 m of paint and 9 m without

// --- chance, the same for the same place on every computer ---

std::uint32_t mixed(std::int64_t a, std::int64_t b, std::uint32_t seed)
{
    std::uint32_t h = seed;
    for (const std::int64_t part : {a, b})
    {
        h ^= static_cast<std::uint32_t>(part) * 0x85EBCA6BU + static_cast<std::uint32_t>(part >> 32);
        h = (h << 13U) | (h >> 19U);
        h = h * 5U + 0xE6546B64U;
    }
    h ^= h >> 16U;
    h *= 0xC2B2AE35U;
    return h ^ (h >> 15U);
}

double chance(std::int64_t a, std::int64_t b, std::uint32_t seed)
{
    return static_cast<double>(mixed(a, b, seed)) / 4294967296.0;
}

double smooth(double t)
{
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// Gentle hills between 0 and 1, about a unit wide.
double hills(double x, double y, std::uint32_t seed)
{
    const double fx = std::floor(x);
    const double fy = std::floor(y);
    const auto i = static_cast<std::int64_t>(fx);
    const auto j = static_cast<std::int64_t>(fy);
    const double u = smooth(x - fx);
    const double v = smooth(y - fy);
    const double low = std::lerp(chance(i, j, seed), chance(i + 1, j, seed), u);
    const double high = std::lerp(chance(i, j + 1, seed), chance(i + 1, j + 1, seed), u);
    return std::lerp(low, high, v);
}

// How high the land is above the road, `away` from its edge. It is flat beside the road and
// climbs more on the left, which the camera looks at first.
double rise(double x, double away, bool left)
{
    const double ditch = -0.05 - 0.35 * smooth((away - 1.5) / 3.0);
    const double wave = hills(x / 150.0, away / 110.0, left ? 11U : 12U) * 0.7 +
                        hills(x / 57.0, away / 49.0, left ? 13U : 14U) * 0.3;
    const double climb = left ? 15.0 * smooth((away - 9.0) / 90.0) * (0.25 + wave) +
                                    34.0 * smooth((away - 120.0) / 500.0) * wave
                              : 7.0 * smooth((away - 14.0) / 130.0) * (wave - 0.45) +
                                    20.0 * smooth((away - 200.0) / 500.0) * wave;
    return ditch + climb;
}

// --- building shapes ---

void add_vertex(Shape& shape, const Vec3& at, const Vec3& normal, double first, double second)
{
    for (const double part : {at.x, at.y, at.z})
    {
        shape.places.push_back(static_cast<float>(part));
    }
    for (const double part : {normal.x, normal.y, normal.z})
    {
        shape.normals.push_back(static_cast<float>(part));
    }
    shape.marks.push_back(static_cast<float>(first));
    shape.marks.push_back(static_cast<float>(second));
}

int vertices(const Shape& shape)
{
    return static_cast<int>(shape.places.size() / 3);
}

// A mesh of `columns` by `rows` vertices that were added row by row.
void add_mesh(Shape& shape, int first, int columns, int rows, bool other_way)
{
    for (int j = 0; j + 1 < rows; ++j)
    {
        for (int i = 0; i + 1 < columns; ++i)
        {
            const int a = first + j * columns + i;
            std::array<int, 6> corners{a, a + 1, a + columns + 1, a, a + columns + 1, a + columns};
            if (other_way)
            {
                std::swap(corners[1], corners[2]);
                std::swap(corners[4], corners[5]);
            }
            for (const int k : corners)
            {
                shape.indices.push_back(static_cast<unsigned short>(k));
            }
        }
    }
}

// A box from one end to the other, which goes along x or z, with its own normals.
void add_box(Shape& shape, const Vec3& from, const Vec3& to, double half_y, double half_z)
{
    const Vec3 along = malloy::math::normalize(to - from);
    const Vec3 side{0.0, 1.0, 0.0};
    const Vec3 up = malloy::math::cross(along, side);
    const Vec3 middle = (from + to) * 0.5;
    const Vec3 half = (to - from) * 0.5;
    const std::array<Vec3, 3> reach{half, side * half_y, up * half_z};
    for (std::size_t k = 0; k < 3; ++k)
    {
        for (const double sign : {1.0, -1.0})
        {
            const Vec3 out = reach[k] * sign;
            const Vec3 u = reach[(k + 1) % 3] * sign;
            const Vec3 v = reach[(k + 2) % 3];
            const Vec3 normal = malloy::math::normalize(out);
            const int first = vertices(shape);
            add_vertex(shape, middle + out - u - v, normal, 0.0, 0.0);
            add_vertex(shape, middle + out + u - v, normal, 0.0, 0.0);
            add_vertex(shape, middle + out + u + v, normal, 0.0, 0.0);
            add_vertex(shape, middle + out - u + v, normal, 0.0, 0.0);
            for (const int c : {0, 1, 2, 0, 2, 3})
            {
                shape.indices.push_back(static_cast<unsigned short>(first + c));
            }
        }
    }
}

// Normals from the triangles round each vertex.
void smooth_normals(Shape& shape)
{
    const std::size_t count = shape.places.size() / 3;
    std::vector<Vec3> sums(count);
    const auto place = [&](std::size_t i) {
        return Vec3{shape.places[3 * i], shape.places[3 * i + 1], shape.places[3 * i + 2]};
    };
    for (std::size_t t = 0; t + 2 < shape.indices.size(); t += 3)
    {
        const std::size_t a = shape.indices[t];
        const std::size_t b = shape.indices[t + 1];
        const std::size_t c = shape.indices[t + 2];
        const Vec3 normal = malloy::math::cross(place(b) - place(a), place(c) - place(a));
        for (const std::size_t i : {a, b, c})
        {
            sums[i] += normal;
        }
    }
    shape.normals.clear();
    for (const Vec3& sum : sums)
    {
        const double length = malloy::math::length(sum);
        const Vec3 normal = length > 0.0 ? sum / length : Vec3{0.0, 0.0, 1.0};
        for (const double part : {normal.x, normal.y, normal.z})
        {
            shape.normals.push_back(static_cast<float>(part));
        }
    }
}

// --- the land ---

// Where the road is above x, which the land beside it follows.
double height_at(const cars::RoadProfile& road, double x)
{
    return road.height(road.position(x));
}

// The places along x where the land has vertices: dense in the middle, and wherever the
// road bends, so that no edge of the land cuts through it there.
std::vector<double> places_along(const cars::RoadProfile& road, double center, double reach)
{
    std::vector<double> all{center};
    for (double out = 4.0; out < reach; out += std::max(4.0, 0.06 * out))
    {
        all.push_back(center + out);
        all.push_back(center - out);
    }
    all.push_back(center + reach);
    all.push_back(center - reach);
    std::vector<double> joints;
    for (std::size_t i = 1; i < road.pieces().size(); ++i)
    {
        const double x = road.pieces()[i].run;
        if (std::abs(x - center) < reach)
        {
            joints.push_back(x);
        }
    }
    if (joints.size() > most_joints) // the nearest ones, and the rest are far away
    {
        std::sort(joints.begin(), joints.end(), [center](double a, double b) {
            return std::abs(a - center) < std::abs(b - center);
        });
        joints.resize(most_joints);
    }
    all.insert(all.end(), joints.begin(), joints.end());
    std::sort(all.begin(), all.end());
    all.erase(std::unique(all.begin(), all.end(),
                          [](double a, double b) { return b - a < 0.05; }),
              all.end());
    return all;
}

constexpr std::array places_across{0.0,   0.4,   1.0,   2.0,   3.2,   5.0,   8.0,   12.0,  18.0,
                                   26.0,  36.0,  48.0,  62.0,  80.0,  100.0, 125.0, 155.0, 190.0,
                                   230.0, 280.0, 340.0, 420.0, 520.0, 650.0, 800.0, 1000.0, 1300.0};

std::vector<double> places_away(double reach)
{
    std::vector<double> all(places_across.begin(), places_across.end());
    while (all.back() < 0.8 * reach)
    {
        all.push_back(all.back() * 1.5);
    }
    return all;
}

// How high the land is drawn `away` from the road: on the flat between the places of the
// mesh round there, or a little under it.
double drawn_rise(const cars::RoadProfile& road, const std::vector<double>& along,
                  const std::vector<double>& across, double x, double away, bool left)
{
    const auto before = [](const std::vector<double>& all, double at) {
        const auto next = std::upper_bound(all.begin() + 1, all.end() - 1, at);
        return static_cast<std::size_t>(next - all.begin()) - 1;
    };
    const std::size_t i = before(along, x);
    const std::size_t j = before(across, away);
    const double u = std::clamp((x - along[i]) / (along[i + 1] - along[i]), 0.0, 1.0);
    const double v = std::clamp((away - across[j]) / (across[j + 1] - across[j]), 0.0, 1.0);
    const auto corner = [&](std::size_t k, std::size_t m) {
        return height_at(road, along[i + k]) + rise(along[i + k], across[j + m], left);
    };
    // Each square is two triangles, one on each side of the line from its first corner.
    const double near = corner(0, 0);
    const double far = corner(1, 1);
    return u > v ? near + (corner(1, 0) - near) * u + (far - corner(1, 0)) * v
                 : near + (corner(0, 1) - near) * v + (far - corner(0, 1)) * u;
}

Shape ground_of(const cars::RoadProfile& road, const std::vector<double>& along,
                const std::vector<double>& across, double half_width, const Vec3& base)
{
    Shape ground;
    for (const bool left : {true, false})
    {
        const int first = vertices(ground);
        const double side = left ? 1.0 : -1.0;
        const auto place = [&](double x, double away) {
            return Vec3{x, side * (half_width - 0.05 + away),
                        height_at(road, x) + rise(x, away, left)};
        };
        for (const double away : across)
        {
            for (const double x : along)
            {
                // The slope of the land, from what is a little to each side.
                const double step = 0.5 + 0.02 * away;
                const Vec3 u = place(x + step, away) - place(x - step, away);
                const Vec3 v = place(x, away + step) - place(x, std::max(away - step, 0.0));
                const Vec3 normal = malloy::math::normalize(malloy::math::cross(u, v) * side);
                add_vertex(ground, place(x, away) - base, normal, away, side);
            }
        }
        add_mesh(ground, first, static_cast<int>(along.size()),
                 static_cast<int>(across.size()), !left);
    }
    return ground;
}

Shape road_shape(const cars::RoadProfile& road, const std::vector<double>& along,
                 double half_width, const Vec3& base)
{
    Shape shape;
    const double from = std::floor(road.position(base.x) / dash_period) * dash_period;
    for (const double y : {-half_width, half_width})
    {
        for (const double x : along)
        {
            const double position = road.position(x);
            const cars::Slope slope = road.pieces()[road.index(position)].slope;
            add_vertex(shape, Vec3{x, y, height_at(road, x)} - base,
                       Vec3{-slope.sine, 0.0, slope.cosine}, position - from, y);
        }
    }
    add_mesh(shape, 0, static_cast<int>(along.size()), 2, false);
    return shape;
}

// A rail on the left of the road, and a lamp every 60 m.
Shape fittings_of(const cars::RoadProfile& road, double center, double half_width,
                  const Vec3& base)
{
    Shape shape;
    const double y = half_width + 1.5;
    const auto on_ground = [&](double x, double up) {
        return Vec3{x, y, height_at(road, x) + up} - base;
    };
    constexpr double post = 4.0;
    const auto first = static_cast<std::int64_t>(std::floor((center - 700.0) / post));
    const auto last = static_cast<std::int64_t>(std::ceil((center + 700.0) / post));
    const double first_near = std::floor((center - 256.0) / 16.0) * 16.0; // where i % 4 is 0
    for (std::int64_t i = first; i < last; ++i)
    {
        const double x = static_cast<double>(i) * post;
        const bool near = x >= first_near && x < first_near + 512.0;
        if (near)
        {
            add_box(shape, on_ground(x, -0.5), on_ground(x, 0.72), 0.05, 0.05);
        }
        if (near)
        {
            add_box(shape, on_ground(x, 0.62), on_ground(x + post, 0.62), 0.035, 0.15);
        }
        else if (i % 4 == 0)
        {
            add_box(shape, on_ground(x, 0.62), on_ground(x + 4.0 * post, 0.62), 0.035, 0.15);
        }
    }
    constexpr double lamp = 60.0;
    for (auto i = static_cast<std::int64_t>(std::floor((center - 500.0) / lamp));
         static_cast<double>(i) * lamp < center + 500.0; ++i)
    {
        const double x = static_cast<double>(i) * lamp + 20.0;
        const Vec3 foot = Vec3{x, y + 1.2, height_at(road, x) - 0.5} - base;
        const Vec3 top = foot + Vec3{0.0, 0.0, 8.7};
        add_box(shape, foot, top, 0.07, 0.07);
        add_box(shape, top + Vec3{-0.05, -1.0, 0.0}, top + Vec3{0.05, -1.0, 0.0}, 1.05, 0.04);
        add_box(shape, top + Vec3{-0.14, -1.9, -0.06}, top + Vec3{0.14, -1.9, -0.06}, 0.38, 0.05);
    }
    return shape;
}

// Trees in clumps. On the right, where the eye is at first, they stand farther away.
std::vector<Tree> trees_of(const cars::RoadProfile& road, const std::vector<double>& along,
                           const std::vector<double>& across, double center, double half_width,
                           const Vec3& base)
{
    std::vector<Tree> trees;
    constexpr double cell = 13.0;
    const auto around = static_cast<std::int64_t>(std::floor(center / cell));
    for (const bool left : {true, false})
    {
        const double nearest = left ? 12.0 : 42.0;
        for (std::int64_t j = 0; j < 24; ++j)
        {
            for (std::int64_t i = around - 34; i <= around + 34; ++i)
            {
                const std::uint32_t seed = left ? 21U : 31U;
                const double clump = hills(static_cast<double>(i) / 4.0,
                                           static_cast<double>(j) / 4.0, seed);
                if (chance(i, j, seed + 1U) > 0.05 + 0.5 * smooth((clump - 0.45) * 2.5))
                {
                    continue;
                }
                const double x = (static_cast<double>(i) + chance(i, j, seed + 2U)) * cell;
                const double away =
                    nearest + (static_cast<double>(j) + chance(i, j, seed + 3U)) * cell;
                Tree tree;
                tree.x = static_cast<float>(x - base.x);
                tree.y = static_cast<float>((left ? 1.0 : -1.0) * (half_width + away) - base.y);
                tree.z = static_cast<float>(drawn_rise(road, along, across, x, away, left) - 0.15 -
                                            base.z);
                tree.height = static_cast<float>(5.5 + 5.0 * chance(i, j, seed + 4U));
                tree.turn = static_cast<float>(2.0 * pi * chance(i, j, seed + 5U));
                tree.shade = static_cast<float>(chance(i, j, seed + 6U));
                trees.push_back(tree);
            }
        }
    }
    return trees;
}

bool same(const std::vector<cars::Stretch>& a, const std::vector<cars::Stretch>& b)
{
    return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                      [](const cars::Stretch& x, const cars::Stretch& y) {
                          return x.length == y.length && x.grade == y.grade;
                      });
}

// --- the car ---

struct Knot
{
    double at;
    double value;
};

// A smooth line through the knots that never overshoots them.
double through(std::span<const Knot> knots, double at)
{
    if (at <= knots.front().at)
    {
        return knots.front().value;
    }
    for (std::size_t i = 0; i + 1 < knots.size(); ++i)
    {
        if (at > knots[i + 1].at)
        {
            continue;
        }
        const auto slope = [&](std::size_t k) {
            if (k == 0 || k + 1 == knots.size())
            {
                return 0.0;
            }
            const double before =
                (knots[k].value - knots[k - 1].value) / (knots[k].at - knots[k - 1].at);
            const double after =
                (knots[k + 1].value - knots[k].value) / (knots[k + 1].at - knots[k].at);
            return before * after <= 0.0 ? 0.0 : 2.0 * before * after / (before + after);
        };
        const double wide = knots[i + 1].at - knots[i].at;
        const double t = (at - knots[i].at) / wide;
        const double t2 = t * t;
        const double t3 = t2 * t;
        return knots[i].value * (2.0 * t3 - 3.0 * t2 + 1.0) +
               slope(i) * wide * (t3 - 2.0 * t2 + t) +
               knots[i + 1].value * (3.0 * t2 - 2.0 * t3) + slope(i + 1) * wide * (t3 - t2);
    }
    return knots.back().value;
}

// Seen from the side, the top of the car, and seen from above, half its width.
constexpr std::array car_top{Knot{-2.25, 0.66}, Knot{-2.20, 0.84}, Knot{-2.05, 0.93},
                             Knot{-1.55, 0.98}, Knot{-0.85, 1.36}, Knot{-0.45, 1.43},
                             Knot{0.05, 1.44},  Knot{0.35, 1.39},  Knot{1.02, 0.98},
                             Knot{1.55, 0.90},  Knot{2.02, 0.78},  Knot{2.18, 0.68},
                             Knot{2.25, 0.54}};
constexpr std::array car_side_line{Knot{-2.25, 0.60}, Knot{-2.15, 0.76}, Knot{-1.80, 0.85},
                                   Knot{-0.80, 0.89}, Knot{0.80, 0.89},  Knot{1.60, 0.86},
                                   Knot{2.05, 0.74},  Knot{2.20, 0.62},  Knot{2.25, 0.50}};
constexpr double belt = 0.93; // where the windows begin

double car_bottom(double x)
{
    double low = 0.24 + 0.16 * smooth((std::abs(x) - 1.95) / 0.3);
    for (const double axle : {static_cast<double>(front_axle), static_cast<double>(rear_axle)})
    {
        constexpr double arch = static_cast<double>(wheel_radius) + 0.055;
        const double from = std::abs(x - axle);
        if (from < arch)
        {
            low = std::max(low, static_cast<double>(wheel_radius) +
                                    std::sqrt(arch * arch - from * from));
        }
    }
    return low;
}

// Half of the outline across the car, from the middle of its floor to the middle of its roof.
std::vector<Vec3> car_section(double x)
{
    const double top = through(car_top, x);
    const double w = through(car_side_line, x);
    const double low = std::min(car_bottom(x), top - 0.12);
    const double shoulder = std::min(belt, top - 0.035);
    const double cabin = std::max(top - shoulder - 0.035, 0.0) / 0.5; // 0 over the hood, 1 at the roof
    const double roof = std::lerp(w * 0.90, 0.60, std::min(cabin, 1.0));
    const double mid = std::lerp(low, shoulder, 0.5);
    return {Vec3{x, 0.0, low},
            Vec3{x, w * 0.80, low},
            Vec3{x, w * 0.955, low + 0.02},
            Vec3{x, w * 0.985, low + 0.07},
            Vec3{x, w, mid},
            Vec3{x, w * 0.985, std::lerp(mid, shoulder, 0.7)},
            Vec3{x, w * 0.955, shoulder - 0.015},
            Vec3{x, w * 0.92, shoulder + 0.01},
            Vec3{x, std::lerp(w * 0.915, roof, 0.5), std::lerp(shoulder + 0.01, top - 0.04, 0.5)},
            Vec3{x, std::lerp(w * 0.90, roof, 0.94), std::lerp(shoulder + 0.012, top - 0.04, 0.93)},
            Vec3{x, roof * 0.93, top - 0.022},
            Vec3{x, roof * 0.62, top - 0.006},
            Vec3{x, 0.0, top}};
}
} // namespace

double Landscape::height(const cars::CarWorld& world, double x, double y) const
{
    const double away = std::abs(y) - land_.half_width;
    if (!(away > 0.0) || along_.empty())
    {
        return height_at(world.road(), x);
    }
    // Far out the land is drawn flat over wide places, and can be higher than it is.
    return std::max(height_at(world.road(), x) + rise(x, away, y > 0.0),
                    drawn_rise(world.road(), along_, across_, x, away, y > 0.0));
}

const Land& Landscape::round(const cars::CarWorld& world, const view3d::Camera& camera)
{
    static std::uint64_t made = 0; // of every road in the program, so that no two are taken for one
    const double away = malloy::math::distance(camera.position, camera.target);
    double reach = least_reach;
    for (int i = 0; i < most_doublings && reach < 2.5 * away; ++i)
    {
        reach *= 2.0;
    }
    const std::size_t count = view3d::lanes(world.cars().size());
    // What is there already may reach twice as far, so that an eye at the limit does not have
    // the land made again and again.
    if (land_.made != 0 && reach < land_.reach && 2.0 * reach >= land_.reach)
    {
        reach = land_.reach;
    }
    const double center =
        std::round(std::clamp(camera.target.x, -last_place, last_place) / made_every) * made_every;
    if (land_.made != 0 && center == center_ && reach == land_.reach && count == land_.lanes &&
        same(stretches_, world.road_settings().stretches))
    {
        return land_;
    }
    center_ = center;
    stretches_ = world.road_settings().stretches;
    const cars::RoadProfile& road = world.road();
    land_.made = ++made;
    land_.reach = reach;
    land_.lanes = count;
    land_.half_width = view3d::road_half_width(world.cars().size());
    land_.base = Vec3{std::round(center / base_every) * base_every, 0.0, height_at(road, center)};
    along_ = places_along(road, center, reach);
    across_ = places_away(reach);
    land_.ground = ground_of(road, along_, across_, land_.half_width, land_.base);
    land_.road = road_shape(road, along_, land_.half_width, land_.base);
    land_.fittings = fittings_of(road, center, land_.half_width, land_.base);
    land_.trees = trees_of(road, along_, across_, center, land_.half_width, land_.base);
    return land_;
}

Shape car_shape()
{
    Shape shape;
    constexpr int stations = 130;
    int columns = 0;
    for (int i = 0; i <= stations; ++i)
    {
        // Closer together toward the two ends, where it is round.
        const double t = static_cast<double>(i) / stations * 2.0 - 1.0;
        const double x = 2.25 * (0.72 * t + 0.28 * std::sin(t * pi * 0.5));
        std::vector<Vec3> half = car_section(x);
        std::vector<Vec3> ring = half;
        for (std::size_t k = half.size() - 1; k-- > 0;)
        {
            ring.push_back(Vec3{half[k].x, -half[k].y, half[k].z});
        }
        columns = static_cast<int>(ring.size());
        for (const Vec3& at : ring)
        {
            add_vertex(shape, at, Vec3{}, 0.0, 0.0);
        }
    }
    add_mesh(shape, 0, columns, stations + 1, false);
    // The two ends are flat, with a point in the middle.
    for (const bool front : {false, true})
    {
        const int ring = front ? stations * columns : 0;
        const auto at = static_cast<std::size_t>(ring) * 3;
        const double x = shape.places[at];
        const int middle = vertices(shape);
        add_vertex(shape, Vec3{x, 0.0, 0.5}, Vec3{}, 0.0, 0.0);
        for (int k = 0; k + 1 < columns; ++k)
        {
            const std::array<int, 3> corners{middle, front ? ring + k : ring + k + 1,
                                             front ? ring + k + 1 : ring + k};
            for (const int c : corners)
            {
                shape.indices.push_back(static_cast<unsigned short>(c));
            }
        }
    }
    // A mirror on each side.
    for (const double side : {1.0, -1.0})
    {
        const int first = vertices(shape);
        constexpr int rings = 8;
        constexpr int slices = 12;
        for (int j = 0; j <= rings; ++j)
        {
            const double down = pi * j / rings;
            for (int i = 0; i <= slices; ++i)
            {
                const double turn = 2.0 * pi * i / slices;
                add_vertex(shape,
                           Vec3{0.72 + 0.055 * std::sin(down) * std::cos(turn),
                                side * 0.93 + 0.095 * std::sin(down) * std::sin(turn),
                                0.985 + 0.062 * std::cos(down)},
                           Vec3{}, 1.0, 0.0);
            }
        }
        add_mesh(shape, first, slices + 1, rings + 1, true);
    }
    smooth_normals(shape);
    return shape;
}

Shape wheel_shape()
{
    // Its outline from the hub out over the tread and back, turned round y.
    struct Edge
    {
        double out;
        double side;
        bool starts; // a sharp edge: the next part has normals of its own
    };
    constexpr std::array outline{Edge{0.001, 0.70, false}, Edge{0.55, 0.72, false},
                                 Edge{0.66, 0.84, false},  Edge{0.70, 0.96, false},
                                 Edge{0.90, 1.00, false},  Edge{0.98, 0.88, false},
                                 Edge{1.00, 0.60, false},  Edge{1.00, -0.60, false},
                                 Edge{0.98, -0.88, false}, Edge{0.90, -1.00, false},
                                 Edge{0.70, -0.96, false}, Edge{0.66, -0.84, false},
                                 Edge{0.55, -0.72, false}, Edge{0.001, -0.70, false}};
    constexpr int round = 40;
    Shape shape;
    for (const Edge& edge : outline)
    {
        for (int i = 0; i <= round; ++i)
        {
            const double turn = 2.0 * pi * i / round;
            add_vertex(shape,
                       Vec3{edge.out * std::cos(turn), edge.side, edge.out * std::sin(turn)},
                       Vec3{}, 0.0, 0.0);
        }
    }
    add_mesh(shape, 0, round + 1, static_cast<int>(outline.size()), false);
    smooth_normals(shape);
    return shape;
}

Shape crown_shape(bool near)
{
    const int rings = near ? 26 : 8;
    const int slices = near ? 34 : 10;
    Shape shape;
    for (int j = 0; j <= rings; ++j)
    {
        const double down = pi * j / rings;
        for (int i = 0; i <= slices; ++i)
        {
            const double turn = 2.0 * pi * (i % slices) / slices;
            const Vec3 out{std::sin(down) * std::cos(turn), std::sin(down) * std::sin(turn),
                           std::cos(down)};
            // Lumps, and a narrower top than bottom.
            const double lumps =
                0.17 * std::sin(5.0 * out.x + 2.0 * out.z) * std::sin(4.0 * out.y + 1.0) +
                0.10 * std::sin(11.0 * out.x - 3.0) * std::sin(10.0 * out.y) *
                    std::sin(9.0 * out.z + 1.0) +
                0.035 * std::sin(21.0 * out.x + 1.0) * std::sin(19.0 * out.y + 2.0) *
                    std::sin(20.0 * out.z);
            const double wide = (0.37 - 0.05 * out.z) * (1.0 + lumps);
            add_vertex(shape,
                       Vec3{out.x * wide, out.y * wide, 0.60 + out.z * 0.38 * (1.0 + 0.6 * lumps)},
                       Vec3{}, 0.0, 0.0);
        }
    }
    add_mesh(shape, 0, slices + 1, rings + 1, true);
    smooth_normals(shape);
    return shape;
}

Shape trunk_shape()
{
    constexpr int slices = 8;
    Shape shape;
    for (const auto& [up, wide] : {std::pair{0.0, 0.034}, std::pair{0.42, 0.022}})
    {
        for (int i = 0; i <= slices; ++i)
        {
            const double turn = 2.0 * pi * i / slices;
            const Vec3 out{std::cos(turn), std::sin(turn), 0.0};
            add_vertex(shape, out * wide + Vec3{0.0, 0.0, up}, out, 0.0, 0.0);
        }
    }
    add_mesh(shape, 0, slices + 1, 2, false);
    return shape;
}
} // namespace viewer
