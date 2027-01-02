#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>

#include <malloy/nbody/real_bodies.hpp>
#include <malloy/nodes/rebuild.hpp>
#include <malloy/scene/file.hpp>

#include "../test_check.hpp"
#include "examples.hpp"

// What nodes make, against numbers that were worked out with 70-digit decimals and not with this
// program. Lengths are in m and angles in degrees. A turn is w, x, y, z.
using namespace node_tests;
using malloy::math::Quat;

namespace
{
using Row = std::vector<Real>;

// clang-format off
const std::vector<Row> ring{{3, 0, 0.5, 1, 0, 0, 0},
         {2.59807621135332, 1.5, 0.5, 0.965925826289068, 0, 0, 0.258819045102521},
         {1.5, 2.59807621135332, 0.5, 0.866025403784439, 0, 0, 0.5},
         {0, 3, 0.5, 0.707106781186548, 0, 0, 0.707106781186548},
         {-1.5, 2.59807621135332, 0.5, 0.5, 0, 0, 0.866025403784439},
         {-2.59807621135332, 1.5, 0.5, 0.258819045102521, 0, 0, 0.965925826289068},
         {-3, 0, 0.5, 0, 0, 0, 1},
         {-2.59807621135332, -1.5, 0.5, 0.258819045102521, 0, 0, -0.965925826289068},
         {-1.5, -2.59807621135332, 0.5, 0.5, 0, 0, -0.866025403784439},
         {0, -3, 0.5, 0.707106781186548, 0, 0, -0.707106781186548},
         {1.5, -2.59807621135332, 0.5, 0.866025403784439, 0, 0, -0.5},
         {2.59807621135332, -1.5, 0.5, 0.965925826289068, 0, 0, -0.258819045102521}};
const std::vector<Row> turned{{2.1, 0.2, 0.7, 0.90630778703665, 0.422618261740699, 0, 0},
         {0.458724384928359, 2.05902208309481, 0.7, 0.733218401847, 0.341905355881425, 0.248408781600663, 0.53271435125797},
         {-1.81649273864588, 1.0725456309392, 0.7, 0.280064508328676, 0.130596225011076, 0.401933851733823, 0.861949926630246},
         {-1.58137863772889, -1.39615242868918, 0.7, 0.280064508328676, 0.130596225011076, -0.401933851733823, -0.861949926630246},
         {0.83914699144642, -1.93541528534483, 0.7, 0.733218401847, 0.341905355881425, -0.248408781600663, -0.53271435125797}};
const std::vector<Row> speeds{{1, 2, 3},
         {-1.59309603821536, 1.56909050504505, 3},
         {-1.98458749895989, -1.03024873645742, 3},
         {0.366553510209999, -2.20581924104237, 3},
         {2.21113002696525, -0.333022527545259, 3}};
const std::vector<Row> wheel{{7, 0, 2, 0.707106781186548, 0.707106781186548, 0, 0},
         {5, 0, 4, 0.5, 0.5, -0.5, 0.5},
         {3, 0, 2, 0, 0, 0.707106781186548, -0.707106781186548},
         {5, 0, 0, 0.5, 0.5, 0.5, -0.5}};
const std::vector<Row> odd{{-0.5, -0.7, 1},
         {0, -0.7, 1},
         {0.5, -0.7, 1},
         {-0.5, 0, 1},
         {0, 0, 1},
         {0.5, 0, 1},
         {-0.5, 0.7, 1},
         {0, 0.7, 1},
         {0.5, 0.7, 1}};
const std::vector<Row> even{{-0.5, -2.75, -0.5},
         {0.5, -2.75, -0.5},
         {1.5, -2.75, -0.5},
         {2.5, -2.75, -0.5},
         {-0.5, -1.25, -0.5},
         {0.5, -1.25, -0.5},
         {1.5, -1.25, -0.5},
         {2.5, -1.25, -0.5},
         {-0.5, -2.75, 1.5},
         {0.5, -2.75, 1.5},
         {1.5, -2.75, 1.5},
         {2.5, -2.75, 1.5},
         {-0.5, -1.25, 1.5},
         {0.5, -1.25, 1.5},
         {1.5, -1.25, 1.5},
         {2.5, -1.25, 1.5}};
const std::vector<Row> stair{{1, 1, 0.1, 1, 0, 0, 0},
         {1.3, 1, 0.3, 0.99144486137381, 0, 0, 0.130526192220052},
         {1.6, 1, 0.5, 0.965925826289068, 0, 0, 0.258819045102521},
         {1.9, 1, 0.7, 0.923879532511287, 0, 0, 0.38268343236509},
         {2.2, 1, 0.9, 0.866025403784439, 0, 0, 0.5},
         {2.5, 1, 1.1, 0.793353340291235, 0, 0, 0.608761429008721}};
const std::vector<Row> rings{{2.5, 0, 0.2, 1, 0, 0, 0},
         {1.75, 0.433012701892219, 0.2, 0.5, 0, 0, 0.866025403784439},
         {1.75, -0.433012701892219, 0.2, 0.5, 0, 0, -0.866025403784439},
         {0, 2.5, 0.2, 0.707106781186548, 0, 0, 0.707106781186548},
         {-0.433012701892219, 1.75, 0.2, 0.258819045102521, 0, 0, -0.965925826289068},
         {0.433012701892219, 1.75, 0.2, 0.965925826289068, 0, 0, -0.258819045102521},
         {-2.5, 0, 0.2, 0, 0, 0, 1},
         {-1.75, -0.433012701892219, 0.2, 0.866025403784439, 0, 0, -0.5},
         {-1.75, 0.433012701892219, 0.2, 0.866025403784439, 0, 0, 0.5},
         {0, -2.5, 0.2, 0.707106781186548, 0, 0, -0.707106781186548},
         {0.433012701892219, -1.75, 0.2, 0.965925826289068, 0, 0, 0.258819045102521},
         {-0.433012701892219, -1.75, 0.2, 0.258819045102521, 0, 0, 0.965925826289068}};
const std::vector<Row> edges{{0, 0, 0, 0, 0, 2, 0, 0, 0, 0.707106781186548, 0},
         {0, 0, 0, 0, 90, 0, 2, 0, -0.707106781186548, 0, 0},
         {0.5, 0, 0, 0, 0, 1, 0, 0, 0, 1.22474487139159, 0},
         {0.5, 0, 0, 0, 180, -3, 0, 0, 0, -0.408248290463863, 0},
         {0.5, 0, 20, 30, 40, 0, 1.08458127180965, 0, -1.12923291525039, 0.262416942785883, 0},
         {0.5, 0, 50, 0, 40, 0, 1.08458127180965, 0, -1.12923291525039, 0.262416942785883, 0},
         {0.5, 180, 20, 30, 40, 0.697155403217313, -0.830837456380697, 0, -0.696364240320019, -0.926879967174557, 0},
         {0.5, 90, 0, 90, 0, 0, 0, 1, -1.22474487139159, 0, 0}};
const std::vector<Row> angles{{0, 1, 1},
         {0.1, 1, 1.17946926269977},
         {0.5, 3, 3.08703957887136},
         {0.9, 0.1, 1.9160557773452},
         {0.967, 0.01, 1.48941808897698},
         {0.99, -2, -3.09848453023339},
         {0.999999, 0.000001, 2.98531373039767},
         {0.999999, 1, 3.14061782252639},
         {0.5, 10, -2.9164808410385}};
// clang-format on

// How far the items are from a table of places and, where it has seven columns, of turns.
Real off(const Built& built, const std::vector<Row>& rows)
{
    if (!built.ok() || built.items.size() != rows.size())
    {
        std::cerr << built.error << ' ' << built.items.size() << " items\n";
        return 1;
    }
    Real worst = 0;
    for (std::size_t i = 0; i < rows.size(); ++i)
    {
        const Row& row = rows[i];
        worst = std::max(worst, distance(vec(built.items[i], "px"), {row[0], row[1], row[2]}));
        if (row.size() == 7)
        {
            const Quat q = turn(built.items[i]);
            const Real same = q.w * row[3] + q.v.x * row[4] + q.v.y * row[5] + q.v.z * row[6];
            worst = std::max(worst, std::abs(std::abs(same) - 1));
        }
    }
    return worst;
}

// A box of these half widths about the origin.
int box(Document& document, const Vec3& half, Real mass)
{
    return make(document, Kind::Box,
                {{1, 2 * half.x}, {2, 2 * half.y}, {3, 2 * half.z}, {4, mass}, {7, -half.z}});
}
int move(Document& document, int from, int out, const Vec3& by, Real angle = 0,
         const std::string& axis = {})
{
    return make(document, Kind::Move, {{2, by.x}, {3, by.y}, {4, by.z}, {5, angle}},
                {{from, out, 1}}, axis);
}

int test_rings()
{
    Document one;
    const int a = move(one, box(one, {0.1, 0.3, 0.5}, 2), 8, {0, 0, 0.5});
    make(one, Kind::Put, {}, {{make(one, Kind::Ring, {{2, 12}, {3, 3}}, {{a, 6, 1}}), 4, 1}});
    const Built built = build(one, rigid());
    MALLOY_CHECK_NEAR(off(built, ring), 0.0, 1e-14);
    for (const Item& item : built.items)
    {
        const Vec3 half = vec(item, "hx");
        MALLOY_CHECK_TRUE(half.x == 0.1 && half.y == 0.3 && half.z == 0.5);
        MALLOY_CHECK_EQ(::node_tests::one(item, "mass"), 2.0);
        MALLOY_CHECK_TRUE(std::abs(length(vec(item, "axisx")) - 1) < 1e-15);
    }
    // Not turned along: the same places.
    must(set_word(one, "", 3, "keep"));
    std::vector<Row> flat = ring;
    for (Row& row : flat)
    {
        row = {row[0], row[1], row[2], 1, 0, 0, 0};
    }
    MALLOY_CHECK_NEAR(off(build(one, rigid()), flat), 0.0, 1e-14);

    // Of things that are turned and go somewhere already. A velocity turns along and a spin,
    // which is about the thing's own axes, stays. So does the order of two turns tell.
    Document two;
    const int b = move(two, box(two, {0.2, 0.3, 0.4}, 1.5), 8, {0.1, 0.2, 0.7}, 50, "x");
    const int c = make(two, Kind::Speed, {{2, 1}, {3, 2}, {4, 3}, {5, 0.4}, {6, 0.5}, {7, 0.6}},
                       {{b, 6, 1}});
    make(two, Kind::Put, {}, {{make(two, Kind::Ring, {{2, 5}, {3, 2}}, {{c, 8, 1}}), 4, 1}});
    const Built going = build(two, rigid());
    MALLOY_CHECK_NEAR(off(going, turned), 0.0, 1e-14);
    for (std::size_t i = 0; i < 5; ++i)
    {
        const Row& v = speeds[i];
        MALLOY_CHECK_NEAR(distance(vec(going.items[i], "vx"), {v[0], v[1], v[2]}), 0.0, 1e-14);
        const Vec3 spin = vec(going.items[i], "wx");
        MALLOY_CHECK_TRUE(spin.x == 0.4 && spin.y == 0.5 && spin.z == 0.6);
    }

    // A wheel that stands up: the whole figure turns about the origin and moves then.
    Document three;
    const int ball = make(three, Kind::Ball, {{1, 0.25}, {2, 1}, {5, -0.25}});
    const int round = make(three, Kind::Ring, {{2, 4}, {3, 2}}, {{ball, 6, 1}});
    make(three, Kind::Put, {}, {{move(three, round, 4, {5, 0, 2}, 90, "x"), 6, 1}});
    MALLOY_CHECK_NEAR(off(build(three, rigid()), wheel), 0.0, 1e-14);

    // A ring of rings.
    Document four;
    const int small = move(four, box(four, {0.1, 0.05, 0.2}, 1), 8, {0, 0, 0.2});
    const int inner = make(four, Kind::Ring, {{2, 3}, {3, 0.5}}, {{small, 6, 1}});
    const int outer = make(four, Kind::Ring, {{2, 4}, {3, 2}}, {{inner, 4, 1}});
    make(four, Kind::Put, {}, {{outer, 4, 1}});
    const Built both = build(four, rigid());
    MALLOY_CHECK_NEAR(off(both, rings), 0.0, 1e-14);
    MALLOY_CHECK_EQ(both.items[7].item, std::string{"4#3:3#2:1"});
    return 0;
}

int test_rows()
{
    Document nine;
    const int ball = make(nine, Kind::Ball, {{1, 0.1}, {5, 0.9}});
    make(nine, Kind::Put, {},
         {{make(nine, Kind::Grid, {{5, 0.5}, {6, 0.7}}, {{ball, 6, 1}}), 8, 1}});
    const Built grid = build(nine, rigid());
    MALLOY_CHECK_NEAR(off(grid, odd), 0.0, 1e-15);
    const Vec3 middle = vec(grid.items[4], "px");
    MALLOY_CHECK_TRUE(middle.x == 0 && middle.y == 0 && middle.z == 1);
    // Called after its place, so a row more takes nobody's name.
    MALLOY_CHECK_EQ(grid.items[5].item, std::string{"2#3,2,1:1"});
    must(set_value(nine, "", 2, 2, 4));
    MALLOY_CHECK_EQ(build(nine, rigid()).items[6].item, std::string{"2#3,2,1:1"});

    Document sixteen;
    const int turned_box = move(sixteen, box(sixteen, {0.1, 0.2, 0.3}, 3), 8, {1, -2, 0.5}, 30);
    const int block =
        make(sixteen, Kind::Grid, {{2, 4}, {3, 2}, {4, 2}, {5, 1}, {6, 1.5}, {7, 2}},
             {{turned_box, 6, 1}});
    make(sixteen, Kind::Put, {}, {{block, 8, 1}});
    std::vector<Row> with_turns = even;
    for (Row& row : with_turns)
    {
        row.insert(row.end(), {0.965925826289068, 0, 0, 0.258819045102521});
    }
    const Built cube = build(sixteen, rigid());
    MALLOY_CHECK_NEAR(off(cube, with_turns), 0.0, 1e-14);
    MALLOY_CHECK_EQ(cube.items[9].item, std::string{"3#2,1,2:1"});

    // A winding stair: each step is turned about its own middle, so they are on one line.
    Document six;
    const int step = move(six, box(six, {0.5, 0.2, 0.1}, 4), 8, {1, 1, 0.1});
    const int line = make(six, Kind::Line, {{2, 6}, {3, 0.3}, {5, 0.2}, {6, 15}}, {{step, 6, 1}});
    make(six, Kind::Put, {}, {{line, 7, 1}});
    MALLOY_CHECK_NEAR(off(build(six, rigid()), stair), 0.0, 1e-14);

    // One copy of each leaves the thing where it was, and two things into a ring of 3 are six.
    Document few;
    const int first = make(few, Kind::Ball, {{3, 1}, {4, 2}, {5, 2.5}});
    const int ring1 = make(few, Kind::Ring, {{2, 1}, {3, 4}}, {{first, 6, 1}});
    const int grid1 = make(few, Kind::Grid, {{2, 1}, {3, 1}, {4, 1}}, {{first, 6, 1}});
    const int line1 = make(few, Kind::Line, {{2, 1}}, {{first, 6, 1}});
    const int second = make(few, Kind::Ball, {});
    const int three = make(few, Kind::Ring, {{2, 3}}, {{first, 6, 1}, {second, 6, 1}});
    make(few, Kind::Put, {}, {{ring1, 4, 1}, {grid1, 8, 1}, {line1, 7, 1}, {three, 4, 1}});
    const Built all = build(few, rigid());
    NODES_CHECK(all.items.size() == 9, all.error);
    MALLOY_CHECK_TRUE(vec(all.items[0], "px").x == 5 && vec(all.items[0], "px").y == 2);
    MALLOY_CHECK_TRUE(vec(all.items[1], "px").x == 1 && vec(all.items[2], "px").x == 1);
    MALLOY_CHECK_TRUE(all.items[3].item == "6#1:1" && all.items[4].item == "6#1:5");
    return 0;
}

// Whole turns change nothing and quarters are good to a rounding, however many there are. Half
// a turn is the most that an object says.
int test_turns()
{
    Document document;
    const int from = make(document, Kind::Ball, {{3, 1}});
    const int line = make(document, Kind::Line, {{2, 9}, {3, 0}, {6, 360}}, {{from, 6, 1}});
    const int full = move(document, line, 7, {}, 36000);
    make(document, Kind::Put, {}, {{full, 6, 1}});
    const Built built = build(document, rigid());
    NODES_CHECK(built.items.size() == 9, built.error);
    for (const Item& item : built.items)
    {
        MALLOY_CHECK_TRUE(one(item, "angle") == 0 && vec(item, "px").x == 1 &&
                          vec(item, "px").y == 0);
    }
    must(set_value(document, "", line, 6, 50));
    for (const Item& item : build(document, rigid()).items)
    {
        MALLOY_CHECK_TRUE(one(item, "angle") >= 0 &&
                          one(item, "angle") <= std::numbers::pi + 1e-15);
    }
    Document twice; // 150 degrees and 150 more are 60 the other way
    const int ball = make(twice, Kind::Ball, {});
    const int once = move(twice, ball, 6, {}, 150);
    make(twice, Kind::Put, {}, {{move(twice, once, 6, {}, 150), 6, 1}});
    const Built both = build(twice, rigid());
    MALLOY_CHECK_NEAR(one(both.items[0], "angle"), std::numbers::pi / 3, 1e-15);
    MALLOY_CHECK_NEAR(vec(both.items[0], "axisx").z, -1.0, 1e-15);
    return 0;
}

// A floor and a slope through the same height, and what a move and a turn do to them.
int test_ground()
{
    Document document;
    const int slope = make(document, Kind::Ground, {{1, 2}, {2, 30}});
    make(document, Kind::Put, {}, {{move(document, slope, 3, {3, 0, 1}, 90), 6, 1}});
    const Built built = build(document, rigid());
    NODES_CHECK(built.items.size() == 1, built.error);
    // Through (0, 0, 2) and falling toward +x. Turned it falls toward +y, and then it goes
    // through (3, 0, 3). By hand: n = (0, sin 30, cos 30), offset = 3 cos 30.
    const Vec3 n = vec(built.items[0], "nx");
    MALLOY_CHECK_NEAR(distance(n, {0, 0.5, std::sqrt(3.0) / 2}), 0.0, 1e-15);
    MALLOY_CHECK_NEAR(one(built.items[0], "offset"), 1.5 * std::sqrt(3.0), 1e-15);
    return 0;
}

int test_scatter()
{
    const auto scattered = [](Real many, Real seed)
    {
        Document document;
        const int ball = make(document, Kind::Ball, {{1, 0.05}, {5, -0.05}});
        const int all =
            make(document, Kind::Scatter,
                 {{2, many}, {3, seed}, {4, -1}, {5, 3}, {6, 2}, {7, 5}, {8, 0}, {9, 2}},
                 {{ball, 6, 1}});
        make(document, Kind::Put, {}, {{all, 10, 1}});
        return build(document, rigid());
    };
    const Built seven = scattered(200, 7);
    NODES_CHECK(seven.items.size() == 200, seven.error);
    // SplitMix64 from seed 7 gives 0.389829748391271, 0.0167882945281562, 0.900760680606883.
    const Vec3 first = vec(seven.items[0], "px");
    MALLOY_CHECK_NEAR(first.x, -1 + 4 * 0.389829748391271, 1e-14);
    MALLOY_CHECK_NEAR(first.y, 2 + 3 * 0.0167882945281562, 1e-14);
    MALLOY_CHECK_NEAR(first.z, 2 * 0.900760680606883, 1e-14);

    Vec3 mean;
    Vec3 halves;
    const Vec3 center{1, 3.5, 1};
    const Vec3 width{4, 3, 2};
    Vec3 cross;
    Vec3 square;
    for (const Item& item : seven.items)
    {
        const Vec3 p = vec(item, "px");
        MALLOY_CHECK_TRUE(p.x >= -1 && p.x <= 3 && p.y >= 2 && p.y <= 5 && p.z >= 0 && p.z <= 2);
        const Vec3 d = p - center;
        mean += d / 200;
        halves += Vec3{d.x > 0 ? 1.0 : 0.0, d.y > 0 ? 1.0 : 0.0, d.z > 0 ? 1.0 : 0.0};
        cross += Vec3{d.y * d.z, d.z * d.x, d.x * d.y};
        square += Vec3{d.x * d.x, d.y * d.y, d.z * d.z};
    }
    // Within four standard deviations of even.
    MALLOY_CHECK_TRUE(std::abs(mean.x) < 4 * width.x / std::sqrt(2400.0));
    MALLOY_CHECK_TRUE(std::abs(mean.y) < 4 * width.y / std::sqrt(2400.0));
    MALLOY_CHECK_TRUE(std::abs(mean.z) < 4 * width.z / std::sqrt(2400.0));
    for (const Real half : {halves.x, halves.y, halves.z})
    {
        MALLOY_CHECK_NEAR(half, 100.0, 29.0);
    }
    MALLOY_CHECK_TRUE(std::abs(cross.x) < 0.283 * std::sqrt(square.y * square.z));
    MALLOY_CHECK_TRUE(std::abs(cross.y) < 0.283 * std::sqrt(square.z * square.x));
    MALLOY_CHECK_TRUE(std::abs(cross.z) < 0.283 * std::sqrt(square.x * square.y));

    // One more leaves the first 200 as they were, and another seed is another spread.
    const Built more = scattered(201, 7);
    for (std::size_t i = 0; i < 200; ++i)
    {
        MALLOY_CHECK_TRUE(more.items[i].object.values == seven.items[i].object.values);
    }
    MALLOY_CHECK_FALSE(scattered(200, 8).items[0].object.values == seven.items[0].object.values);
    MALLOY_CHECK_TRUE(scattered(3, 0).ok() && scattered(3, 9007199254740991.0).ok());

    // Random number and Pick, from seed 0: 0.883310808213643, 0.43152799704851, 0.0264337715925979.
    Document chance;
    make(chance, Kind::Random, {{1, 0}, {2, 10}, {3, 20}});
    MALLOY_CHECK_NEAR(value_of(chance, "", 1, 4, rigid()).value.number, 18.83310808213643, 1e-13);
    const int ball = make(chance, Kind::Ball, {});
    const int three = make(chance, Kind::Line, {{2, 3}}, {{ball, 6, 1}});
    const int pick = make(chance, Kind::Pick, {{2, 0.5}, {3, 0}}, {{three, 7, 1}});
    make(chance, Kind::Put, {}, {{pick, 4, 1}});
    const Built picked = build(chance, rigid());
    MALLOY_CHECK_TRUE(picked.items.size() == 2 && picked.items[0].item == "3#2:2" &&
                      picked.items[1].item == "3#3:2");
    must(set_value(chance, "", pick, 2, 0));
    MALLOY_CHECK_EQ(build(chance, rigid()).items.size(), std::size_t{0});
    must(set_value(chance, "", pick, 2, 1));
    MALLOY_CHECK_EQ(build(chance, rigid()).items.size(), std::size_t{3});
    return 0;
}

// --- Orbits ---

Scene gravity(Real g)
{
    Scene scene = malloy::scene::blank_scene(ScenarioType::NBody3D);
    scene.science.settings.nbody_settings.g = g;
    scene.science.settings.nbody_settings.softening = 0;
    return scene;
}

Real near(const Item& item, const Vec3& at, const Vec3& velocity)
{
    return std::max(distance(vec(item, "px"), at) / length(at),
                    distance(vec(item, "vx"), velocity) / length(velocity));
}

// The orbit's numbers in the order of the node's inputs, from 3 on.
int orbit(Document& document, int what, int around, const Row& numbers,
          const std::string& start = {})
{
    std::vector<std::pair<int, Real>> values;
    for (std::size_t i = 0; i < numbers.size(); ++i)
    {
        values.emplace_back(static_cast<int>(i) + 3, numbers[i]);
    }
    const Kind kind = document.graph.nodes.at(around).kind;
    return make(document, Kind::Orbit, values,
                {{what, 8, 1}, {around, kind == Kind::World ? 8 : 9, 2}}, start);
}

int test_orbits()
{
    // The Moon round the Earth, with the mean elements that JPL prints.
    Document moon;
    const int earth = make(moon, Kind::World, {}, {}, "earth");
    const int body = make(moon, Kind::World, {}, {}, "moon");
    const int path =
        orbit(moon, body, earth, {3.844e8, 0.0554, 5.16, 125.08, 318.15, 135.27}, "time");
    make(moon, Kind::Put, {}, {{earth, 8, 1}, {path, 9, 1}});
    const Built built = build(moon, gravity(6.67430e-11));
    NODES_CHECK(built.items.size() == 2, built.error);
    MALLOY_CHECK_TRUE(length(vec(built.items[0], "px")) == 0 &&
                      length(vec(built.items[0], "vx")) == 0);
    MALLOY_CHECK_NEAR(near(built.items[1],
                           {-292453880.058343, -270671919.860572, 35659873.3080016},
                           {639.820991062631, -746.975211303018, -8.51527561594453}),
                      0.0, 1e-13);
    MALLOY_CHECK_EQ(one(built.items[1], "mass"), malloy::nbody::real_body("moon")->mass);
    // By angle the same number is another place.
    must(set_word(moon, "", path, ""));
    MALLOY_CHECK_NEAR(distance(vec(build(moon, gravity(6.67430e-11)).items[1], "px"),
                               {-310878113.298526, -247406628.155833, 35813972.0737229}),
                      0.0, 1e-4);

    // A planet of a star that goes somewhere, its moon, and a moon of that.
    Document deep;
    const int star =
        make(deep, Kind::World,
             {{1, 2e30}, {2, 1e9}, {3, -2e9}, {4, 3e9}, {5, 100}, {6, 200}, {7, -50}});
    const int planet =
        orbit(deep, make(deep, Kind::World, {{1, 6e24}}), star, {1.5e11, 0.2, 10, 40, 70, 25});
    const int second =
        orbit(deep, make(deep, Kind::World, {{1, 8e22}}), planet, {4e8, 0.1, 30, 200, 15, 130});
    const int third =
        orbit(deep, make(deep, Kind::World, {{1, 5e15}}), second, {6e6, 0.05, 60, 310, 95, 220});
    make(deep, Kind::Put, {}, {{star, 8, 1}, {planet, 9, 1}, {second, 9, 1}, {third, 9, 1}});
    const Built four = build(deep, gravity(6.67430e-11));
    NODES_CHECK(four.items.size() == 4, four.error);
    MALLOY_CHECK_TRUE(vec(four.items[0], "px").y == -2e9 && vec(four.items[0], "vx").y == 200);
    MALLOY_CHECK_NEAR(near(four.items[1], {-84012934728.0113, 82785533049.5317, 24087780745.093},
                           {-27156.5652717749, -23404.9395078644, -149.139897951273}),
                      0.0, 1e-13);
    MALLOY_CHECK_NEAR(near(four.items[2], {-83615274857.5574, 82706559705.7896, 24209150368.5025},
                           {-26802.9850136907, -22602.1450506385, -514.861535069431}),
                      0.0, 1e-13);
    MALLOY_CHECK_NEAR(near(four.items[3], {-83614131737.544, 82701774339.9115, 24205339348.9576},
                           {-26149.6810664251, -22864.4028718252, 59.9780349097094}),
                      0.0, 1e-13);

    // The edges: round, flat, standing up and turned over, for a = 2 and a strength of 1.
    for (const Row& row : edges)
    {
        Document edge;
        const int center = make(edge, Kind::World, {});
        const int light = make(edge, Kind::World, {{1, 1e-20}});
        const int there = orbit(edge, light, center, {2, row[0], row[1], row[2], row[3], row[4]});
        make(edge, Kind::Put, {}, {{center, 8, 1}, {there, 9, 1}});
        const Built at = build(edge, gravity(1));
        NODES_CHECK(at.items.size() == 2, at.error);
        MALLOY_CHECK_NEAR(distance(vec(at.items[1], "px"), {row[5], row[6], row[7]}), 0.0, 2e-14);
        MALLOY_CHECK_NEAR(distance(vec(at.items[1], "vx"), {row[8], row[9], row[10]}), 0.0,
                          2e-14);
    }
    // By time: the angle from the nearest point, seen from the middle.
    for (const Row& row : angles)
    {
        Document time;
        const int center = make(time, Kind::World, {});
        const int light = make(time, Kind::World, {{1, 1e-20}});
        const Real degrees = row[1] * (180 / std::numbers::pi);
        const int there = orbit(time, light, center, {2, row[0], 0, 0, 0, degrees}, "time");
        make(time, Kind::Put, {}, {{center, 8, 1}, {there, 9, 1}});
        const Built at = build(time, gravity(1));
        NODES_CHECK(at.items.size() == 2, at.error);
        const Vec3 p = vec(at.items[1], "px");
        MALLOY_CHECK_NEAR(std::remainder(std::atan2(p.y, p.x) - row[2], 2 * std::numbers::pi),
                          0.0, 1e-9);
    }
    return 0;
}

int test_springs()
{
    const Scene scene = malloy::scene::blank_scene(ScenarioType::Springs3D);
    Document document;
    const int bead = make(document, Kind::Bead, {{1, 0.1}, {2, 1}, {3, 2}, {4, 3}});
    const int line = make(document, Kind::Line, {{2, 6}, {3, 0.2}, {5, -0.1}}, {{bead, 8, 1}});
    const int joined = make(document, Kind::Springs, {{2, 500}, {3, 0.05}}, {{line, 7, 1}});
    make(document, Kind::Put, {}, {{joined, 5, 1}});
    const Built chain = build(document, scene);
    NODES_CHECK(chain.items.size() == 11, chain.error);
    for (std::size_t i = 0; i < 6; ++i)
    {
        const Real k = static_cast<Real>(i);
        MALLOY_CHECK_NEAR(distance(vec(chain.items[i], "px"), {1 + 0.2 * k, 2, 3 - 0.1 * k}), 0.0,
                          1e-15);
    }
    for (std::size_t i = 6; i < 11; ++i)
    {
        const Item& spring = chain.items[i];
        MALLOY_CHECK_TRUE(spring.object.kind == ObjectKind::Spring);
        MALLOY_CHECK_TRUE(spring.a == chain.items[i - 6].item &&
                          spring.b == chain.items[i - 5].item);
        MALLOY_CHECK_NEAR(one(spring, "rest_length"), 0.223606797749979, 1e-15);
        MALLOY_CHECK_TRUE(one(spring, "stiffness") == 500 && one(spring, "damping") == 0.05);
    }
    must(set_word(document, "", joined, "closed"));
    const Built loop = build(document, scene);
    MALLOY_CHECK_EQ(loop.items.size(), std::size_t{12});
    MALLOY_CHECK_TRUE(loop.items[11].a == "2#6:1" && loop.items[11].b == "2#1:1");
    MALLOY_CHECK_NEAR(one(loop.items[11], "rest_length"), 1.11803398874989, 1e-14);
    must(set_value(document, "", joined, 4, 0.3));
    MALLOY_CHECK_EQ(one(build(document, scene).items[11], "rest_length"), 0.3);
    must(set_value(document, "", line, 2, 2)); // two beads and closed: one spring and not two
    MALLOY_CHECK_EQ(build(document, scene).items.size(), std::size_t{3});
    must(set_value(document, "", line, 2, 1));
    MALLOY_CHECK_TRUE(build(document, scene).ok() && build(document, scene).items.size() == 1);

    // A ring of chains: the springs of each copy hold the beads of that copy.
    must(set_value(document, "", line, 2, 3));
    must(remove_node(document, "", 4));
    make(document, Kind::Put, {},
         {{make(document, Kind::Ring, {{2, 2}}, {{joined, 5, 1}}), 4, 1}});
    const Built two = build(document, scene);
    NODES_CHECK(two.items.size() == 12, two.error); // 2 x (3 beads and 3 springs)
    for (std::size_t i = 6; i < 12; ++i)
    {
        MALLOY_CHECK_TRUE(two.items[i].a.substr(0, 4) == two.items[i].item.substr(0, 4) &&
                          two.items[i].b.substr(0, 4) == two.items[i].item.substr(0, 4));
    }
    return 0;
}

int test_the_other_sciences()
{
    Document gas;
    const int one_of_them = make(
        gas, Kind::Particle, {{1, 2}, {2, 0.3}, {3, 1}, {4, 2}, {5, 3}, {6, 4}, {7, 5}, {8, 6}});
    make(gas, Kind::Put, {}, {{one_of_them, 9, 1}});
    const Built particle = build(gas, malloy::scene::blank_scene(ScenarioType::Particles3D));
    NODES_CHECK(particle.ok(), particle.error);
    const Row wanted{2, 0.3, 1, 2, 3, 4, 5, 6};
    const Item& p = particle.items[0];
    MALLOY_CHECK_TRUE((Row{one(p, "mass"), one(p, "radius"), vec(p, "px").x, vec(p, "px").y,
                           vec(p, "px").z, vec(p, "vx").x, vec(p, "vx").y, vec(p, "vx").z}) ==
                      wanted);

    Document lab;
    const int charge = make(lab, Kind::Charge,
                            {{1, 2}, {2, -0.3}, {3, 1}, {4, 2}, {5, 3}, {6, 4}, {7, 5}, {8, 6}});
    make(lab, Kind::Put, {}, {{charge, 9, 1}});
    const Built charged = build(lab, malloy::scene::blank_scene(ScenarioType::Charges3D));
    NODES_CHECK(charged.ok(), charged.error);
    MALLOY_CHECK_TRUE(one(charged.items[0], "q") == -0.3 && vec(charged.items[0], "vx").z == 6);
    // What belongs to another science is refused by name.
    NODES_CHECK(build(lab, rigid()).error ==
                    "Charge: This scene is about something else, so it cannot be made here.",
                build(lab, rigid()).error);
    return 0;
}

// A formula with units, and what it gives into a ring.
int test_formula()
{
    Document document;
    const int many = number_node(document, "n", "", 12);
    const int gap = number_node(document, "gap", "m", 0.8);
    std::string id;
    must(add_formula_node(document, "Ring size",
                          {{1, "R", "Radius", true, false, "m"},
                           {2, "n", "How many", false, false, "", 3},
                           {3, "gap", "Gap", false, false, "m", 1}},
                          {{1, "n * gap / 6.283185307179586"}}, id, TestIds{}));
    const int size = make(document, Kind::Mine, {}, {{many, 2, 2}, {gap, 2, 3}}, id);
    const int ball = make(document, Kind::Ball, {});
    const int ring_node =
        make(document, Kind::Ring, {}, {{ball, 6, 1}, {many, 2, 2}, {size, 1, 3}});
    make(document, Kind::Put, {}, {{ring_node, 4, 1}});
    const Built built = build(document, rigid());
    NODES_CHECK(built.items.size() == 12, built.error);
    MALLOY_CHECK_NEAR(vec(built.items[0], "px").x, 1.5278874536822, 1e-14);
    MALLOY_CHECK_NEAR(distance(vec(built.items[0], "px"), vec(built.items[1], "px")),
                      0.790892743572295, 1e-14);
    wire(document, "", size, 1, ring_node, 2);
    NODES_CHECK(build(document, rigid()).error == "Ring: How many needs no unit, and gets m.",
                build(document, rigid()).error);
    // In a scene that has no units nothing is checked but the numbers themselves.
    Scene bare = rigid();
    bare.units = malloy::scene::Units::None;
    NODES_CHECK(build(document, bare)
                    .error.starts_with(
                        "Ring: How many must be a whole number from 1 to 10000. It is 1.5"),
                build(document, bare).error);
    return 0;
}

int test_refusals()
{
    const auto error = [](const Document& document, const Scene& scene)
    {
        const Built built = build(document, scene);
        return built.items.empty() ? built.error : "something was made";
    };
    Document many;
    const int ball = make(many, Kind::Ball, {});
    const int ten = make(many, Kind::Ring, {{2, 10}}, {{ball, 6, 1}});
    const int hundred = make(many, Kind::Ring, {{2, 10}}, {{ten, 4, 1}});
    const int grid = make(many, Kind::Grid, {{2, 10}, {3, 10}}, {{hundred, 4, 1}});
    make(many, Kind::Put, {}, {{grid, 8, 1}});
    MALLOY_CHECK_EQ(build(many, rigid()).items.size(), std::size_t{10'000});
    must(set_value(many, "", grid, 4, 2));
    MALLOY_CHECK_EQ(error(many, rigid()),
                    std::string{"Grid: This would make more than 20000 things."});
    must(set_value(many, "", grid, 2, 10'000));
    must(set_value(many, "", grid, 3, 10'000));
    must(set_value(many, "", grid, 4, 10'000)); // 10^14, and nothing overflows
    MALLOY_CHECK_EQ(error(many, rigid()),
                    std::string{"Grid: This would make more than 20000 things."});
    for (const Real count : {0.0, -1.0, 2.5})
    {
        MALLOY_CHECK_FALSE(set_value(many, "", ten, 2, count).empty());
        Document written = many;
        written.graph.nodes.at(ten).values[2] = count;
        MALLOY_CHECK_TRUE(
            error(written, rigid()).starts_with("Ring: How many must be a whole number from 1"));
    }

    Document worlds;
    const int sun = make(worlds, Kind::World, {{1, 10}});
    const int rock = make(worlds, Kind::World, {});
    const int path = orbit(worlds, rock, sun, {5});
    const int put = make(worlds, Kind::Put, {}, {{path, 9, 1}});
    MALLOY_CHECK_EQ(
        error(worlds, gravity(1)),
        std::string{"Planet or star 2 goes round something that is not put in the scene."});
    wire(worlds, "", sun, 8, put, 1);
    MALLOY_CHECK_EQ(build(worlds, gravity(1)).items.size(), std::size_t{2});
    MALLOY_CHECK_TRUE(error(worlds, gravity(0)).find("needs gravity that pulls") !=
                      std::string::npos);
    Document twice = worlds;
    wire(twice, "", rock, 8, path, 2);
    MALLOY_CHECK_EQ(error(twice, gravity(1)),
                    std::string{"Orbit: Round what takes one world, and gets 2 things."});
    Document self;
    const int lone = make(self, Kind::World, {});
    make(self, Kind::Put, {}, {{orbit(self, lone, lone, {5}), 9, 1}});
    MALLOY_CHECK_EQ(error(self, gravity(1)),
                    std::string{"Orbit: Planet or star cannot go round itself."});
    for (const auto& [input, value] : {std::pair{4, -0.1}, {3, 0.0}, {3, -5.0}, {4, 1.0}})
    {
        MALLOY_CHECK_FALSE(set_value(worlds, "", path, input, value).empty());
    }
    // A real world has kilograms, and a scene without units has none.
    Scene bare = gravity(1);
    bare.units = malloy::scene::Units::None;
    must(set_word(worlds, "", sun, "sun"));
    MALLOY_CHECK_TRUE(error(worlds, bare).find("This scene has no units") != std::string::npos);

    // A box takes a spin and a world does not.
    Document spun;
    const int star = make(spun, Kind::World, {});
    make(spun, Kind::Put, {}, {{make(spun, Kind::Speed, {{7, 1}}, {{star, 8, 1}}), 8, 1}});
    MALLOY_CHECK_EQ(
        error(spun, gravity(1)),
        std::string{"Give speed: Planet or star does not turn, so it takes no spin."});
    // Numbers that get out of hand, and springs for what is no bead.
    Document big;
    const int huge = number_node(big, "a", "", 1e300);
    const int square = make(big, Kind::Math, {}, {{huge, 2, 1}, {huge, 2, 2}}, "multiply");
    MALLOY_CHECK_EQ(value_of(big, "", square, 3, rigid()).error,
                    std::string{"Math: The result is not a number that can be used."});
    return 0;
}

// Every kind has a place in the list by its number, ports that the text can hold, and units as
// they are written.
int test_kinds()
{
    std::set<std::string_view> words;
    for (std::size_t i = 0; i < kinds().size(); ++i)
    {
        const KindInfo& kind = kinds()[i];
        MALLOY_CHECK_EQ(static_cast<std::size_t>(kind.kind), i);
        MALLOY_CHECK_TRUE(words.insert(kind.word).second && !kind.title.empty() &&
                          kind.about.ends_with('.'));
        std::set<int> numbers;
        for (const Port& port : kind.ports)
        {
            MALLOY_CHECK_TRUE(numbers.insert(port.number).second && !port.label.empty() &&
                              !port.gone);
            MALLOY_CHECK_TRUE(port.things || port.out || inside(port, port.start));
            const auto unit = malloy::formula::parse_unit(port.unit);
            const auto* const read = std::get_if<malloy::formula::Unit>(&unit);
            NODES_CHECK(read != nullptr && malloy::formula::to_text(*read) == port.unit,
                        port.unit);
        }
        for (const ChoiceInfo& choice : choices(kind.kind))
        {
            MALLOY_CHECK_TRUE(word_error(kind.kind, std::string{choice.word}).empty() &&
                              !choice.label.empty());
        }
    }
    MALLOY_CHECK_EQ(kinds().size(), static_cast<std::size_t>(Kind::Grey));
    return 0;
}
// docs/17_NODES.md: its graph is built, its formula is checked, and its tables name every node
// with every input and output.
int test_the_guide()
{
    std::ifstream file(std::filesystem::path{MALLOY_DOC_DIR} / "17_NODES.md", std::ios::binary);
    const std::string guide = plain_lines(std::string{std::istreambuf_iterator<char>{file}, {}});
    const auto block = [&](const std::string& with)
    {
        const std::size_t inside = guide.find(with);
        const std::size_t from = guide.rfind("```text\n", inside) + 8;
        return guide.substr(from, guide.find("```", from) - from);
    };
    Document document;
    const std::string text = block("malloy_nodes 1\ngraph");
    must(read_document(text, document));
    MALLOY_CHECK_EQ(write(document) + '\n', text);
    const Built stones = build(document, rigid());
    NODES_CHECK(stones.items.size() == 12, stones.error);
    MALLOY_CHECK_TRUE(vec(stones.items[0], "px").x == 2.5 && stones.items[2].item == "2#3:1");

    const std::string formula = block("(G * M * T^2");
    const auto made = malloy::formula::compile(
        formula.substr(0, formula.size() - 1),
        std::vector<malloy::formula::Name>{
            {"G", {3, -1, -2, 0, 0}}, {"M", {0, 1, 0, 0, 0}}, {"T", {0, 0, 1, 0, 0}}},
        malloy::formula::Unit{1, 0, 0, 0, 0});
    MALLOY_CHECK_TRUE(std::holds_alternative<malloy::formula::Formula>(made));

    for (const KindInfo& kind : kinds())
    {
        if (kind.kind == Kind::Mine)
        {
            continue;
        }
        const std::size_t at = guide.find("| **" + std::string{kind.title} + "** |");
        NODES_CHECK(at != std::string::npos, kind.title);
        const std::string row = guide.substr(at, guide.find('\n', at) - at);
        for (const Port& port : kind.ports)
        {
            NODES_CHECK(row.find(port.label) != std::string::npos, row + " lacks " + port.label);
        }
        for (const ChoiceInfo& choice : choices(kind.kind))
        {
            NODES_CHECK(kind.kind != Kind::Math || row.find(choice.label) != std::string::npos,
                        row);
        }
    }
    return 0;
}

// The scene that comes with the program: its nodes give what stands in it, so building again
// changes nothing.
int test_the_scene()
{
    auto opened = malloy::scene::open_scene_file(
        (std::filesystem::path{MALLOY_SCENE_DIR} / "satellites_from_nodes.mscene").string());
    NODES_CHECK(opened.run.has_value(), opened.errors.front());
    malloy::scene::Timeline& run = *opened.run;
    MALLOY_CHECK_EQ(run.recipes().size(), std::size_t{1});
    const malloy::scene::Recipe recipe = run.recipes().front();
    MALLOY_CHECK_TRUE(recipe.built == recipe.text);
    Document document;
    must(read_document(recipe.text, document));
    const Built built = build(document, run.now());
    const auto things = run.worlds().things();
    NODES_CHECK(built.items.size() == 4 && things.size() == 4, built.error);
    for (std::size_t i = 0; i < 4; ++i)
    {
        MALLOY_CHECK_TRUE(run.label(things[i].id) == built.items[i].name);
        MALLOY_CHECK_TRUE(
            (run.origin(things[i].id) == malloy::scene::Origin{recipe.id, built.items[i].item}));
        for (std::size_t k = 0; k < built.items[i].object.values.size(); ++k)
        {
            // A sine may end in another digit elsewhere.
            const Real is = things[i].object.values[k];
            MALLOY_CHECK_NEAR(is, built.items[i].object.values[k], 1e-14 * std::abs(is) + 1e-6);
        }
    }
    const BuiltInto again = build_into(run, recipe.id);
    MALLOY_CHECK_TRUE(again.ok() && again.rebuilt.changes.size() == 1);
    return 0;
}
} // namespace

int known_tests()
{
    return test_rings() != 0 || test_rows() != 0 || test_turns() != 0 || test_ground() != 0 ||
                   test_scatter() != 0 || test_orbits() != 0 || test_springs() != 0 ||
                   test_the_other_sciences() != 0 || test_formula() != 0 ||
                   test_refusals() != 0 || test_kinds() != 0 || test_the_guide() != 0 ||
                   test_the_scene() != 0
               ? 1
               : 0;
}
