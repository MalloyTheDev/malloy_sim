#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>

#include "layout.hpp"
#include "palette.hpp"
#include "picker.hpp"
#include "playback.hpp"
#include "plot.hpp"
#include "stage.hpp"
#include "world_picture.hpp"

// The parts of the interface that need no toolkit (issue #81): where the panels
// go, the colours, the arithmetic of a plot, choosing a scenario, the camera,
// and when the values shown are read again. Each run_ function returns 0, or 1
// after printing what failed.
namespace
{
namespace fs = std::filesystem;
namespace view3d = malloy::view3d;
namespace scenario = malloy::scenario;
using viewer::Layout;
using viewer::LayoutInput;
using viewer::Rect;

const std::string scenario_dir = MALLOY_SCENARIO_DIR;

// --- layout ---

LayoutInput window(float width, float height, float scale)
{
    LayoutInput in;
    in.width = width;
    in.height = height;
    in.scale = scale;
    return in;
}

bool inside(const Rect& r, float width, float height)
{
    return r.x >= 0.0F && r.y >= 0.0F && r.w >= 0.0F && r.h >= 0.0F &&
           r.x + r.w <= width + 0.01F && r.y + r.h <= height + 0.01F;
}

bool overlap(const Rect& a, const Rect& b)
{
    return !a.empty() && !b.empty() && a.x + 0.01F < b.x + b.w && b.x + 0.01F < a.x + a.w &&
           a.y + 0.01F < b.y + b.h && b.y + 0.01F < a.y + a.h;
}

int run_layout()
{
    using viewer::Tab;
    // The sizes docs/12 gives, worked out by hand for 1280 x 720: the world from the top
    // of the window down to a bar of 52 under a timeline of 6.
    const Layout full = viewer::make_layout(window(1280, 720, 1));
    MALLOY_CHECK_EQ(full.bar.y, 662.0F);
    MALLOY_CHECK_EQ(full.bar.h, 58.0F);
    MALLOY_CHECK_EQ(full.bar.w, 1280.0F);
    MALLOY_CHECK_TRUE(full.view.x == 0.0F && full.view.y == 0.0F);
    MALLOY_CHECK_TRUE(full.view.w == 1280.0F && full.view.h == 662.0F);
    MALLOY_CHECK_TRUE(full.left.empty() && full.right.empty() && full.lab.empty());
    MALLOY_CHECK_EQ(full.top, 44.0F);
    // What takes a press is higher than the line, and has it in its middle.
    MALLOY_CHECK_EQ(full.timeline.h, 14.0F);
    MALLOY_CHECK_EQ(full.timeline.y + 7.0F, full.bar.y + 3.0F);

    // A drawer takes its side of the world, from the top of the window.
    LayoutInput both = window(1280, 720, 1);
    both.left_open = both.right_open = true;
    const Layout drawers = viewer::make_layout(both);
    MALLOY_CHECK_TRUE(drawers.left.x == 0.0F && drawers.left.w == 300.0F);
    MALLOY_CHECK_TRUE(drawers.left.y == 0.0F && drawers.left.h == 662.0F);
    MALLOY_CHECK_TRUE(drawers.right.x == 980.0F && drawers.right.w == 300.0F);
    MALLOY_CHECK_TRUE(drawers.view.x == 300.0F && drawers.view.w == 680.0F);

    // The lab: 44 parts of a hundred for the world, under the strip at the top.
    LayoutInput lab = window(1280, 720, 1);
    lab.tab = Tab::Lab;
    const Layout numbers = viewer::make_layout(lab);
    MALLOY_CHECK_TRUE(numbers.view.y == 52.0F && numbers.view.w == 563.0F);
    MALLOY_CHECK_TRUE(numbers.lab.x == 563.0F && numbers.lab.w == 717.0F);
    MALLOY_CHECK_EQ(numbers.lab.h, 610.0F);
    lab.tab = Tab::Script; // the same places
    MALLOY_CHECK_EQ(viewer::make_layout(lab).lab.w, 717.0F);
    lab.tab = Tab::Lab;
    // A drawer there stands beside both while there is room, and over them if not.
    lab.right_open = true;
    const Layout beside = viewer::make_layout(lab);
    MALLOY_CHECK_TRUE(beside.view.w == 431.0F && beside.lab.w == 549.0F);
    MALLOY_CHECK_EQ(beside.lab.x + beside.lab.w, beside.right.x);
    lab.left_open = true;
    lab.width = 1239;
    MALLOY_CHECK_TRUE(overlap(viewer::make_layout(lab).lab, viewer::make_layout(lab).right));
    lab.width = 1240;
    MALLOY_CHECK_FALSE(overlap(viewer::make_layout(lab).lab, viewer::make_layout(lab).right));

    // The shelf lies over the lower edge of the world, between the drawers, and only there.
    LayoutInput shelf = window(1280, 720, 1);
    shelf.shelf_open = true;
    const Layout over = viewer::make_layout(shelf);
    MALLOY_CHECK_TRUE(over.shelf.x == 8.0F && over.shelf.w == 1264.0F);
    MALLOY_CHECK_TRUE(over.shelf.h == 178.0F && over.shelf.y == 476.0F);
    MALLOY_CHECK_TRUE(over.view.h == full.view.h);
    shelf.right_open = true;
    MALLOY_CHECK_EQ(viewer::make_layout(shelf).shelf.w, 964.0F);
    shelf.tab = Tab::Lab;
    MALLOY_CHECK_TRUE(viewer::make_layout(shelf).shelf.empty());
    shelf.tab = Tab::World;
    shelf.width = 480; // where the drawer covers all of the world
    MALLOY_CHECK_TRUE(viewer::make_layout(shelf).shelf.empty());
    shelf.right_open = false;
    shelf.height = 360;
    MALLOY_CHECK_TRUE(viewer::make_layout(shelf).shelf.h == 178.0F);
    shelf.height = 200; // and where it would be too low for a picture
    MALLOY_CHECK_TRUE(viewer::make_layout(shelf).shelf.empty());

    // At twice the scale a window of twice the size has the same layout.
    both = window(2560, 1440, 2);
    both.left_open = both.right_open = true;
    const Layout twice = viewer::make_layout(both);
    MALLOY_CHECK_EQ(twice.view.w, 2.0F * drawers.view.w);
    MALLOY_CHECK_EQ(twice.view.h, 2.0F * drawers.view.h);
    MALLOY_CHECK_EQ(twice.timeline.y, 2.0F * drawers.timeline.y);

    // Both thresholds, from either side. In a narrow window only one drawer is open, and
    // it leaves the groups at the top free; in the lab the numbers go under the world.
    MALLOY_CHECK_TRUE(viewer::make_layout(window(999, 720, 1)).narrow);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(1000, 720, 1)).narrow);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(1999, 720, 2)).narrow);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(699, 720, 1)).tiny);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(700, 720, 1)).tiny);
    // Build: the list over the numbers at the right, the tools at the left, and a tall
    // timeline over the bar.
    LayoutInput build = window(1280, 720, 1);
    build.tab = Tab::Build;
    const Layout built = viewer::make_layout(build);
    MALLOY_CHECK_TRUE(built.list.x == 980.0F && built.list.y == 52.0F && built.list.w == 300.0F);
    MALLOY_CHECK_TRUE(built.right.y == built.list.y + built.list.h &&
                      built.right.y + built.right.h == built.track.y);
    MALLOY_CHECK_TRUE(built.track.y == 598.0F && built.track.h == 64.0F && built.low == 598.0F);
    MALLOY_CHECK_TRUE(built.timeline.x == 146.0F && built.timeline.x + built.timeline.w == 1260.0F);
    MALLOY_CHECK_TRUE(built.view.w == 980.0F && built.view.y == 52.0F && built.view.h == 546.0F);
    MALLOY_CHECK_TRUE(built.rail.x == 8.0F && built.rail.y == 60.0F);
    build.width = 800; // the list opens as it does over the world
    MALLOY_CHECK_TRUE(viewer::make_layout(build).list.empty() &&
                      viewer::make_layout(build).right.empty());
    MALLOY_CHECK_FALSE(viewer::make_layout(build).track.empty());
    build.height = 320; // and the timeline is the thin one
    MALLOY_CHECK_TRUE(viewer::make_layout(build).track.empty());
    MALLOY_CHECK_EQ(viewer::make_layout(build).timeline.w, 800.0F);
    // The start screen takes all of it: a column at the left, or the scenes in its place.
    LayoutInput start = window(1280, 720, 1);
    start.start = true;
    const Layout fresh = viewer::make_layout(start);
    MALLOY_CHECK_TRUE(fresh.bar.empty() && fresh.timeline.empty() && fresh.shelf.empty());
    MALLOY_CHECK_TRUE(fresh.side.w == 280.0F && fresh.start.x == 280.0F &&
                      fresh.start.w == 1000.0F && fresh.start.h == 720.0F);
    start.left_open = true;
    MALLOY_CHECK_TRUE(viewer::make_layout(start).side.empty());
    MALLOY_CHECK_TRUE(viewer::make_layout(start).left.w == 300.0F &&
                      viewer::make_layout(start).start.w == 980.0F);
    start.width = 480;
    MALLOY_CHECK_TRUE(viewer::make_layout(start).start.empty()); // the scenes cover it
    start.left_open = false;
    MALLOY_CHECK_TRUE(viewer::make_layout(start).side.empty() &&
                      viewer::make_layout(start).start.w == 480.0F);
    LayoutInput narrow = window(800, 600, 1);
    narrow.left_open = narrow.right_open = true;
    const Layout one = viewer::make_layout(narrow);
    MALLOY_CHECK_TRUE(one.left.empty() && one.right.w == 300.0F);
    MALLOY_CHECK_EQ(one.right.y, 52.0F);
    narrow.tab = Tab::Lab;
    narrow.left_open = narrow.right_open = false;
    const Layout under = viewer::make_layout(narrow);
    MALLOY_CHECK_TRUE(under.view.w == 800.0F && under.lab.w == 800.0F);
    MALLOY_CHECK_EQ(under.lab.y, under.view.y + under.view.h);
    narrow.right_open = true;
    MALLOY_CHECK_TRUE(viewer::make_layout(narrow).lab.w == 500.0F); // beside the drawer
    MALLOY_CHECK_TRUE(viewer::make_layout(narrow).view.w == 500.0F);
    LayoutInput less = window(719, 600, 1);
    less.tab = Tab::Lab;
    less.right_open = true;
    MALLOY_CHECK_TRUE(viewer::make_layout(less).lab.w == 719.0F); // under it
    // One that would leave the world no room covers it.
    LayoutInput small = window(480, 360, 1);
    small.right_open = true;
    MALLOY_CHECK_EQ(viewer::make_layout(small).right.w, 480.0F);
    MALLOY_CHECK_EQ(viewer::make_layout(small).view.w, 480.0F);

    // Every window, however small: nothing is negative or outside the window, nothing
    // lies on the bar, and the world is not under a drawer that stands beside it.
    for (const float scale : {1.0F, 1.5F, 2.0F, 4.0F})
    {
        for (float w = 0; w <= 2600; w += 97)
        {
            for (float h = 0; h <= 1600; h += 89)
            {
                for (int open = 0; open < 32; ++open)
                {
                    LayoutInput in = window(w, h, scale);
                    in.left_open = (open & 1) != 0;
                    in.right_open = (open & 2) != 0;
                    in.shelf_open = (open & 4) != 0;
                    in.tab = std::array{Tab::World, Tab::Build, Tab::Lab, Tab::Nodes}.at(
                        static_cast<std::size_t>(open / 8));
                    in.split = static_cast<float>(open % 3) * 0.5F;
                    const Layout l = viewer::make_layout(in);
                    for (const Rect* r :
                         {&l.view, &l.lab, &l.divide, &l.left, &l.right, &l.shelf, &l.timeline, &l.bar})
                    {
                        MALLOY_CHECK_TRUE(inside(*r, w, h));
                        MALLOY_CHECK_TRUE(r == &l.bar || r == &l.timeline || !overlap(*r, l.bar));
                    }
                    for (const Rect* r : {&l.list, &l.rail, &l.track})
                    {
                        MALLOY_CHECK_TRUE(inside(*r, w, h) && !overlap(*r, l.bar));
                        MALLOY_CHECK_FALSE(overlap(*r, l.shelf));
                        MALLOY_CHECK_TRUE(r == &l.list || !overlap(*r, l.list));
                        MALLOY_CHECK_TRUE(r->empty() || in.tab == Tab::Build);
                    }
                    MALLOY_CHECK_FALSE(overlap(l.list, l.right) || overlap(l.list, l.view));
                    MALLOY_CHECK_FALSE(overlap(l.track, l.view) || overlap(l.track, l.right));
                    MALLOY_CHECK_FALSE(overlap(l.view, l.lab));
                    MALLOY_CHECK_FALSE(overlap(l.shelf, l.lab));
                    MALLOY_CHECK_TRUE(l.divide.empty() || in.tab == Tab::Nodes);
                    MALLOY_CHECK_FALSE(overlap(l.shelf, l.left) || overlap(l.shelf, l.right));
                    MALLOY_CHECK_TRUE(l.shelf.empty() || l.shelf.y >= l.top);
                    MALLOY_CHECK_TRUE(l.left.w == w || !overlap(l.left, l.right));
                    if (in.tab != Tab::Lab && l.right.w < w && l.left.w < w)
                    {
                        MALLOY_CHECK_FALSE(overlap(l.view, l.left));
                        MALLOY_CHECK_FALSE(overlap(l.view, l.right));
                        const float least = std::min(w, viewer::min_view_width * scale);
                        MALLOY_CHECK_TRUE(l.view.w >= least - 1.0F);
                    }
                }
            }
        }
    }

    // Nonsense sizes fall back to ones that can be drawn.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    LayoutInput bad = window(1280, 720, 1);
    for (const float scale : {nan, 0.0F, -2.0F, std::numeric_limits<float>::infinity()})
    {
        bad.scale = scale;
        MALLOY_CHECK_EQ(viewer::make_layout(bad).bar.y, 662.0F);
    }
    bad.width = bad.height = nan;
    MALLOY_CHECK_TRUE(viewer::make_layout(bad).view.empty());
    return 0;
}

// --- colours ---

int run_palette()
{
    namespace p = viewer::palette;
    // The ratios docs/12 section 4 states, to its two places.
    MALLOY_CHECK_NEAR(p::contrast(viewer::Rgb{0, 0, 0}, viewer::Rgb{255, 255, 255}), 21.0, 1e-9);
    MALLOY_CHECK_NEAR(p::contrast(p::text, p::panel), 16.16, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::secondary, p::panel), 9.74, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::disabled, p::panel), 5.66, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::focus, p::panel), 10.09, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::edge, p::panel), 5.57, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::warning, p::panel), 12.69, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::error, p::panel), 9.26, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::known, p::panel), 12.24, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::primary_text, p::primary), 4.90, 0.006);
    // The ground of a panel over the brightest world there could be.
    const auto over_white = [](std::uint8_t c) {
        return std::lround(static_cast<double>(c) * static_cast<double>(p::panel_cover) +
                           255.0 * (1.0 - static_cast<double>(p::panel_cover)));
    };
    MALLOY_CHECK_EQ(over_white(p::panel.r), static_cast<long>(p::panel_over_white.r));
    MALLOY_CHECK_EQ(over_white(p::panel.g), static_cast<long>(p::panel_over_white.g));
    MALLOY_CHECK_EQ(over_white(p::panel.b), static_cast<long>(p::panel_over_white.b));

    // Text on every background it is ever drawn on.
    for (const viewer::Rgb& back : {p::panel, p::panel_over_white, p::control, p::hovered,
                                    p::pressed, p::selected})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::text, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::secondary, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::edge, back) >= 3.0);
        MALLOY_CHECK_TRUE(p::contrast(p::focus, back) >= 3.0);
    }
    // What is only ever written on a panel, and the edges that say the same around a
    // field.
    for (const viewer::Rgb& ink : {p::disabled, p::warning, p::error})
    {
        MALLOY_CHECK_TRUE(p::contrast(ink, p::panel) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(ink, p::panel_over_white) >= 4.5);
    }
    MALLOY_CHECK_TRUE(p::contrast(p::warning, p::control) >= 3.0);
    MALLOY_CHECK_TRUE(p::contrast(p::error, p::control) >= 3.0);
    // The played part of the timeline on what is left of it, and its handle on both.
    MALLOY_CHECK_TRUE(p::contrast(p::focus, p::line) >= 3.0);
    MALLOY_CHECK_TRUE(p::contrast(p::reached, p::line) >= 3.0);
    for (const viewer::Rgb& back : {p::primary, p::control, p::hovered, p::primary_hovered, p::primary_pressed})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::primary_text, back) >= 4.5);
    }
    // The name of a node on its title, what it gives and its wires on the box and the map.
    for (const viewer::Rgb& title : {p::node_number, p::node_maker, p::node_doer, p::node_end,
                                     p::node_own, p::filled})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::primary_text, title) >= 4.5);
    }
    for (const viewer::Rgb& back : {p::node, p::panel})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::secondary, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::known, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::wire_things, back) >= 3.0);
        MALLOY_CHECK_TRUE(p::contrast(p::wire_number, back) >= 3.0);
    }
    // An outline and a name show on anything: one of their tones always stands out.
    for (int v = 0; v <= 255; v += 5)
    {
        const auto c = static_cast<std::uint8_t>(v);
        const viewer::Rgb gray{c, c, c};
        MALLOY_CHECK_TRUE(std::max(p::contrast(p::outline_light, gray),
                                   p::contrast(p::outline_dark, gray)) >= 3.0);
    }
    return 0;
}

// --- plots ---

int run_plot()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const double big = std::numeric_limits<double>::max();

    const viewer::AxisRange plain = viewer::axis_range({3.0, nan, -1.0, 2.0, inf});
    MALLOY_CHECK_EQ(plain.low, -1.0);
    MALLOY_CHECK_EQ(plain.high, 3.0);
    MALLOY_CHECK_EQ(plain.fraction(1.0), 0.5);
    // A conserved energy and its rounding noise: the noise stays flat.
    const viewer::AxisRange flat = viewer::axis_range({15.288, 15.288 * (1 + 1e-14)});
    MALLOY_CHECK_TRUE(flat.high - flat.low > 15.288 * 0.9e-4);
    MALLOY_CHECK_TRUE(flat.low < 15.288 && flat.high > 15.288);
    MALLOY_CHECK_NEAR(flat.fraction(15.288), 0.5, 1e-9);
    const viewer::AxisRange zero = viewer::axis_range({0.0, 0.0});
    MALLOY_CHECK_EQ(zero.low, -1.0);
    MALLOY_CHECK_EQ(zero.high, 1.0);
    const std::vector<std::vector<double>> odd{{},
                                               {nan},
                                               {inf, -inf},
                                               {big, -big},
                                               {big, big},
                                               {5e-324, 5e-324},
                                               {-big},
                                               {1e-320, 2e-320}};
    for (const std::vector<double>& values : odd)
    {
        const viewer::AxisRange r = viewer::axis_range(values);
        MALLOY_CHECK_TRUE(std::isfinite(r.low) && std::isfinite(r.high) && r.low < r.high);
        MALLOY_CHECK_TRUE(std::isfinite(r.high - r.low));
    }

    MALLOY_CHECK_TRUE(viewer::axis_marks({0.0, 10.0}, 6) ==
                      (std::vector<double>{0.0, 2.0, 4.0, 6.0, 8.0, 10.0}));
    MALLOY_CHECK_TRUE(viewer::axis_marks({-1.0, 1.0}, 5) ==
                      (std::vector<double>{-1.0, -0.5, 0.0, 0.5, 1.0}));
    MALLOY_CHECK_TRUE(viewer::axis_marks({0.0, 1.0}, 0).empty());
    MALLOY_CHECK_TRUE(viewer::axis_marks({1.0, 1.0}, 5).empty());
    std::mt19937_64 random{81};
    std::uniform_real_distribution<double> exponent{-250.0, 250.0};
    std::uniform_real_distribution<double> offset{-10.0, 10.0};
    for (int i = 0; i < 20000; ++i)
    {
        const double span = std::pow(10.0, exponent(random));
        const double low = span * offset(random);
        const viewer::AxisRange range{low, low + span};
        const int most = 5 + i % 8;
        const std::vector<double> marks = viewer::axis_marks(range, most);
        MALLOY_CHECK_TRUE(marks.size() >= 2 && marks.size() <= static_cast<std::size_t>(most));
        for (std::size_t k = 0; k < marks.size(); ++k)
        {
            const double f = range.fraction(marks[k]);
            MALLOY_CHECK_TRUE(f >= -1e-9 && f <= 1 + 1e-9);
            MALLOY_CHECK_TRUE(k == 0 || marks[k] > marks[k - 1]);
        }
    }

    const std::vector<viewer::Piece> pieces =
        viewer::line_pieces({nan, 1.0, 2.0, inf, nan, 3.0, nan, 4.0, 5.0});
    MALLOY_CHECK_EQ(pieces.size(), std::size_t{3});
    MALLOY_CHECK_TRUE(pieces[0].first == 1 && pieces[0].last == 3);
    MALLOY_CHECK_TRUE(pieces[1].first == 5 && pieces[1].last == 6);
    MALLOY_CHECK_TRUE(pieces[2].first == 7 && pieces[2].last == 9);
    MALLOY_CHECK_TRUE(viewer::line_pieces({}).empty());

    const std::vector<double> times{0.0, 1.0, 2.0, 4.0};
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, -3.0), std::size_t{0});
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, 0.4), std::size_t{0});
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, 0.6), std::size_t{1});
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, 2.9), std::size_t{2});
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, 3.1), std::size_t{3});
    MALLOY_CHECK_EQ(viewer::nearest_sample(times, 99.0), std::size_t{3});
    MALLOY_CHECK_EQ(viewer::nearest_sample({}, 1.0), std::size_t{0});
    return 0;
}

// --- choosing a scenario ---

// A folder of its own for this run, removed at the end.
class Folder
{
public:
    Folder()
    {
        std::random_device device;
        path_ = fs::temp_directory_path() /
                ("malloy_picker_" + std::to_string(device()) + "_" + std::to_string(device()));
        fs::create_directories(path_);
    }
    Folder(const Folder&) = delete;
    Folder& operator=(const Folder&) = delete;
    ~Folder()
    {
        std::error_code ignored;
        fs::remove_all(path_, ignored);
    }
    std::string add(const std::string& name, const std::string& text) const
    {
        std::ofstream{path_ / name} << text;
        return (path_ / name).string();
    }
    void remove(const std::string& name) const { fs::remove(path_ / name); }
    std::string path() const { return path_.string(); }

private:
    fs::path path_;
};

std::vector<std::string> texts(const viewer::Picker& picker)
{
    std::vector<std::string> out;
    for (const viewer::Picker::Row& r : picker.rows())
    {
        out.push_back((r.entry ? "" : "#") + r.text + (r.detail.empty() ? "" : " | " + r.detail));
    }
    return out;
}

int run_picker()
{
    const std::string body = "body3 1 0 0 0 0 0 0\n";
    Folder folder;
    const std::string orbit =
        folder.add("orbit.scn", "# MalloySim scenario: a quiet orbit\ntype nbody3d\n" + body);
    folder.add("flat.scn", "type nbody\nbody 1 0 0 0 0\n");
    folder.add("wrong.scn", "type nbody3d\nnonsense 1\n");
    folder.add("spin.scn", "# a top\ntype rigid3d\n"
                           "rigid_body3d 1 1 1 1 0.5 0 0 0 0 0 1 0 0 0 0 0 0 1\n");

    viewer::Picker picker{folder.path()};
    MALLOY_CHECK_FALSE(picker.found_any());
    picker.refresh();
    MALLOY_CHECK_TRUE(picker.found_any());
    using Texts = std::vector<std::string>;
    MALLOY_CHECK_TRUE(texts(picker) == (Texts{"#Gravity", "Orbit", "#Rigid bodies", "Spin",
                                              "#Files with an error", "Wrong | Error"}));
    using malloy::scenario::Domain;
    picker.set_kind({Domain::Rigid});
    MALLOY_CHECK_TRUE(texts(picker) == (Texts{"#Rigid bodies", "Spin"}));
    picker.set_kind({Domain::Cars});
    MALLOY_CHECK_TRUE(picker.rows().empty());
    picker.set_kind({std::nullopt, true});
    MALLOY_CHECK_TRUE(texts(picker) == (Texts{"#Gravity", "Flat | 2D"}));
    MALLOY_CHECK_EQ(picker.refusal(), std::string{"2D: run with malloy_nbody_terminal"});
    picker.set_kind({});

    // One is chosen from the start. A heading and a row past the end are not choices.
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    picker.choose_row(0);
    picker.choose_row(99);
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    picker.choose_row(5);
    MALLOY_CHECK_EQ(picker.refusal(),
                    std::string{"This file has an error and cannot be loaded."});
    picker.choose_row(1);
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    MALLOY_CHECK_EQ(picker.refusal(), std::string{});

    // A choice survives a search and a refresh that still list it, and only
    // those: what is loaded is always something on show. The first one on show
    // takes the place of one that is not.
    picker.set_search("QUIET");
    MALLOY_CHECK_TRUE(texts(picker) == (Texts{"#Gravity", "Orbit"}));
    MALLOY_CHECK_TRUE(picker.chosen_row() == std::optional<std::size_t>{1});
    folder.add("another.scn", "# quiet too\ntype nbody3d\n" + body);
    picker.refresh();
    MALLOY_CHECK_TRUE(picker.chosen_row() == std::optional<std::size_t>{2});
    picker.set_search("nothing like it");
    MALLOY_CHECK_TRUE(picker.rows().empty());
    MALLOY_CHECK_TRUE(picker.chosen() == nullptr);
    MALLOY_CHECK_EQ(picker.refusal(), std::string{"Choose a scenario to load."});
    picker.set_search("");
    MALLOY_CHECK_TRUE(picker.chosen_row() == std::optional<std::size_t>{1});
    picker.set_search("top");
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"spin.scn"});
    picker.set_search("");
    picker.choose_row(2);
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    folder.remove("orbit.scn");
    picker.refresh();
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"another.scn"});

    // Loading over a run that has nothing to lose: no question.
    folder.add("orbit.scn", "type nbody3d\nsteps 7\n" + body);
    MALLOY_CHECK_FALSE(picker.take().has_value());
    picker.request(orbit, false);
    MALLOY_CHECK_TRUE(picker.waiting() == nullptr && !picker.problem());
    const std::optional<viewer::Loaded> taken = picker.take();
    MALLOY_CHECK_TRUE(taken.has_value());
    MALLOY_CHECK_EQ(taken->path, orbit);
    MALLOY_CHECK_EQ(taken->start.scenario.steps, 7);
    MALLOY_CHECK_FALSE(picker.take().has_value()); // once

    // Over one that has: nothing is handed over until the answer, and "no"
    // leaves nothing behind.
    picker.request(orbit, true);
    MALLOY_CHECK_TRUE(picker.waiting() != nullptr);
    MALLOY_CHECK_FALSE(picker.take().has_value());
    picker.decline();
    MALLOY_CHECK_TRUE(picker.waiting() == nullptr);
    picker.confirm(); // of nothing
    MALLOY_CHECK_FALSE(picker.take().has_value());
    picker.request(orbit, true);
    picker.confirm();
    MALLOY_CHECK_TRUE(picker.waiting() == nullptr);
    MALLOY_CHECK_TRUE(picker.take().has_value());

    // Every refusal, in the words of docs/11 section 11.
    struct Refusal
    {
        std::string text;
        std::string says;
    };
    const std::vector<Refusal> refusals{
        {"", "The file defines nothing to simulate (no bodies, particles, charges or springs)."},
        {"type nbody3d\nnonsense 1\n", "line 2"},
        {"type nbody\nbody 1 0 0 0 0\n",
         "This is a 2D scenario (type nbody). The viewer draws 3D scenarios only. Run it with "
         "malloy_nbody_terminal."},
        // A 2D file is refused for its dimension first.
        {"type nbody\ndt 0\nbody 1 0 0 0 0\n", "This is a 2D scenario (type nbody)."},
        {"type nbody3d\ndt 0\n" + body, "bad.scn: invalid configuration. Invalid settings."},
        {"type nbody3d\nbody3 -1 0 0 0 0 0 0\n",
         "bad.scn: invalid configuration. Invalid state."},
    };
    for (const Refusal& r : refusals)
    {
        const std::string bad = folder.add("bad.scn", r.text);
        picker.request(bad, true);
        MALLOY_CHECK_TRUE(picker.problem().has_value());
        MALLOY_CHECK_EQ(picker.problem()->title, std::string{"bad.scn could not be loaded"});
        MALLOY_CHECK_EQ(picker.problem()->path, bad);
        if (picker.problem()->message.find(r.says) == std::string::npos)
        {
            std::cerr << "expected '" << r.says << "' in '" << picker.problem()->message << "'\n";
            return 1;
        }
        MALLOY_CHECK_TRUE(picker.waiting() == nullptr);
        MALLOY_CHECK_FALSE(picker.take().has_value());
    }
    picker.request(orbit, false); // a later success clears the message
    MALLOY_CHECK_FALSE(picker.problem().has_value());
    MALLOY_CHECK_TRUE(picker.take().has_value());

    // The shipped templates: all fifteen 3D ones are on offer, and load.
    viewer::Picker shipped{scenario_dir};
    shipped.refresh();
    std::size_t entries = 0;
    for (std::size_t r = 0; r < shipped.rows().size(); ++r)
    {
        if (shipped.rows()[r].entry)
        {
            ++entries;
            shipped.choose_row(r);
            MALLOY_CHECK_EQ(shipped.refusal(), std::string{});
            shipped.request(shipped.chosen()->path, false);
            MALLOY_CHECK_TRUE(shipped.take().has_value());
        }
    }
    MALLOY_CHECK_EQ(entries, std::size_t{15});
    return 0;
}

// --- camera ---

view3d::Frame two_points(double distance)
{
    view3d::Frame frame;
    frame.points.push_back(view3d::Point{{distance, 0, 0}, 1.0, 0, view3d::Role::Mass});
    frame.points.push_back(view3d::Point{{-distance, 0, 0}, 1.0, 1, view3d::Role::Mass});
    return frame;
}

double eye_distance(const viewer::Look& look)
{
    return malloy::math::distance(look.camera.position, look.camera.target);
}

int run_stage()
{
    const viewer::ViewSize size{800, 400, 2};
    MALLOY_CHECK_EQ(size.aspect(), 2.0);
    viewer::Stage stage;
    stage.start(two_points(1), size);
    const viewer::Look start = stage.look_at(two_points(1), size);
    MALLOY_CHECK_EQ(start.aspect, 2.0);
    MALLOY_CHECK_EQ(start.viewport_height, 400.0);
    MALLOY_CHECK_EQ(start.point_pixels, 20.0); // 10 logical pixels at twice the scale
    const view3d::PickView aim = viewer::pick_view(start, size);
    MALLOY_CHECK_EQ(aim.viewport_height_pixels, 200.0);
    MALLOY_CHECK_EQ(aim.point_pixels, 10.0);
    MALLOY_CHECK_EQ(aim.aspect, 2.0);

    // Auto-fit follows a scene that grows, and orbiting leaves it on.
    stage.orbit(10, 0);
    MALLOY_CHECK_TRUE(stage.auto_fit());
    MALLOY_CHECK_TRUE(eye_distance(stage.look_at(two_points(3), size)) >
                      2.5 * eye_distance(start));
    // Off, the camera stays where it is.
    stage.toggle_auto_fit();
    const double still = eye_distance(stage.look_at(two_points(3), size));
    MALLOY_CHECK_EQ(eye_distance(stage.look_at(two_points(30), size)), still);
    // Refit measures the scene as it is now, and not the largest it has been.
    stage.refit(two_points(1), size);
    MALLOY_CHECK_NEAR(eye_distance(stage.look_at(two_points(1), size)), eye_distance(start), 1e-12);

    // Following: the camera looks at the body, from the same side and as near,
    // and only one of it and auto-fit decides where the camera looks.
    viewer::Stage follower;
    follower.start(two_points(1), size);
    const viewer::Look wide = follower.look_at(two_points(1), size);
    follower.toggle_follow();
    MALLOY_CHECK_TRUE(follower.following());
    MALLOY_CHECK_FALSE(follower.auto_fit());
    for (const double away : {1.0, 2.0, 40.0})
    {
        const viewer::Look on = follower.look_at(two_points(away), size, 1);
        MALLOY_CHECK_NEAR(malloy::math::distance(on.camera.target, view3d::Vec3{-away, 0, 0}), 0.0,
                          1e-12);
        MALLOY_CHECK_NEAR(eye_distance(on), eye_distance(wide), 1e-9);
    }
    const view3d::Vec3 held = follower.look_at(two_points(40), size, 1).camera.target;
    const viewer::Look let_go = follower.look_at(two_points(3), size); // nothing to follow
    MALLOY_CHECK_FALSE(follower.following());
    MALLOY_CHECK_NEAR(malloy::math::distance(let_go.camera.target, held), 0.0, 1e-12);
    follower.toggle_follow();
    follower.look_at(two_points(3), size, 7); // a body that is not there
    MALLOY_CHECK_FALSE(follower.following());
    follower.toggle_follow();
    follower.toggle_auto_fit();
    MALLOY_CHECK_TRUE(follower.auto_fit() && !follower.following());
    follower.toggle_follow();
    follower.pan(5, 0, size);
    MALLOY_CHECK_FALSE(follower.following());
    follower.toggle_follow();
    follower.orbit(5, 0);
    follower.zoom(1);
    MALLOY_CHECK_TRUE(follower.following()); // the side and the distance are free
    follower.refit(two_points(1), size);
    MALLOY_CHECK_FALSE(follower.following() || follower.auto_fit());

    // The standard views: where the eye is, from what it looks at.
    viewer::Stage angled;
    angled.start(two_points(1), size);
    const auto eye_from = [&](viewer::Angle angle) {
        angled.look_from(angle);
        const viewer::Look look = angled.look_at(two_points(1), size);
        return malloy::math::normalize(look.camera.position - look.camera.target);
    };
    MALLOY_CHECK_TRUE(eye_from(viewer::Angle::Top).z > 0.999);
    MALLOY_CHECK_NEAR(eye_from(viewer::Angle::Front).y, -1.0, 1e-12);
    MALLOY_CHECK_NEAR(eye_from(viewer::Angle::Side).x, 1.0, 1e-12);
    const view3d::Vec3 standard =
        malloy::math::normalize(start.camera.position - start.camera.target);
    MALLOY_CHECK_NEAR(malloy::math::distance(eye_from(viewer::Angle::Angled), standard), 0.0,
                      1e-12);
    MALLOY_CHECK_TRUE(angled.auto_fit());

    // A drag of one logical pixel is 0.005 radians, whatever the scale.
    viewer::Stage by_drag;
    viewer::Stage by_angle;
    by_drag.start(two_points(1), size);
    by_angle.start(two_points(1), size);
    by_drag.orbit(40, -20);
    by_angle.orbit_by(0.2, -0.1);
    MALLOY_CHECK_NEAR(malloy::math::distance(by_drag.look_at(two_points(1), size).camera.position,
                                             by_angle.look_at(two_points(1), size).camera.position),
                      0.0, 1e-12);
    MALLOY_CHECK_TRUE(malloy::math::distance(by_drag.look_at(two_points(1), size).camera.position,
                                             start.camera.position) > 0.1);

    // Panning by p logical pixels moves the target by p of them on screen.
    viewer::Stage panned;
    panned.start(two_points(1), size);
    const viewer::Look before = panned.look_at(two_points(1), size);
    panned.pan(30, 0, size);
    MALLOY_CHECK_FALSE(panned.auto_fit());
    const viewer::Look after = panned.look_at(two_points(1), size);
    const view3d::Vec3 ndc = view3d::project(after.camera, 2.0, before.camera.target);
    MALLOY_CHECK_NEAR(ndc.x * 0.5 * 800 / 2, 30.0, 1e-9);

    viewer::Stage zoomed;
    zoomed.start(two_points(1), size);
    zoomed.zoom(1);
    MALLOY_CHECK_FALSE(zoomed.auto_fit());
    MALLOY_CHECK_NEAR(eye_distance(zoomed.look_at(two_points(1), size)),
                      0.85 * eye_distance(start), 1e-12);
    // However far the wheel goes: a thousandth and a thousand times the radius.
    zoomed.start(two_points(5), size);
    const double radius = zoomed.bounds().radius;
    MALLOY_CHECK_TRUE(radius > 2.0);
    zoomed.zoom(200);
    MALLOY_CHECK_NEAR(eye_distance(zoomed.look_at(two_points(5), size)), 1e-3 * radius, 1e-9);
    zoomed.zoom(-200);
    MALLOY_CHECK_NEAR(eye_distance(zoomed.look_at(two_points(5), size)), 1e3 * radius, 1e-3);
    return 0;
}

// --- when the values shown are read again ---

viewer::Playback begun(const std::string& file,
                       std::optional<std::uint64_t> stop_at = std::nullopt)
{
    const scenario::LoadResult loaded =
        scenario::load_scenario_file(scenario_dir + "/" + file);
    return std::move(viewer::Playback::begin(loaded.scenario, stop_at, 0.0).run).value();
}

int run_shown()
{
    viewer::Playback run = begun("hard_sphere_gas.scn");
    viewer::Shown shown;
    const malloy::scene::Id none = malloy::scene::no_id;

    MALLOY_CHECK_TRUE(shown.refresh(run, none, 0.0));
    MALLOY_CHECK_FALSE(shown.refresh(run, none, 5.0)); // nothing changed
    MALLOY_CHECK_EQ(shown.walls().size(), std::size_t{6});
    MALLOY_CHECK_TRUE(shown.selected().empty());
    MALLOY_CHECK_EQ(shown.changes().size(), shown.readouts().size());
    MALLOY_CHECK_EQ(shown.changes()[0], std::string{"0 %"});

    // Running: ten times a second and no more, all rows from one step.
    const std::vector<scenario::Quantity> start = shown.readouts();
    run.play(5.0);
    MALLOY_CHECK_TRUE(shown.refresh(run, none, 5.0)); // the state changed
    int reads = 0;
    for (int frame = 1; frame <= 100; ++frame)
    {
        const double now = 5.0 + frame * 0.01;
        run.advance(now, std::nullopt);
        if (shown.refresh(run, none, now))
        {
            ++reads;
            MALLOY_CHECK_EQ(shown.tick(), run.tick());
            MALLOY_CHECK_EQ(shown.readouts()[0].components[0].value,
                            scenario::readout(*run.worlds().particles()).energy);
            MALLOY_CHECK_TRUE(shown.changes() == scenario::changes(start, shown.readouts()));
        }
        MALLOY_CHECK_TRUE(run.tick() - shown.tick() <= 11);
    }
    MALLOY_CHECK_TRUE(reads >= 9 && reads <= 10);

    // A choice and a pause are answered at once.
    const malloy::scene::Id third = run.worlds().at({scenario::EntityKind::Body, 3});
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.001));
    MALLOY_CHECK_FALSE(shown.selected().empty());
    run.advance(6.02, std::nullopt);
    run.pause(6.02);
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.02));
    MALLOY_CHECK_EQ(shown.tick(), run.tick());
    // So is every single step, and a way back.
    for (int i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_TRUE(run.step(6.021));
        MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.021));
        MALLOY_CHECK_EQ(shown.tick(), run.tick());
        MALLOY_CHECK_EQ(shown.selected()[0].components[0].value,
                        run.worlds().particles()->particles()[3].position.x);
        MALLOY_CHECK_FALSE(shown.refresh(run, third, 6.022));
    }
    run.go_to(0, 6.03);
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.03));
    MALLOY_CHECK_EQ(shown.tick(), std::uint64_t{0});
    MALLOY_CHECK_TRUE(shown.refresh(run, none, 6.03));
    MALLOY_CHECK_TRUE(shown.selected().empty());

    // Whoever looks later is told the same changes since step 0.
    viewer::Shown late;
    run.step(6.04);
    shown.refresh(run, none, 7.0);
    late.refresh(run, none, 7.0);
    MALLOY_CHECK_FALSE(late.changes().empty());
    MALLOY_CHECK_TRUE(late.changes() == shown.changes());

    // The last step is shown however soon it comes after the last reading.
    viewer::Playback brief = begun("hard_sphere_gas.scn", 2);
    viewer::Shown last;
    brief.play(0.0);
    last.refresh(brief, none, 0.0);
    brief.advance(0.03, std::nullopt);
    MALLOY_CHECK_TRUE(brief.state() == viewer::RunState::Finished);
    MALLOY_CHECK_TRUE(last.refresh(brief, none, 0.03));
    MALLOY_CHECK_EQ(last.tick(), std::uint64_t{2});
    return 0;
}

// --- the full look ---

double apart(const viewer::Float3& a, const malloy::math::Vec3& b)
{
    return malloy::math::distance(malloy::math::Vec3{a.x, a.y, a.z}, b);
}

// A picture of one template, as a stage of this size sees its start.
template <typename World>
struct Seen
{
    view3d::Frame frame;
    viewer::Look look;
    viewer::WorldPicture picture;
    viewer::Stage stage;

    Seen(const std::string& name, World (*make)(const scenario::Scenario&), viewer::Place place)
    {
        scenario::LoadResult loaded =
            scenario::load_scenario_file(scenario_dir + "/" + name + ".scn");
        const World world = make(loaded.scenario);
        const viewer::ViewSize size{1000, 600, 1};
        stage.start(view3d::build_frame(world, view3d::Bounds{}), size);
        frame = view3d::build_frame(world, stage.bounds());
        stage.size_points(frame);
        look = stage.look_at(frame, size);
        viewer::WorldChoices choices;
        choices.place = place;
        choices.bounds = stage.bounds();
        picture = viewer::world_picture(frame, look, choices);
    }

    // Where the picture has to have a place of the world.
    malloy::math::Vec3 place(const malloy::math::Vec3& p) const
    {
        return (p - look.camera.target) / stage.bounds().radius;
    }
};

int run_world_picture()
{
    using viewer::Surface;
    // Gravity: each body a ball where the model has it, lit by the heavy one.
    const Seen orbits{"inclined_orbits", scenario::make_nbody3d_world, viewer::Place::Space};
    MALLOY_CHECK_EQ(orbits.picture.balls.size(), std::size_t{3});
    MALLOY_CHECK_TRUE(orbits.picture.star.has_value());
    const malloy::math::Vec3 star = orbits.place(orbits.frame.points[0].position);
    MALLOY_CHECK_TRUE(apart(*orbits.picture.star, star) < 1e-6);
    for (std::size_t i = 0; i < 3; ++i)
    {
        const viewer::Ball& ball = orbits.picture.balls[i];
        MALLOY_CHECK_TRUE(apart(ball.at, orbits.place(orbits.frame.points[i].position)) < 1e-6);
        MALLOY_CHECK_NEAR(static_cast<double>(ball.radius),
                          viewer::point_radius(orbits.look, orbits.frame.points[i]) /
                              orbits.stage.bounds().radius,
                          1e-6);
        MALLOY_CHECK_TRUE((ball.surface == Surface::Star) == (i == 0));
    }
    MALLOY_CHECK_TRUE(orbits.picture.floors.empty());
    MALLOY_CHECK_TRUE(apart(viewer::Float3{orbits.picture.camera.position[0],
                                           orbits.picture.camera.position[1],
                                           orbits.picture.camera.position[2]},
                            orbits.place(orbits.look.camera.position)) < 1e-6);

    // The light comes from the star also when it is behind the eye.
    viewer::Look turned = orbits.look;
    turned.camera.target =
        orbits.look.camera.position +
        (orbits.look.camera.position - orbits.frame.points[0].position);
    viewer::WorldChoices space;
    space.place = viewer::Place::Space;
    space.bounds = orbits.stage.bounds();
    const viewer::WorldPicture away = viewer::world_picture(orbits.frame, turned, space);
    MALLOY_CHECK_TRUE(away.star.has_value());
    MALLOY_CHECK_TRUE(std::none_of(away.balls.begin(), away.balls.end(), [](const auto& b) {
        return b.surface == Surface::Star;
    }));

    // Rigid bodies: blocks, the ground they rest on, and their axes.
    const Seen stack{"box_stack", scenario::make_rigid3d_world, viewer::Place::Workshop};
    MALLOY_CHECK_EQ(stack.picture.blocks.size(), std::size_t{3});
    // The ground is there from above, and cannot be clicked from below.
    const malloy::math::Vec3 above{0.0, 0.0, 9.0};
    MALLOY_CHECK_EQ(viewer::without_unseen_planes(stack.frame, above).patches.size(),
                    stack.frame.patches.size());
    MALLOY_CHECK_TRUE(viewer::without_unseen_planes(stack.frame, above * -1.0).patches.empty());
    MALLOY_CHECK_EQ(stack.picture.ribbons.size(), std::size_t{9}); // the axes there are
    MALLOY_CHECK_EQ(stack.picture.floors.size(), std::size_t{1});
    const viewer::Floor& floor = stack.picture.floors[0];
    MALLOY_CHECK_TRUE(floor.solid);
    MALLOY_CHECK_EQ(floor.reach, 0.0F); // level, so it goes on to the horizon
    for (const view3d::Box& box : stack.frame.boxes)
    {
        for (const malloy::math::Vec3& corner : box.corners)
        {
            // Nothing rests inside the floor that is drawn.
            MALLOY_CHECK_TRUE(stack.place(corner).z > static_cast<double>(floor.offset) - 1e-3);
        }
    }

    // Springs: a coil for each, which starts and ends where the spring does.
    const Seen net{"spring_tetrahedron", scenario::make_spring3d_world,
                   viewer::Place::Workshop};
    MALLOY_CHECK_EQ(net.picture.balls.size(), std::size_t{4});
    MALLOY_CHECK_EQ(net.picture.ribbons.size(), std::size_t{6});
    for (std::size_t i = 0; i < 6; ++i)
    {
        const viewer::Ribbon& coil = net.picture.ribbons[i];
        MALLOY_CHECK_TRUE(coil.parts.size() > 50);
        MALLOY_CHECK_TRUE(apart(coil.parts.front().at, net.place(net.frame.segments[i].a)) <
                          1e-6);
        MALLOY_CHECK_TRUE(apart(coil.parts.back().at, net.place(net.frame.segments[i].b)) < 1e-6);
    }
    MALLOY_CHECK_FALSE(net.picture.floors.at(0).solid); // nothing holds them up

    // A gas: its balls have no turn, and its box has twelve edges.
    const Seen gas{"hard_sphere_gas", scenario::make_particle3d_world, viewer::Place::Workshop};
    MALLOY_CHECK_EQ(gas.picture.balls.size(), gas.frame.spheres.size());
    MALLOY_CHECK_EQ(gas.picture.ribbons.size(), std::size_t{12});
    MALLOY_CHECK_TRUE(gas.picture.balls[0].surface == Surface::Plain);

    // Charges: red for positive, and an arrow of five lines for each field.
    const Seen helix{"magnetic_helix", scenario::make_charge3d_world, viewer::Place::Workshop};
    MALLOY_CHECK_TRUE(helix.picture.balls[0].color.r > helix.picture.balls[0].color.b);
    MALLOY_CHECK_EQ(helix.picture.ribbons.size(), 5 * helix.frame.arrows.size());

    // Trails: no more parts than can be seen, the newest strongest, up to the body.
    viewer::Trails trails;
    const std::vector<malloy::scene::Id> bodies_of_it{7, 8, 9};
    view3d::Frame moving = orbits.frame;
    for (std::uint64_t i = 0; i < 5000; ++i)
    {
        moving.points[1].position.x += 1e-4;
        trails.record(i, moving, bodies_of_it);
    }
    viewer::WorldChoices choices;
    choices.place = viewer::Place::Space;
    choices.bounds = orbits.stage.bounds();
    choices.trails = trails.of(bodies_of_it);
    const viewer::WorldPicture traced = viewer::world_picture(moving, orbits.look, choices);
    MALLOY_CHECK_EQ(traced.ribbons.size(), std::size_t{3});
    const viewer::Ribbon& trail = traced.ribbons[1];
    MALLOY_CHECK_TRUE(trail.parts.size() > 100 && trail.parts.size() <= 302);
    MALLOY_CHECK_TRUE(trail.parts.front().strength < 0.1F);
    MALLOY_CHECK_TRUE(trail.parts.back().strength > 0.85F);
    MALLOY_CHECK_TRUE(apart(trail.parts.back().at, orbits.place(moving.points[1].position)) <
                      1e-6);

    // Taken back, a trail ends at the last place it had by then, and it is thinned as a
    // whole, so its ticks stay in step with its places.
    const viewer::Trails::Path& path = trails.paths().at(8);
    MALLOY_CHECK_EQ(path.ticks.size(), path.positions.size());
    MALLOY_CHECK_TRUE(path.ticks.back() == 4999 &&
                      std::is_sorted(path.ticks.begin(), path.ticks.end()));
    trails.forget_after(4000);
    MALLOY_CHECK_TRUE(path.ticks.back() <= 4000 && path.ticks.back() > 3900);
    MALLOY_CHECK_EQ(path.ticks.size(), path.positions.size());
    trails.forget_after(0);
    MALLOY_CHECK_TRUE(trails.of(bodies_of_it)[1] == nullptr ||
                      trails.of(bodies_of_it)[1]->ticks.size() <= 1);

    // Sizes after a change: a body keeps the one it has while its mass is the same, also
    // when the others have come nearer, and one with another mass is on their scale.
    {
        const std::vector<malloy::scene::Id> ids{4, 9, 7};
        view3d::Frame three;
        three.points = {view3d::Point{{0, 0, 0}, 8.0, 0, view3d::Role::Mass},
                        view3d::Point{{100, 0, 0}, 1.0, 1, view3d::Role::Mass},
                        view3d::Point{{0, 100, 0}, 1.0, 2, view3d::Role::Mass}};
        viewer::Stage stage;
        stage.start(three, viewer::ViewSize{1000, 600, 1}, ids);
        const auto sizes_of = [](const viewer::Stage& of, view3d::Frame frame) {
            of.size_points(frame);
            std::vector<double> out;
            for (const view3d::Point& p : frame.points)
            {
                out.push_back(p.shown_radius);
            }
            return out;
        };
        const auto sizes = [&](const view3d::Frame& frame) { return sizes_of(stage, frame); };
        const std::vector<double> at_first = sizes(three);
        MALLOY_CHECK_NEAR(at_first[0], 2 * at_first[1], 1e-12);
        three.points[1].position = {3, 0, 0};
        three.points[2].weight = 8.0;
        stage.resize_points(three, ids);
        const std::vector<double> after = sizes(three);
        MALLOY_CHECK_TRUE(after[0] == at_first[0] && after[1] == at_first[1]);
        MALLOY_CHECK_NEAR(after[2], at_first[0], 1e-12); // as heavy as the first
        // Heavier than all of them: larger than they are, and less than twice that.
        view3d::Frame heavy = three;
        heavy.points[2].weight = 64.0;
        viewer::Stage other = stage;
        other.resize_points(heavy, ids);
        const std::vector<double> larger = sizes_of(other, heavy);
        MALLOY_CHECK_TRUE(larger[0] == at_first[0] && larger[1] == at_first[1]);
        MALLOY_CHECK_NEAR(larger[2], 2 * at_first[0], 1e-12);
        // The first is taken away: the others move up in the list and keep their sizes.
        view3d::Frame two;
        two.points = {three.points[1], three.points[2]};
        two.points[0].source = 0;
        two.points[1].source = 1;
        stage.resize_points(two, {9, 7});
        MALLOY_CHECK_TRUE(sizes(two)[0] == after[1] && sizes(two)[1] == after[2]);
    }

    // The looks of bodies: no star among equals, a crowd of rocks, and a moon.
    view3d::Frame bodies = two_points(1);
    MALLOY_CHECK_TRUE(viewer::world_surfaces(bodies)[1] == Surface::Ocean);
    // A look goes with the body, and not with its place.
    MALLOY_CHECK_TRUE(viewer::world_surfaces(bodies, {5, 2})[1] == Surface::Ocean);
    MALLOY_CHECK_TRUE(viewer::world_surfaces(bodies, {2, 5})[0] == Surface::Ocean);
    bodies.points[1].weight = 1e-2;
    bodies.points.push_back(view3d::Point{{0, 1, 0}, 1e-2, 2, view3d::Role::Mass});
    bodies.points.push_back(view3d::Point{{0, 2, 0}, 1e-4, 3, view3d::Role::Mass});
    const std::vector<Surface> looks = viewer::world_surfaces(bodies);
    MALLOY_CHECK_TRUE(looks[0] == Surface::Star && looks[1] == Surface::Ocean &&
                      looks[2] == Surface::Desert && looks[3] == Surface::Rock);
    // One of them is made heavier: the star and the others stay what they were. Heavier than
    // the star, it is no star before it outweighs all of them twenty times.
    const std::vector<malloy::scene::Id> ids{1, 2, 3, 4};
    viewer::WorldLooks kept;
    kept.begin(bodies, ids);
    MALLOY_CHECK_TRUE(kept.surfaces() == looks);
    view3d::Frame changed = bodies;
    changed.points[1].weight = 0.4;
    kept.update(changed, ids);
    MALLOY_CHECK_TRUE(kept.surfaces() == looks);
    changed.points[1].weight = 2.0;
    kept.update(changed, ids);
    MALLOY_CHECK_TRUE(kept.surfaces()[0] != Surface::Star && kept.surfaces()[1] == Surface::Ocean);
    changed.points[1].weight = 30.0;
    kept.update(changed, ids);
    MALLOY_CHECK_TRUE(kept.surfaces()[1] == Surface::Star && kept.surfaces()[2] == looks[2]);
    kept.update(bodies, ids);
    MALLOY_CHECK_TRUE(kept.surfaces()[0] == Surface::Star && kept.surfaces()[1] == Surface::Ocean);
    // The star is put back below one that it does not outweigh twenty times, and shines again.
    changed.points[1].weight = 0.4;
    kept.update(changed, ids);
    changed.points[1].weight = 2.0;
    kept.update(changed, ids);
    changed.points[1].weight = 0.4;
    kept.update(changed, ids);
    MALLOY_CHECK_TRUE(kept.surfaces() == looks);
    // Without it the heaviest of the others is what it was, and no star.
    view3d::Frame without = bodies;
    without.points.erase(without.points.begin());
    for (std::size_t i = 0; i < without.points.size(); ++i)
    {
        without.points[i].source = i;
    }
    without.points[0].weight = bodies.points[1].weight;
    viewer::WorldLooks alone;
    bodies.points[2].weight = 1e-4;
    alone.begin(bodies, ids);
    without.points[1].weight = 1e-4;
    alone.update(without, {2, 3, 4});
    MALLOY_CHECK_TRUE(alone.surfaces()[0] == Surface::Ocean);
    bodies.points[2].weight = 1e-2;
    {
        // Beside a star as the planets of ours are beside the Sun: each has the look of the
        // one that is about as heavy. Two stars of a kind are stars together.
        view3d::Frame ours;
        for (const double share : {1.0, 9.5e-4, 4.4e-5, 3.0e-6, 2.4e-6, 3.2e-7, 3.7e-8})
        {
            ours.points.push_back(
                view3d::Point{{share, 0, 0}, 5.0 * share, ours.points.size(), view3d::Role::Mass});
        }
        const std::vector<Surface> known{Surface::Star,  Surface::Giant,  Surface::Ice,
                                         Surface::Ocean, Surface::Cloud, Surface::Desert,
                                         Surface::Rock};
        MALLOY_CHECK_TRUE(viewer::world_surfaces(ours) == known);
        ours.points.push_back(view3d::Point{{9, 0, 0}, 4.0, 7, view3d::Role::Mass});
        MALLOY_CHECK_TRUE(viewer::world_surfaces(ours)[7] == Surface::Star);
        MALLOY_CHECK_TRUE(viewer::world_surfaces(ours)[0] == Surface::Star);
        MALLOY_CHECK_TRUE(viewer::world_surfaces(ours)[3] == Surface::Ocean);

        // In kilograms a body looks like the one of ours that weighs as much, whatever is
        // beside it: the Earth is no star for the Moon. Of the giants only the lighter has a
        // ring to be seen.
        using malloy::scenario::Units;
        view3d::Frame real;
        for (const double mass : {5.97e24, 7.35e22, 1.9e27, 5.7e26, 1.6e29, 1.4e29})
        {
            real.points.push_back(
                view3d::Point{{mass / 1e29, 1, 0}, mass, real.points.size(), view3d::Role::Mass});
        }
        const std::vector<Surface> weighed{Surface::Ocean, Surface::Rock, Surface::Giant,
                                           Surface::Giant, Surface::Star, Surface::Giant};
        MALLOY_CHECK_TRUE(viewer::world_surfaces(real, {}, Units::SI) == weighed);
        viewer::WorldLooks of_real;
        of_real.begin(real, {1, 2, 3, 4, 5, 6}, Units::SI);
        of_real.update(real, {1, 2, 3, 4, 5, 6});
        MALLOY_CHECK_TRUE(of_real.surfaces() == weighed);

        // One that was given a look keeps it, whatever its mass would say, and takes none
        // from the rest.
        view3d::Frame more = bodies;
        viewer::WorldLooks added;
        added.begin(more, ids);
        more.points.push_back(view3d::Point{{3, 0, 0}, 2.9e-4, 4, view3d::Role::Mass});
        added.give(5, Surface::Giant);
        added.update(more, {1, 2, 3, 4, 5});
        MALLOY_CHECK_TRUE(added.surfaces()[4] == Surface::Giant);
        added.update(more, {1, 2, 3, 4, 5});
        MALLOY_CHECK_TRUE(added.surfaces()[4] == Surface::Giant);
        MALLOY_CHECK_TRUE(std::equal(looks.begin(), looks.end(), added.surfaces().begin()));
        // Taken back, and put there again.
        added.update(bodies, ids);
        added.update(more, {1, 2, 3, 4, 5});
        MALLOY_CHECK_TRUE(added.surfaces()[4] == Surface::Giant);
    }
    for (std::size_t i = 4; i < 100; ++i)
    {
        bodies.points.push_back(
            view3d::Point{{0, static_cast<double>(i), 0}, 1e-4, i, view3d::Role::Mass});
    }
    MALLOY_CHECK_TRUE(viewer::world_surfaces(bodies)[1] == Surface::Rock);
    MALLOY_CHECK_TRUE(viewer::world_surfaces(view3d::Frame{}).empty());
    return 0;
}

// Less is drawn when a computer does not keep up, one step at a time and for good.
int run_detail()
{
    using viewer::Detail;
    viewer::DetailChooser fast;
    fast.note(3.0); // the first picture makes everything, and does not count
    for (int i = 0; i < 1000; ++i)
    {
        fast.note(i % 20 == 0 ? 0.3 : 0.016); // a stutter now and then is none either
    }
    MALLOY_CHECK_TRUE(fast.detail() == Detail::Full);
    fast.note(60.0); // the window was hidden for a minute
    for (int i = 0; i < 40; ++i)
    {
        fast.note(0.016);
    }
    MALLOY_CHECK_TRUE(fast.detail() == Detail::Full);
    viewer::DetailChooser slow;
    for (int i = 0; i < 24; ++i)
    {
        slow.note(0.2);
    }
    MALLOY_CHECK_TRUE(slow.detail() == Detail::Full);
    slow.note(0.2);
    MALLOY_CHECK_TRUE(slow.detail() == Detail::Low);
    for (int i = 0; i < 25; ++i)
    {
        slow.note(0.2);
    }
    MALLOY_CHECK_TRUE(slow.detail() == Detail::Simple);
    slow.note(0.001);
    MALLOY_CHECK_TRUE(slow.detail() == Detail::Simple);
    slow.reset(Detail::Full);
    MALLOY_CHECK_TRUE(slow.detail() == Detail::Full);
    return 0;
}
} // namespace

int run_interface_tests();

int run_interface_tests()
{
    return run_layout() != 0 || run_palette() != 0 || run_plot() != 0 || run_picker() != 0 ||
                   run_stage() != 0 || run_shown() != 0 || run_world_picture() != 0 ||
                   run_detail() != 0
               ? 1
               : 0;
}
