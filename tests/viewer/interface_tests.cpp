#include <test_check.hpp>

#include <algorithm>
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
#include "plot.hpp"
#include "run.hpp"
#include "shown.hpp"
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
    in.run_bar_height = 86.0F * scale;
    in.status_height = 32.0F * scale;
    in.tab_strip_height = 50.0F * scale;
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
    // The sizes docs/11 section 3 gives, worked out by hand for 1280 x 720.
    const Layout full = viewer::make_layout(window(1280, 720, 1));
    MALLOY_CHECK_FALSE(full.objects_in_right);
    MALLOY_CHECK_TRUE(full.bottom_open);
    MALLOY_CHECK_EQ(full.left.w, 200.0F);
    MALLOY_CHECK_EQ(full.right.w, 372.0F);
    MALLOY_CHECK_EQ(full.right.x, 908.0F);
    MALLOY_CHECK_EQ(full.bottom.h, 200.0F);
    MALLOY_CHECK_EQ(full.bottom.y, 488.0F); // 720 - 32 - 200
    MALLOY_CHECK_EQ(full.view.x, 208.0F);
    MALLOY_CHECK_EQ(full.view.w, 692.0F); // 1280 - 200 - 372 and two gaps of 8
    MALLOY_CHECK_EQ(full.view.y, 86.0F);
    MALLOY_CHECK_EQ(full.view.h, 394.0F); // 488 - 8 - 86
    MALLOY_CHECK_EQ(full.status.y, 688.0F);

    // At twice the scale a window of twice the size has the same layout.
    const Layout twice = viewer::make_layout(window(2560, 1440, 2));
    MALLOY_CHECK_EQ(twice.view.w, 2.0F * full.view.w);
    MALLOY_CHECK_EQ(twice.view.h, 2.0F * full.view.h);
    MALLOY_CHECK_EQ(twice.bottom.y, 2.0F * full.bottom.y);

    // Both thresholds, from either side.
    MALLOY_CHECK_TRUE(viewer::make_layout(window(999, 720, 1)).objects_in_right);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(999, 720, 1)).left.empty());
    MALLOY_CHECK_FALSE(viewer::make_layout(window(1000, 720, 1)).objects_in_right);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(1280, 599, 1)).bottom_open);
    MALLOY_CHECK_EQ(viewer::make_layout(window(1280, 599, 1)).bottom.h, 50.0F);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(1280, 600, 1)).bottom_open);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(1999, 1440, 2)).objects_in_right);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(2000, 1440, 2)).objects_in_right);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(2560, 1199, 2)).bottom_open);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(2560, 1200, 2)).bottom_open);
    // Readouts beside the plot: in a wide window, while the panel is open.
    MALLOY_CHECK_TRUE(full.bottom_split);
    MALLOY_CHECK_TRUE(viewer::make_layout(window(1200, 720, 1)).bottom_split);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(1199, 720, 1)).bottom_split);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(2399, 1440, 2)).bottom_split);
    MALLOY_CHECK_FALSE(viewer::make_layout(window(1280, 599, 1)).bottom_split);
    // The right panel keeps its width when the objects move into it, or has the
    // one that is asked for.
    MALLOY_CHECK_EQ(viewer::make_layout(window(999, 720, 1)).right.w, 372.0F);
    LayoutInput wide = window(999, 720, 1);
    wide.sizes.right = 450.0F;
    MALLOY_CHECK_EQ(viewer::make_layout(wide).right.w, 450.0F);

    // A window too low to open the bottom panel in does without it, so that the
    // view has the room.
    const Layout low = viewer::make_layout(window(1280, 300, 1));
    MALLOY_CHECK_FALSE(low.bottom_can_open);
    MALLOY_CHECK_TRUE(low.bottom.empty());
    MALLOY_CHECK_EQ(low.view.h, 182.0F); // 300 - 86 - 32

    // What the person said wins over the height, where there is room.
    LayoutInput asked = window(1280, 560, 1);
    asked.open_bottom = true;
    MALLOY_CHECK_TRUE(viewer::make_layout(asked).bottom_open);
    asked = window(1280, 720, 1);
    asked.open_bottom = false;
    MALLOY_CHECK_FALSE(viewer::make_layout(asked).bottom_open);

    // A hidden panel takes no space and has no edge to drag.
    LayoutInput bare = window(1280, 720, 1);
    bare.show_left = bare.show_right = bare.show_bottom = false;
    const Layout only_view = viewer::make_layout(bare);
    MALLOY_CHECK_TRUE(only_view.left.empty() && only_view.right.empty() &&
                      only_view.bottom.empty());
    MALLOY_CHECK_TRUE(only_view.left_splitter.empty() && only_view.right_splitter.empty() &&
                      only_view.bottom_splitter.empty());
    MALLOY_CHECK_EQ(only_view.view.w, 1280.0F);
    // Hiding the inspector must not hide the objects of a narrow window.
    bare = window(900, 720, 1);
    bare.show_right = false;
    MALLOY_CHECK_FALSE(viewer::make_layout(bare).right.empty());
    bare.show_left = false;
    MALLOY_CHECK_TRUE(viewer::make_layout(bare).right.empty());

    // Every window, however small, and every panel size: nothing is negative,
    // outside the window or on top of something else, and the view keeps its
    // smallest size for as long as the window has it.
    for (const float scale : {1.0F, 1.5F, 2.0F, 4.0F})
    {
        for (float w = 0; w <= 2600; w += 97)
        {
            for (float h = 0; h <= 1600; h += 89)
            {
                for (const float size : {0.0F, 300.0F, 5000.0F})
                {
                    for (const int shown : {0, 1, 2, 3, 4, 5, 6, 7})
                    {
                        LayoutInput in = window(w, h, scale);
                        in.sizes = viewer::PanelSizes{size, size, size};
                        in.show_left = (shown & 1) != 0;
                        in.show_right = (shown & 2) != 0;
                        in.show_bottom = (shown & 4) != 0;
                        in.open_bottom = (shown % 2) == 0;
                        const Layout l = viewer::make_layout(in);
                        const std::vector<const Rect*> all{
                            &l.run_bar,       &l.left,           &l.view,
                            &l.right,         &l.bottom,         &l.status,
                            &l.left_splitter, &l.right_splitter, &l.bottom_splitter};
                        for (std::size_t i = 0; i < all.size(); ++i)
                        {
                            MALLOY_CHECK_TRUE(inside(*all[i], w, h));
                            for (std::size_t j = i + 1; j < all.size(); ++j)
                            {
                                MALLOY_CHECK_FALSE(overlap(*all[i], *all[j]));
                            }
                        }
                        const float least_w = std::min(w, viewer::min_view_width * scale);
                        const float least_h =
                            std::min(h - (86.0F + 32.0F + (in.show_bottom ? 50.0F : 0.0F)) * scale,
                                     viewer::min_view_height * scale);
                        MALLOY_CHECK_TRUE(l.view.w >= least_w - 0.01F);
                        MALLOY_CHECK_TRUE(l.view.h >= least_h - 0.01F);
                    }
                }
            }
        }
    }

    // Nonsense sizes fall back to the standard ones.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const viewer::PanelSizes fixed = viewer::clamp_sizes({nan, 1.0F, 9999.0F});
    MALLOY_CHECK_EQ(fixed.left, 200.0F);
    MALLOY_CHECK_EQ(fixed.right, 240.0F);
    MALLOY_CHECK_EQ(fixed.bottom, 600.0F);
    LayoutInput bad = window(1280, 720, 1);
    for (const float scale : {nan, 0.0F, -2.0F, std::numeric_limits<float>::infinity()})
    {
        bad.scale = scale;
        MALLOY_CHECK_EQ(viewer::make_layout(bad).left.w, 200.0F);
    }
    return 0;
}

// --- colours ---

int run_palette()
{
    namespace p = viewer::palette;
    // The ratios docs/11 section 10 states, to its two places.
    MALLOY_CHECK_NEAR(p::contrast(viewer::Rgb{0, 0, 0}, viewer::Rgb{255, 255, 255}), 21.0, 1e-9);
    MALLOY_CHECK_NEAR(p::contrast(p::text, p::panel), 13.48, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::secondary, p::panel), 9.00, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::disabled, p::panel), 5.33, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::focus, p::panel), 9.11, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::primary_text, p::primary), 6.37, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::edge, p::panel), 6.18, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::warning, p::panel), 11.45, 0.006);
    MALLOY_CHECK_NEAR(p::contrast(p::error, p::panel), 8.36, 0.006);

    // Text on every background it is ever drawn on.
    for (const viewer::Rgb& back : {p::panel, p::control, p::hovered, p::pressed, p::selected})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::text, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::secondary, back) >= 4.5);
        MALLOY_CHECK_TRUE(p::contrast(p::edge, back) >= 3.0);
        MALLOY_CHECK_TRUE(p::contrast(p::focus, back) >= 3.0);
    }
    // What is only ever written on a panel, and the edges that say the same
    // around a field.
    for (const viewer::Rgb& ink : {p::disabled, p::warning, p::error})
    {
        MALLOY_CHECK_TRUE(p::contrast(ink, p::panel) >= 4.5);
    }
    MALLOY_CHECK_TRUE(p::contrast(p::warning, p::control) >= 3.0);
    MALLOY_CHECK_TRUE(p::contrast(p::error, p::control) >= 3.0);
    // The bar that shows how far a run is, on what is left of it.
    MALLOY_CHECK_TRUE(p::contrast(p::focus, p::line) >= 3.0);
    for (const viewer::Rgb& back : {p::primary, p::primary_hovered, p::primary_pressed})
    {
        MALLOY_CHECK_TRUE(p::contrast(p::primary_text, back) >= 4.5);
    }
    // The outline shows on anything: one of its tones always stands out.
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
    picker.set_show_2d(true);
    MALLOY_CHECK_TRUE(texts(picker) ==
                      (Texts{"#Gravity", "Flat | 2D", "Orbit", "#Rigid bodies", "Spin",
                             "#Files with an error", "Wrong | Error"}));

    // One is chosen from the start, and stays so when more are shown. A heading
    // and a row past the end are not choices.
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    picker.choose_row(0);
    picker.choose_row(99);
    MALLOY_CHECK_EQ(picker.chosen()->file_name, std::string{"orbit.scn"});
    picker.choose_row(1);
    MALLOY_CHECK_EQ(picker.refusal(), std::string{"2D: run with malloy_nbody_terminal"});
    picker.choose_row(6);
    MALLOY_CHECK_EQ(picker.refusal(),
                    std::string{"This file has an error and cannot be loaded."});
    picker.choose_row(2);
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
    picker.choose_row(3);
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
    MALLOY_CHECK_EQ(taken->scenario.steps, 7);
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

int run_shown()
{
    scenario::LoadResult loaded =
        scenario::load_scenario_file(scenario_dir + "/hard_sphere_gas.scn");
    MALLOY_CHECK_TRUE(loaded.ok());
    using World = malloy::particles::ParticleWorld3D;
    viewer::Run<World> run{std::move(loaded.scenario), scenario::make_particle3d_world, {}, 0.0};
    viewer::Shown<World> shown;
    const std::optional<scenario::Entity> none;

    MALLOY_CHECK_TRUE(shown.refresh(run, none, 0.0));
    MALLOY_CHECK_FALSE(shown.refresh(run, none, 5.0)); // nothing changed
    MALLOY_CHECK_EQ(shown.walls().size(), std::size_t{6});
    MALLOY_CHECK_TRUE(shown.selected().empty());
    MALLOY_CHECK_EQ(shown.changes().size(), shown.readouts().size());
    MALLOY_CHECK_EQ(shown.changes()[0], std::string{"0 %"});

    // Running: ten times a second and no more, all rows from one tick.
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
            MALLOY_CHECK_EQ(shown.readouts()[0].components[0].value, run.readout().energy);
            MALLOY_CHECK_TRUE(shown.changes() == scenario::changes(start, shown.readouts()));
        }
        MALLOY_CHECK_TRUE(run.tick() - shown.tick() <= 11);
    }
    MALLOY_CHECK_TRUE(reads >= 9 && reads <= 10);

    // A choice and a pause are answered at once.
    const std::optional<scenario::Entity> third{scenario::Entity{scenario::EntityKind::Body, 3}};
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.001));
    MALLOY_CHECK_FALSE(shown.selected().empty());
    run.advance(6.02, std::nullopt);
    run.pause(6.02);
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.02));
    MALLOY_CHECK_EQ(shown.tick(), run.tick());
    // So is every single step, and a reset.
    for (int i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_TRUE(run.step());
        MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.021));
        MALLOY_CHECK_EQ(shown.tick(), run.tick());
        MALLOY_CHECK_EQ(shown.selected()[0].components[0].value,
                        run.world().particles()[3].position.x);
        MALLOY_CHECK_FALSE(shown.refresh(run, third, 6.022));
    }
    run.reset(6.03);
    MALLOY_CHECK_TRUE(shown.refresh(run, third, 6.03));
    MALLOY_CHECK_EQ(shown.tick(), std::uint64_t{0});
    MALLOY_CHECK_TRUE(shown.refresh(run, none, 6.03));
    MALLOY_CHECK_TRUE(shown.selected().empty());

    // Without a reading at tick 0 there is no change to tell.
    viewer::Shown<World> late;
    run.step();
    late.refresh(run, none, 7.0);
    MALLOY_CHECK_TRUE(late.changes().empty());

    // The last tick is shown however soon it comes after the last reading.
    loaded = scenario::load_scenario_file(scenario_dir + "/hard_sphere_gas.scn");
    viewer::Run<World> brief{std::move(loaded.scenario), scenario::make_particle3d_world,
                             viewer::Run<World>::Options{2, nullptr, false}, 0.0};
    viewer::Shown<World> last;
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
    view3d::Frame moving = orbits.frame;
    for (int i = 0; i < 5000; ++i)
    {
        moving.points[1].position.x += 1e-4;
        trails.record(moving);
    }
    viewer::WorldChoices choices;
    choices.place = viewer::Place::Space;
    choices.bounds = orbits.stage.bounds();
    choices.trails = &trails;
    const viewer::WorldPicture traced = viewer::world_picture(moving, orbits.look, choices);
    MALLOY_CHECK_EQ(traced.ribbons.size(), std::size_t{3});
    const viewer::Ribbon& trail = traced.ribbons[1];
    MALLOY_CHECK_TRUE(trail.parts.size() > 100 && trail.parts.size() <= 302);
    MALLOY_CHECK_TRUE(trail.parts.front().strength < 0.1F);
    MALLOY_CHECK_TRUE(trail.parts.back().strength > 0.85F);
    MALLOY_CHECK_TRUE(apart(trail.parts.back().at, orbits.place(moving.points[1].position)) <
                      1e-6);

    // The looks of bodies: no star among equals, a crowd of rocks, and a moon.
    view3d::Frame bodies = two_points(1);
    MALLOY_CHECK_TRUE(viewer::world_surfaces(bodies)[0] == Surface::Ocean);
    bodies.points[1].weight = 1e-4;
    bodies.points.push_back(view3d::Point{{0, 1, 0}, 1e-4, 2, view3d::Role::Mass});
    bodies.points.push_back(view3d::Point{{0, 2, 0}, 1e-7, 3, view3d::Role::Mass});
    const std::vector<Surface> looks = viewer::world_surfaces(bodies);
    MALLOY_CHECK_TRUE(looks[0] == Surface::Star && looks[1] == Surface::Ocean &&
                      looks[2] == Surface::Desert && looks[3] == Surface::Rock);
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
