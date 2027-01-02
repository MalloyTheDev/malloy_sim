#include "gui.hpp"

#include <algorithm>
#include <cmath>

#include <imgui.h>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"
#include "plot.hpp"

// The graphs of the lab (docs/11, section 6.6): what was recorded of one quantity, with what
// theory says it must be, and how many balls of a gas have each speed.
namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;
using widgets::px;

namespace
{
using Channel = run_layer::History::Channel;

bool begin_card(const char* id, float height)
{
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    const bool visible = ImGui::BeginChild(
        id, ImVec2(0.0F, height), ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened,
        ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    return visible;
}

// Where the lines of one graph go: the two axes and the pixels that they cover.
struct Field
{
    AxisRange across;
    AxisRange up;
    float left;
    float right;
    float top;
    float bottom;

    float x(double value) const
    {
        return left + static_cast<float>(across.fraction(value)) * (right - left);
    }
    float y(double value) const
    {
        return bottom - static_cast<float>(up.fraction(value)) * (bottom - top);
    }
    float tall() const { return bottom - top; }
};

// Two marks at least where five would fit close together (plot.hpp).
std::vector<double> height_marks(const AxisRange& up, float tall)
{
    const float line = ImGui::GetTextLineHeight();
    return axis_marks(
        up, tall >= 5.0F * line ? std::clamp(static_cast<int>(tall / (line * 2.0F)), 5, 8) : 2);
}

float widest(const std::vector<double>& marks, float least, int digits = 6)
{
    for (const double m : marks)
    {
        least = std::max(least, ImGui::CalcTextSize(run_layer::format_number(m, digits).c_str()).x);
    }
    return least;
}

void draw_heights(ImDrawList& list, const Field& f, const std::vector<double>& marks,
                  int digits = 6)
{
    const float line = ImGui::GetTextLineHeight();
    for (const double m : marks)
    {
        const std::string number = run_layer::format_number(m, digits);
        const float y = f.y(m);
        list.AddLine(ImVec2(f.left, y), ImVec2(f.right, y), widgets::color(palette::line));
        list.AddText(ImVec2(f.left - px(6.0F) - ImGui::CalcTextSize(number.c_str()).x,
                            y - line * 0.5F),
                     widgets::color(palette::secondary), number.c_str());
    }
}

// The marks below, from `top` down. The name of the axis ends the line of its numbers,
// which make way for it.
void draw_widths(ImDrawList& list, const Field& f, float top, const std::string& name)
{
    const ImU32 quiet = widgets::color(palette::secondary);
    const float under = f.bottom + px(3.0F);
    const float name_at = f.right - ImGui::CalcTextSize(name.c_str()).x;
    list.AddText(ImVec2(name_at, under), quiet, name.c_str());
    const int most = std::clamp(static_cast<int>((f.right - f.left) / px(110.0F)), 2, 12);
    for (const double m : axis_marks(f.across, most))
    {
        const std::string number = run_layer::format_number(m);
        const float x = f.x(m);
        list.AddLine(ImVec2(x, top), ImVec2(x, f.bottom), widgets::color(palette::line));
        const float width = ImGui::CalcTextSize(number.c_str()).x;
        const float from = std::max(x - width * 0.5F, f.left);
        if (from + width + px(12.0F) <= name_at)
        {
            list.AddText(ImVec2(from, under), quiet, number.c_str());
        }
    }
}

void draw_line(ImDrawList& list, const Field& f, const std::vector<double>& times,
               const std::vector<double>& values, const Rgb& c, bool dashed = false)
{
    std::vector<ImVec2> points;
    for (const Piece& piece : line_pieces(values))
    {
        points.clear();
        for (std::size_t i = piece.first; i < piece.last; ++i)
        {
            points.emplace_back(f.x(times[i]), f.y(values[i]));
        }
        if (points.size() == 1)
        {
            list.AddCircleFilled(points[0], px(dashed ? 1.5F : 2.5F), widgets::color(c));
        }
        else if (dashed)
        {
            widgets::dashed_line(list, points, c);
        }
        else
        {
            list.AddPolyline(points.data(), static_cast<int>(points.size()), widgets::color(c),
                             ImDrawFlags_None, px(1.5F));
        }
    }
}

// Words with a piece of their line before them, ending at `right`. Returns where they begin.
float line_name(float right, float y, const std::string& words, const Rgb& c, bool dashed)
{
    const float from = right - ImGui::CalcTextSize(words.c_str()).x;
    widgets::place(from, y);
    widgets::text(words, palette::secondary);
    const float middle = y + ImGui::GetTextLineHeight() * 0.5F;
    const ImVec2 ends[] = {ImVec2(from - px(28.0F), middle), ImVec2(from - px(6.0F), middle)};
    ImDrawList& list = *ImGui::GetWindowDrawList();
    if (dashed)
    {
        widgets::dashed_line(list, ends, c);
    }
    else
    {
        list.AddLine(ends[0], ends[1], widgets::color(c), px(1.5F));
    }
    return ends[0].x;
}

const Channel* named(const std::vector<Channel>& channels, const std::string& label)
{
    const auto found = std::find_if(channels.begin(), channels.end(),
                                    [&label](const Channel& c) { return c.label == label; });
    return found == channels.end() ? nullptr : &*found;
}
} // namespace

void Interface::graph(const RunView& run, float height)
{
    const run_layer::History& history = run.run->history();
    const bool visible = begin_card("Graph", height);
    focus_requested(Part::Lab);
    if (visible && !history.channels().empty())
    {
        graph_of(run, history);
    }
    ImGui::EndChild();
}

void Interface::graph_of(const RunView& run, const run_layer::History& history)
{
    const Playback& now = *run.run;
    const std::vector<scene::Answer>& answers = run.shown->answers();
    const std::vector<Channel>& channels = history.channels();
    const std::vector<double>& times = history.times();
    const Channel* shown = named(channels, plotted_);
    if (shown == nullptr)
    {
        // What theory has most to say about: an answer that is no readout as well. Otherwise
        // the energy.
        const auto& rows = run.shown->readouts();
        const auto own = std::find_if(answers.begin(), answers.end(), [&rows](const auto& a) {
            return std::none_of(rows.begin(), rows.end(), [&a](const auto& row) {
                return a.channel.starts_with(row.label);
            });
        });
        shown = own == answers.end() ? nullptr : named(channels, own->channel);
        shown = shown == nullptr ? &channels.front() : shown;
    }
    const auto answer = std::find_if(answers.begin(), answers.end(), [shown](const auto& a) {
        return a.channel == shown->label;
    });
    const bool found = answer != answers.end();
    const Channel* const known = named(channels, scene::known_channel(shown->label));
    const Channel* apart = named(channels, scene::apart_channel(shown->label));
    ImGui::SetNextItemWidth(std::min(px(360.0F), ImGui::GetContentRegionAvail().x));
    if (ImGui::BeginCombo("##quantity", scene::channel_name(shown->label, now.scene()).c_str(),
                           ImGuiComboFlags_HeightLarge))
    {
        for (const Channel& c : channels)
        {
            if (!scene::beside_another(c.label) &&
                ImGui::Selectable(
                    (scene::channel_name(c.label, now.scene()) + "###" + c.label).c_str(),
                    &c == shown))
            {
                plotted_ = c.label;
            }
        }
        ImGui::EndCombo();
    }
    const std::vector<double>& values = shown->values;
    const std::string unit = now.unit(shown->dimension);
    const auto with_unit = [&unit](double value, int digits = 6) {
        return run_layer::format_number(value, digits) +
               (unit == "dimensionless" ? "" : ' ' + unit);
    };
    const auto value_text = [&](const std::vector<double>& of, std::size_t i) {
        return std::isfinite(of[i]) ? with_unit(of[i]) : std::string{"no value"};
    };
    // The unit over its axis, and what the lines are at the other end.
    const widgets::Sized sized(widgets::small_size);
    const ImVec2 above = ImGui::GetCursorScreenPos();
    const float end = above.x + ImGui::GetContentRegionAvail().x;
    // The sample of this moment, or the last one before it, whose step it names.
    const std::vector<std::uint64_t>& ticks = history.ticks();
    const std::size_t here = static_cast<std::size_t>(
        std::max<std::ptrdiff_t>(std::upper_bound(ticks.begin(), ticks.end(), now.tick()) -
                                     ticks.begin(),
                                 1) -
        1);
    const std::string latest = value_text(values, here) + " at step " + grouped(ticks[here]);
    float free = end; // where what stands at the right begins
    if (known != nullptr && std::isfinite(known->values[here]))
    {
        std::string words = (found && answer->at_most ? "No more than " : "Known: ") +
                            value_text(known->values, here);
        const std::string more =
            !found || !(answer->chance > 0.0) ? ""
            : answer->too_early() ? ", too early to compare"
                                  : ", give or take " + run_layer::format_number(answer->chance, 2);
        if (ImGui::CalcTextSize((words + more).c_str()).x + px(28.0F) <= end - above.x)
        {
            words += more;
        }
        const float both = ImGui::CalcTextSize((words + latest).c_str()).x + px(80.0F);
        if (both <= end - above.x)
        {
            free = line_name(end, above.y, words, palette::known, true) - px(16.0F);
        }
        else // one under the other
        {
            line_name(std::min(end, above.x + px(28.0F) + ImGui::CalcTextSize(words.c_str()).x),
                   above.y + ImGui::GetTextLineHeight() + px(3.0F), words, palette::known, true);
        }
        free = line_name(std::max(free, above.x), above.y, latest, palette::focus, false);
        widgets::place(above.x, both <= end - above.x
                                    ? above.y
                                    : above.y + ImGui::GetTextLineHeight() + px(3.0F));
        ImGui::Dummy(ImVec2(1.0F, ImGui::GetTextLineHeight()));
    }
    else
    {
        free = std::max(end - ImGui::CalcTextSize(latest.c_str()).x, above.x);
        widgets::place(free, above.y);
        widgets::text(latest, palette::secondary);
    }
    if (unit != "dimensionless" &&
        above.x + ImGui::CalcTextSize(unit.c_str()).x + px(16.0F) <= free)
    {
        const ImVec2 after = ImGui::GetCursorScreenPos();
        widgets::place(above.x, above.y);
        widgets::text(unit, palette::secondary);
        widgets::place(after.x, after.y);
    }

    // The graph takes what is left, and no less than it needs to be read.
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(room.x, px(160.0F)), std::max(room.y, px(70.0F)));
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("graph", size, ImGuiButtonFlags_EnableNav);
    const bool hovered = ImGui::IsItemHovered();
    const bool focused = widgets::focused_item_owns(
        {ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_Home, ImGuiKey_End});
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float line = ImGui::GetTextLineHeight();
    const std::string time_label = "Time (" + now.unit(run_layer::dimension::time) + ")";

    std::vector<double> both = values;
    if (known != nullptr)
    {
        both.insert(both.end(), known->values.begin(), known->values.end());
    }
    Field f{axis_range(times), axis_range(both, found ? answer->size : 0.0),
            0.0F, 0.0F, corner.y + px(2.0F), 0.0F};
    f.bottom = corner.y + size.y - line - px(4.0F);
    // How far apart the two are has a graph of its own below, where that is high enough.
    Field low = f;
    if (f.tall() < px(150.0F) || known == nullptr)
    {
        apart = nullptr;
    }
    const double most = apart != nullptr ? scene::farthest(apart->values) : 0.0;
    const bool rounding = most == 0.0;
    if (apart != nullptr)
    {
        low.top = f.bottom - std::floor(rounding ? 0.0F : f.tall() * 0.24F);
        f.bottom = low.top - line - px(8.0F);
        low.up = axis_range(apart->values);
    }
    const std::vector<double> up_marks = height_marks(f.up, f.tall());
    const std::vector<double> low_marks =
        apart != nullptr && !rounding ? axis_marks(low.up, 2) : std::vector<double>{};
    constexpr int few = 2; // digits: they are far from the last one of the value itself
    f.left = low.left = corner.x + widest(low_marks, widest(up_marks, px(20.0F)), few) + px(8.0F);
    f.right = low.right = corner.x + size.x - px(12.0F);
    if (f.right <= f.left || f.tall() <= 0.0F)
    {
        return;
    }
    draw_heights(list, f, up_marks);
    const auto frame = [&list](const Field& of) {
        list.AddRect(ImVec2(of.left, of.top), ImVec2(of.right, of.bottom),
                     widgets::color(palette::line));
    };
    draw_widths(list, apart != nullptr ? low : f, f.top, time_label);
    frame(f);
    const float lowest = apart != nullptr ? low.bottom : f.bottom;
    if (apart != nullptr)
    {
        const std::string words =
            rounding ? "Apart by no more than rounding"
                          : "How far apart: never more than " + with_unit(most, 2);
        const ImVec2 at(f.left, f.bottom + px(3.0F));
        // Over the marks of the time, which go through to the lower graph.
        list.AddRectFilled(at, ImVec2(at.x + ImGui::CalcTextSize(words.c_str()).x + px(6.0F),
                                      at.y + line),
                           widgets::color(palette::panel));
        widgets::place(at.x, at.y);
        widgets::text(words);
        if (!rounding)
        {
            draw_heights(list, low, low_marks, few);
            frame(low);
            draw_line(list, low, times, apart->values, palette::warning);
        }
    }

    // Where something was changed by hand, which the line may jump at.
    const auto& changes = now.scene().changes();
    for (std::size_t i = 0; i < changes.size(); ++i)
    {
        const double at = now.time_at(changes[i].tick);
        if ((i == 0 || changes[i].group != changes[i - 1].group) && at <= f.across.high)
        {
            const float x = f.x(at);
            list.AddLine(ImVec2(x, f.top), ImVec2(x, lowest),
                         widgets::color(palette::warning, 0.6F), px(1.0F));
            list.AddTriangleFilled(ImVec2(x - px(4.0F), f.top), ImVec2(x + px(4.0F), f.top),
                                   ImVec2(x, f.top + px(6.0F)), widgets::color(palette::warning));
        }
    }
    draw_line(list, f, times, values, palette::focus);
    if (known != nullptr)
    {
        draw_line(list, f, times, known->values, palette::known, true);
    }
    if (std::isfinite(values[here])) // where the run is now
    {
        list.AddCircleFilled(ImVec2(f.x(times[here]), f.y(values[here])), px(4.0F),
                             widgets::color(palette::focus));
    }

    // One sample in words: the nearest to the pointer, or the one the arrow
    // keys are on, which is the latest until one of them is pressed.
    const ImVec2 mouse = ImGui::GetMousePos();
    std::optional<std::size_t> told;
    const auto pressed = [focused](ImGuiKey key) { return focused && ImGui::IsKeyPressed(key); };
    const bool back = pressed(ImGuiKey_LeftArrow);
    const bool on = pressed(ImGuiKey_RightArrow);
    const bool first = pressed(ImGuiKey_Home);
    const bool last = pressed(ImGuiKey_End);
    const bool moved = back || on || first || last;
    if (moved)
    {
        ImGui::SetNavCursorVisible(true); // a click gives the focus without showing it
    }
    const bool by_keys = moved || (focused && ImGui::GetIO().NavVisible);
    if (by_keys)
    {
        // Kept as a tick and not as a place, which thinning moves.
        const auto at = plot_tick_ ? std::lower_bound(ticks.begin(), ticks.end(), *plot_tick_)
                                      : ticks.end();
        const std::size_t newest = ticks.size() - 1;
        std::size_t i =
            at == ticks.end() ? newest : static_cast<std::size_t>(at - ticks.begin());
        if (back && i > 0)
        {
            --i;
        }
        if (on && i < newest)
        {
            ++i;
        }
        if (first)
        {
            i = 0;
        }
        if (last)
        {
            i = newest;
        }
        plot_tick_ = i == newest ? std::nullopt : std::optional<std::uint64_t>{ticks[i]};
        told = i;
    }
    else if (hovered && mouse.x >= f.left && mouse.x <= f.right)
    {
        const double t = f.across.low + (f.across.high - f.across.low) *
                                            ((mouse.x - f.left) / (f.right - f.left));
        told = nearest_sample(times, t);
    }
    if (told)
    {
        const float x = f.x(times[*told]);
        list.AddLine(ImVec2(x, f.top), ImVec2(x, lowest),
                     widgets::color(palette::edge));
        const std::string words =
            "Step " + grouped(ticks[*told]) + ", time " +
            run_layer::format_number(times[*told]) + ": " + value_text(values, *told) +
            (known != nullptr ? "\nKnown answer: " + value_text(known->values, *told) : "");
        const widgets::Sized readable(widgets::text_size);
        if (by_keys)
        {
            // Beside the sample, and inside the window however far right it is.
            const float width =
                ImGui::CalcTextSize(words.c_str()).x + 2.0F * ImGui::GetStyle().WindowPadding.x;
            const float farthest = ImGui::GetIO().DisplaySize.x - width;
            ImGui::SetNextWindowPos(
                ImVec2(std::max(std::min(x + px(8.0F), farthest), 0.0F), f.top), ImGuiCond_Always);
        }
        ImGui::SetTooltip("%s", words.c_str());
    }
}

// A bar for each speed, as high as the share of the balls that had it, and the curve that
// balls settle to when they have met often enough.
void Interface::speed_graph(const RunView& run, const scene::SpeedRecord::Spread& spread,
                            float height)
{
    if (begin_card("Speeds", height))
    {
        speeds_of(*run.run, spread);
    }
    ImGui::EndChild();
}

void Interface::speeds_of(const Playback& now, const scene::SpeedRecord::Spread& spread)
{
    const float top = ImGui::GetCursorScreenPos().y;
    const float end = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    widgets::heading("How many balls at each speed");
    const float after = ImGui::GetItemRectMax().x;
    const widgets::Sized sized(widgets::small_size);
    const std::string curve = "Settled: Maxwell and Boltzmann";
    if (after + px(50.0F) + ImGui::CalcTextSize(curve.c_str()).x <= end)
    {
        const ImVec2 next = ImGui::GetCursorScreenPos();
        line_name(end, top + px(1.5F), curve, palette::known, false);
        widgets::place(next.x, next.y);
    }
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(room.x, px(160.0F)), std::max(room.y, px(60.0F)));
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("speeds", size, ImGuiButtonFlags_EnableNav);
    const bool hovered = ImGui::IsItemHovered();
    const bool focused = widgets::focused_item_owns({ImGuiKey_LeftArrow, ImGuiKey_RightArrow});
    const std::size_t last = spread.measured.size() - 1;
    const bool back = focused && ImGui::IsKeyPressed(ImGuiKey_LeftArrow);
    const bool on = focused && ImGui::IsKeyPressed(ImGuiKey_RightArrow);
    if (back || on)
    {
        ImGui::SetNavCursorVisible(true); // a click gives the focus without showing it
        speed_bar_ = on               ? std::min(speed_bar_ + 1, last)
                     : speed_bar_ > 0 ? speed_bar_ - 1
                                      : 0;
    }
    const bool by_keys = back || on || (focused && ImGui::GetIO().NavVisible);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const auto percent = [](double share) {
        return run_layer::format_number(share * 100.0, 3) + " %";
    };
    const double fastest = spread.width * static_cast<double>(spread.measured.size());
    double most = 0.0;
    for (const double share : spread.measured)
    {
        most = std::max(most, share);
    }
    for (const double share : spread.known)
    {
        most = std::max(most, share);
    }
    Field f{{0.0, fastest}, {0.0, most * 1.05}, 0.0F, 0.0F, corner.y + px(2.0F), 0.0F};
    f.bottom = corner.y + size.y - ImGui::GetTextLineHeight() - px(4.0F);
    const std::vector<double> marks = axis_marks({0.0, f.up.high * 100.0}, 4);
    f.left = corner.x + widest(marks, px(20.0F)) + ImGui::CalcTextSize(" %").x + px(8.0F);
    f.right = corner.x + size.x - px(12.0F);
    if (f.right > f.left && f.tall() > 0.0F)
    {
        for (const double m : marks)
        {
            const std::string words = run_layer::format_number(m) + " %";
            const float y = f.y(m / 100.0);
            list.AddLine(ImVec2(f.left, y), ImVec2(f.right, y), widgets::color(palette::line));
            list.AddText(ImVec2(f.left - px(6.0F) - ImGui::CalcTextSize(words.c_str()).x,
                                y - ImGui::GetTextLineHeight() * 0.5F),
                         widgets::color(palette::secondary), words.c_str());
        }
        for (std::size_t i = 0; i < spread.measured.size(); ++i)
        {
            const double from = spread.width * static_cast<double>(i);
            list.AddRectFilled(ImVec2(f.x(from) + px(0.5F), f.y(spread.measured[i])),
                               ImVec2(f.x(from + spread.width) - px(0.5F), f.bottom),
                               widgets::color(palette::focus, 0.65F));
        }
        std::vector<ImVec2> points;
        for (std::size_t i = 0; i < spread.known.size(); ++i)
        {
            points.emplace_back(
                f.x(spread.width * static_cast<double>(i) /
                    static_cast<double>(scene::SpeedRecord::finer)),
                f.y(spread.known[i]));
        }
        list.AddPolyline(points.data(), static_cast<int>(points.size()),
                         widgets::color(palette::known), ImDrawFlags_None, px(1.5F));
        draw_widths(list, f, f.bottom - px(3.0F),
                    "Speed (" + now.unit(run_layer::dimension::velocity) + "), steps " +
                        grouped(spread.first) + " to " + grouped(spread.last));
        const float x = ImGui::GetMousePos().x;
        if (by_keys || (hovered && x >= f.left && x < f.right))
        {
            const auto i = by_keys ? speed_bar_
                                   : std::min(static_cast<std::size_t>(
                                                  (x - f.left) / (f.right - f.left) *
                                                  static_cast<float>(last + 1)),
                                              last);
            const double from = spread.width * static_cast<double>(i);
            list.AddRect(ImVec2(f.x(from), f.top), ImVec2(f.x(from + spread.width), f.bottom),
                         widgets::color(palette::edge));
            if (by_keys)
            {
                ImGui::SetNextWindowPos(ImVec2(f.x(from + spread.width) + px(8.0F), f.top),
                                        ImGuiCond_Always,
                                        ImVec2(i > last / 2 ? 1.0F : 0.0F, 0.0F));
            }
            constexpr std::size_t finer = scene::SpeedRecord::finer;
            const std::size_t middle = i * finer + finer / 2;
            const widgets::Sized readable(widgets::text_size);
            ImGui::SetTooltip(
                "Speed %s to %s: %s of the balls\nWhen settled: %s",
                run_layer::format_number(spread.width * static_cast<double>(i), 3).c_str(),
                run_layer::format_number(spread.width * static_cast<double>(i + 1), 3).c_str(),
                percent(spread.measured[i]).c_str(), percent(spread.known[middle]).c_str());
        }
    }
}
} // namespace viewer
