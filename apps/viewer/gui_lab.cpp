#include "gui.hpp"

#include <algorithm>
#include <cmath>

#include <imgui.h>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"
#include "plot.hpp"

// The lab (docs/12, section 1): a graph and the readouts beside the world, of the same
// run at the same moment. They lay out rows that the run layer made; no number is
// computed here.
namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

void Interface::lab(const RunView* run)
{
    const Rect& r = layout_.lab;
    if (r.empty())
    {
        return;
    }
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    ground.pad = 8.0F;
    ground.scrolls = true;
    begin_region("Lab", r, ground);
    const float gap = px(8.0F);
    const float room = ImGui::GetContentRegionAvail().y;
    // Half each, and no less than it takes to read them: then all of it scrolls.
    const float first = std::max(std::floor((room - gap) * 0.48F), px(190.0F));
    const float second = std::max(room - gap - first, px(210.0F));
    graph(*run, first);
    widgets::place(ImGui::GetCursorScreenPos().x,
                   ImGui::GetItemRectMax().y + gap);
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    if (ImGui::BeginChild("Numbers", ImVec2(0.0F, second),
                          ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened,
                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
    {
        numbers(*run);
    }
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    note_focus(Part::Lab);
    ImGui::EndChild();
}

void Interface::numbers(const RunView& run)
{
    const Playback& now = *run.run;
    const Shown& shown = *run.shown;
    const malloy::scenario::Units units = now.scene().start().units;
    const ImVec2 at = ImGui::GetCursorScreenPos();
    widgets::heading("Numbers");
    ImGui::SameLine(0.0F, px(10.0F));
    widgets::place(ImGui::GetCursorScreenPos().x, at.y + px(1.5F));
    widgets::small("at step " + grouped(shown.tick()));
    const float foot = ImGui::GetFrameHeight() + widgets::line_height(widgets::small_size) +
                       3.0F * ImGui::GetStyle().ItemSpacing.y;
    if (ImGui::BeginChild("number rows",
                          ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - foot,
                                                px(60.0F))),
                          ImGuiChildFlags_NavFlattened))
    {
        widgets::readout_rows(shown.readouts(), shown.changes(), units);
        if (!shown.walls().empty())
        {
            widgets::group_gap();
            widgets::heading("Impulse from each wall since the start");
            ImGui::PushID("walls");
            widgets::readout_rows(shown.walls(), {}, units);
            ImGui::PopID();
        }
    }
    ImGui::EndChild();
    widgets::divider();

    // What it takes to judge the numbers, always beside them.
    std::string about = "Step size " + run_layer::format_number(now.dt()) + ' ' +
                        now.unit(run_layer::dimension::time);
    if (now.type() == run_layer::ScenarioType::Particles3D) // the only one that draws numbers
    {
        about += ", seed " + run_layer::seed_text(*run.scenario);
    }
    about += units == malloy::scenario::Units::None
                 ? ", no units: L, M, T and Q are this world's own"
                 : ", SI units";
    if (now.edits() > 0)
    {
        about += ", changed by hand " +
                 (now.edits() == 1 ? std::string{"once"} : grouped(now.edits()) + " times");
    }
    widgets::small(widgets::elided(about, ImGui::GetContentRegionAvail().x, widgets::small_size));
    widgets::tip(about.c_str());
    if (widgets::button("Copy numbers"))
    {
        std::string copied = "Step " + std::to_string(shown.tick()) + '\n' +
                             run_layer::copy_text(shown.readouts(), units);
        if (!shown.walls().empty())
        {
            copied += run_layer::copy_text(shown.walls(), units);
        }
        ImGui::SetClipboardText(copied.c_str());
    }
    widgets::tip("All of them, in full");
    widgets::same_line_if_fits(widgets::button_width("Copy run details"));
    if (widgets::button("Copy run details"))
    {
        const std::size_t edits = now.edits();
        ImGui::SetClipboardText((run_layer::run_details(*run.scenario, *run.file,
                                                        run_layer::file_name(run.path),
                                                        now.tick()) +
                                 "Changed by hand: " +
                                 (edits == 0   ? "nothing"
                                  : edits == 1 ? "once"
                                               : std::to_string(edits) + " times") +
                                 '\n' + now.changes_text())
                                    .c_str());
    }
    widgets::tip("What it takes to get to this state again");
}

void Interface::graph(const RunView& run, float height)
{
    const Playback& now = *run.run;
    const run_layer::History& history = now.history();
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    const bool visible = ImGui::BeginChild(
        "Graph", ImVec2(0.0F, height), ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened,
        ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    focus_requested(Part::Lab);
    if (visible && !history.channels().empty())
    {
        graph_of(now, history);
    }
    ImGui::EndChild();
}

void Interface::graph_of(const Playback& now, const run_layer::History& history)
{
    const std::vector<run_layer::History::Channel>& channels = history.channels();
    const std::vector<double>& times = history.times();
    auto shown = std::find_if(channels.begin(), channels.end(),
                              [this](const auto& c) { return c.label == plotted_; });
    if (shown == channels.end())
    {
        shown = channels.begin(); // the energy, or what the last scene showed
    }
    ImGui::SetNextItemWidth(std::min(px(360.0F), ImGui::GetContentRegionAvail().x));
    if (ImGui::BeginCombo("##quantity", shown->label.c_str(), ImGuiComboFlags_HeightLarge))
    {
        for (const auto& c : channels)
        {
            if (ImGui::Selectable(c.label.c_str(), c.label == shown->label))
            {
                plotted_ = c.label;
            }
        }
        ImGui::EndCombo();
    }
    const std::vector<double>& values = shown->values;
    const std::string unit = now.unit(shown->dimension);
    const auto value_text = [&](std::size_t i) {
        return std::isfinite(values[i])
                   ? run_layer::format_number(values[i]) + (unit == "dimensionless" ? "" : ' ' + unit)
                   : std::string{"no value"};
    };
    // The unit over its axis, and the newest value at the other end.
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
    const std::string latest =
        value_text(here) + " at step " + grouped(ticks[here]);
    const float latest_width = ImGui::CalcTextSize(latest.c_str()).x;
    if (unit != "dimensionless" &&
        ImGui::CalcTextSize(unit.c_str()).x + px(16.0F) + latest_width <= end - above.x)
    {
        widgets::text(unit, palette::secondary);
    }
    widgets::place(std::max(end - latest_width, above.x), above.y);
    widgets::text(latest, palette::secondary);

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
    const AxisRange across = axis_range(times);
    const AxisRange up = axis_range(values);
    const std::string time_label =
        "Time (" + now.unit(run_layer::dimension::time) + ")";

    const ImU32 quiet = widgets::color(palette::secondary);
    const ImU32 edge = widgets::color(palette::edge);
    const float top = corner.y + px(2.0F);
    const float bottom = corner.y + size.y - line - px(4.0F);
    // Two marks at least where five would fit close together (plot.hpp).
    const float tall = bottom - top;
    const std::vector<double> up_marks = axis_marks(
        up, tall >= 5.0F * line ? std::clamp(static_cast<int>(tall / (line * 2.0F)), 5, 8) : 2);
    float gutter = px(20.0F);
    for (const double m : up_marks)
    {
        gutter = std::max(gutter, ImGui::CalcTextSize(run_layer::format_number(m).c_str()).x);
    }
    const float left = corner.x + gutter + px(8.0F);
    const float right = corner.x + size.x - px(12.0F);
    if (right <= left || bottom <= top)
    {
        return;
    }
    const auto x_of = [&](double t) {
        return left + static_cast<float>(across.fraction(t)) * (right - left);
    };
    const auto y_of = [&](double v) {
        return bottom - static_cast<float>(up.fraction(v)) * (bottom - top);
    };
    for (const double m : up_marks)
    {
        const std::string number = run_layer::format_number(m);
        const float y = y_of(m);
        list.AddLine(ImVec2(left, y), ImVec2(right, y), widgets::color(palette::line));
        list.AddText(ImVec2(left - px(6.0F) - ImGui::CalcTextSize(number.c_str()).x,
                            y - line * 0.5F),
                     quiet, number.c_str());
    }
    // The name of the axis ends the line of its numbers, which make way for it.
    const float name_at = right - ImGui::CalcTextSize(time_label.c_str()).x;
    list.AddText(ImVec2(name_at, bottom + px(3.0F)), quiet, time_label.c_str());
    for (const double m :
         axis_marks(across, std::clamp(static_cast<int>((right - left) / px(110.0F)), 2, 12)))
    {
        const std::string number = run_layer::format_number(m);
        const float x = x_of(m);
        list.AddLine(ImVec2(x, top), ImVec2(x, bottom), widgets::color(palette::line));
        const float width = ImGui::CalcTextSize(number.c_str()).x;
        const float from = std::max(x - width * 0.5F, left);
        if (from + width + px(12.0F) <= name_at)
        {
            list.AddText(ImVec2(from, bottom + px(3.0F)), quiet, number.c_str());
        }
    }
    list.AddRect(ImVec2(left, top), ImVec2(right, bottom), widgets::color(palette::line));

    // Where something was changed by hand, which the line may jump at.
    const auto& changes = now.scene().changes();
    for (std::size_t i = 0; i < changes.size(); ++i)
    {
        const double at = now.time_at(changes[i].tick);
        if ((i == 0 || changes[i].group != changes[i - 1].group) && at <= across.high)
        {
            const float x = x_of(at);
            list.AddLine(ImVec2(x, top), ImVec2(x, bottom), widgets::color(palette::warning, 0.6F),
                         px(1.0F));
            list.AddTriangleFilled(ImVec2(x - px(4.0F), top), ImVec2(x + px(4.0F), top),
                                   ImVec2(x, top + px(6.0F)), widgets::color(palette::warning));
        }
    }
    const ImU32 ink = widgets::color(palette::focus);
    std::vector<ImVec2> points;
    for (const Piece& piece : line_pieces(values))
    {
        points.clear();
        for (std::size_t i = piece.first; i < piece.last; ++i)
        {
            points.emplace_back(x_of(times[i]), y_of(values[i]));
        }
        if (points.size() == 1)
        {
            list.AddCircleFilled(points[0], px(2.5F), ink);
            continue;
        }
        list.AddPolyline(points.data(), static_cast<int>(points.size()), ink,
                         ImDrawFlags_None, px(1.5F));
    }

    if (std::isfinite(values[here])) // where the run is now
    {
        list.AddCircleFilled(ImVec2(x_of(times[here]), y_of(values[here])), px(4.0F), ink);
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
        const auto found = plot_tick_ ? std::lower_bound(ticks.begin(), ticks.end(), *plot_tick_)
                                      : ticks.end();
        const std::size_t newest = ticks.size() - 1;
        std::size_t i =
            found == ticks.end() ? newest : static_cast<std::size_t>(found - ticks.begin());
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
    else if (hovered && mouse.x >= left && mouse.x <= right)
    {
        const double t =
            across.low + (across.high - across.low) * ((mouse.x - left) / (right - left));
        told = nearest_sample(times, t);
    }
    if (told)
    {
        const float x = x_of(times[*told]);
        list.AddLine(ImVec2(x, top), ImVec2(x, bottom), edge);
        const std::string words = "Step " + grouped(ticks[*told]) + ", time " +
                                  run_layer::format_number(times[*told]) + ": " +
                                  value_text(*told);
        const widgets::Sized readable(widgets::text_size);
        if (by_keys)
        {
            // Beside the sample, and inside the window however far right it is.
            const float width =
                ImGui::CalcTextSize(words.c_str()).x + 2.0F * ImGui::GetStyle().WindowPadding.x;
            const float most = ImGui::GetIO().DisplaySize.x - width;
            ImGui::SetNextWindowPos(
                ImVec2(std::max(std::min(x + px(8.0F), most), 0.0F), top), ImGuiCond_Always);
        }
        ImGui::SetTooltip("%s", words.c_str());
    }
}
} // namespace viewer
