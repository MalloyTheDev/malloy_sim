#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include <imgui.h>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"
#include "plot.hpp"

// Build (docs/11, section 7.6): the same running scene with its tools at the left, the list
// of its things over the numbers of one of them at the right, and a tall timeline.
namespace viewer
{
namespace run_layer = malloy::scenario;
using malloy::scene::no_id;
using widgets::px;

void Interface::rail(const RunView& run)
{
    const Rect& r = layout_.rail;
    begin_region("Tools", r, Ground{});
    const float side = px(widgets::bar_button);
    const float pad = std::round((r.w - side) * 0.5F);
    const float step = std::floor((r.h - 2.0F * pad - side) / 4.0F);
    float y = r.y + pad;
    for (const Tool tool : {Tool::Select, Tool::Move, Tool::Turn, Tool::Throw, Tool::Size})
    {
        widgets::place(r.x + pad, y);
        if (tool == Tool::Select)
        {
            focus_requested(Part::Rail);
        }
        tool_button(tool, &run);
        y += step;
    }
    note_focus(Part::Rail);
    ImGui::EndChild();
}

void Interface::build_column(const RunView& run, Actions& actions)
{
    const auto edge = [](const Rect& r, bool above) {
        ImDrawList& list = *ImGui::GetWindowDrawList();
        list.AddRectFilled(ImVec2(r.x, r.y), ImVec2(r.x + 1.0F, r.y + r.h),
                           widgets::color(palette::line));
        if (above)
        {
            list.AddRectFilled(ImVec2(r.x, r.y), ImVec2(r.x + r.w, r.y + 1.0F),
                               widgets::color(palette::line));
        }
    };
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    ground.pad = 14.0F;
    begin_region("Things list", layout_.list, ground);
    edge(layout_.list, false);
    focus_requested(Part::List);
    widgets::heading("In this scene");
    things(run, true);
    note_focus(Part::List);
    ImGui::EndChild();

    begin_region(selection_ != no_id ? "Thing numbers" : "Scene numbers", layout_.right, ground);
    edge(layout_.right, true);
    focus_requested(Part::Right);
    if (selection_ != no_id)
    {
        thing(run, actions);
    }
    else
    {
        whole_scene(run, actions);
    }
    note_focus(Part::Right);
    ImGui::EndChild();
}

// With nothing selected: what counts for everything here.
void Interface::whole_scene(const RunView& run, Actions& actions)
{
    widgets::heading("The whole scene");
    widgets::small_wrapped("Click a thing, here or in the world, for its own numbers.");
    widgets::divider();
    if (ImGui::BeginChild("rows", ImVec2(0.0F, 0.0F), ImGuiChildFlags_NavFlattened))
    {
        if (changes_of(*run.run, no_id, 8, actions))
        {
            widgets::divider();
        }
        ImGui::Spacing();
        live_settings(run, actions);
    }
    ImGui::EndChild();
}

bool Interface::changes_of(const Playback& now, Id of, std::size_t most, Actions& actions)
{
    const std::vector<malloy::scene::TimedChange>& all = now.scene().changes();
    // One for each time, as it stood when the hand left it. The last ones are the ones that
    // somebody looks for.
    struct Row
    {
        std::uint64_t tick{0};
        std::size_t last{0};
        std::vector<Id> things; // that it is about
    };
    std::vector<Row> rows;
    std::uint64_t group = 0;
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        if (of != no_id && malloy::scene::subject(all[i].change) != of)
        {
            continue;
        }
        if (rows.empty() || all[i].group != group)
        {
            rows.push_back({all[i].tick, i, {}});
        }
        rows.back().last = i;
        std::vector<Id>& things = rows.back().things;
        const Id subject = malloy::scene::subject(all[i].change);
        if (std::find(things.begin(), things.end(), subject) == things.end())
        {
            things.push_back(subject);
        }
        group = all[i].group;
    }
    if (rows.empty())
    {
        return false;
    }
    ImGui::Spacing();
    widgets::heading("What you changed (" + grouped(rows.size()) + ")");
    const std::size_t from = rows.size() > most ? rows.size() - most : 0;
    if (from > 0)
    {
        widgets::small(grouped(from) + " earlier ones are not listed");
    }
    for (std::size_t i = from; i < rows.size(); ++i)
    {
        std::string words = now.scene().describe(all[rows[i].last].change);
        const std::string who = of != no_id ? now.scene().label(of) + ": " : std::string{};
        if (!who.empty() && words.starts_with(who))
        {
            words = sentence(words.substr(who.size())); // whose it is stands over all of them
        }
        if (rows[i].things.size() > 1)
        {
            words += " and " + grouped(rows[i].things.size() - 1) + " more";
        }
        const std::string id = "change " + std::to_string(i);
        if (widgets::change_row(id.c_str(), words, "step " + grouped(rows[i].tick)))
        {
            actions.go_to = rows[i].tick;
        }
    }
    return true;
}

// The line of time with its marks: what was changed stands over it, and how far the run has
// been worked out on it.
void Interface::track(const Playback& now, const Marks& marks, bool lit)
{
    const Rect& all = layout_.track;
    const Rect& r = layout_.timeline;
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(ImVec2(all.x, all.y), ImVec2(all.x + all.w, all.y + 1.0F),
                       widgets::color(palette::line));
    const float top = all.y + px(42.0F);
    const float bottom = top + px(8.0F);
    const float flags = top - px(10.0F);
    if (!layout_.narrow)
    {
        widgets::words_at(px(14.0F), flags - px(2.0F), "What you changed", widgets::tiny_size,
                          palette::secondary);
        widgets::words_at(px(14.0F), (top + bottom) * 0.5F, "Worked out", widgets::tiny_size,
                          palette::secondary);
    }
    const auto x_of = [&](double part) {
        return r.x + static_cast<float>(std::clamp(part, 0.0, 1.0)) * r.w;
    };
    const double end = static_cast<double>(std::max<std::uint64_t>(timeline_end_, 1));
    const auto bar = [&](double part, const Rgb& c) {
        list.AddRectFilled(ImVec2(r.x, top), ImVec2(x_of(part), bottom), widgets::color(c),
                           px(3.0F));
    };
    bar(1.0, palette::line);
    bar(static_cast<double>(now.scene().reached()) / end, palette::reached);
    const double here = static_cast<double>(now.tick()) / end;
    bar(here, palette::focus);

    // Where the run is, with the time of it. The number of a mark makes way for that.
    const bool clock = !now.clock_text().empty();
    const std::string time = clock ? now.clock_text()
                                   : steady_time(now.time(), now.dt()) + ' ' +
                                         now.unit(run_layer::dimension::time);
    const float knob = x_of(here);
    const float time_wide =
        widgets::text_width(time, widgets::small_size, Weight::SemiBold) + 2.0F * px(7.0F);
    const float time_at = std::clamp(knob - time_wide * 0.5F, all.x + px(2.0F),
                                     std::max(all.x + all.w - time_wide - px(2.0F), all.x));

    // Marks at round times, in what such a time is counted in.
    const double last = now.time_at(timeline_end_);
    const run_layer::ClockUnit unit = clock ? run_layer::clock_unit(last) : run_layer::ClockUnit{};
    const std::string name = clock ? unit.name : now.unit(run_layer::dimension::time);
    const AxisRange range{0.0, last / unit.length};
    if (std::isfinite(range.high) && range.high > 0.0)
    {
        for (const double mark :
             axis_marks(range, std::clamp(static_cast<int>(r.w / px(90.0F)), 2, 12)))
        {
            const float x = x_of(range.fraction(mark));
            list.AddLine(ImVec2(x, all.y + px(22.0F)), ImVec2(x, top), widgets::color(palette::line),
                         px(1.0F));
            const std::string words = run_layer::format_number(mark) + ' ' + name;
            const float wide = widgets::text_width(words, widgets::tiny_size);
            const float left = std::clamp(x - wide * 0.5F, all.x + px(4.0F),
                                          std::max(all.x + all.w - wide - px(4.0F), all.x));
            if (left + wide + px(4.0F) < time_at || left > time_at + time_wide + px(4.0F))
            {
                widgets::words_at(left, all.y + px(13.0F), words, widgets::tiny_size,
                                  palette::secondary);
            }
        }
    }
    for (const Marks::Mark& mark : marks.all)
    {
        const float x = r.x + mark.x;
        const float half = px(5.0F);
        const float high = flags - px(6.0F);
        const std::array<ImVec2, 5> points{
            ImVec2(x - half, high), ImVec2(x + half, high), ImVec2(x + half, top - px(6.0F)),
            ImVec2(x, top), ImVec2(x - half, top - px(6.0F))};
        list.AddConvexPolyFilled(points.data(), static_cast<int>(points.size()),
                                 widgets::color(palette::warning));
    }

    list.AddLine(ImVec2(knob, all.y + px(20.0F)), ImVec2(knob, bottom + px(7.0F)),
                 widgets::color(palette::text), px(lit ? 3.0F : 2.0F));
    list.AddRectFilled(ImVec2(time_at, all.y + px(3.0F)),
                       ImVec2(time_at + time_wide, all.y + px(23.0F)),
                       widgets::color(palette::text), px(5.0F));
    widgets::words_at(time_at + px(7.0F), all.y + px(13.0F), time, widgets::small_size,
                      palette::panel, Weight::SemiBold);
}
} // namespace viewer
