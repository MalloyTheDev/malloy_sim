#include "gui.hpp"

#include <algorithm>
#include <cmath>

#include <imgui.h>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// The lab (docs/12, section 1): graphs, what theory says and the readouts beside the world,
// of the same run at the same moment. They lay out rows that the library made; no number is
// computed here. The graphs are in gui_graph.cpp.
namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

void Interface::lab(const RunView* run, Actions& actions)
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
    // A part each, and no less than it takes to read them: then all of it scrolls.
    const auto part = [room, gap](float share, float least) {
        return std::max(std::floor((room - gap) * share), px(least));
    };
    const auto below = [gap] {
        widgets::place(ImGui::GetCursorScreenPos().x, ImGui::GetItemRectMax().y + gap);
    };
    const auto& spread = run->shown->speeds();
    const float first = spread ? part(0.29F, 170.0F) : part(0.48F, 190.0F);
    const float speeds = spread ? part(0.23F, 135.0F) + gap : 0.0F;
    const float second = std::max(room - gap - first - speeds, px(210.0F));
    graph(*run, first);
    below();
    if (spread)
    {
        speed_graph(*run, *spread, speeds - gap);
        below();
    }
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    if (ImGui::BeginChild("Numbers", ImVec2(0.0F, second),
                          ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened,
                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
    {
        numbers(*run, actions);
    }
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    note_focus(Part::Lab);
    ImGui::EndChild();
}

void Interface::numbers(const RunView& run, Actions& actions)
{
    const Playback& now = *run.run;
    const Shown& shown = *run.shown;
    const malloy::scenario::Units units = now.scene().start().units;
    const bool known = !shown.answers().empty();
    const auto titled = [](const char* title, const std::string& when) {
        const float top = ImGui::GetCursorScreenPos().y;
        widgets::heading(title);
        // Beside the title where it fits, or under it.
        if (widgets::same_line_if_fits(widgets::text_width(when, widgets::small_size) + px(2.0F)))
        {
            widgets::place(ImGui::GetCursorScreenPos().x + px(2.0F), top + px(1.5F));
        }
        widgets::small_wrapped(when);
    };
    const std::string step = "at step " + grouped(shown.tick());
    titled(known ? "Known answers" : "Numbers",
           !known || now.left_alone_since() == 0
               ? step
               : step + ", with nothing changed since step " +
                     grouped(now.left_alone_since()));
    // Under the rows: a line about the run, and the buttons in as many rows as they take.
    const ImVec2 space = ImGui::GetStyle().ItemSpacing;
    const float across = ImGui::GetContentRegionAvail().x;
    float lines = 1.0F;
    float used = 0.0F;
    for (const char* name : {"Save numbers", "Copy numbers", "Copy run details"})
    {
        const float wide = widgets::button_width(name);
        const bool fits = used == 0.0F || used + space.x + wide <= across;
        lines += fits ? 0.0F : 1.0F;
        used = fits && used > 0.0F ? used + space.x + wide : wide;
    }
    const float foot = lines * (ImGui::GetFrameHeight() + space.y) +
                       widgets::line_height(widgets::small_size) + 2.0F * space.y;
    if (ImGui::BeginChild("number rows",
                          ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - foot,
                                                px(60.0F))),
                          ImGuiChildFlags_NavFlattened))
    {
        if (known)
        {
            ImGui::PushID("known");
            widgets::answer_rows(shown.answers(), units);
            ImGui::PopID();
            widgets::group_gap();
            widgets::heading("All numbers");
        }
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
    if (widgets::button("Save numbers"))
    {
        actions.save_as = SaveAs{file_stem(run) + ".csv", SaveKind::Numbers};
        actions.pause = true;
    }
    widgets::tip("Every number of the graphs at every step that they hold, as a table (CSV) for a "
                 "spreadsheet or a program");
    widgets::same_line_if_fits(widgets::button_width("Copy numbers"));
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
} // namespace viewer
