#include "gui.hpp"

#include <algorithm>
#include <array>

#include <imgui.h>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_widgets.hpp"
#include "palette.hpp"

// The dialogs: the scenario picker, the path field, the question before a run
// is discarded, and the help (docs/11, sections 4, 9 and 11). Whether each one
// is open is the Interface's own state; the toolkit's windows follow it, and
// give the keyboard focus back where it was when one closes.
namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

namespace
{
constexpr ImGuiWindowFlags dialog_flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove |
                                          ImGuiWindowFlags_NoResize |
                                          ImGuiWindowFlags_NoSavedSettings;

// Opens, shows or closes a modal dialog to match `open`. True when its contents
// are to be drawn, and then ImGui::EndPopup() follows. `size` is in logical
// pixels; a height of zero fits the contents.
bool begin_dialog(const char* id, bool open, ImVec2 size, float scale)
{
    if (open && !ImGui::IsPopupOpen(id))
    {
        ImGui::OpenPopup(id);
    }
    const ImVec2 window = ImGui::GetIO().DisplaySize;
    const float margin = 16.0F * scale;
    const float width = std::max(std::min(size.x * scale, window.x - margin), 1.0F);
    const float height = std::max(std::min(size.y * scale, window.y - margin), 0.0F);
    ImGui::SetNextWindowPos(ImVec2(window.x * 0.5F, window.y * 0.5F), ImGuiCond_Always,
                            ImVec2(0.5F, 0.5F));
    ImGui::SetNextWindowSize(ImVec2(width, height));
    ImGui::SetNextWindowSizeConstraints(ImVec2(1.0F, 1.0F),
                                        ImVec2(window.x, std::max(window.y - margin, 1.0F)));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, scale); // one may lie on another
    const bool shown = ImGui::BeginPopupModal(id, nullptr, dialog_flags);
    ImGui::PopStyleVar();
    if (!shown)
    {
        return false;
    }
    if (!open)
    {
        ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
        return false;
    }
    return true;
}

// The next button ends at the right edge, when there is room to push it there.
void push_right(float width)
{
    const float free = ImGui::GetContentRegionAvail().x - width;
    if (free > 0.0F)
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + free);
    }
}

// Windows' "Copy as path" puts quotes around a path, and a pasted line can
// bring spaces or a line end with it.
std::string cleaned(std::string path)
{
    constexpr const char* around = " \t\r\n\"";
    const std::size_t first = path.find_first_not_of(around);
    if (first == std::string::npos)
    {
        return {};
    }
    return path.substr(first, path.find_last_not_of(around) - first + 1);
}
} // namespace

void Interface::dialogs(const RunView* run, Actions& actions)
{
    dialog_tick_ = run != nullptr ? run->tick : 0;
    picker_dialog(actions);
    if (!picker_open_)
    {
        path_dialog();
        confirm_dialog();
    }
    help_dialog();
}

void Interface::picker_dialog(Actions& actions)
{
    if (!begin_dialog("Choose a scenario", picker_open_, ImVec2(960.0F, 620.0F), scale_))
    {
        return;
    }
    const float line = ImGui::GetFrameHeightWithSpacing();
    widgets::heading("Choose a scenario");
    ImGui::AlignTextToFramePadding();
    widgets::text("Search", palette::secondary);
    ImGui::SameLine();
    std::string search = picker_.search();
    if (ImGui::IsWindowAppearing())
    {
        ImGui::SetKeyboardFocusHere();
    }
    if (widgets::text_field("##search", "Name or description", search,
                            std::min(px(280.0F), ImGui::GetContentRegionAvail().x)))
    {
        picker_.set_search(search);
        reveal_choice_ = true;
    }
    bool show_2d = picker_.show_2d();
    widgets::same_line_if_fits(px(200.0F));
    if (widgets::checkbox("Show 2D scenarios", show_2d))
    {
        picker_.set_show_2d(show_2d);
        reveal_choice_ = true;
    }

    // The list and the details share what the error and the buttons leave.
    bool load = false;
    const float problem_height = picker_.problem() ? px(150.0F) : 0.0F;
    const float buttons = 2.0F * line;
    const float middle = std::max(
        ImGui::GetContentRegionAvail().y - buttons - problem_height, px(120.0F));
    if (!picker_.found_any())
    {
        ImGui::BeginChild("no templates", ImVec2(0.0F, middle), ImGuiChildFlags_Borders);
        widgets::wrapped("No scenario templates were found in " + picker_.directory() +
                             ". Open a scenario file instead.",
                         palette::text);
        ImGui::EndChild();
    }
    else if (picker_.rows().empty())
    {
        ImGui::BeginChild("no matches", ImVec2(0.0F, middle),
                          ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened);
        widgets::wrapped("No templates match \"" + picker_.search() + "\".", palette::text);
        if (widgets::button("Clear search"))
        {
            picker_.set_search({});
        }
        ImGui::EndChild();
    }
    else
    {
        const float width = ImGui::GetContentRegionAvail().x;
        const std::vector<Picker::Row>& rows = picker_.rows();
        widgets::ListState state{reveal_choice_};
        const widgets::ListResult picked = widgets::list_box(
            "##templates", ImVec2(width * 0.42F, middle), rows.size(), picker_.chosen_row(),
            [&rows](std::size_t r) {
                return widgets::ListItem{rows[r].text, {}, !rows[r].entry.has_value()};
            },
            state);
        reveal_choice_ = false;
        if (picked.chosen)
        {
            picker_.choose_row(*picked.chosen);
        }
        load = picked.activated;
        ImGui::SameLine();
        if (ImGui::BeginChild("details", ImVec2(0.0F, middle),
                              ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened))
        {
            picker_details();
        }
        ImGui::EndChild();
    }
    problem_area();

    const std::string refusal = picker_.refusal();
    widgets::wrapped(refusal.empty() ? " " : refusal, palette::secondary);
    if (widgets::button("Open file..."))
    {
        actions.open_file = true;
    }
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    ImGui::SameLine();
    push_right(widgets::button_width("Cancel") + spacing +
               widgets::button_width("Load scenario"));
    if (widgets::button("Cancel"))
    {
        picker_open_ = false;
    }
    ImGui::SameLine();
    load = widgets::button("Load scenario", refusal.empty(), widgets::ButtonKind::Primary) || load;
    if (load && refusal.empty() && picker_.chosen() != nullptr)
    {
        picker_.request(picker_.chosen()->path, discards());
    }

    // On top of the picker, so that closing one comes back to it.
    path_dialog();
    confirm_dialog();
    ImGui::EndPopup();
}

void Interface::picker_details()
{
    const run_layer::TemplateInfo* info = picker_.chosen();
    if (info == nullptr)
    {
        widgets::wrapped("Choose a scenario in the list to read what it shows.",
                         palette::secondary);
        return;
    }
    widgets::heading(info->file_name);
    if (!info->error.empty())
    {
        widgets::wrapped("Error", palette::error);
        widgets::wrapped(info->error, palette::text);
        return;
    }
    const auto fact = [](const char* label, const std::string& value) {
        widgets::wrapped(std::string{label} + ": " + value, palette::text);
    };
    fact("Type", run_layer::type_name(info->type));
    fact("Fixed timestep",
         run_layer::format_number(info->dt) + ' ' +
             run_layer::unit_label(run_layer::dimension::time));
    fact("Steps", std::to_string(info->steps));
    fact(run_layer::is_3d(info->type)
             ? run_layer::plural(info->type, run_layer::EntityKind::Body)
             : "Bodies",
         std::to_string(info->entities));
    fact("Seed", info->seed);
    if (!info->description.empty())
    {
        ImGui::Spacing();
        widgets::wrapped(info->description, palette::text);
    }
}

void Interface::problem_area()
{
    if (!picker_.problem())
    {
        return;
    }
    const Problem problem = *picker_.problem();
    if (ImGui::BeginChild("problem", ImVec2(0.0F, px(142.0F)),
                          ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened))
    {
        widgets::wrapped("Error: " + problem.title, palette::error);
        widgets::wrapped(problem.message, palette::text);
        if (widgets::button("Copy error"))
        {
            ImGui::SetClipboardText((problem.title + '\n' + problem.message).c_str());
        }
        if (!problem.path.empty())
        {
            widgets::same_line_if_fits(widgets::button_width("Try again"));
            if (widgets::button("Try again"))
            {
                picker_.request(problem.path, discards());
            }
        }
        widgets::same_line_if_fits(widgets::button_width("Dismiss"));
        if (widgets::button("Dismiss"))
        {
            picker_.dismiss_problem();
        }
    }
    ImGui::EndChild();
}

void Interface::path_dialog()
{
    if (!begin_dialog("Open a scenario file", path_open_, ImVec2(620.0F, 0.0F), scale_))
    {
        return;
    }
    widgets::heading("Open a scenario file");
    widgets::text("Type or paste the path of the file", palette::secondary);
    if (path_just_opened_)
    {
        ImGui::SetKeyboardFocusHere();
        path_just_opened_ = false;
    }
    bool entered = false;
    widgets::text_field("##path", "/home/me/scenario.scn", path_,
                        ImGui::GetContentRegionAvail().x, &entered);
    const std::string path = cleaned(path_);
    push_right(widgets::button_width("Cancel") + ImGui::GetStyle().ItemSpacing.x +
               widgets::button_width("Open"));
    if (widgets::button("Cancel"))
    {
        path_open_ = false;
    }
    ImGui::SameLine();
    if ((widgets::button("Open", !path.empty(), widgets::ButtonKind::Primary) || entered) &&
        !path.empty())
    {
        path_open_ = false;
        request(path);
    }
    ImGui::EndPopup();
}

void Interface::confirm_dialog()
{
    const Loaded* waiting = picker_.waiting();
    if (!begin_dialog("Discard the current run?", waiting != nullptr, ImVec2(520.0F, 0.0F),
                      scale_))
    {
        confirm_shown_ = false;
        return;
    }
    // The run can have ended since the question came up; its tick is then what is
    // left to name.
    std::string lost = discards_progress_ || !discards_settings_
                           ? "the current run at tick " + std::to_string(dialog_tick_)
                           : std::string{};
    if (discards_settings_)
    {
        lost += lost.empty() ? "the changed settings" : " and the changed settings";
    }
    widgets::wrapped("Load " + run_layer::file_name(waiting->path) + " and discard " + lost + "?",
                     palette::text);
    push_right(widgets::button_width("Load scenario") + ImGui::GetStyle().ItemSpacing.x +
               widgets::button_width("Cancel"));
    const bool load = widgets::button("Load scenario");
    ImGui::SameLine();
    if (!confirm_shown_)
    {
        // The safe answer has the focus, and says so.
        confirm_shown_ = true;
        widgets::focus_next_item();
    }
    const bool cancel = widgets::button("Cancel", true, widgets::ButtonKind::Primary);
    if (load)
    {
        picker_.confirm();
    }
    else if (cancel)
    {
        picker_.decline();
    }
    ImGui::EndPopup();
}

void Interface::help_dialog()
{
    if (!begin_dialog("Help", help_open_, ImVec2(760.0F, 640.0F), scale_))
    {
        return;
    }
    struct Key
    {
        const char* keys;
        const char* action;
    };
    constexpr std::array keys{
        Key{"Space", "Play or pause"},
        Key{"N, or Right in the 3D view", "One step, while paused"},
        Key{"R", "Reset to tick 0"},
        Key{"] and [", "Double and halve the playback speed"},
        Key{"F", "Refit the camera"},
        Key{"A", "Auto-fit on or off"},
        Key{"T", "Trails on or off (point masses and charges)"},
        Key{"Ctrl+O", "Open a file"},
        Key{"Ctrl+T", "Choose a scenario"},
        Key{"F1", "This help"},
        Key{"F6, Shift+F6", "Next and previous panel"},
        Key{"Tab, Shift+Tab", "Next and previous control"},
        Key{"Arrow keys", "Move inside a list or a plot, or between tabs"},
        Key{"Home, End", "First and last in a list or a plot"},
        Key{"Enter or Space", "Use the focused control"},
        Key{"Esc", "Close a dialog, or clear the selection"},
        Key{"Ctrl+Plus, Ctrl+Minus, Ctrl+0", "Larger, smaller and standard size"},
        Key{"Ctrl+Q", "Quit"},
    };
    constexpr std::array mouse{
        Key{"Click", "Select an object, or clear the selection"},
        Key{"Left drag", "Orbit"},
        Key{"Right drag, or Shift and left drag", "Pan"},
        Key{"Wheel", "Zoom"},
        Key{"Ctrl and arrow keys", "Orbit by 5 degrees"},
        Key{"Shift and arrow keys", "Pan"},
        Key{"Page Up, Page Down", "Zoom"},
    };
    const float footer = ImGui::GetFrameHeightWithSpacing();
    if (ImGui::BeginChild("help text",
                          ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - footer,
                                                px(80.0F)))))
    {
        const auto table = [](const char* id, const auto& entries) {
            if (ImGui::BeginTable(id, 2, ImGuiTableFlags_RowBg))
            {
                for (const Key& k : entries)
                {
                    ImGui::TableNextColumn();
                    widgets::wrapped(k.keys, palette::text);
                    ImGui::TableNextColumn();
                    widgets::wrapped(k.action, palette::secondary);
                }
                ImGui::EndTable();
            }
        };
        widgets::heading("Keys");
        table("keys", keys);
        widgets::checkbox("Single-key shortcuts (Space, N, R, ], [, F, A, T)", single_keys_);
        widgets::heading("In the 3D view");
        table("mouse", mouse);
        widgets::heading("Repeating a run");
        widgets::wrapped(
            "The same binary, platform, initial state, fixed timestep, update order and seed "
            "repeat a run. Pausing, stepping and changing playback speed do not change the "
            "result at a given tick: speed changes how often a step is taken, and never the "
            "fixed timestep. Identical results across different platforms are not "
            "guaranteed.",
            palette::text);
        widgets::heading("Units");
        widgets::wrapped(
            "Scenarios use normalized units unless they say otherwise. L, M, T and Q stand for "
            "the world's own units of length, mass, time and electric charge, so a velocity "
            "reads L / T. Nothing is converted.",
            palette::text);
        widgets::heading("Made with");
        widgets::wrapped("raylib (zlib licence), Dear ImGui (MIT licence) and rlImGui (zlib "
                         "licence).",
                         palette::secondary);
    }
    ImGui::EndChild();
    if (ImGui::IsWindowAppearing())
    {
        ImGui::SetKeyboardFocusHere();
    }
    push_right(widgets::button_width("Close"));
    if (widgets::button("Close", true, widgets::ButtonKind::Primary))
    {
        help_open_ = false;
    }
    ImGui::EndPopup();
}
} // namespace viewer
