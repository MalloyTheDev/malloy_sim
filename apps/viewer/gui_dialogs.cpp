#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <imgui.h>

#include <malloy/scenario/inspect.hpp>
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
    const ImGuiStyle& style = ImGui::GetStyle();
    const float frame = ImGui::GetFrameHeight();
    const float whole = ImGui::GetContentRegionAvail().x;
    widgets::title("Choose a scenario");
    std::string search = picker_.search();
    if (ImGui::IsWindowAppearing())
    {
        ImGui::SetKeyboardFocusHere();
    }
    bool load = false;
    const float box =
        frame + style.ItemInnerSpacing.x + ImGui::CalcTextSize("Show 2D scenarios").x + px(16.0F);
    const char* const hint = "Search by name or description";
    const float field = std::clamp(whole - box, std::min(px(180.0F), whole), px(360.0F));
    const bool fits = ImGui::CalcTextSize(hint).x + 2.0F * style.FramePadding.x <= field;
    if (widgets::text_field("##search", fits ? hint : "Search", search, field, &load))
    {
        picker_.set_search(search);
        reveal_choice_ = true;
    }
    bool show_2d = picker_.show_2d();
    if (widgets::same_line_if_fits(box - px(8.0F)))
    {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + px(8.0F));
    }
    if (widgets::checkbox("Show 2D scenarios", show_2d))
    {
        picker_.set_show_2d(show_2d);
        reveal_choice_ = true;
    }
    widgets::divider();

    // The list and the details share what the error and the buttons leave. Why
    // the choice cannot be loaded stands between the buttons, or on a line that
    // is always there for it, so that choosing moves nothing.
    const auto buttons_with = [&style](const char* last) {
        return widgets::button_width("Open file...") + widgets::button_width("Cancel") +
               widgets::button_width(last) + 4.0F * style.ItemSpacing.x;
    };
    const char* const load_label =
        buttons_with("Load scenario") <= whole ? "Load scenario###load" : "Load###load";
    const float buttons = buttons_with(load_label);
    const float longest = widgets::text_width("This file has an error and cannot be loaded.",
                                              widgets::small_size);
    const bool between = buttons + longest <= whole;
    const float problem_height = picker_.problem() ? px(118.0F) : 0.0F;
    const float below = frame + 3.0F * style.ItemSpacing.y + problem_height +
                        (between ? 0.0F : px(widgets::small_size) + style.ItemSpacing.y);
    const float middle = std::max(ImGui::GetContentRegionAvail().y - below, px(96.0F));
    if (!picker_.found_any())
    {
        ImGui::BeginChild("no templates", ImVec2(0.0F, middle));
        widgets::wrapped("No scenario files were found in " + picker_.directory() +
                             ". Open a scenario file instead.",
                         palette::text);
        ImGui::EndChild();
        load = false;
    }
    else if (picker_.rows().empty())
    {
        ImGui::BeginChild("no matches", ImVec2(0.0F, middle), ImGuiChildFlags_NavFlattened);
        widgets::wrapped("No scenario matches \"" + picker_.search() + "\".", palette::text);
        if (widgets::button("Clear search"))
        {
            picker_.set_search({});
        }
        ImGui::EndChild();
        load = false;
    }
    else
    {
        const ImVec2 at = ImGui::GetCursorScreenPos();
        const float list = std::floor(std::max(whole * 0.4F, std::min(px(230.0F), whole * 0.5F)));
        const float apart = px(25.0F);
        const std::vector<Picker::Row>& rows = picker_.rows();
        widgets::ListState state{reveal_choice_};
        const widgets::ListResult picked = widgets::list_box(
            "##templates", ImVec2(list, middle), rows.size(), picker_.chosen_row(),
            [&rows](std::size_t r) {
                return widgets::ListItem{rows[r].text, rows[r].detail,
                                         !rows[r].entry.has_value()};
            },
            state);
        reveal_choice_ = false;
        if (picked.chosen)
        {
            picker_.choose_row(*picked.chosen);
        }
        load = load || picked.activated;
        const float line = at.x + list + apart * 0.5F;
        ImGui::GetWindowDrawList()->AddRectFilled(
            ImVec2(line - px(0.5F), at.y), ImVec2(line + px(0.5F), at.y + middle),
            widgets::color(palette::line));
        widgets::place(at.x + list + apart, at.y);
        if (ImGui::BeginChild("details", ImVec2(0.0F, middle)))
        {
            picker_details();
        }
        widgets::end_text_area();
    }
    problem_area();
    widgets::divider();

    const std::string refusal = picker_.refusal();
    if (!between)
    {
        widgets::small(refusal.empty() ? " " : refusal, palette::warning);
    }
    if (widgets::button("Open file..."))
    {
        actions.open_file = true;
    }
    ImGui::SameLine();
    if (between && !refusal.empty())
    {
        const ImVec2 at = ImGui::GetCursorScreenPos();
        widgets::place(at.x, at.y + (frame - px(widgets::small_size)) * 0.5F);
        widgets::small(refusal, palette::warning);
        ImGui::SameLine();
        widgets::place(ImGui::GetCursorScreenPos().x, at.y);
    }
    push_right(widgets::button_width("Cancel") + style.ItemSpacing.x +
               widgets::button_width(load_label));
    if (widgets::button("Cancel"))
    {
        picker_open_ = false;
    }
    ImGui::SameLine();
    load = widgets::button(load_label, refusal.empty(), widgets::ButtonKind::Primary) || load;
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
        return; // the list is empty, and says so
    }
    widgets::title(run_layer::title(info->file_name));
    widgets::small(info->file_name);
    ImGui::Spacing();
    if (!info->error.empty())
    {
        widgets::wrapped("Error: this file cannot be read.", palette::error);
        widgets::wrapped(info->error, palette::text);
        return;
    }
    if (!info->description.empty())
    {
        widgets::wrapped(info->description, palette::text);
        ImGui::Spacing();
    }
    widgets::divider();
    ImGui::Spacing();
    const auto fact = [](const char* label, const std::string& value) {
        const ImVec2 at = ImGui::GetCursorScreenPos();
        widgets::place(at.x, at.y + px(1.5F));
        widgets::small(label);
        widgets::place(at.x + px(84.0F), at.y);
        ImGui::PushTextWrapPos(0.0F);
        widgets::text(value);
        ImGui::PopTextWrapPos();
    };
    const bool is_3d = run_layer::is_3d(info->type);
    std::string noun = info->entities == 1 ? run_layer::body_noun(info->type)
                       : is_3d ? run_layer::plural(info->type, run_layer::EntityKind::Body)
                               : "bodies";
    noun[0] = static_cast<char>(noun[0] >= 'A' && noun[0] <= 'Z' ? noun[0] - 'A' + 'a' : noun[0]);
    fact("Kind", std::string{run_layer::domain_name(run_layer::domain_of(info->type))} +
                     (is_3d ? ", 3D" : ", 2D"));
    fact("Objects", std::to_string(info->entities) + ' ' + noun);
    fact("Length", std::to_string(info->steps) + (info->steps == 1 ? " step, " : " steps, ") +
                       run_layer::format_number(info->duration) + ' ' +
                       run_layer::unit_label(run_layer::dimension::time));
    if (info->type == run_layer::ScenarioType::Particles3D ||
        info->type == run_layer::ScenarioType::Particles)
    {
        fact("Seed", info->seed);
    }
}

void Interface::problem_area()
{
    if (!picker_.problem())
    {
        return;
    }
    const Problem problem = *picker_.problem();
    if (ImGui::BeginChild("problem", ImVec2(0.0F, px(110.0F)),
                          ImGuiChildFlags_NavFlattened))
    {
        widgets::divider();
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
    widgets::title("Open a scenario file");
    widgets::small("Type or paste the path of the file");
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
    // The run can have ended since the question came up; its step is then what is
    // left to name.
    std::string lost = discards_progress_ || !discards_settings_
                           ? "the current run at step " + std::to_string(dialog_tick_)
                           : std::string{};
    if (discards_settings_)
    {
        lost += lost.empty() ? "the changed settings" : " and the changed settings";
    }
    widgets::wrapped("Load " + run_layer::title(run_layer::file_name(waiting->path)) +
                         " and discard " + lost + "?",
                     palette::text);
    ImGui::Spacing();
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
    constexpr std::array run_keys{
        Key{"Space", "Play or pause"},
        Key{"N", "One step, while paused"},
        Key{"R", "Back to step 0"},
        Key{"[  ]", "Half and twice the playback speed"},
    };
    constexpr std::array view_keys{
        Key{"F", "Show everything"},
        Key{"1  2  3  4", "Look from the top, front, side or at an angle"},
        Key{"A", "Auto-fit on or off"},
        Key{"T", "Trails on or off (bodies under gravity and charges)"},
    };
    constexpr std::array mouse{
        Key{"Click", "Select an object, or clear the selection"},
        Key{"Left drag", "Turn the view"},
        Key{"Right drag", "Move the view (also Shift and left drag)"},
        Key{"Wheel", "Zoom"},
    };
    constexpr std::array camera_keys{
        Key{"Right arrow", "One step"},
        Key{"Ctrl+arrows", "Turn the view by 5 degrees"},
        Key{"Shift+arrows", "Move the view"},
        Key{"Page Up/Down", "Zoom"},
    };
    constexpr std::array program_keys{
        Key{"Ctrl+T", "Choose a scenario"},
        Key{"Ctrl+O", "Open a file"},
        Key{"Ctrl+Plus", "Larger text and controls (Ctrl+Minus: smaller, Ctrl+0: standard)"},
        Key{"F1", "This help"},
        Key{"Ctrl+Q", "Quit"},
    };
    constexpr std::array moving_keys{
        Key{"Tab", "Next control (Shift+Tab: the one before)"},
        Key{"F6", "Next panel (Shift+F6: the one before)"},
        Key{"Arrows", "Move inside a list or a plot, or between tabs"},
        Key{"Home, End", "First and last in a list or a plot"},
        Key{"Enter, Space", "Use the control that has the focus"},
        Key{"Esc", "Close a dialog, or clear the selection"},
    };
    widgets::title("Help");
    const float footer = ImGui::GetFrameHeight() + 3.0F * ImGui::GetStyle().ItemSpacing.y;
    // The text moves with the keys whichever of its two controls has the focus.
    const auto keep_keys = [] {
        widgets::focused_item_owns({ImGuiKey_UpArrow, ImGuiKey_DownArrow, ImGuiKey_PageUp,
                                    ImGuiKey_PageDown, ImGuiKey_Home, ImGuiKey_End});
    };
    if (ImGui::BeginChild("help text",
                          ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - footer,
                                                px(80.0F))),
                          ImGuiChildFlags_NavFlattened))
    {
        const auto keys = [](const char* name, const auto& entries) {
            widgets::small(name);
            for (const Key& k : entries)
            {
                const float left = ImGui::GetCursorScreenPos().x;
                const float top = ImGui::GetCursorScreenPos().y;
                widgets::text(k.keys);
                widgets::place(left + px(140.0F), top);
                widgets::wrapped(k.action, palette::secondary);
            }
            widgets::group_gap();
        };
        widgets::heading("Getting started");
        widgets::wrapped("1. Press Scenarios and choose one. Each says what to watch for.",
                         palette::text);
        widgets::wrapped("2. Press Play. Step takes one step at a time, and Reset starts again.",
                         palette::text);
        widgets::wrapped("3. Click an object in the view to see its numbers. The Scenario tab "
                         "has the settings, which you can change and run again.",
                         palette::text);
        widgets::group_gap();
        widgets::heading("Keys and mouse");
        keys("The run", run_keys);
        keys("The view", view_keys);
        widgets::checkbox("Single-key shortcuts (the ones above)", single_keys_);
        keep_keys();
        widgets::group_gap();
        keys("The mouse in the view", mouse);
        keys("The keyboard in the view, once it has the focus", camera_keys);
        keys("The program", program_keys);
        keys("Moving around with the keyboard", moving_keys);
        widgets::heading("Units");
        widgets::wrapped(
            "Scenarios use normalized units unless they say otherwise. L, M, T and Q stand for "
            "the world's own units of length, mass, time and electric charge, so a velocity "
            "reads L / T. Nothing is converted.",
            palette::text);
        widgets::group_gap();
        widgets::heading("Repeating a run");
        widgets::wrapped(
            "The same binary, platform, initial state, fixed timestep, update order and seed "
            "repeat a run. Pausing, stepping and changing playback speed do not change the "
            "result at a given step: speed changes how often a step is taken, and never the "
            "fixed timestep. Identical results across different platforms are not "
            "guaranteed.",
            palette::text);
        widgets::group_gap();
        widgets::heading("Made with");
        widgets::wrapped("raylib (zlib licence), Dear ImGui (MIT licence) and rlImGui (zlib "
                         "licence).",
                         palette::secondary);
        const float by =
            widgets::scroll_asked(ImGui::GetWindowHeight(), ImGui::GetScrollMaxY());
        if (by != 0.0F)
        {
            ImGui::SetScrollY(std::clamp(ImGui::GetScrollY() + by, 0.0F, ImGui::GetScrollMaxY()));
        }
    }
    ImGui::EndChild();
    if (ImGui::IsWindowAppearing())
    {
        ImGui::SetKeyboardFocusHere();
    }
    widgets::divider();
    push_right(widgets::button_width("Close"));
    if (widgets::button("Close", true, widgets::ButtonKind::Primary))
    {
        help_open_ = false;
    }
    keep_keys();
    ImGui::EndPopup();
}
} // namespace viewer
