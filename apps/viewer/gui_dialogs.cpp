#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <imgui.h>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// The dialogs: the path field, the question before a run is discarded, and the help
// (docs/11, sections 4, 9 and 11). Whether each one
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
    dialog_tick_ = run != nullptr ? run->run->tick() : 0;
    path_dialog(actions);
    confirm_dialog(run, actions);
    script_dialog(actions);
    help_dialog();
}

// --- saving and leaving ------------------------------------------------------------

// Into the file the scene is in, or a new one while it has none that can hold it. What is
// beside the program stays as it came, and each build makes it anew.
void Interface::save(const RunView& run, Actions& actions)
{
    if (is_scene_path(run.path) && !picker_.ships(run.path))
    {
        actions.save_to = SaveTo{run.path, true};
    }
    else
    {
        save_as(run, actions);
    }
}

void Interface::save_as(const RunView& run, Actions& actions)
{
    actions.save_as = SaveAs{file_stem(run) + ".mscene"};
    actions.pause = true;
}

std::string Interface::file_stem(const RunView& run)
{
    constexpr std::string_view old_ending = ".scn";
    std::string name = run_layer::suggested_file_name(run.name);
    name.resize(name.size() - old_ending.size());
    return name;
}

void Interface::quit(Actions& actions)
{
    if (may_close())
    {
        actions.quit = true;
    }
}

void Interface::path_dialog(Actions& actions)
{
    struct Kind
    {
        const char* name;
        const char* hint;
        const char* ending;
    };
    constexpr std::array<Kind, 4> kinds{
        Kind{"Save the scene", "/home/me/road_test.mscene", ".mscene"},
        Kind{"Save the numbers", "/home/me/road_test.csv", ".csv"},
        Kind{"Save the script", "/home/me/ring.lua", ".lua"},
        Kind{"Save the node", "/home/me/domino_ring.mnode", ".mnode"}};
    const Kind kind = path_saves_ ? kinds[static_cast<std::size_t>(*path_saves_)]
                                  : Kind{"Open a file", kinds.front().hint, ""};
    if (!begin_dialog("File path", path_open_, ImVec2(620.0F, 0.0F), scale_))
    {
        return;
    }
    widgets::title(kind.name);
    widgets::small(path_saves_ ? "Type or paste where to put it"
                               : "Type or paste the path of a scene, a scenario, a script or a node");
    if (path_just_opened_)
    {
        ImGui::SetKeyboardFocusHere();
        path_just_opened_ = false;
    }
    bool entered = false;
    widgets::text_field("##path",
                        kind.hint, path_,
                        ImGui::GetContentRegionAvail().x, &entered);
    std::string path = cleaned(path_);
    if (path_saves_ && !path.empty() && !has_ending(path, kind.ending))
    {
        path += kind.ending;
    }
    const bool replaces = path_saves_ && !path_replaces_.empty() && path == path_replaces_;
    if (replaces)
    {
        widgets::wrapped("There is a file with this name. Replacing it loses what is in it.",
                         palette::warning);
    }
    const char* const act = !path_saves_ ? "Open" : replaces ? "Replace" : "Save";
    push_right(widgets::button_width("Cancel") + ImGui::GetStyle().ItemSpacing.x +
               widgets::button_width(act));
    if (widgets::button("Cancel"))
    {
        path_open_ = false;
        after_saving_ = false;
    }
    ImGui::SameLine();
    if ((widgets::button(act, !path.empty(), widgets::ButtonKind::Primary) || entered) &&
        !path.empty())
    {
        std::error_code unknown;
        const std::u8string text{path.begin(), path.end()};
        if (!path_saves_)
        {
            path_open_ = false;
            request(path);
        }
        else if (!replaces && std::filesystem::exists(std::filesystem::path{text}, unknown))
        {
            path_replaces_ = path;
        }
        else
        {
            path_open_ = false;
            actions.save_to = SaveTo{path, replaces, *path_saves_};
        }
    }
    ImGui::EndPopup();
}

// Before something that a person made is left behind: what goes, and a way to keep it.
void Interface::confirm_dialog(const RunView* run, Actions& actions)
{
    if (!begin_dialog("Leave the current scene?", asks(), ImVec2(560.0F, 0.0F), scale_))
    {
        confirm_shown_ = false;
        return;
    }
    const bool quitting = quit_asked_;
    // The run can have ended since the question came up; its step is then what is
    // left to name.
    std::vector<std::string> parts;
    if (!quitting && (discards_progress_ ||
                      (!discards_settings_ && !unsaved_ && !discards_copies_)))
    {
        parts.push_back("the current run at step " + grouped(dialog_tick_));
    }
    if (discards_edits_ > 0)
    {
        parts.push_back(discards_edits_ == 1 ? "the change you made"
                                             : "the " + grouped(discards_edits_) +
                                                   " changes you made");
    }
    else if (unsaved_ && !discards_settings_)
    {
        parts.emplace_back("what you changed");
    }
    if (discards_settings_)
    {
        parts.emplace_back("the changed settings");
    }
    if (quitting && desk_.unsaved()) // it stays when another scene is opened
    {
        parts.emplace_back("the script you wrote");
    }
    if (discards_copies_)
    {
        parts.emplace_back("the kept copies");
    }
    std::string lost = parts.front();
    for (std::size_t i = 1; i < parts.size(); ++i)
    {
        lost += (i + 1 < parts.size() ? ", " : " and ") + parts[i];
    }
    const Loaded* const waiting = picker_.waiting();
    widgets::wrapped(
        (quitting || waiting == nullptr
             ? std::string{"Quit"}
         : waiting->path.empty()
             ? std::string{"Begin a new scene"}
             : "Open " + run_layer::title(run_layer::file_name(waiting->path))) +
            " and leave " + lost + "?",
        palette::text);
    if (said_.unsaved && unsaved_)
    {
        ImGui::Spacing();
        widgets::wrapped("Error: " + said_.text, palette::error); // why this is asked again
    }
    if (quitting && desk_.unsaved() && script_said_.unsaved)
    {
        ImGui::Spacing();
        widgets::wrapped("Error: " + script_said_.text, palette::error);
    }
    ImGui::Spacing();
    const char* const leave = quitting                                            ? "Quit without saving"
                              : waiting != nullptr && waiting->path.empty() ? "Begin it"
                                                                            : "Open it";
    const bool can_save = (unsaved_ && run != nullptr) || (quitting && desk_.unsaved());
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float all = (can_save ? widgets::button_width("Save first") + gap : 0.0F) +
                      widgets::button_width(leave) + gap + widgets::button_width("Cancel");
    const bool in_a_row = all <= ImGui::GetContentRegionAvail().x; // or under each other
    push_right(all);
    if (can_save)
    {
        if (widgets::button("Save first"))
        {
            after_saving_ = true;
            unsaved_ && run != nullptr ? save(*run, actions) : save_script(actions);
        }
        if (in_a_row)
        {
            ImGui::SameLine();
        }
    }
    const bool go_on = widgets::button(leave);
    if (in_a_row)
    {
        ImGui::SameLine();
    }
    if (!confirm_shown_)
    {
        // The safe answer has the focus, and says so.
        confirm_shown_ = true;
        widgets::focus_next_item();
    }
    const bool cancel = widgets::button("Cancel", true, widgets::ButtonKind::Primary);
    if (go_on && quitting)
    {
        quit_asked_ = false;
        actions.quit = true;
    }
    else if (go_on)
    {
        picker_.confirm();
    }
    else if (cancel)
    {
        quit_asked_ = false;
        picker_.decline();
    }
    ImGui::EndPopup();
}

// Before another script takes the place of one that is in no file.
void Interface::script_dialog(Actions& actions)
{
    if (!begin_dialog("Leave the script?", next_script_.has_value() && !after_saving_,
                      ImVec2(560.0F, 0.0F), scale_))
    {
        return;
    }
    widgets::wrapped("Put another script in its place and leave the one you wrote?", palette::text);
    if (script_said_.unsaved)
    {
        ImGui::Spacing();
        widgets::wrapped("Error: " + script_said_.text, palette::error);
    }
    ImGui::Spacing();
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    push_right(widgets::button_width("Save first") + widgets::button_width("Leave it") +
               widgets::button_width("Cancel") + 2.0F * gap);
    const bool save_it = widgets::button("Save first");
    widgets::same_line_if_fits(widgets::button_width("Leave it"));
    const bool leave = widgets::button("Leave it");
    widgets::same_line_if_fits(widgets::button_width("Cancel"));
    if (ImGui::IsWindowAppearing())
    {
        widgets::focus_next_item(); // the safe answer
    }
    const bool cancel = widgets::button("Cancel", true, widgets::ButtonKind::Primary);
    if (save_it)
    {
        after_saving_ = true;
        save_script(actions);
    }
    else if (leave)
    {
        load_script(std::move(next_script_->text), std::move(next_script_->path));
    }
    else if (cancel)
    {
        next_script_.reset();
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
        Key{"R", "Back to the start"},
        Key{"[  ]", "Half and twice the speed"},
    };
    constexpr std::array view_keys{
        Key{"F", "Fit everything"},
        Key{"1  2  3  4", "Look from the top, front, side or a corner"},
        Key{"A", "Keep everything in view, on or off"},
        Key{"T", "Trails on or off (bodies under gravity and charges)"},
        Key{"H", "Hide the selected thing, or show it again"},
    };
    constexpr std::array tool_keys{
        Key{"5", "Select"},
        Key{"6", "Move"},
        Key{"7", "Turn (solid bodies)"},
        Key{"8", "Throw"},
        Key{"9", "Size (solid bodies and the balls of a gas)"},
        Key{"Shift+A", "Add"},
    };
    constexpr std::array mouse{
        Key{"Click", "Select a thing, or nothing"},
        Key{"Left drag", "Turn the view"},
        Key{"Right drag", "Move the view (also Shift and left drag)"},
        Key{"Wheel", "Come closer or go back"},
        Key{"Drag a handle", "Move, turn, throw or size the selected thing. Time holds until you let "
                             "go. With Shift in steps, and Esc puts it back"},
        Key{"Drag a number", "Change it while it runs (with Shift, ten times finer)"},
        Key{"Click a number", "Type it"},
    };
    constexpr std::array change_keys{
        Key{"Ctrl+Z", "Undo, and go back to just before the change"},
        Key{"Ctrl+Y", "Redo (also Ctrl+Shift+Z)"},
        Key{"Delete", "Take the selected thing out of the scene"},
    };
    constexpr std::array camera_keys{
        Key{"Right arrow", "One step"},
        Key{"Ctrl+arrows", "Turn the view by 5 degrees"},
        Key{"Shift+arrows", "Move the view"},
        Key{"Page Up/Down", "Come closer or go back"},
    };
    constexpr std::array timeline_keys{
        Key{"Left, Right", "One step back or on"},
        Key{"Page Up/Down", "A twentieth of it on or back"},
        Key{"Home, End", "The start, and the last step reached"},
    };
    constexpr std::array node_keys{
        Key{"Pull a dot", "A wire to what takes it. In an empty place it offers the nodes that do"},
        Key{"Drag a box", "Put it somewhere else (by its title)"},
        Key{"Right drag", "Move the map. The wheel comes closer or goes back"},
        Key{"Right click", "Add a node there. On a box, its name and what else it can do"},
        Key{"Double click", "Look inside a node that is made of nodes. Esc goes out again"},
        Key{"Drag over boxes", "Choose them, to make one node of them or to take them out"},
        Key{"F", "Bring all of them into sight"},
        Key{"Ctrl+D", "Another one like the chosen one"},
        Key{"Delete", "Take out the chosen boxes or wires"},
        Key{"Ctrl+Enter", "Build"},
    };
    constexpr std::array program_keys{
        Key{"Ctrl+N", "New scene"},
        Key{"Ctrl+T", "Scenes"},
        Key{"Ctrl+O", "Open a file"},
        Key{"Ctrl+S", "Save the scene (Ctrl+Shift+S: as a new file), or the script you type in"},
        Key{"Ctrl+Enter", "Add what the script makes"},
        Key{"Ctrl+Plus", "Everything larger (Ctrl+Minus: smaller, Ctrl+0: standard)"},
        Key{"F1", "This help"},
        Key{"Ctrl+Q", "Quit"},
    };
    constexpr std::array moving_keys{
        Key{"Tab", "Next control (Shift+Tab: the one before)"},
        Key{"F6", "Next part of the window (Shift+F6: the one before)"},
        Key{"Arrows", "Move inside a list or a graph"},
        Key{"Home, End", "First and last in a list or a graph"},
        Key{"Enter, Space", "Use the control that has the focus"},
        Key{"Esc", "Close one thing at a time, then the tool, then select nothing"},
    };
    struct Mark
    {
        Icon icon;
        const char* name;
        const char* action;
    };
    constexpr std::array marks{
        Mark{Icon::Menu, "Menu", "Scenes, files, settings and the size of everything"},
        Mark{Icon::Start, "Start", "Back to step 0. Playing again takes the same steps"},
        Mark{Icon::Save, "Save", "Keep the scene, and what was changed on the way, in a file"},
        Mark{Icon::Undo, "Undo", "Take back the last change"},
        Mark{Icon::Redo, "Redo", "Make it again"},
        Mark{Icon::Play, "Play", "Run, and pause"},
        Mark{Icon::Step, "One step", "Take one step"},
        Mark{Icon::Slower, "Slower", "Half the speed"},
        Mark{Icon::Faster, "Faster", "Twice the speed"},
        Mark{Icon::Select, "Select", "Click a thing to see its numbers"},
        Mark{Icon::Move, "Move", "Drag the selected thing somewhere else"},
        Mark{Icon::Turn, "Turn", "Drag a ring round it"},
        Mark{Icon::Throw, "Throw", "Drag an arrow out of it: how fast, and which way"},
        Mark{Icon::Add, "Add", "New things for this scene. Click one, or drag it into the world"},
        Mark{Icon::Things, "Things in this scene", "A list of everything in it"},
        Mark{Icon::Shown, "What is shown", "Names, trails, sizes, and how it is drawn"},
        Mark{Icon::Camera, "Camera", "Fit, follow, and where to look from"},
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
        widgets::wrapped("1. Choose New scene in the menu to begin one, or Scenes for one that is "
                         "ready. Each of those says what to watch for.",
                         palette::text);
        widgets::wrapped("2. Press Play. Drag the line over the bar to go back to an earlier "
                         "moment, and play again from there.",
                         palette::text);
        widgets::wrapped("3. Click a thing in the world to see its numbers. The Lab has the "
                         "numbers of the whole scene, and a graph.",
                         palette::text);
        widgets::group_gap();
        widgets::heading("Icons");
        for (const Mark& mark : marks)
        {
            const ImVec2 at = ImGui::GetCursorScreenPos();
            draw_icon(*ImGui::GetWindowDrawList(), mark.icon, ImVec2(at.x, at.y + px(0.5F)),
                      px(17.0F), widgets::color(palette::text));
            widgets::place(at.x + px(28.0F), at.y);
            widgets::text(mark.name);
            widgets::place(at.x + px(190.0F), at.y);
            widgets::wrapped(mark.action, palette::secondary);
        }
        widgets::group_gap();
        widgets::heading("Keys and mouse");
        keys("The run", run_keys);
        keys("The view", view_keys);
        keys("The tools", tool_keys);
        widgets::checkbox("Single-key shortcuts (the ones above)", single_keys_);
        keep_keys();
        widgets::group_gap();
        keys("Changing things", change_keys);
        keys("The mouse", mouse);
        keys("The keyboard in the world, once it has the focus", camera_keys);
        keys("The timeline over the bar, once it has the focus", timeline_keys);
        keys("The Nodes tab", node_keys);
        keys("The program", program_keys);
        keys("Moving around with the keyboard", moving_keys);
        widgets::heading("Units");
        widgets::wrapped(
            "A scenario file has no units. L, M, T and Q stand for "
            "the world's own units of length, mass, time and electric charge, so a velocity "
            "reads L / T. Nothing is converted.",
            palette::text);
        widgets::group_gap();
        widgets::heading("Repeating a run");
        widgets::wrapped(
            "The same program, platform, start, step size, update order and seed "
            "repeat a run, with the same changes at the same steps. Pausing, stepping and changing playback speed do not change the "
            "result at a given step, and neither does going back. Speed changes how often a step "
            "is taken, and never the step size. Identical results across different platforms are not "
            "guaranteed.",
            palette::text);
        widgets::group_gap();
        widgets::heading("Made with");
        widgets::wrapped("raylib (zlib licence), Dear ImGui (MIT licence), rlImGui (zlib "
                         "licence), imgui-node-editor (MIT licence), Lua (MIT licence) and the "
                         "Inter font (SIL Open Font License 1.1).",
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
        ImGui::SetNavCursorVisible(true); // the keys move the text from here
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
