#include "gui.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <utility>

#include <imgui.h>
#include <imgui_internal.h> // the windowing keys, and what the focused item is

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_widgets.hpp"
#include "palette.hpp"

namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

namespace
{
constexpr std::array<int, 5> ui_percents{100, 125, 150, 175, 200};
constexpr double key_orbit = 5.0 * 3.14159265358979323846 / 180.0; // docs/11 section 9
constexpr double key_pan = 30.0;                                   // logical pixels
constexpr float click_slack = 4.0F; // logical pixels a click may move

constexpr ImGuiWindowFlags host_flags =
    ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
    ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoBackground |
    ImGuiWindowFlags_NoScrollWithMouse;

bool has(const Rect& r)
{
    return !r.empty();
}

// A region of the window as a child of the host. Flattened, so that the Tab key
// walks through every panel in reading order as one window.
bool begin_region(const char* id, const Rect& r, ImGuiWindowFlags flags = ImGuiWindowFlags_None)
{
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    return ImGui::BeginChild(
        id, ImVec2(std::max(r.w, 1.0F), std::max(r.h, 1.0F)),
        ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_NavFlattened, flags);
}

bool chord(ImGuiKeyChord key)
{
    return ImGui::IsKeyChordPressed(key);
}

std::string status_sentence(malloy::sim_core::StepStatus status)
{
    std::string s = run_layer::status_text(status);
    if (!s.empty() && s[0] >= 'a' && s[0] <= 'z')
    {
        s[0] = static_cast<char>(s[0] - 'a' + 'A');
    }
    return s;
}
} // namespace

void configure_toolkit()
{
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; // nothing is written to the working directory
    io.LogFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigNavEscapeClearFocusItem = false; // Esc closes or deselects, and the focus stays
    io.ConfigNavEscapeClearFocusWindow = false;
    io.ConfigWindowsMoveFromTitleBarOnly = true;
    io.ConfigErrorRecoveryEnableTooltip = false;
    // One window holds everything, so there is nothing for Ctrl+Tab to switch.
    ImGuiContext& g = *ImGui::GetCurrentContext();
    g.ConfigNavWindowingKeyNext = 0;
    g.ConfigNavWindowingKeyPrev = 0;
}

Interface::Interface(std::string template_directory) : picker_{std::move(template_directory)} {}

void Interface::prepare(float display_scale)
{
    display_scale_ =
        std::isfinite(display_scale) ? std::clamp(display_scale, 0.5F, 8.0F) : 1.0F;
    const float scale = display_scale_ * static_cast<float>(ui_percent_) / 100.0F;
    if (scale != scale_)
    {
        scale_ = scale;
        widgets::set_style(scale_);
    }
}

void Interface::set_ui_percent(int percent)
{
    ui_percent_ = percent; // prepare() builds the style before the next frame
}

void Interface::select(const std::optional<Entity>& entity)
{
    selection_ = entity;
    reveal_selection_ = entity.has_value();
}

void Interface::request(const std::string& path)
{
    // A question or a reason takes the place of a dialog that is open beside
    // the picker (two at one level would fight for it), and the run waits.
    help_open_ = false;
    path_open_ = false;
    picker_.request(path, discards());
    pause_wanted_ = picker_.waiting() != nullptr || picker_.problem().has_value();
    if (picker_.problem())
    {
        open_picker();
    }
}

void Interface::refuse(Problem problem)
{
    help_open_ = false;
    path_open_ = false;
    pause_wanted_ = true;
    picker_.refuse(std::move(problem));
    open_picker();
}

void Interface::ask_path()
{
    path_open_ = true;
    path_just_opened_ = true;
}

void Interface::forget_held_keys()
{
    ImGui::GetIO().ClearInputKeys();
    ImGui::GetIO().ClearInputMouse();
}

void Interface::open_picker()
{
    if (!picker_open_)
    {
        picker_open_ = true;
        reveal_choice_ = true;
        picker_.refresh();
    }
}

void Interface::run_replaced()
{
    selection_.reset();
    reveal_selection_ = false;
    index_filter_.clear();
    plot_tick_.reset();
    ++runs_;
    form_.clear();
    form_errors_.clear();
    form_error_.clear();
    focus_setting_.reset();
    picker_open_ = false;
    path_open_ = false;
    focus_play_ = true;
    focus_pause_ = false;
    discards_progress_ = false;
    discards_settings_ = false;
}

Actions Interface::update(const RunView* run, double fps)
{
    Actions actions;
    discards_progress_ = run != nullptr && run->tick > 0 && run->state != RunState::Finished &&
                         run->state != RunState::Failed;
    discards_settings_ = run != nullptr && (run->modified || settings_changed(*run));
    if (run != nullptr && selection_ &&
        selection_->index >= run_layer::count(*run->scenario, selection_->kind))
    {
        selection_.reset();
    }

    const ImGuiIO& io = ImGui::GetIO();
    LayoutInput in;
    in.width = io.DisplaySize.x;
    in.height = io.DisplaySize.y;
    in.scale = scale_;
    in.run_bar_height = run_bar_height_ > 0.0F ? run_bar_height_ : px(92.0F);
    in.status_height = status_height_ > 0.0F ? status_height_ : px(32.0F);
    in.tab_strip_height = px(50.0F);
    in.show_left = show_left_;
    in.show_right = show_right_;
    in.show_bottom = show_bottom_;
    in.open_bottom = open_bottom_;
    in.sizes = sizes_;
    layout_ = make_layout(in);

    shortcuts(run, actions);
    scene_focused_ = false; // view_area() says so again

    ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0F, 0.0F));
    ImGui::Begin("MalloySim", nullptr, host_flags);
    ImGui::PopStyleVar();

    // In reading order, which is also the order of the Tab key.
    run_bar(run, actions);
    if (has(layout_.left))
    {
        if (begin_region("Objects", layout_.left))
        {
            focus_requested(Panel::Objects);
            objects(run);
        }
        note_focus(Panel::Objects);
        ImGui::EndChild();
    }
    view_area(run, actions);
    if (has(layout_.right))
    {
        right_panel(run, actions);
    }
    if (has(layout_.bottom))
    {
        bottom_panel(run);
    }
    status_bar(run, fps);
    splitters();
    dialogs(run, actions);
    ImGui::End();
    actions.pause = actions.pause || pause_wanted_;
    pause_wanted_ = false;

    widgets::draw_focus_mark();
    was_busy_ = io.WantTextInput || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId |
                                                                    ImGuiPopupFlags_AnyPopupLevel);
    return actions;
}

// --- keys -------------------------------------------------------------------

void Interface::shortcuts(const RunView* run, Actions& actions)
{
    const ImGuiIO& io = ImGui::GetIO();
    const bool dialog = picker_open_ || path_open_ || help_open_ || picker_.waiting() != nullptr;
    const bool popup = ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId |
                                                       ImGuiPopupFlags_AnyPopupLevel);

    // Anywhere, a text field included: none of these writes a character.
    actions.quit = chord(ImGuiMod_Ctrl | ImGuiKey_Q);
    const auto at = std::find(ui_percents.begin(), ui_percents.end(), ui_percent_);
    if (chord(ImGuiMod_Ctrl | ImGuiKey_Equal) ||
        chord(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Equal) ||
        chord(ImGuiMod_Ctrl | ImGuiKey_KeypadAdd))
    {
        set_ui_percent(at + 1 < ui_percents.end() ? *(at + 1) : *at);
    }
    else if (chord(ImGuiMod_Ctrl | ImGuiKey_Minus) ||
             chord(ImGuiMod_Ctrl | ImGuiKey_KeypadSubtract))
    {
        set_ui_percent(at != ui_percents.begin() ? *(at - 1) : *at);
    }
    else if (chord(ImGuiMod_Ctrl | ImGuiKey_0) || chord(ImGuiMod_Ctrl | ImGuiKey_Keypad0))
    {
        set_ui_percent(100);
    }

    // Esc closes the one dialog on top, whatever in it has the focus. Without a
    // dialog it clears the selection, unless it has just closed a menu or ended
    // an edit, which happens as the frame begins: hence was_busy_.
    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
    {
        if (picker_.waiting() != nullptr)
        {
            picker_.decline();
        }
        else if (path_open_)
        {
            path_open_ = false;
        }
        else if (help_open_)
        {
            help_open_ = false;
        }
        else if (picker_open_)
        {
            picker_open_ = false;
        }
        else if (!was_busy_)
        {
            selection_.reset();
        }
    }
    if (dialog)
    {
        return;
    }

    if (chord(ImGuiKey_F1))
    {
        help_open_ = true;
        return;
    }
    if (chord(ImGuiMod_Ctrl | ImGuiKey_O))
    {
        actions.open_file = true;
        actions.pause = true;
        return;
    }
    if (chord(ImGuiMod_Ctrl | ImGuiKey_T))
    {
        open_picker();
        actions.pause = true;
        return;
    }
    if (chord(ImGuiKey_F6))
    {
        move_focus(1);
    }
    else if (chord(ImGuiMod_Shift | ImGuiKey_F6))
    {
        move_focus(-1);
    }

    if (!single_keys_ || io.WantTextInput || popup || run == nullptr || io.KeyMods != 0)
    {
        return;
    }
    const auto key = [](ImGuiKey k, bool repeat = false) { return ImGui::IsKeyPressed(k, repeat); };
    // A button that has the focus keeps the space bar; one that is disabled, or
    // whose focus is not shown, does not.
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    const bool button_has_space = io.NavVisible && g.NavId != 0 &&
                                  (g.NavIdItemFlags & ImGuiItemFlags_Disabled) == 0 &&
                                  !scene_focused_;
    if (key(ImGuiKey_Space) && !button_has_space)
    {
        (run->state == RunState::Running ? actions.pause : actions.play) = true;
    }
    actions.step = key(ImGuiKey_N, true);
    actions.reset = key(ImGuiKey_R);
    if (key(ImGuiKey_RightBracket))
    {
        actions.speed_exponent = run->speed_exponent + 1;
    }
    if (key(ImGuiKey_LeftBracket))
    {
        actions.speed_exponent = run->speed_exponent - 1;
    }
    actions.refit = key(ImGuiKey_F);
    actions.toggle_auto_fit = key(ImGuiKey_A);
    if (key(ImGuiKey_T) && run->leaves_trails)
    {
        trails_ = !trails_;
    }
}

bool Interface::focus_requested(Panel panel)
{
    // Not under a dialog, which keeps the focus until it is closed.
    if (focus_request_ != panel ||
        ImGui::IsPopupOpen(nullptr,
                           ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
    {
        return false;
    }
    focus_request_.reset();
    widgets::focus_next_item();
    return true;
}

void Interface::note_focus(Panel panel)
{
    if (ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows))
    {
        focused_panel_ = panel;
    }
}

void Interface::move_focus(int direction)
{
    std::vector<Panel> order{Panel::RunBar};
    if (has(layout_.left))
    {
        order.push_back(Panel::Objects);
    }
    order.push_back(Panel::View);
    if (has(layout_.right))
    {
        order.push_back(Panel::Right);
    }
    if (has(layout_.bottom))
    {
        order.push_back(Panel::Bottom);
    }
    const auto here = std::find(order.begin(), order.end(), focused_panel_);
    const auto count = static_cast<std::ptrdiff_t>(order.size());
    const std::ptrdiff_t index = here == order.end() ? 0 : here - order.begin();
    focus_request_ = order[static_cast<std::size_t>((index + direction + count) % count)];
}

// --- run bar ------------------------------------------------------------------

void Interface::run_bar(const RunView* run, Actions& actions)
{
    const bool loaded = run != nullptr;
    const RunState state = loaded ? run->state : RunState::Ready;
    const bool can_step = loaded && (state == RunState::Ready || state == RunState::Paused);
    const bool running = loaded && state == RunState::Running;

    begin_region("Run bar", layout_.run_bar, ImGuiWindowFlags_NoScrollbar);
    focus_requested(Panel::RunBar);
    if (widgets::button("Scenarios"))
    {
        open_picker();
        actions.pause = true;
    }
    widgets::same_line_if_fits(widgets::button_width("Open file..."));
    if (widgets::button("Open file..."))
    {
        actions.open_file = true;
        actions.pause = true;
    }
    widgets::same_line_if_fits(widgets::button_width("View"));
    view_menu();
    widgets::same_line_if_fits(widgets::button_width("Help"));
    if (widgets::button("Help"))
    {
        help_open_ = true;
    }
    const std::string title =
        loaded ? run_layer::file_name(run->path) + " (" +
                     run_layer::type_name(run->scenario->type) + ")" +
                     (run->modified ? " - Modified from file" : "")
               : std::string{"No scenario loaded"};
    widgets::same_line_if_fits(ImGui::CalcTextSize(title.c_str()).x);
    ImGui::AlignTextToFramePadding();
    widgets::wrapped(title, palette::text);

    // A control that the keyboard has just used up hands the focus to the one
    // that undoes it, so Space goes on playing and pausing.
    const auto take_focus = [](bool& wanted) {
        if (wanted && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId |
                                                       ImGuiPopupFlags_AnyPopupLevel))
        {
            wanted = false;
            widgets::focus_next_item();
        }
    };
    const bool by_key = ImGui::GetIO().NavVisible;
    if (can_step)
    {
        take_focus(focus_play_);
    }
    if (widgets::button("Play", can_step, widgets::ButtonKind::Primary))
    {
        actions.play = true;
        focus_pause_ = by_key;
    }
    widgets::same_line_if_fits(widgets::button_width("Pause"));
    if (running)
    {
        take_focus(focus_pause_);
    }
    if (widgets::button("Pause", running, widgets::ButtonKind::Primary))
    {
        actions.pause = true;
        focus_play_ = by_key;
    }
    widgets::same_line_if_fits(widgets::button_width("Step"));
    ImGui::PushItemFlag(ImGuiItemFlags_ButtonRepeat, true);
    if (widgets::button("Step", can_step))
    {
        actions.step = true;
    }
    ImGui::PopItemFlag();
    widgets::same_line_if_fits(widgets::button_width("Reset"));
    if (widgets::button("Reset", loaded))
    {
        actions.reset = true;
    }

    const int exponent = loaded ? run->speed_exponent : 0;
    const std::string speed = "Speed " + speed_text(exponent) +
                              (exponent == max_speed_exponent    ? " max"
                               : exponent == -max_speed_exponent ? " min"
                                                                 : "");
    const float speed_width = ImGui::CalcTextSize("Speed 1/64x min").x;
    const float minus = widgets::button_width("-");
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    widgets::same_line_if_fits(speed_width + 2.0F * (minus + gap));
    const float start = ImGui::GetCursorPosX();
    ImGui::AlignTextToFramePadding();
    widgets::text(speed);
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("%s", "Changes playback only. The fixed timestep does not change.");
    }
    ImGui::SameLine(start + speed_width + gap);
    if (widgets::button("-##slower", loaded && exponent > -max_speed_exponent))
    {
        actions.speed_exponent = exponent - 1;
    }
    ImGui::SameLine();
    if (widgets::button("+##faster", loaded && exponent < max_speed_exponent))
    {
        actions.speed_exponent = exponent + 1;
    }

    if (loaded)
    {
        const std::string status = std::string{"Status: "} + state_text(state);
        widgets::same_line_if_fits(ImGui::CalcTextSize(status.c_str()).x);
        ImGui::AlignTextToFramePadding();
        widgets::text(status);
        run_messages(*run);
    }
    note_focus(Panel::RunBar);
    run_bar_height_ = ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y +
                      ImGui::GetStyle().WindowPadding.y;
    ImGui::EndChild();
}

void Interface::run_messages(const RunView& run)
{
    const auto message = [](const std::string& s, const Rgb& c) {
        widgets::same_line_if_fits(ImGui::CalcTextSize(s.c_str()).x);
        ImGui::AlignTextToFramePadding();
        widgets::wrapped(s, c);
    };
    if (run.state == RunState::Finished)
    {
        message("The run has ended. Reset starts it again.", palette::secondary);
    }
    if (run.state == RunState::Failed)
    {
        message("Step " + std::to_string(run.tick + 1) +
                    " failed: " + status_sentence(run.failure) +
                    ". Showing the last successful state at tick " + std::to_string(run.tick) +
                    ".",
                palette::error);
    }
    if (run.behind)
    {
        message("Behind: playback is slower than requested", palette::warning);
    }
    if (run.dropped > 0)
    {
        message("Warning: " + std::to_string(run.dropped) +
                    " drawing items left out, because their values are not finite",
                palette::warning);
    }
}

void Interface::view_menu()
{
    if (widgets::button("View"))
    {
        ImGui::OpenPopup("View menu");
    }
    if (!ImGui::BeginPopup("View menu"))
    {
        return;
    }
    widgets::heading("Panels");
    widgets::checkbox("Objects", show_left_);
    widgets::checkbox("Inspector, Scenario and Checks", show_right_);
    widgets::checkbox("Readouts and Plots", show_bottom_);
    if (widgets::button("Standard panel sizes"))
    {
        sizes_ = PanelSizes{};
    }
    widgets::heading("Size of text and controls");
    for (const int percent : ui_percents)
    {
        const std::string label = std::to_string(percent) + "%";
        if (ImGui::RadioButton(label.c_str(), ui_percent_ == percent))
        {
            set_ui_percent(percent);
        }
        if (percent != ui_percents.back())
        {
            ImGui::SameLine();
        }
    }
    widgets::heading("Keys");
    widgets::checkbox("Single-key shortcuts", single_keys_);
    ImGui::EndPopup();
}

// --- 3D view --------------------------------------------------------------------

void Interface::view_area(const RunView* run, Actions& actions)
{
    const Rect& r = layout_.view;
    if (!has(r))
    {
        return;
    }
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.0F, 0.0F, 0.0F, 0.0F));
    begin_region("3D view", r,
                 ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleColor();
    if (run == nullptr)
    {
        const char* message = "No scenario loaded. Choose a scenario to begin.";
        const float width = std::min(ImGui::CalcTextSize(message).x, r.w - px(20.0F));
        ImGui::SetCursorScreenPos(ImVec2(r.x + (r.w - width) * 0.5F, r.y + r.h * 0.45F));
        widgets::wrapped(message, palette::text);
        note_focus(Panel::View);
        ImGui::EndChild();
        return;
    }

    // The whole view is one item, under the small controls in its corner.
    focus_requested(Panel::View);
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    ImGui::SetNextItemAllowOverlap();
    ImGui::InvisibleButton("scene", ImVec2(r.w, r.h),
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_EnableNav);
    const ImGuiIO& io = ImGui::GetIO();
    const bool held = ImGui::IsItemActive();
    const bool left = ImGui::IsMouseDown(ImGuiMouseButton_Left);
    const bool right = ImGui::IsMouseDown(ImGuiMouseButton_Right);
    if (ImGui::IsItemActivated())
    {
        dragging_ = false;
    }
    if (held && (left || right))
    {
        const ImGuiMouseButton with = left ? ImGuiMouseButton_Left : ImGuiMouseButton_Right;
        if (!dragging_ && ImGui::IsMouseDragPastThreshold(with, px(click_slack)))
        {
            dragging_ = true;
            // The part of the movement spent deciding it is a drag is not lost.
            const ImVec2 so_far = ImGui::GetMouseDragDelta(with, 0.0F);
            (right || io.KeyShift ? actions.pan_dx : actions.orbit_dx) = so_far.x / scale_;
            (right || io.KeyShift ? actions.pan_dy : actions.orbit_dy) = so_far.y / scale_;
        }
        else if (dragging_)
        {
            (right || io.KeyShift ? actions.pan_dx : actions.orbit_dx) = io.MouseDelta.x / scale_;
            (right || io.KeyShift ? actions.pan_dy : actions.orbit_dy) = io.MouseDelta.y / scale_;
        }
    }
    if (ImGui::IsItemDeactivated() && !dragging_ &&
        ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
        r.contains(io.MousePos.x, io.MousePos.y))
    {
        actions.click = malloy::math::Vec2{2.0 * (io.MousePos.x - r.x) / r.w - 1.0,
                                           1.0 - 2.0 * (io.MousePos.y - r.y) / r.h};
    }
    if (ImGui::IsItemHovered() && io.MouseWheel != 0.0F)
    {
        actions.zoom = io.MouseWheel;
    }
    const bool focused = widgets::focused_item_owns(
        {ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_UpArrow, ImGuiKey_DownArrow,
         ImGuiKey_PageUp, ImGuiKey_PageDown, ImGuiKey_Space});
    if (focused)
    {
        scene_focused_ = true;
        camera_keys(*run, actions);
    }

    // The view's own controls, over its lower left corner.
    const float pad = px(8.0F);
    const float line = ImGui::GetFrameHeight();
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const auto box_width = [&](const char* label) {
        return line + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(label).x;
    };
    const float controls = widgets::button_width("Refit") + spacing + box_width("Auto-fit") +
                           (run->leaves_trails ? spacing + box_width("Trails") : 0.0F);
    const ImVec2 corner(r.x + pad, r.y + r.h - line - pad);
    ImGui::GetWindowDrawList()->AddRectFilled(
        ImVec2(corner.x - pad * 0.5F, corner.y - pad * 0.5F),
        ImVec2(corner.x + controls + pad, corner.y + line + pad * 0.5F),
        widgets::color(palette::panel));
    ImGui::SetCursorScreenPos(corner);
    if (widgets::button("Refit"))
    {
        actions.refit = true;
    }
    ImGui::SameLine();
    bool auto_fit = run->auto_fit;
    if (widgets::checkbox("Auto-fit", auto_fit))
    {
        actions.toggle_auto_fit = true;
    }
    if (run->leaves_trails)
    {
        ImGui::SameLine();
        widgets::checkbox("Trails", trails_);
    }
    note_focus(Panel::View);
    ImGui::EndChild();
}

void Interface::camera_keys(const RunView& run, Actions& actions)
{
    const ImGuiIO& io = ImGui::GetIO();
    const auto pressed = [](ImGuiKey k) { return ImGui::IsKeyPressed(k, true); };
    const double across = (pressed(ImGuiKey_RightArrow) ? 1.0 : 0.0) -
                          (pressed(ImGuiKey_LeftArrow) ? 1.0 : 0.0);
    const double down =
        (pressed(ImGuiKey_DownArrow) ? 1.0 : 0.0) - (pressed(ImGuiKey_UpArrow) ? 1.0 : 0.0);
    if (io.KeyMods == ImGuiMod_Ctrl)
    {
        actions.orbit_yaw += across * key_orbit;
        actions.orbit_pitch += down * key_orbit;
    }
    else if (io.KeyMods == ImGuiMod_Shift)
    {
        actions.pan_dx += across * key_pan;
        actions.pan_dy += down * key_pan;
    }
    else if (io.KeyMods == 0)
    {
        actions.step = actions.step || pressed(ImGuiKey_RightArrow);
        actions.zoom += (pressed(ImGuiKey_PageUp) ? 1.0 : 0.0) -
                        (pressed(ImGuiKey_PageDown) ? 1.0 : 0.0);
        // Without single-key shortcuts the space bar belongs to the focused
        // item like any other, and here it plays and pauses.
        if (!single_keys_ && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            (run.state == RunState::Running ? actions.pause : actions.play) = true;
        }
    }
}

void Interface::draw_overlay(const Overlay& overlay, const RunView* run)
{
    const Rect& r = layout_.view;
    if (run == nullptr || !has(r))
    {
        return;
    }
    ImDrawList& list = *ImGui::GetBackgroundDrawList();
    list.PushClipRect(ImVec2(r.x, r.y), ImVec2(r.x + r.w, r.y + r.h));
    const auto at = [&r](const malloy::math::Vec2& ndc) {
        return ImVec2(r.x + static_cast<float>((ndc.x + 1.0) * 0.5) * r.w,
                      r.y + static_cast<float>((1.0 - ndc.y) * 0.5) * r.h);
    };
    const float line = ImGui::GetTextLineHeight();
    const auto label = [&](ImVec2 where, std::string_view s) {
        const ImVec2 size = ImGui::CalcTextSize(s.data(), s.data() + s.size());
        const float pad = px(4.0F);
        where.x = std::clamp(where.x, r.x + pad, std::max(r.x + r.w - size.x - pad, r.x + pad));
        where.y = std::clamp(where.y, r.y + pad, std::max(r.y + r.h - size.y - pad, r.y + pad));
        list.AddRectFilled(ImVec2(where.x - pad, where.y - pad * 0.5F),
                           ImVec2(where.x + size.x + pad, where.y + size.y + pad * 0.5F),
                           widgets::color(palette::panel));
        list.AddText(where, widgets::color(palette::text), s.data(), s.data() + s.size());
    };

    if (overlay.outline && selection_ && overlay.outline->points.size() >= 2)
    {
        // Far outside the view a point says only which way its edge goes, and
        // the drawing keeps floats, so it is brought nearer first.
        std::vector<ImVec2> points;
        points.reserve(overlay.outline->points.size());
        for (const malloy::math::Vec2& p : overlay.outline->points)
        {
            points.push_back(at(malloy::math::Vec2{std::clamp(p.x, -50.0, 50.0),
                                                   std::clamp(p.y, -50.0, 50.0)}));
        }
        const bool closed = overlay.outline->closed && points.size() > 2;
        const auto stroke = [&](const Rgb& c, float width) {
            list.AddPolyline(points.data(), static_cast<int>(points.size()), widgets::color(c),
                             closed ? ImDrawFlags_Closed : ImDrawFlags_None, px(width));
        };
        stroke(palette::outline_dark, 5.0F);
        stroke(palette::outline_light, 2.0F);
        const std::string tag = run_layer::name(run->scenario->type, *selection_);
        ImVec2 where = at(overlay.outline->label);
        where.x -= ImGui::CalcTextSize(tag.c_str()).x * 0.5F;
        where.y -= line + px(8.0F);
        label(where, tag);
    }

    // The axis marker, in the lower right corner: letters, not colors alone.
    const float arm = px(30.0F);
    const ImVec2 origin(r.x + r.w - arm - px(20.0F), r.y + r.h - arm - px(20.0F));
    constexpr std::array<Rgb, 3> axis_colors{Rgb{255, 138, 138}, Rgb{140, 224, 161},
                                             Rgb{142, 197, 255}};
    constexpr std::array<const char*, 3> axis_names{"x", "y", "z"};
    std::array<std::size_t, 3> order{0, 1, 2}; // farthest first
    std::sort(order.begin(), order.end(), [&overlay](std::size_t a, std::size_t b) {
        return overlay.axes[a].z < overlay.axes[b].z;
    });
    for (const std::size_t i : order)
    {
        const malloy::math::Vec3& axis = overlay.axes[i];
        const ImVec2 tip(origin.x + static_cast<float>(axis.x) * arm,
                         origin.y - static_cast<float>(axis.y) * arm);
        list.AddLine(origin, tip, widgets::color(palette::outline_dark), px(4.0F));
        list.AddLine(origin, tip, widgets::color(axis_colors[i]), px(2.0F));
        const ImVec2 size = ImGui::CalcTextSize(axis_names[i]);
        const ImVec2 name(origin.x + static_cast<float>(axis.x) * (arm + px(10.0F)) -
                              size.x * 0.5F,
                          origin.y - static_cast<float>(axis.y) * (arm + px(10.0F)) -
                              size.y * 0.5F);
        list.AddText(name, widgets::color(axis_colors[i]), axis_names[i]);
    }

    // What the colors and markers of this domain stand for.
    std::vector<const char*> legend;
    switch (run->scenario->type)
    {
    case run_layer::ScenarioType::NBody3D:
        legend = {"Dots: point masses, drawn at a fixed size", "Lines behind them: trails"};
        break;
    case run_layer::ScenarioType::Particles3D:
        legend = {"Spheres: particles", "Frame: the walls"};
        break;
    case run_layer::ScenarioType::Rigid3D:
        legend = {"Orange: a collision shape", "Purple: no collider, a box of equal inertia"};
        break;
    case run_layer::ScenarioType::Springs3D:
        legend = {"Dots: nodes, drawn at a fixed size",
                  "Springs: red stretched, blue compressed, gray at rest"};
        break;
    case run_layer::ScenarioType::Charges3D:
        legend = {"Dots: red positive, blue negative, gray neutral",
                  "Arrows: yellow electric field, cyan magnetic field"};
        break;
    default:
        break;
    }
    float y = r.y + px(6.0F);
    for (const char* entry : legend)
    {
        if (ImGui::CalcTextSize(entry).x + px(16.0F) <= r.w && y + line < r.y + r.h * 0.4F)
        {
            label(ImVec2(r.x + px(8.0F), y), entry);
            y += line + px(4.0F);
        }
    }
    list.PopClipRect();
}

// --- status bar and splitters -------------------------------------------------------

void Interface::status_bar(const RunView* run, double fps)
{
    begin_region("Status bar", layout_.status, ImGuiWindowFlags_NoScrollbar);
    std::vector<std::string> parts;
    if (run != nullptr)
    {
        const malloy::scenario::Scenario& s = *run->scenario;
        const std::string time = ' ' + run_layer::unit_label(run_layer::dimension::time);
        parts.emplace_back(state_text(run->state));
        parts.push_back("Tick " + std::to_string(run->tick) + " / " +
                        std::to_string(run->end_tick));
        parts.push_back("Time " + run_layer::format_number(run->time) + time);
        parts.push_back("Fixed timestep " + run_layer::format_number(s.simulation.dt) + time);
        parts.push_back("Seed: " + run_layer::seed_text(s));
        parts.emplace_back("Units: normalized (default)");
        if (run->modified)
        {
            parts.emplace_back("Modified from file");
        }
    }
    else
    {
        parts.emplace_back("No scenario loaded");
    }
    parts.push_back(std::to_string(static_cast<int>(std::lround(std::clamp(fps, 0.0, 99999.0)))) +
                    " fps");
    bool first = true;
    for (const std::string& part : parts)
    {
        // A separator before each part, but not at the start of a line.
        const std::string joined = "|  " + part;
        const bool follows =
            !first && widgets::same_line_if_fits(ImGui::CalcTextSize(joined.c_str()).x);
        widgets::text(follows ? joined : part, palette::secondary);
        if (part[0] == 'U' && ImGui::IsItemHovered())
        {
            ImGui::SetTooltip("%s", "L, M, T and Q are the world's own units of length, mass, "
                                    "time and charge.");
        }
        first = false;
    }
    status_height_ = ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y +
                     ImGui::GetStyle().WindowPadding.y;
    ImGui::EndChild();
}

void Interface::splitters()
{
    struct Edge
    {
        const char* id;
        Rect rect;
        float PanelSizes::* size;
        bool across; // moves left and right
        float sign;  // of the size for a movement right or down
    };
    const std::array<Edge, 3> edges{
        Edge{"resize objects", layout_.left_splitter, &PanelSizes::left, true, 1.0F},
        Edge{"resize inspector", layout_.right_splitter, &PanelSizes::right, true, -1.0F},
        Edge{"resize readouts", layout_.bottom_splitter, &PanelSizes::bottom, false, -1.0F}};
    for (const Edge& edge : edges)
    {
        if (!has(edge.rect))
        {
            continue;
        }
        ImGui::SetCursorScreenPos(ImVec2(edge.rect.x, edge.rect.y));
        ImGui::InvisibleButton(edge.id, ImVec2(edge.rect.w, edge.rect.h),
                               ImGuiButtonFlags_EnableNav);
        const bool active = ImGui::IsItemActive();
        const bool hovered = ImGui::IsItemHovered();
        if (active || hovered)
        {
            ImGui::SetMouseCursor(edge.across ? ImGuiMouseCursor_ResizeEW
                                              : ImGuiMouseCursor_ResizeNS);
        }
        if (ImGui::IsItemActivated())
        {
            drag_from_ = clamp_sizes(sizes_);
        }
        if (active && drag_from_ && ImGui::IsMouseDown(ImGuiMouseButton_Left))
        {
            const ImVec2 moved = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0.0F);
            sizes_ = *drag_from_;
            sizes_.*edge.size += edge.sign * (edge.across ? moved.x : moved.y) / scale_;
            sizes_ = clamp_sizes(sizes_);
        }
        const ImGuiKey less = edge.across ? ImGuiKey_LeftArrow : ImGuiKey_UpArrow;
        const ImGuiKey more = edge.across ? ImGuiKey_RightArrow : ImGuiKey_DownArrow;
        if (widgets::focused_item_owns({less, more}))
        {
            const float by = (ImGui::IsKeyPressed(more) ? 16.0F : 0.0F) -
                             (ImGui::IsKeyPressed(less) ? 16.0F : 0.0F);
            sizes_ = clamp_sizes(sizes_);
            sizes_.*edge.size += edge.sign * by;
            sizes_ = clamp_sizes(sizes_);
        }
        // A short grip in the middle, so the gap reads as something to drag.
        const ImVec2 middle(edge.rect.x + edge.rect.w * 0.5F, edge.rect.y + edge.rect.h * 0.5F);
        const float along = px(18.0F);
        const float thick = px(1.5F);
        ImGui::GetWindowDrawList()->AddRectFilled(
            ImVec2(middle.x - (edge.across ? thick : along),
                   middle.y - (edge.across ? along : thick)),
            ImVec2(middle.x + (edge.across ? thick : along),
                   middle.y + (edge.across ? along : thick)),
            widgets::color(active || hovered ? palette::focus : palette::edge), px(1.5F));
    }
}
} // namespace viewer
