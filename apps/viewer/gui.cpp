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
constexpr const char* ended_words = "Reset starts it again.";

struct NamedAngle
{
    const char* name;
    Angle angle;
};
// In the order of their keys, 1 to 4.
constexpr std::array<NamedAngle, 4> angles{
    NamedAngle{"Top", Angle::Top}, NamedAngle{"Front", Angle::Front},
    NamedAngle{"Side", Angle::Side}, NamedAngle{"Angled", Angle::Angled}};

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

// The time with as many digits after the point as the timestep has, so that it
// keeps its width while it counts. Only zeros that format_number() dropped are
// put back: never past six significant digits.
std::string steady_time(double time, double dt)
{
    std::string s = run_layer::format_number(time);
    const std::string step = run_layer::format_number(dt);
    const auto decimals = [](const std::string& text) {
        const std::size_t point = text.find('.');
        return point == std::string::npos ? std::size_t{0} : text.size() - point - 1;
    };
    if (!std::isfinite(time) || s.find('e') != std::string::npos ||
        step.find('e') != std::string::npos)
    {
        return s;
    }
    std::size_t significant = 0;
    for (const char c : s)
    {
        significant += c >= (significant > 0 ? '0' : '1') && c <= '9' ? 1U : 0U;
    }
    for (std::size_t d = decimals(s); d < decimals(step) && significant < 6; ++d)
    {
        s += s.find('.') == std::string::npos ? ".0" : "0";
        significant += significant > 0 ? 1U : 0U;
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
    focus_fold_ = 0;
    shapeless_.reset();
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
    in.run_bar_height = run_bar_height_ > 0.0F ? run_bar_height_ : px(88.0F);
    in.status_height = status_height_ > 0.0F ? status_height_ : px(26.0F);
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
            objects(run, true);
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
    form_shown_ = std::exchange(form_drawn_, false); // for the run bar of the next frame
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
    else if (ImGui::IsKeyPressed(ImGuiKey_Tab, false) &&
             ImGui::GetCurrentContext()->NavId == 0 && !popup)
    {
        // Nothing has the focus, as after the first picker is closed, and the
        // toolkit then has no place to go on from: begin at the beginning.
        focus_request_ = Panel::RunBar;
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
                                  !widgets::focus_rests() &&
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
    for (std::size_t i = 0; i < angles.size(); ++i)
    {
        if (key(static_cast<ImGuiKey>(ImGuiKey_1 + static_cast<int>(i))) ||
            key(static_cast<ImGuiKey>(ImGuiKey_Keypad1 + static_cast<int>(i))))
        {
            actions.look_from = angles[i].angle;
        }
    }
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
    begin_region("Run bar", layout_.run_bar, ImGuiWindowFlags_NoScrollbar);
    focus_requested(Panel::RunBar);
    widgets::Flow flow{ImGui::GetFrameHeight(), ImGui::GetStyle().ItemSpacing.x};
    scenario_row(run, actions, flow);
    flow.new_row();
    run_row(run, actions, flow);
    note_focus(Panel::RunBar);
    widgets::panel_edge(layout_.run_bar, false);
    run_bar_height_ = flow.bottom() + ImGui::GetStyle().WindowPadding.y - layout_.run_bar.y;
    ImGui::EndChild();
}

// Which scenario this is, and what belongs to the program.
void Interface::scenario_row(const RunView* run, Actions& actions, widgets::Flow& flow)
{
    flow.next(widgets::button_width("Scenarios"));
    if (widgets::button("Scenarios"))
    {
        open_picker();
        actions.pause = true;
    }
    widgets::tip("Choose another scenario (Ctrl+T)");
    flow.next(widgets::button_width("Open..."));
    if (widgets::button("Open..."))
    {
        actions.open_file = true;
        actions.pause = true;
    }
    widgets::tip("Open a scenario file (Ctrl+O)");

    const std::string file = run != nullptr ? run_layer::file_name(run->path) : std::string{};
    const std::string name =
        run != nullptr ? run_layer::title(file) : std::string{"No scenario loaded"};
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float view = widgets::button_width("View");
    const float tail = view + gap + widgets::button_width("Help");
    const float name_width = widgets::text_width(name, widgets::title_size);
    const float end = ImGui::GetWindowPos().x + ImGui::GetWindowWidth() -
                      ImGui::GetStyle().WindowPadding.x;
    float free = flow.room() - tail - px(24.0F);
    const bool beside = free >= std::min(name_width, px(110.0F));
    const float top = flow.bottom() - ImGui::GetFrameHeight();
    const auto program_buttons = [this] {
        view_menu();
        ImGui::SameLine();
        if (widgets::button("Help"))
        {
            help_open_ = true;
        }
        widgets::tip("Keys, units and what this is made with (F1)");
    };
    if (!beside) // a very narrow window: the name has the next line to itself
    {
        flow.next(tail);
        program_buttons();
        flow.new_row();
        free = flow.room();
    }

    // The name, and then what there is room for, the most useful first.
    flow.skip(beside ? px(8.0F) : 0.0F);
    const std::string shown = widgets::elided(name, free, widgets::title_size);
    flow.words(shown, widgets::title_size, palette::text);
    widgets::tip(run != nullptr ? run->path.c_str() : name.c_str());
    free -= widgets::text_width(shown, widgets::title_size);
    const auto also = [&](const std::string& words, const Rgb& ink) {
        const float width = widgets::text_width(words, widgets::small_size);
        if (width + gap + px(8.0F) > free)
        {
            return false;
        }
        flow.skip(px(8.0F));
        flow.words(words, widgets::small_size, ink);
        free -= width + gap + px(8.0F);
        return true;
    };
    modified_shown_ = false;
    pending_shown_ = false;
    if (run != nullptr)
    {
        modified_shown_ = run->modified && also("Modified from file", palette::warning);
        if (!form_shown_ && settings_changed(*run))
        {
            pending_shown_ = also("Settings not applied", palette::warning);
        }
        if (also(run_layer::domain_name(run_layer::domain_of(run->scenario->type)),
                 palette::secondary))
        {
            also(file, palette::secondary);
        }
    }
    if (beside)
    {
        widgets::place(end - tail, top);
        program_buttons();
    }
}

// The run, and nothing else.
void Interface::run_row(const RunView* run, Actions& actions, widgets::Flow& flow)
{
    const bool loaded = run != nullptr;
    const RunState state = loaded ? run->state : RunState::Ready;
    const bool can_step = loaded && (state == RunState::Ready || state == RunState::Paused);
    const bool running = loaded && state == RunState::Running;
    const bool over = state == RunState::Finished || state == RunState::Failed;
    played_ = played_ || running;
    // One blue button at a time: while settings wait to be applied, and the
    // button that does it is there to see, that is the one.
    const bool first = !loaded || !form_shown_ || !settings_changed(*run);
    const widgets::ButtonKind primary =
        first ? widgets::ButtonKind::Primary : widgets::ButtonKind::Plain;
    // A tooltip names the key only while the key works.
    const auto key_tip = [this](const char* words, const char* key) {
        widgets::tip((single_keys_ ? std::string{words} + " (" + key + ")" : std::string{words})
                         .c_str());
    };

    // One control that plays and pauses, so it keeps its place and the focus.
    const float play_width = px(104.0F);
    flow.next(play_width);
    if (can_step && focus_play_ &&
        !ImGui::IsPopupOpen(nullptr,
                            ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
    {
        focus_play_ = false;
        widgets::focus_next_item();
    }
    if (widgets::button(running ? "Pause###play" : "Play###play", running || can_step,
                        primary,
                        running ? widgets::Icon::Pause : widgets::Icon::Play, play_width))
    {
        (running ? actions.pause : actions.play) = true;
    }
    key_tip(running ? "Pause the run" : "Play the run", "Space");
    flow.next(widgets::button_width("Step", widgets::Icon::Step));
    ImGui::PushItemFlag(ImGuiItemFlags_ButtonRepeat, true);
    if (widgets::button("Step", can_step, widgets::ButtonKind::Plain, widgets::Icon::Step))
    {
        actions.step = true;
    }
    ImGui::PopItemFlag();
    key_tip("Take one step", "N");
    flow.next(widgets::button_width("Reset", widgets::Icon::Reset));
    if (widgets::button("Reset", loaded,
                        over ? primary : widgets::ButtonKind::Plain,
                        widgets::Icon::Reset))
    {
        actions.reset = true;
    }
    key_tip("Back to step 0", "R");

    // The speed of playback, as one item, so that it never breaks in two.
    const int exponent = loaded ? run->speed_exponent : 0;
    const std::string speed = speed_text(exponent);
    const float label = widgets::text_width("Speed", widgets::small_size);
    const float value = widgets::text_width("1/64x");
    const float side = px(28.0F);
    const float close = px(4.0F);
    flow.skip(px(4.0F));
    flow.next(label + 2.0F * (side + close) + px(8.0F) + value);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float middle = (ImGui::GetFrameHeight() - ImGui::GetTextLineHeight()) * 0.5F;
    widgets::place(at.x, at.y + middle + px(1.5F));
    widgets::small("Speed");
    widgets::tip("Changes playback only. The fixed timestep does not change.");
    widgets::place(at.x + label + px(8.0F), at.y);
    if (widgets::button("-##slower", loaded && exponent > -max_speed_exponent,
                        widgets::ButtonKind::Plain, widgets::Icon::None, side))
    {
        actions.speed_exponent = exponent - 1;
    }
    key_tip("Half the playback speed", "[");
    widgets::place(at.x + label + px(8.0F) + side + close +
                       (value - widgets::text_width(speed)) * 0.5F,
                   at.y + middle);
    widgets::text(speed);
    widgets::place(at.x + label + px(8.0F) + side + 2.0F * close + value, at.y);
    if (widgets::button("+##faster", loaded && exponent < max_speed_exponent,
                        widgets::ButtonKind::Plain, widgets::Icon::None, side))
    {
        actions.speed_exponent = exponent + 1;
    }
    key_tip("Twice the playback speed", "]");

    if (loaded)
    {
        run_progress(*run, flow);
        run_messages(*run, flow);
    }
}

// Where the run is: the time, a bar when there is room for one, the step and
// the state. Each keeps its width, so nothing moves while it counts.
void Interface::run_progress(const RunView& run, widgets::Flow& flow)
{
    const std::string time = steady_time(run.time, run.scenario->simulation.dt);
    const std::string unit = run_layer::unit_label(run_layer::dimension::time);
    const std::string last = std::to_string(run.end_tick);
    const std::string step = "Step " + std::to_string(run.tick) + " of " + last;
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float time_width =
        widgets::text_width("Time", widgets::small_size) + gap +
        std::max(widgets::text_width(time, widgets::title_size),
                 widgets::text_width("00.000", widgets::title_size)) +
        gap + widgets::text_width(unit, widgets::small_size);
    const float step_width =
        widgets::text_width("Step " + last + " of " + last, widgets::small_size);
    const float state_width = widgets::text_width("Running behind");
    const float apart = px(4.0F); // more than the space between two controls

    flow.skip(2.0F * apart);
    if (flow.room() < time_width + step_width + state_width + 2.0F * (gap + apart))
    {
        flow.new_row(); // all of it together
    }
    flow.next(time_width);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float middle = (ImGui::GetFrameHeight() - ImGui::GetTextLineHeight()) * 0.5F;
    widgets::place(at.x, at.y + middle + px(1.5F));
    widgets::small("Time");
    ImGui::SameLine(0.0F, gap);
    widgets::place(ImGui::GetCursorScreenPos().x, at.y + middle - px(3.0F));
    {
        const widgets::Sized sized(widgets::title_size);
        widgets::text(time);
    }
    ImGui::SameLine(0.0F, gap);
    widgets::place(ImGui::GetCursorScreenPos().x, at.y + middle + px(1.5F));
    widgets::small(unit);

    // The bar leaves room for what is said when the run ends.
    const float rest = step_width + state_width + 2.0F * (gap + apart) + gap + apart +
                       widgets::text_width(ended_words, widgets::small_size);
    const float bar = std::min(flow.room() - apart - gap - apart - rest, px(280.0F));
    if (bar >= px(80.0F))
    {
        flow.skip(apart);
        const float thick = px(6.0F);
        flow.next(bar, thick);
        const ImVec2 from = ImGui::GetCursorScreenPos();
        ImDrawList& list = *ImGui::GetWindowDrawList();
        list.AddRectFilled(from, ImVec2(from.x + bar, from.y + thick),
                           widgets::color(palette::line), px(3.0F));
        const double part = run.end_tick > 0 ? static_cast<double>(run.tick) /
                                                   static_cast<double>(run.end_tick)
                                             : 1.0;
        const float done = bar * static_cast<float>(std::clamp(part, 0.0, 1.0));
        if (done > 0.0F)
        {
            list.AddRectFilled(from, ImVec2(from.x + done, from.y + thick),
                               widgets::color(palette::focus), px(3.0F));
        }
    }
    flow.skip(apart);
    flow.words(step, widgets::small_size, palette::secondary, step_width);
    flow.skip(apart);
    const bool behind = run.behind && run.state == RunState::Running;
    flow.words(behind ? "Running behind" : state_text(run.state), widgets::text_size,
               behind                          ? palette::warning
               : run.state == RunState::Failed ? palette::error
                                               : palette::text,
               state_width);
    if (behind)
    {
        widgets::tip("This computer cannot keep up with the playback speed. Every step is still "
                     "taken, only later.");
    }
}

void Interface::run_messages(const RunView& run, widgets::Flow& flow)
{
    // One that is wider than the window wraps on lines of its own.
    const auto message = [&flow](const std::string& words, const Rgb& ink) {
        flow.skip(px(4.0F));
        const float width = widgets::text_width(words, widgets::small_size);
        if (width <= flow.room())
        {
            flow.words(words, widgets::small_size, ink);
            return;
        }
        flow.paragraph(words, widgets::small_size, ink);
    };
    if (run.state == RunState::Finished)
    {
        message(ended_words, palette::secondary);
    }
    if (run.state == RunState::Failed)
    {
        message("Error: step " + std::to_string(run.tick + 1) +
                    " failed: " + status_sentence(run.failure) +
                    ". The view shows step " + std::to_string(run.tick) +
                    ", the last one that succeeded. Reset starts again.",
                palette::error);
    }
    if (run.modified && !modified_shown_)
    {
        message("Modified from file", palette::warning);
    }
    if (!form_shown_ && settings_changed(run) && !pending_shown_)
    {
        message("Settings not applied", palette::warning);
    }
    if (run.dropped > 0)
    {
        message("Warning: " + std::to_string(run.dropped) +
                    " drawing items are left out, because their values are not finite",
                palette::warning);
    }
}

void Interface::view_menu()
{
    if (widgets::button("View"))
    {
        ImGui::OpenPopup("View menu");
    }
    widgets::tip("Panels, text size and keys");
    // Under the button and against the right edge, where all of it is in sight.
    ImGui::SetNextWindowPos(ImVec2(layout_.run_bar.w - ImGui::GetStyle().WindowPadding.x,
                                   ImGui::GetItemRectMax().y + px(4.0F)),
                            ImGuiCond_Always, ImVec2(1.0F, 0.0F));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(12.0F), px(12.0F)));
    const bool open = ImGui::BeginPopup("View menu");
    ImGui::PopStyleVar();
    if (!open)
    {
        return;
    }
    widgets::small("Panels");
    widgets::checkbox("Objects", show_left_);
    widgets::checkbox("Inspector and Scenario", show_right_);
    widgets::checkbox("Readouts and plot", show_bottom_);
    if (widgets::button("Standard panel sizes"))
    {
        sizes_ = PanelSizes{};
    }
    widgets::group_gap();
    widgets::small("Size of text and controls");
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
    widgets::group_gap();
    widgets::small("Look of the world");
    struct Choice
    {
        const char* name;
        LookChoice choice;
        const char* meaning;
    };
    for (const Choice& c :
         {Choice{"Automatic", LookChoice::Automatic, "Simpler when this computer is too slow"},
          Choice{"Full", LookChoice::Full, "Light, shadows and a sky, however slow it gets"},
          Choice{"Simple", LookChoice::Simple, "Plain shapes on a plain background"}})
    {
        if (ImGui::RadioButton(c.name, look_choice_ == c.choice))
        {
            look_choice_ = c.choice;
        }
        widgets::tip(c.meaning);
        if (c.choice != LookChoice::Simple)
        {
            ImGui::SameLine();
        }
    }
    widgets::checkbox("Points at true size", true_size_);
    widgets::tip("A point has no size. Without this it is drawn as a ball, larger for more mass.");
    widgets::group_gap();
    widgets::small("Keys");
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

    view_controls(*run, actions);
    start_cue(*run);
    note_focus(Panel::View);
    ImGui::EndChild();
}

// Over the lower left corner of the view: two buttons and then the boxes, on a
// second line where one has no room for all of them.
void Interface::view_controls(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.view;
    const float pad = px(8.0F);
    const float line = ImGui::GetFrameHeight();
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const auto box_width = [line](const char* label) {
        return line + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(label).x;
    };
    const float buttons = widgets::button_width("Fit") + gap + widgets::button_width("Look from");
    const float boxes =
        box_width("Auto-fit") + (run.leaves_trails ? gap + box_width("Trails") : 0.0F);
    const bool two_lines = pad + buttons + gap + boxes + pad > r.w;
    const float width = two_lines ? std::max(buttons, boxes) : buttons + gap + boxes;
    const float height = two_lines ? 2.0F * line + gap : line;
    const ImVec2 corner(r.x + pad, r.y + r.h - height - pad);
    const float edge = px(4.0F);
    view_controls_width_ = pad + width + 2.0F * edge;
    view_controls_height_ = pad + height + edge;
    ImGui::GetWindowDrawList()->AddRectFilled(
        ImVec2(corner.x - edge, corner.y - edge),
        ImVec2(corner.x + width + 2.0F * edge, corner.y + height + edge),
        widgets::color(palette::panel), px(4.0F));
    widgets::place(corner.x, corner.y);
    if (widgets::button("Fit"))
    {
        actions.refit = true;
    }
    widgets::tip(single_keys_ ? "Show everything (F)" : "Show everything");
    ImGui::SameLine();
    if (widgets::button("Look from"))
    {
        ImGui::OpenPopup("Look from menu");
    }
    widgets::tip(single_keys_ ? "From the top, front, side or at an angle (1 to 4)"
                              : "From the top, front, side or at an angle");
    // Upwards, where it covers the scene and not the numbers.
    ImGui::SetNextWindowPos(
        ImVec2(ImGui::GetItemRectMin().x, ImGui::GetItemRectMin().y - px(4.0F)),
        ImGuiCond_Always, ImVec2(0.0F, 1.0F));
    look_menu(actions);
    if (two_lines)
    {
        widgets::place(corner.x, corner.y + line + gap);
    }
    else
    {
        ImGui::SameLine();
    }
    bool auto_fit = run.auto_fit;
    if (widgets::checkbox("Auto-fit", auto_fit))
    {
        actions.toggle_auto_fit = true;
    }
    widgets::tip(single_keys_ ? "Keep everything in view while it moves (A)"
                              : "Keep everything in view while it moves");
    if (run.leaves_trails)
    {
        ImGui::SameLine();
        widgets::checkbox("Trails", trails_);
        widgets::tip(single_keys_ ? "Lines where each body has been (T)"
                                  : "Lines where each body has been");
    }
}

void Interface::look_menu(Actions& actions)
{
    if (!ImGui::BeginPopup("Look from menu"))
    {
        return;
    }
    for (std::size_t i = 0; i < angles.size(); ++i)
    {
        const ImVec2 at = ImGui::GetCursorScreenPos();
        const float high = px(26.0F);
        ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign, ImVec2(0.0F, 0.5F));
        if (ImGui::Selectable(angles[i].name, false, ImGuiSelectableFlags_None,
                              ImVec2(px(120.0F), high)))
        {
            actions.look_from = angles[i].angle;
        }
        ImGui::PopStyleVar();
        if (single_keys_)
        {
            const std::string key = std::to_string(i + 1);
            ImGui::GetWindowDrawList()->AddText(
                ImVec2(at.x + px(108.0F), at.y + (high - ImGui::GetTextLineHeight()) * 0.5F),
                widgets::color(palette::secondary), key.c_str());
        }
    }
    ImGui::EndPopup();
}

// A word to someone who has not started a run yet.
void Interface::start_cue(const RunView& run)
{
    const Rect& r = layout_.view;
    if (played_ || run.state != RunState::Ready)
    {
        return;
    }
    const char* const words =
        single_keys_ ? "Press Play, or Space, to start" : "Press Play to start";
    const ImVec2 size = ImGui::CalcTextSize(words);
    const float pad = px(8.0F);
    const ImVec2 at(r.x + (r.w - size.x) * 0.5F,
                    r.y + r.h - view_controls_height_ - size.y - px(24.0F));
    if (size.x + 2.0F * pad > r.w || at.y < r.y + r.h * 0.4F)
    {
        return; // the scene needs the room more
    }
    ImGui::GetWindowDrawList()->AddRectFilled(
        ImVec2(at.x - pad, at.y - pad), ImVec2(at.x + size.x + pad, at.y + size.y + pad),
        widgets::color(palette::panel), px(4.0F));
    widgets::place(at.x, at.y);
    widgets::text(words);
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

// What the colors and markers of this domain stand for, where the scene does
// not say it by itself.
std::vector<const char*> Interface::legend(const RunView& run)
{
    const run_layer::Scenario& s = *run.scenario;
    switch (s.type)
    {
    case run_layer::ScenarioType::NBody3D:
        return {true_size_ ? "Dots: bodies, which are points"
                           : "Sizes and looks of bodies are for show: each is a point",
                "Lines behind them: trails"};
    case run_layer::ScenarioType::Particles3D:
        return {"Frame: the walls"};
    case run_layer::ScenarioType::Rigid3D:
        if (!shapeless_)
        {
            shapeless_ = false;
            const std::size_t bodies = run_layer::count(s, run_layer::EntityKind::Body);
            for (std::size_t i = 0; i < bodies && !*shapeless_; ++i)
            {
                shapeless_ =
                    run_layer::summary(s, Entity{run_layer::EntityKind::Body, i}) == "No collider";
            }
        }
        return *shapeless_ ? std::vector<const char*>{"Purple: no collision shape, drawn as a "
                                                      "box of equal inertia"}
                           : std::vector<const char*>{};
    case run_layer::ScenarioType::Springs3D:
        return {"Balls: nodes, which are points",
                "Springs: red stretched, blue compressed, gray at rest"};
    case run_layer::ScenarioType::Charges3D:
        return {"Charges: red positive, blue negative, gray neutral",
                "Arrows: yellow electric field, cyan magnetic field"};
    default:
        return {};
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
    // Above the view's controls where they reach under it.
    const float reach = arm + px(20.0F);
    const float lift = view_controls_width_ + 2.0F * reach > r.w ? view_controls_height_ : 0.0F;
    const ImVec2 origin(r.x + r.w - reach, r.y + r.h - reach - lift);
    constexpr std::array<Rgb, 3> axis_colors{Rgb{255, 138, 138}, Rgb{140, 224, 161},
                                             Rgb{142, 197, 255}};
    constexpr std::array<const char*, 3> axis_names{"x", "y", "z"};
    std::array<std::size_t, 3> order{0, 1, 2}; // farthest first
    std::sort(order.begin(), order.end(), [&overlay](std::size_t a, std::size_t b) {
        return overlay.axes[a].z < overlay.axes[b].z;
    });
    const bool room_for_axes = lift + 2.0F * reach <= r.h;
    for (const std::size_t i : order)
    {
        if (!room_for_axes)
        {
            break;
        }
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

    // Under each other in the upper left corner, in small letters, and only all
    // of it: a part would leave the rest unexplained.
    ImFont* const font = ImGui::GetFont();
    const float small = px(widgets::small_size);
    const float row = small + px(4.0F);
    const std::vector<const char*> lines = legend(*run);
    bool fits = row * static_cast<float>(lines.size()) <= r.h * 0.3F;
    for (const char* entry : lines)
    {
        fits = fits && widgets::text_width(entry, widgets::small_size) + px(24.0F) <= r.w;
    }
    float y = r.y + px(8.0F);
    for (const char* entry : fits ? lines : std::vector<const char*>{})
    {
        const ImVec2 where(r.x + px(12.0F), y);
        const float width = widgets::text_width(entry, widgets::small_size);
        list.AddRectFilled(ImVec2(where.x - px(4.0F), y - px(2.0F)),
                           ImVec2(where.x + width + px(4.0F), y + small + px(2.0F)),
                           widgets::color(palette::panel));
        list.AddText(font, small, where, widgets::color(palette::secondary), entry);
        y += row;
    }
    list.PopClipRect();
}

// --- status bar and splitters -------------------------------------------------------

void Interface::status_bar(const RunView* run, double fps)
{
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,
                        ImVec2(ImGui::GetStyle().WindowPadding.x, px(6.0F)));
    begin_region("Status bar", layout_.status, ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleVar();
    const float small = widgets::small_size;
    widgets::Flow flow{px(small), px(6.0F)};
    const auto part = [&](const std::string& words, float width = 0.0F) {
        flow.skip(px(10.0F));
        flow.words(words, small, palette::secondary, width);
    };
    if (run != nullptr)
    {
        const malloy::scenario::Scenario& s = *run->scenario;
        part("Fixed timestep " + run_layer::format_number(s.simulation.dt) + ' ' +
             run_layer::unit_label(run_layer::dimension::time));
        if (s.type == run_layer::ScenarioType::Particles3D) // the only one that draws numbers
        {
            part("Seed: " + run_layer::seed_text(s));
        }
        part("Units: normalized");
        widgets::tip("L, M, T and Q are the world's own units of length, mass, time and "
                     "charge.");
    }
    if (run != nullptr && !run->can_draw_full && look_choice_ != LookChoice::Simple)
    {
        part("Drawn simply: this computer cannot draw the full look");
    }
    else if (run != nullptr && run->detail != Detail::Full &&
             look_choice_ == LookChoice::Automatic)
    {
        part(run->detail == Detail::Low ? "Drawn less sharp, to keep up"
                                        : "Drawn simply, to keep up");
        widgets::tip("View, Look of the world changes this.");
    }
    part(std::to_string(static_cast<int>(std::lround(std::clamp(fps, 0.0, 99999.0)))) + " fps",
         widgets::text_width("0000 fps", small));
    widgets::panel_edge(layout_.status, true);
    status_height_ = flow.bottom() + px(6.0F) - layout_.status.y;
    ImGui::EndChild();
}

void Interface::splitters()
{
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float thin = std::max(std::floor(px(1.0F)), 1.0F);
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
        // The gap belongs to the panels: their color, a line along it, and a
        // short grip that says it can be dragged.
        const Rect& gap = edge.rect;
        const ImVec2 middle(gap.x + gap.w * 0.5F, gap.y + gap.h * 0.5F);
        const auto bar_along = [&](float along, float thick, const Rgb& c, float round) {
            list.AddRectFilled(ImVec2(middle.x - (edge.across ? thick : along),
                                      middle.y - (edge.across ? along : thick)),
                               ImVec2(middle.x + (edge.across ? thick : along),
                                      middle.y + (edge.across ? along : thick)),
                               widgets::color(c), round);
        };
        list.AddRectFilled(ImVec2(gap.x, gap.y), ImVec2(gap.x + gap.w, gap.y + gap.h),
                           widgets::color(palette::panel));
        bar_along((edge.across ? gap.h : gap.w) * 0.5F, thin * 0.5F,
                  active || hovered ? palette::focus : palette::line, 0.0F);
        bar_along(px(14.0F), px(1.5F), active || hovered ? palette::focus : palette::edge,
                  px(1.5F));
    }
}
} // namespace viewer
