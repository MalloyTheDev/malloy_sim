#include "gui.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <string_view>
#include <utility>

#include <imgui.h>
#include <imgui_internal.h> // the windowing keys, and what the focused item is

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

namespace viewer
{
namespace run_layer = malloy::scenario;
using run_layer::EntityKind;
using widgets::px;
using widgets::words_at;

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

bool chord(ImGuiKeyChord key)
{
    return ImGui::IsKeyChordPressed(key);
}

std::string status_sentence(malloy::sim_core::StepStatus status)
{
    return sentence(run_layer::status_text(status));
}
} // namespace

// The time with as many digits after the point as the step size has, so that it keeps
// its width while it counts. Only zeros that format_number() dropped are put back:
// never past six significant digits.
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

bool any_popup()
{
    return ImGui::IsPopupOpen(nullptr,
                              ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel);
}

bool begin_region(const char* id, const Rect& r, const Ground& ground)
{
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, 0U);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(ground.pad), px(ground.pad)));
    const bool shown = ImGui::BeginChild(
        id, ImVec2(std::max(r.w, 1.0F), std::max(r.h, 1.0F)),
        ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_NavFlattened |
            ImGuiChildFlags_None,
        ground.scrolls ? ImGuiWindowFlags_None
                       : ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    // Its ground goes into its own list. The toolkit can put it into that of the window
    // round it, and then what lies under a drawer shows at its edges.
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const ImVec2 from = ImGui::GetWindowPos();
    const ImVec2 to(from.x + ImGui::GetWindowSize().x, from.y + ImGui::GetWindowSize().y);
    const float bar = ImGui::GetScrollMaxY() > 0.0F ? ImGui::GetStyle().ScrollbarSize : 0.0F;
    list.PushClipRect(from, to);
    list.AddRectFilled(from, ImVec2(to.x - bar, to.y), // the toolkit has drawn the bar already
                       widgets::color(palette::panel, ground.solid ? 1.0F : ground.cover),
                       px(ground.round));
    if (ground.edge)
    {
        list.AddRect(from, to, widgets::color(palette::line), px(ground.round));
    }
    list.PopClipRect();
    return shown;
}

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

Interface::Interface(std::string scenarios, std::string scenes, std::string scripts,
                     std::string own)
    : picker_{std::move(scenarios), std::move(scenes)}, own_nodes_{std::move(own)},
      scripts_{std::move(scripts)}
{
}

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

void Interface::select(Id id)
{
    selection_ = id;
    reveal_selection_ = id != malloy::scene::no_id;
    if (reveal_selection_)
    {
        drawer_ = Drawer::Thing;
    }
    else if (drawer_ == Drawer::Thing)
    {
        drawer_ = Drawer::None;
    }
}

void Interface::take_answer(const std::vector<malloy::scene::Problem>& problems)
{
    if (problems.empty())
    {
        attempt_ = Attempt{};
        return;
    }
    attempt_.reason = sentence(problems.front().reason);
}

// A question or a reason takes the place of whatever is open (two dialogs at one level
// would fight for it), with what was to happen after that.
void Interface::clear_dialogs()
{
    help_open_ = false;
    path_open_ = false;
    quit_asked_ = false;
    after_saving_ = false;
    next_script_.reset();
}

void Interface::request(const std::string& path)
{
    // The run waits for the answer.
    clear_dialogs();
    if (is_script_path(path))
    {
        open_script_file(path);
        return;
    }
    if (is_node_path(path))
    {
        open_node_file(path);
        return;
    }
    picker_.request(path, discards());
    pause_wanted_ = picker_.waiting() != nullptr || picker_.problem().has_value();
    if (picker_.problem())
    {
        open_scenes();
    }
}

void Interface::refuse(Problem problem)
{
    clear_dialogs();
    pause_wanted_ = true;
    picker_.refuse(std::move(problem));
    open_scenes();
}

void Interface::ask_path()
{
    path_saves_.reset();
    path_replaces_.clear();
    path_open_ = true;
    path_just_opened_ = true;
}

void Interface::ask_save_path(const SaveAs& wanted)
{
    ask_path();
    path_saves_ = wanted.kind;
    path_ = wanted.name;
}

void Interface::take_saved(const SaveTo& where, const std::string& error)
{
    const std::string& path = where.path;
    if (where.kind == SaveKind::Numbers)
    {
        numbers_said_ = error.empty()
                    ? Said{"The numbers are in " + path, false, ImGui::GetTime() + 6.0}
                    : Said{"The numbers could not be saved. " + sentence(error), true, 0.0};
        return;
    }
    if (where.kind == SaveKind::Node)
    {
        nodes_said_ = error.empty()
                          ? Said{"The node is in " + path, false, ImGui::GetTime() + 8.0}
                          : Said{"The node could not be saved. " + sentence(error), true, 0.0};
        return;
    }
    if (where.kind == SaveKind::Script)
    {
        if (!error.empty())
        {
            after_saving_ = false;
            script_said_ = Said{"The script could not be saved. " + sentence(error), true, 0.0, true};
            return;
        }
        desk_.mark_saved(path);
        script_said_ = Said{"Saved as " + path, false, ImGui::GetTime() + 6.0};
        quit_now_ = after_saving_ && quit_asked_;
        if (after_saving_ && next_script_)
        {
            load_script(std::move(next_script_->text), std::move(next_script_->path));
        }
        clear_dialogs();
        return;
    }
    if (!error.empty())
    {
        after_saving_ = false;
        said_ = Said{"The scene could not be saved. " + sentence(error), true, 0.0, true};
        return;
    }
    said_ = Said{"Saved as " + path, false, ImGui::GetTime() + 6.0};
    if (quit_asked_ && desk_.unsaved())
    {
        after_saving_ = false; // and so the question comes again, about the script
        return;
    }
    if (!after_saving_)
    {
        return;
    }
    after_saving_ = false;
    if (quit_asked_)
    {
        quit_asked_ = false;
        quit_now_ = true;
    }
    else if (const Loaded* const waiting = picker_.waiting())
    {
        // Read again, since it may be the file that has just been written.
        const std::string next = waiting->path;
        if (next.empty())
        {
            picker_.confirm(); // a new scene, which is in no file
            return;
        }
        picker_.request(next, false);
        if (picker_.problem())
        {
            open_scenes();
        }
    }
}

bool Interface::may_close()
{
    const bool ask = unsaved_ || desk_.unsaved();
    if (ask)
    {
        clear_dialogs();
        quit_asked_ = true;
        pause_wanted_ = true;
    }
    return !ask;
}

void Interface::forget_held_keys()
{
    ImGui::GetIO().ClearInputKeys();
    ImGui::GetIO().ClearInputMouse();
}

void Interface::open_scenes()
{
    if (!scenes_open_)
    {
        scenes_open_ = true;
        reveal_choice_ = true;
        picker_.refresh();
        focus_request_ = Part::Left;
    }
    if (layout_.narrow)
    {
        drawer_ = Drawer::None; // one at a time
    }
}

void Interface::run_replaced(const run_layer::Scenario& scenario, bool to_fill)
{
    start_open_ = false;
    selection_ = malloy::scene::no_id;
    hidden_.clear();
    forget_coming_node();
    reveal_selection_ = false;
    filter_.clear();
    plot_tick_.reset();
    ++runs_;
    form_.clear();
    form_errors_.clear();
    form_error_.clear();
    focus_setting_.reset();
    scenes_open_ = false;
    path_open_ = false;
    drawer_ = Drawer::None;
    card_ = Card::None;
    focus_play_ = true;
    open_shelf(to_fill);
    focus_play_ = !to_fill;
    tool_ = Tool::Select;
    tool_marks_ = ToolMarks{};
    press_ = Press::Done;
    shapeless_.reset();
    attempt_ = Attempt{};
    named_ = malloy::scene::no_id;
    turned_ = malloy::scene::no_id;
    kept_ = 0;
    speak_until_ = 0.0;
    said_ = Said{};
    numbers_said_ = Said{};
    nodes_said_ = Said{};
    script_wanted_.reset();
    script_errors_.clear();
    unsaved_ = false;
    quit_asked_ = false;
    after_saving_ = false;
    discards_progress_ = false;
    discards_settings_ = false;
    discards_edits_ = 0;
    discards_copies_ = false;
    // A few bodies in space are told apart by their names. Elsewhere they would only
    // stand in front of each other.
    names_ = (scenario.type == run_layer::ScenarioType::NBody3D &&
              run_layer::count(scenario, EntityKind::Body) <= 12) ||
             scenario.type == run_layer::ScenarioType::Pipes; // they say how much flows
}

Actions Interface::update(const RunView* open, double fps)
{
    const RunView* run = open;
    Actions actions;
    fps_ = fps;
    const RunState state = run != nullptr ? run->run->state() : RunState::Ready;
    unsaved_ = run != nullptr && run->run->unsaved();
    discards_progress_ = run != nullptr && run->run->tick() > 0 && state != RunState::Finished &&
                         state != RunState::Failed && run->run->tick() != run->saved_tick;
    discards_settings_ = run != nullptr && (run->modified || settings_changed(*run));
    discards_edits_ = unsaved_ ? run->run->new_edits() : 0;
    discards_copies_ = run != nullptr && !run->run->copies().empty();
    if (run != nullptr && version_ != run->run->version())
    {
        version_ = run->run->version();
        shapeless_.reset();
    }
    if (run != nullptr && kept_ != run->run->kept())
    {
        kept_ = run->run->kept();
        speak_until_ = ImGui::GetTime() + 8.0;
    }
    if (run == nullptr)
    {
        tab_ = Tab::World;
        drawer_ = Drawer::None;
        card_ = Card::None;
        start_open_ = false;
    }
    else if (selection_ != malloy::scene::no_id && !run->run->worlds().has(selection_))
    {
        select(malloy::scene::no_id);
    }

    const ImGuiIO& io = ImGui::GetIO();
    if (start_open_)
    {
        run = nullptr; // it waits behind the start screen, out of reach
    }
    shortcuts(run, actions);
    if (run == nullptr || tab_ != Tab::Script)
    {
        script_wanted_.reset();
    }
    run = start_open_ ? nullptr : open; // as the keys have it now
    LayoutInput in;
    in.width = io.DisplaySize.x;
    in.height = io.DisplaySize.y;
    in.scale = scale_;
    in.tab = tab_;
    in.left_open = scenes_open_;
    in.right_open = drawer_ != Drawer::None;
    in.start = run == nullptr;
    in.split = split_;
    in.shelf_open = shelf_open_ && run != nullptr;
    layout_ = make_layout(in);
    if (in.shelf_open && layout_.lab.empty() && !in.left_open && !in.right_open &&
        layout_.shelf.empty())
    {
        open_shelf(false);
        said_ = Said{"The window is too low for the things to add.", false, ImGui::GetTime() + 6.0};
    }
    world_focused_ = false; // world(), timeline() and the drawers say so again
    timeline_focused_ = false;
    empty_search_ = false;

    ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0F, 0.0F));
    ImGui::Begin("MalloySim", nullptr, host_flags);
    ImGui::PopStyleVar();

    // The world is made first, so that everything else lies over it. The Tab key goes
    // through the parts in this order too.
    if (run != nullptr)
    {
        start_seen_ = false;
        world(*run, actions);
    }
    else
    {
        start(open, actions);
    }
    top(run, actions);
    if (run != nullptr && tab_ == Tab::Lab)
    {
        lab(run, actions);
    }
    nodes_focused_ = nodes_focused_ && tab_ == Tab::Nodes;
    if (run != nullptr && tab_ == Tab::Nodes)
    {
        nodes(*run, actions);
    }
    script_typing_ = script_typing_ && tab_ == Tab::Script;
    if (run != nullptr && tab_ == Tab::Script)
    {
        script(*run, actions);
    }
    if (run != nullptr)
    {
        notices(*run);
        if (!layout_.tiny)
        {
            top_right(*run, actions);
        }
    }
    if (run != nullptr && !layout_.rail.empty())
    {
        rail(*run);
    }
    if (run != nullptr && !layout_.shelf.empty())
    {
        shelf(*run, actions);
    }
    else
    {
        carried_.reset();
    }
    if (!layout_.left.empty())
    {
        left_drawer(actions);
    }
    if (run != nullptr && !layout_.list.empty())
    {
        build_column(*run, actions);
    }
    else if (run != nullptr && !layout_.right.empty())
    {
        right_drawer(*run, actions);
    }
    if (run != nullptr && card_ != Card::None)
    {
        card(*run, actions);
    }
    if (run != nullptr)
    {
        bar(run, actions);
    }
    dialogs(open, actions);
    ImGui::End();
    actions.quit = actions.quit || quit_now_;
    quit_now_ = false;
    actions.pause = actions.pause || pause_wanted_;
    pause_wanted_ = false;

    // What nobody has taken in two frames has no place to go, and would come as a
    // surprise later.
    focus_request_age_ = focus_request_ && !any_popup() ? focus_request_age_ + 1 : 0;
    if (focus_request_age_ > 2)
    {
        focus_request_.reset();
    }

    widgets::draw_focus_mark();
    was_busy_ = io.WantTextInput || any_popup();
    return actions;
}

// --- keys -------------------------------------------------------------------

// Esc closes what was opened last. When nothing is left the tool goes, and then the
// selection.
void Interface::close_newest()
{
    if (asks())
    {
        quit_asked_ = false;
        picker_.decline();
    }
    else if (next_script_ && !after_saving_)
    {
        next_script_.reset();
    }
    else if (path_open_)
    {
        path_open_ = false;
        after_saving_ = false;
    }
    else if (help_open_)
    {
        help_open_ = false;
    }
    else if (was_busy_ && !empty_search_)
    {
        return; // it has just closed a menu or ended an edit, as the frame began
    }
    else if (card_ != Card::None)
    {
        card_ = Card::None;
    }
    else if (scenes_open_ && (!layout_.left.empty() || drawer_ == Drawer::None))
    {
        scenes_open_ = false;
    }
    else if (start_open_)
    {
        start_open_ = false;
    }
    else if (!layout_.shelf.empty())
    {
        open_shelf(false);
    }
    else if (drawer_ == Drawer::Things && layout_.list.empty())
    {
        drawer_ = Drawer::None;
    }
    else if (tab_ == Tab::Nodes && nodes_focused_ && !here().empty())
    {
        node_desk_.leave();
    }
    else if (tool_ != Tool::Select)
    {
        tool_ = Tool::Select;
    }
    else
    {
        select(malloy::scene::no_id);
    }
}

namespace
{
// A key that did something else is not for what the keyboard is on as well.
void press_nothing()
{
    ImGuiContext& g = *ImGui::GetCurrentContext();
    g.NavActivateId = g.NavActivateDownId = g.NavActivatePressedId = 0;
}
} // namespace

void Interface::shortcuts(const RunView* run, Actions& actions)
{
    const ImGuiIO& io = ImGui::GetIO();
    const bool dialog = path_open_ || help_open_ || asks() ||
                        (next_script_.has_value() && !after_saving_);
    const bool popup = any_popup();

    // Anywhere, a text field included: none of these writes a character.
    if (chord(ImGuiMod_Ctrl | ImGuiKey_Q))
    {
        quit(actions);
    }
    if (press_ == Press::Handle)
    {
        // A hand is on a thing, and nothing else happens until it lets go.
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            press_ = Press::Done;
            actions.grip = Grip{Grip::Act::Cancel, malloy::view3d::Handle::None, {}, false};
        }
        return;
    }
    if (carried_ && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
    {
        carried_.reset();
        tile_done_ = true;
        return;
    }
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

    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
    {
        close_newest();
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
    if (chord(ImGuiMod_Ctrl | ImGuiKey_N))
    {
        open_start();
        return;
    }
    if (chord(ImGuiMod_Ctrl | ImGuiKey_T))
    {
        open_scenes();
        return;
    }
    if (run != nullptr && chord(ImGuiMod_Ctrl | ImGuiKey_S))
    {
        script_typing_ ? save_script(actions) : save(*run, actions);
        return;
    }
    if (run != nullptr && tab_ == Tab::Script && !popup && chord(ImGuiMod_Ctrl | ImGuiKey_Enter))
    {
        script_wanted_ = run->script_last;
        script_back_ = script_typing_;
        press_nothing();
        desk_.hurry();
    }
    nodes_build_ = run != nullptr && tab_ == Tab::Nodes && !popup &&
                   chord(ImGuiMod_Ctrl | ImGuiKey_Enter);
    if (nodes_build_)
    {
        press_nothing();
    }
    if (run != nullptr && chord(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_S))
    {
        save_as(*run, actions);
        return;
    }
    if (chord(ImGuiKey_F6))
    {
        move_focus(1, run);
    }
    else if (chord(ImGuiMod_Shift | ImGuiKey_F6))
    {
        move_focus(-1, run);
    }
    else if (ImGui::IsKeyPressed(ImGuiKey_Tab, false) &&
             ImGui::GetCurrentContext()->NavId == 0 && !popup)
    {
        // Nothing has the focus, as after a drawer is closed, and the toolkit then has
        // no place to go on from: begin at the beginning.
        focus_request_ = Part::Top;
    }

    if (io.WantTextInput || popup || run == nullptr)
    {
        return;
    }
    actions.undo = chord(ImGuiMod_Ctrl | ImGuiKey_Z);
    actions.redo = chord(ImGuiMod_Ctrl | ImGuiKey_Y) ||
                   chord(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Z);
    if (chord(ImGuiKey_Delete) && selection_ != malloy::scene::no_id && !nodes_focused_)
    {
        actions.ask_edit({run->run->worlds().removal(selection_), {}});
    }
    if (single_keys_ && chord(ImGuiMod_Shift | ImGuiKey_A))
    {
        open_shelf(layout_.shelf.empty());
        return;
    }
    if (!single_keys_ || io.KeyMods != 0)
    {
        return;
    }
    const auto key = [](ImGuiKey k, bool repeat = false) { return ImGui::IsKeyPressed(k, repeat); };
    // A button that has the focus keeps the space bar; one that is disabled, or whose
    // focus is not shown, does not.
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    const bool button_has_space = io.NavVisible && g.NavId != 0 &&
                                  (g.NavIdItemFlags & ImGuiItemFlags_Disabled) == 0 &&
                                  !widgets::focus_rests() && !world_focused_ &&
                                  !timeline_focused_;
    if (key(ImGuiKey_Space) && !button_has_space)
    {
        (run->run->moving() ? actions.pause : actions.play) = true;
    }
    actions.step = key(ImGuiKey_N, true);
    if (key(ImGuiKey_H) && can_hide(*run->run, selection_))
    {
        hide(selection_);
    }
    if (key(ImGuiKey_R))
    {
        actions.go_to = 0;
        actions.pause = true;
    }
    if (key(ImGuiKey_RightBracket))
    {
        actions.speed_exponent = run->run->speed_exponent() + 1;
    }
    if (key(ImGuiKey_LeftBracket))
    {
        actions.speed_exponent = run->run->speed_exponent() - 1;
    }
    actions.refit = key(ImGuiKey_F) && !nodes_focused_; // the map has its own
    actions.toggle_auto_fit = key(ImGuiKey_A);
    for (std::size_t i = 0; i < named_angles.size(); ++i)
    {
        if (key(static_cast<ImGuiKey>(ImGuiKey_1 + static_cast<int>(i))) ||
            key(static_cast<ImGuiKey>(ImGuiKey_Keypad1 + static_cast<int>(i))))
        {
            actions.look_from = named_angles[i].angle;
        }
    }
    for (const auto& [tool, digit] : {std::pair{Tool::Select, 5}, std::pair{Tool::Move, 6},
                                      std::pair{Tool::Turn, 7}, std::pair{Tool::Throw, 8},
                                      std::pair{Tool::Size, 9}})
    {
        if ((key(static_cast<ImGuiKey>(ImGuiKey_0 + digit)) ||
             key(static_cast<ImGuiKey>(ImGuiKey_Keypad0 + digit))) &&
            can_use(tool, run))
        {
            tool_ = tool;
        }
    }
    if (key(ImGuiKey_T) && run->run->leaves_trails())
    {
        trails_ = !trails_;
    }
}

bool Interface::focus_requested(Part part)
{
    // Not under a dialog, which keeps the focus until it is closed.
    if (focus_request_ != part || any_popup())
    {
        return false;
    }
    focus_request_.reset();
    widgets::focus_next_item();
    return true;
}

void Interface::note_focus(Part part)
{
    if (ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows))
    {
        focused_part_ = part;
    }
}

namespace
{
bool any_thing(const malloy::scene::Worlds& worlds)
{
    return worlds.count(EntityKind::Body) + worlds.count(EntityKind::Spring) +
               worlds.count(EntityKind::Plane) >
           0;
}
} // namespace

void Interface::move_focus(int direction, const RunView* run)
{
    const bool loaded = run != nullptr;
    // Only parts that have something to put the focus on.
    std::vector<Part> order;
    if (!menu_covered() || (loaded && !layout_.tiny))
    {
        order.push_back(Part::Top);
    }
    order.push_back(loaded ? Part::World : Part::Start);
    if (!layout_.rail.empty())
    {
        order.push_back(Part::Rail);
    }
    if (!layout_.shelf.empty())
    {
        order.push_back(Part::Shelf);
    }
    if (!layout_.lab.empty())
    {
        if (tab_ == Tab::Nodes)
        {
            order.push_back(Part::Divide);
        }
        order.push_back(tab_ == Tab::Script  ? Part::Script
                        : tab_ == Tab::Nodes ? Part::Nodes
                                             : Part::Lab);
    }
    if (!layout_.left.empty())
    {
        order.push_back(Part::Left);
    }
    if (!layout_.list.empty() && loaded && any_thing(run->run->worlds()))
    {
        order.push_back(Part::List);
    }
    if (!layout_.right.empty())
    {
        order.push_back(Part::Right);
    }
    if (card_ != Card::None)
    {
        order.push_back(Part::Card);
    }
    if (loaded)
    {
        order.push_back(Part::Bar);
    }
    const auto here = std::find(order.begin(), order.end(), focused_part_);
    const auto count = static_cast<std::ptrdiff_t>(order.size());
    const std::ptrdiff_t index = here == order.end() ? 0 : here - order.begin();
    focus_request_ = order[static_cast<std::size_t>((index + direction + count) % count)];
}

// --- the top ------------------------------------------------------------------

void Interface::top(const RunView* run, Actions& actions)
{
    if (!over_world())
    {
        // Solid, since there is no world behind it.
        ImGui::GetWindowDrawList()->AddRectFilled(
            ImVec2(0.0F, 0.0F), ImVec2(ImGui::GetIO().DisplaySize.x, layout_.top),
            widgets::color(palette::panel));
    }
    top_left(run, actions);
    if (run != nullptr && !layout_.tiny)
    {
        tabs();
    }
}

bool Interface::menu_covered() const
{
    return !layout_.left.empty() && layout_.left.y < layout_.top;
}

// The menu and which scene this is. An open drawer of scenes stands over it.
void Interface::top_left(const RunView* run, Actions& actions)
{
    if (menu_covered())
    {
        return;
    }
    const float high = px(top_height);
    const std::string whole = run != nullptr ? run->name : std::string{"MalloySim"};
    const char* const state = run != nullptr && run->run->unsaved() ? "Not saved" : "";
    const float more =
        *state != '\0' ? widgets::text_width(state, widgets::small_size) + px(10.0F) : 0.0F;
    // Up to the tabs, or to what else stands in the middle of a small window.
    const float limit = layout_.tiny ? layout_.view.w * 0.5F + high : tabs_left() - px(top_gap);
    const float free = std::clamp(limit - px(top_gap) - high - px(18.0F) - more, px(30.0F),
                                  px(280.0F));
    const std::string name =
        widgets::elided(whole, free, widgets::group_size, Weight::SemiBold);
    const float words = widgets::text_width(name, widgets::group_size, Weight::SemiBold);
    Ground ground;
    ground.solid = !over_world();
    begin_region("Top left",
                 Rect{px(top_gap), px(top_gap), high + words + more + px(18.0F), high}, ground);
    focus_requested(Part::Top);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    if (widgets::icon_button({"Menu", Icon::Menu}))
    {
        ImGui::OpenPopup("Menu items");
    }
    const ImVec2 below(at.x, at.y + high + px(4.0F));
    ImGui::SetNextWindowPos(below);
    // It scrolls where the window is too low for all of it.
    ImGui::SetNextWindowSizeConstraints(
        ImVec2(0.0F, 0.0F),
        ImVec2(FLT_MAX, std::max(ImGui::GetIO().DisplaySize.y - below.y - px(4.0F), px(60.0F))));
    menu(run, actions);
    words_at(at.x + high + px(4.0F), at.y + high * 0.5F, name, widgets::group_size,
             palette::text, Weight::SemiBold);
    widgets::tip(run != nullptr && !run->path.empty() ? run->path.c_str() : whole.c_str());
    if (more > 0.0F)
    {
        words_at(at.x + high + words + px(14.0F), at.y + high * 0.5F, state, widgets::small_size,
                 palette::warning);
        widgets::tip("There are changes that no file has yet (Ctrl+S)");
    }
    note_focus(Part::Top);
    ImGui::EndChild();
}

namespace
{
struct TabName
{
    const char* name;
    Tab tab;
    const char* meaning;
};
constexpr std::array<TabName, 5> tab_names{
    TabName{"World", Tab::World, "The scene, over the whole window"},
    TabName{"Build", Tab::Build, "The same scene with a list of its things and a tall timeline"},
    TabName{"Nodes", Tab::Nodes, "The same scene over the nodes that build things in it"},
    TabName{"Lab", Tab::Lab, "The same scene beside its numbers"},
    TabName{"Script", Tab::Script, "The same scene beside a script that adds things to it"}};

float tab_width(const TabName& tab)
{
    return std::round(widgets::text_width(tab.name, widgets::text_size, Weight::SemiBold) +
                      2.0F * px(14.0F));
}

float tabs_width()
{
    float width = 0.0F;
    for (const TabName& tab : tab_names)
    {
        width += tab_width(tab);
    }
    return width;
}
} // namespace

float Interface::tabs_left() const
{
    return std::round(ImGui::GetIO().DisplaySize.x * 0.5F - tabs_width() * 0.5F);
}

void Interface::tabs()
{
    constexpr auto& all = tab_names;
    const float high = px(top_height);
    const float pad = px(14.0F);
    const float width = tabs_width();
    Ground ground;
    ground.solid = !over_world();
    begin_region("Tabs", Rect{tabs_left(), px(top_gap), width, high}, ground);
    focus_requested(Part::Top); // where the menu is covered
    ImVec2 at = ImGui::GetCursorScreenPos();
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        widgets::place(at.x, at.y);
        const bool here = tab_ == all[i].tab;
        const float wide = tab_width(all[i]);
        if (ImGui::InvisibleButton(all[i].name, ImVec2(wide, high),
                                   ImGuiButtonFlags_EnableNav))
        {
            tab_ = all[i].tab;
        }
        widgets::tip(all[i].meaning);
        ImDrawList& list = *ImGui::GetWindowDrawList();
        const ImVec2 to(at.x + wide, at.y + high);
        const float inset = px(3.0F);
        if (here || ImGui::IsItemHovered())
        {
            list.AddRectFilled(ImVec2(at.x + inset, at.y + inset),
                               ImVec2(to.x - inset, to.y - inset),
                               widgets::color(here ? palette::selected : palette::hovered),
                               px(6.0F));
        }
        if (here)
        {
            list.AddRectFilled(ImVec2(at.x + pad, to.y - inset - px(2.5F)),
                               ImVec2(to.x - pad, to.y - inset - px(0.5F)),
                               widgets::color(palette::focus));
        }
        const Weight weight = here ? Weight::SemiBold : Weight::Medium;
        const float words = widgets::text_width(all[i].name, widgets::text_size, weight);
        words_at(at.x + (wide - words) * 0.5F, at.y + high * 0.5F - px(0.5F), all[i].name,
                 widgets::text_size, here ? palette::text : palette::secondary, weight);
        at.x += wide;
    }
    note_focus(Part::Top);
    ImGui::EndChild();
}

// What was changed can be taken back, and put back. They stand beside an open drawer and
// not under it.
void Interface::top_right(const RunView& run, Actions& actions)
{
    const malloy::scene::Timeline& scene = run.run->scene();
    const float high = px(top_height);
    const float right = layout_.right.empty() || layout_.right.y >= layout_.top
                            ? ImGui::GetIO().DisplaySize.x
                            : layout_.right.x;
    Ground ground;
    ground.solid = !over_world();
    begin_region("Changes", Rect{right - px(top_gap) - 3.0F * high, px(top_gap), 3.0F * high, high},
                 ground);
    ImVec2 at = ImGui::GetCursorScreenPos();
    if (widgets::icon_button({"Save", Icon::Save, "Ctrl+S"}))
    {
        save(run, actions);
    }
    at.x += high;
    widgets::place(at.x, at.y);
    std::string last;
    if (scene.undoes_edit())
    {
        last = scene.undo_words() + '.';
    }
    else if (scene.can_undo())
    {
        const malloy::scene::TimedChange& change = scene.changes().back();
        const std::uint64_t group = change.group;
        const auto first = std::find_if(scene.changes().begin(), scene.changes().end(),
                                        [group](const auto& c) { return c.group == group; });
        last = scene.undo_words() + '.';
        // Names are no part of the run, and taking one back moves nothing.
        const bool moves = std::any_of(first, scene.changes().end(), [](const auto& c) {
            return !std::holds_alternative<malloy::scene::SetName>(c.change);
        });
        if (moves)
        {
            last += " Goes back to step " + grouped(std::min(first->tick, run.run->tick()));
        }
    }
    if (widgets::icon_button({"Undo", Icon::Undo, "Ctrl+Z", last.empty() ? nullptr : last.c_str(),
                              top_height, scene.can_undo()}))
    {
        actions.undo = true;
    }
    widgets::place(at.x + high, at.y);
    if (widgets::icon_button(
            {"Redo", Icon::Redo, "Ctrl+Y", nullptr, top_height, scene.can_redo()}))
    {
        actions.redo = true;
    }
    note_focus(Part::Top);
    ImGui::EndChild();
}

void Interface::menu(const RunView* run, Actions& actions)
{
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(6.0F), px(6.0F)));
    const bool open = ImGui::BeginPopup("Menu items");
    ImGui::PopStyleVar();
    if (!open)
    {
        return;
    }
    ImGui::Dummy(ImVec2(px(310.0F), 0.0F));
    const auto row = [](const char* name, Icon icon, const std::string& right = {},
                        bool enabled = true) {
        const bool pressed = widgets::menu_row(name, icon, right, enabled);
        if (pressed)
        {
            ImGui::CloseCurrentPopup();
        }
        return pressed;
    };
    const auto apart = [] {
        ImGui::Spacing();
        widgets::divider();
        ImGui::Spacing();
    };
    if (row("New scene", Icon::Add, "Ctrl+N"))
    {
        open_start();
    }
    if (row("Scenes", Icon::Scenes, "Ctrl+T"))
    {
        open_scenes();
    }
    if (row("Open a file", Icon::Open, "Ctrl+O"))
    {
        actions.open_file = true;
        actions.pause = true;
    }
    if (row("Save", Icon::Save, "Ctrl+S", run != nullptr))
    {
        save(*run, actions);
    }
    if (row("Save as a new file", Icon::Save, "Ctrl+Shift+S", run != nullptr))
    {
        save_as(*run, actions);
    }
    apart();
    if (layout_.tiny && run != nullptr)
    {
        // What a wider window has at the top and at the right end of the bar.
        for (const auto& [name, tab] :
             {std::pair{"Show the world", Tab::World}, std::pair{"Show Build", Tab::Build},
              std::pair{"Show the nodes", Tab::Nodes}, std::pair{"Show the lab", Tab::Lab}, std::pair{"Show the script", Tab::Script}})
        {
            if (tab != tab_ && row(name, Icon::Right))
            {
                tab_ = tab;
            }
        }
        if (row("Undo", Icon::Undo, "Ctrl+Z", run->run->scene().can_undo()))
        {
            actions.undo = true;
        }
        if (row("Redo", Icon::Redo, "Ctrl+Y", run->run->scene().can_redo()))
        {
            actions.redo = true;
        }
        if (row("What is shown", Icon::Shown))
        {
            card_ = Card::Shown;
        }
        if (row("Camera", Icon::Camera))
        {
            card_ = Card::Camera;
        }
        apart();
    }
    if (!add_in_bar_ && run != nullptr)
    {
        if (row("Add", Icon::Add, single_keys_ ? "Shift+A" : ""))
        {
            open_shelf(true);
        }
    }
    if (!tools_in_bar_ && layout_.rail.empty() && run != nullptr)
    {
        tool_rows(*run);
        apart();
    }
    if (row("Scene settings", Icon::Settings, {}, run != nullptr))
    {
        card_ = Card::Settings;
    }
    const std::size_t copies = run != nullptr ? run->run->copies().size() : 0;
    if (row("Kept copies", Icon::Copies, copies > 0 ? grouped(copies) : std::string{"none"},
            copies > 0))
    {
        card_ = Card::Copies;
    }
    apart();
    size_menu();
    if (widgets::menu_row("Single-key shortcuts", Icon::Keys, single_keys_ ? "on" : "off"))
    {
        single_keys_ = !single_keys_;
    }
    if (row("Help", Icon::Help, "F1"))
    {
        help_open_ = true;
    }
    apart();
    if (row("Quit", Icon::Close, "Ctrl+Q"))
    {
        quit(actions);
    }
    ImGui::EndPopup();
}

// The size of everything, on a line of its own: smaller, how large, larger.
void Interface::size_menu()
{
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float high = px(32.0F);
    const float right = at.x + ImGui::GetContentRegionAvail().x - px(6.0F);
    const float mark = px(17.0F);
    draw_icon(*ImGui::GetWindowDrawList(), Icon::Size,
              ImVec2(at.x + px(10.0F), at.y + (high - mark) * 0.5F), mark,
              widgets::color(palette::secondary));
    words_at(at.x + px(38.0F), at.y + high * 0.5F, "Size of everything", widgets::text_size,
             palette::text);
    const auto here = std::find(ui_percents.begin(), ui_percents.end(), ui_percent_);
    const float side = px(28.0F);
    const float value = widgets::text_width("200 %", widgets::small_size) + px(8.0F);
    widgets::place(right - 2.0F * side - value, at.y + px(2.0F));
    if (widgets::button("-##smaller", here != ui_percents.begin(), widgets::ButtonKind::Plain,
                        Icon::None, side))
    {
        set_ui_percent(*(here - 1));
    }
    const std::string percent = std::to_string(ui_percent_) + " %";
    const float width = widgets::text_width(percent, widgets::small_size);
    words_at(right - side - (value + width) * 0.5F, at.y + high * 0.5F, percent,
             widgets::small_size, palette::secondary);
    widgets::place(right - side, at.y + px(2.0F));
    if (widgets::button("+##larger", here + 1 != ui_percents.end(), widgets::ButtonKind::Plain,
                        Icon::None, side))
    {
        set_ui_percent(*(here + 1));
    }
    widgets::place(at.x, at.y + high);
    ImGui::Dummy(ImVec2(0.0F, px(2.0F)));
}

// --- the world --------------------------------------------------------------------

void Interface::world(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.view;
    if (r.empty())
    {
        return;
    }
    Ground ground;
    ground.cover = 0.0F;
    begin_region("The world", r, ground);
    // All of it is one item, under everything that lies over it.
    focus_requested(Part::World);
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    ImGui::InvisibleButton("world", ImVec2(r.w, r.h),
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_EnableNav);
    const ImGuiIO& io = ImGui::GetIO();
    const bool active = ImGui::IsItemActive();
    const bool left = ImGui::IsMouseDown(ImGuiMouseButton_Left);
    const bool right = ImGui::IsMouseDown(ImGuiMouseButton_Right);
    under_pointer_ = press_ == Press::None && ImGui::IsItemHovered()
                         ? malloy::view3d::handle_at(tool_marks_.handles, tool_marks_.view,
                                                     in_view(io.MousePos.x, io.MousePos.y))
                         : malloy::view3d::Handle::None;
    if (under_pointer_ != malloy::view3d::Handle::None || press_ == Press::Handle)
    {
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    }
    if (ImGui::IsItemActivated())
    {
        dragging_ = false;
        handle_pressed(actions);
    }
    else if (press_ == Press::Handle)
    {
        // Only letting go of the button makes the change. A window that loses the mouse, a
        // dialog that comes up and the Tab key put the thing back.
        const bool there = ImGui::IsMousePosValid();
        actions.grip = Grip{active && there ? Grip::Act::Hold
                            : there && ImGui::IsMouseReleased(ImGuiMouseButton_Left)
                                ? Grip::Act::LetGo
                                : Grip::Act::Cancel,
                            malloy::view3d::Handle::None,
                            there ? in_view(io.MousePos.x, io.MousePos.y) : malloy::math::Vec2{},
                            io.KeyShift};
        press_ = actions.grip->act == Grip::Act::Hold ? Press::Handle : Press::Done;
    }
    if (active && press_ == Press::World && (left || right))
    {
        const ImGuiMouseButton with = left ? ImGuiMouseButton_Left : ImGuiMouseButton_Right;
        const bool panning = right || io.KeyShift;
        ImVec2 moved = io.MouseDelta;
        if (!dragging_)
        {
            dragging_ = ImGui::IsMouseDragPastThreshold(with, px(click_slack));
            // The part of the movement spent deciding it is a drag is not lost.
            moved = dragging_ ? ImGui::GetMouseDragDelta(with, 0.0F) : ImVec2(0.0F, 0.0F);
        }
        (panning ? actions.pan_dx : actions.orbit_dx) = moved.x / scale_;
        (panning ? actions.pan_dy : actions.orbit_dy) = moved.y / scale_;
    }
    if (ImGui::IsItemDeactivated() && press_ == Press::World && !dragging_ &&
        ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
        r.contains(io.MousePos.x, io.MousePos.y))
    {
        actions.click = in_view(io.MousePos.x, io.MousePos.y);
    }
    if (ImGui::IsItemHovered() && io.MouseWheel != 0.0F && press_ != Press::Handle)
    {
        actions.zoom = io.MouseWheel;
    }
    if (widgets::focused_item_owns({ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_UpArrow,
                                    ImGuiKey_DownArrow, ImGuiKey_PageUp, ImGuiKey_PageDown,
                                    ImGuiKey_Space}))
    {
        world_focused_ = true;
        if (press_ != Press::Handle)
        {
            camera_keys(run, actions);
        }
    }
    cue(run);
    if (!active)
    {
        press_ = Press::None;
    }
    note_focus(Part::World);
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
        // Without single-key shortcuts the space bar belongs to the focused item like
        // any other, and here it plays and pauses.
        if (!single_keys_ && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            (run.run->moving() ? actions.pause : actions.play) = true;
        }
    }
}

// What a person has to know at once, one under the other below the scene's name.
void Interface::notices(const RunView& run)
{
    notices_end_ = 0.0F;
    const Playback& now = *run.run;
    const Rect& r = layout_.view;
    struct Notice
    {
        const char* word;
        std::string text;
        const Rgb* color;
    };
    std::vector<Notice> all;
    const RunState state = now.state();
    if (state == RunState::Failed)
    {
        // Water that cannot get out says so itself.
        const auto stuck = now.worlds().stuck();
        all.push_back({"Error",
                       "Step " + grouped(now.tick() + 1) + " failed. " +
                           (stuck ? now.scene().label(stuck->id) + ' ' + stuck->text
                                  : status_sentence(now.failure())) +
                           ". This is step " +
                           grouped(now.tick()) +
                           (now.tick() > 0
                                ? ", the last one that could be taken. Go back to an earlier moment."
                                : ", the start."),
                       &palette::error});
    }
    if (const auto target = now.going_to())
    {
        all.push_back({"", "Going to step " + grouped(*target) + ". This is step " +
                               grouped(now.tick()) + ".",
                       &palette::edge});
    }
    if (state == RunState::Finished)
    {
        all.push_back({"", "The end of this scene. Play goes on from here.", &palette::edge});
    }
    if (run.behind && state == RunState::Running)
    {
        all.push_back({"", "Running behind: this computer cannot keep up with this speed. Every "
                           "step is still taken.",
                       &palette::warning});
    }
    if (run.dropped > 0)
    {
        all.push_back({"Warning",
                       grouped(run.dropped) +
                           " things are not drawn, because their values are not finite.",
                       &palette::warning});
    }
    if (const auto refused = now.scene().refused())
    {
        all.push_back({"Warning",
                       "A change at step " +
                           grouped(now.scene().changes()[refused->change].tick) +
                           " was not made. " + malloy::scene::describe(refused->problem) + '.',
                       &palette::warning});
    }
    if (const auto parted = now.parted())
    {
        all.push_back({"Warning",
                       "By step " + grouped(*parted) +
                           " this run is no longer what it was when it was saved. This computer, "
                           "or this version, computes it a little differently.",
                       &palette::warning});
    }
    for (const Said& said : {said_, numbers_said_})
    {
        if (said.bad || ImGui::GetTime() < said.until)
        {
            all.push_back({said.bad ? "Error" : "", said.text,
                           said.bad ? &palette::error : &palette::edge});
        }
    }
    if (ImGui::GetTime() < speak_until_)
    {
        all.push_back({"", "The later changes are gone from this run. It is kept as it was "
                           "under Kept copies, in the menu.",
                       &palette::edge});
    }
    if (settings_changed(run) && card_ != Card::Settings)
    {
        all.push_back({"", "Changed settings are not used yet", &palette::warning});
    }
    else if (run.modified)
    {
        all.push_back({"", "Settings changed from the file", &palette::warning});
    }
    if (all.empty())
    {
        return;
    }
    const float from = layout_.rail.empty() ? r.x : layout_.rail.x + layout_.rail.w;
    const float width = std::min(r.x + r.w - from - px(16.0F), px(360.0F));
    if (width < px(120.0F))
    {
        return;
    }
    // As high as they turn out to be, and nothing of it takes a press.
    ImGui::SetCursorScreenPos(ImVec2(from + px(8.0F), std::max(r.y, layout_.top) + px(8.0F)));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0F, 0.0F));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.0F, 0.0F, 0.0F, 0.0F));
    ImGui::BeginChild("Notices", ImVec2(width, 0.0F), ImGuiChildFlags_AutoResizeY,
                      ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleColor();
    ImGui::PopStyleVar();
    ImVec2 at = ImGui::GetCursorScreenPos();
    for (const Notice& n : all)
    {
        widgets::place(at.x, at.y);
        at.y += widgets::notice(n.word, n.text, *n.color, width) + px(4.0F);
    }
    widgets::place(at.x, at.y);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
    notices_end_ = at.y + px(4.0F);
    ImGui::EndChild();
}

bool names_fit(const malloy::scene::Worlds& worlds)
{
    return worlds.count(EntityKind::Body) +
               (worlds.pipes() != nullptr ? worlds.count(EntityKind::Spring) : 0U) <=
           most_names;
}

// What the colors and markers of this science stand for, where the world does not say
// it by itself.
std::vector<const char*> Interface::legend(const RunView& run)
{
    const malloy::scene::Worlds& worlds = run.run->worlds();
    std::vector<const char*> lines;
    if (worlds.pipes() != nullptr)
    {
        lines.push_back("Not for designing a real water supply, a dam or a pressure vessel");
    }
    if (const auto gone = hidden_here(worlds); gone > 0)
    {
        hidden_words_ = gone == 1 ? "1 thing is hidden"
                                  : grouped(gone) + " things are hidden";
        lines.push_back(hidden_words_.c_str());
    }
    const auto& far = run.shown->too_far_out();
    if (std::any_of(far.begin(), far.end(),
                    [this](const auto& one) { return !hidden_.contains(one.first); }))
    {
        lines.push_back("Triangle: too far out to be calculated well");
    }
    switch (run.run->type())
    {
    case run_layer::ScenarioType::NBody3D:
        lines.push_back(true_size_ ? "Dots: bodies, which are points"
                                   : "Sizes and looks are for show: each body is a point");
        break;
    case run_layer::ScenarioType::Rigid3D:
        if (!shapeless_)
        {
            const std::vector<Id>& bodies = worlds.ids(EntityKind::Body);
            shapeless_ = std::any_of(bodies.begin(), bodies.end(), [&](Id id) {
                const auto object = worlds.object(id);
                return object && object->kind == run_layer::ObjectKind::RigidBody3 &&
                       !(run_layer::values_of(*object, "radius")[0] > 0);
            });
        }
        if (*shapeless_)
        {
            lines.push_back("Purple: no collision shape, drawn as a box of equal inertia");
        }
        break;
    case run_layer::ScenarioType::Springs3D:
        lines.push_back("Springs: red stretched, blue compressed, gray at rest");
        break;
    case run_layer::ScenarioType::Cars:
        lines.push_back(run.detail == Detail::Simple
                            ? "The width of the road and the size of a car are for show"
                            : "The land, the lanes and the size of a car are for show");
        if (worlds.count(EntityKind::Body) > 1)
        {
            lines.push_back("Cars do not meet: one passes through another");
        }
        break;
    case run_layer::ScenarioType::Pipes:
        lines.push_back("The shapes are for show, and so is the width of a thin pipe");
        break;
    case run_layer::ScenarioType::Charges3D:
        lines.push_back("Charges: red positive, blue negative, gray neutral");
        lines.push_back("Arrows: yellow electric field, cyan magnetic field");
        break;
    default:
        break;
    }
    if (!run.can_draw_full && look_choice_ != LookChoice::Simple)
    {
        lines.push_back("Drawn simply: this computer cannot draw the full look");
    }
    else if (look_choice_ == LookChoice::Automatic && run.detail != Detail::Full)
    {
        lines.push_back(run.detail == Detail::Low ? "Drawn less sharp, to keep up"
                                                  : "Drawn simply, to keep up");
    }
    return lines;
}

void Interface::draw_overlay(const Overlay& overlay, const RunView& run)
{
    const Rect& r = layout_.view;
    if (r.empty())
    {
        return;
    }
    ImDrawList& list = *ImGui::GetBackgroundDrawList();
    list.PushClipRect(ImVec2(r.x, r.y), ImVec2(r.x + r.w, r.y + r.h));
    const auto at = [&r](const malloy::math::Vec2& ndc) {
        return ImVec2(r.x + static_cast<float>((ndc.x + 1.0) * 0.5) * r.w,
                      r.y + static_cast<float>((1.0 - ndc.y) * 0.5) * r.h);
    };
    // Where names stand already. One that would be on top of another is left out until
    // there is room for it; the selected thing's name comes first.
    std::vector<ImVec4> taken;
    const auto tag = [&](ImVec2 where, const std::string& name, const Rgb& ink, bool too_far,
                         const std::string& value = {}) {
        const float side = px(15.0F); // of the mark before the name
        const float mark = too_far ? side + px(4.0F) : 0.0F;
        const float before =
            mark + widgets::text_width(name, widgets::small_size, Weight::Medium) +
            (value.empty() ? 0.0F : px(6.0F));
        const float width =
            before + widgets::text_width(value, widgets::small_size, Weight::SemiBold);
        const float high = widgets::line_height(widgets::small_size);
        where.x = std::clamp(where.x - width * 0.5F, r.x + px(4.0F),
                             std::max(r.x + r.w - width - px(4.0F), r.x + px(4.0F)));
        where.y = std::clamp(where.y - high - px(6.0F), r.y + px(4.0F),
                             std::max(r.y + r.h - high - px(4.0F), r.y + px(4.0F)));
        const ImVec4 box(where.x, where.y, where.x + width, where.y + high);
        const bool free = std::none_of(taken.begin(), taken.end(), [&box](const ImVec4& other) {
            return box.x < other.z && other.x < box.z && box.y < other.w && other.y < box.w;
        });
        if (free)
        {
            taken.push_back(box);
            if (too_far)
            {
                const ImVec2 corner(where.x, where.y + (high - side) * 0.5F);
                list.AddRectFilled(ImVec2(corner.x - px(2.0F), corner.y - px(1.0F)),
                                   ImVec2(corner.x + side + px(2.0F), corner.y + side + px(1.0F)),
                                   widgets::color(palette::outline_dark, 0.75F), px(3.0F));
                draw_icon(list, Icon::TooFar, corner, side, widgets::color(palette::warning));
            }
            if (!name.empty())
            {
                widgets::world_text(list, ImVec2(where.x + mark, where.y), name, ink);
            }
            if (!value.empty())
            {
                widgets::world_text(list, ImVec2(where.x + before, where.y), value,
                                    palette::focus, widgets::small_size, Weight::SemiBold);
            }
        }
    };

    if (overlay.outline && overlay.outline->points.size() >= 2)
    {
        // Far outside the view a point says only which way its edge goes, and the
        // drawing keeps floats, so it is brought nearer first.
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
        const bool too_far = run.shown->too_far_out().contains(selection_);
        const ImVec2 over = at(overlay.outline->label);
        if (overlay.tool.handles.empty())
        {
            tag(over, run.run->scene().label(selection_), palette::focus, too_far,
                overlay.value);
        }
        else if (too_far) // the handles stand where its name would be, and the mark beside them
        {
            tag(ImVec2(over.x - px(34.0F), over.y), {}, palette::focus, true);
        }
    }
    for (const Overlay::Name& name : overlay.names)
    {
        if (name.id != selection_)
        {
            tag(at(name.at), run.run->scene().label(name.id), palette::text, name.too_far,
                name.value);
        }
    }

    draw_tool(overlay.tool);

    // Which way is which, in the lower right corner: letters, not colors alone.
    const float arm = px(26.0F);
    const float reach = arm + px(18.0F);
    const float floor = layout_.shelf.empty() ? r.y + r.h : layout_.shelf.y;
    const ImVec2 origin(r.x + r.w - reach, floor - reach);
    constexpr std::array<Rgb, 3> axis_colors{palette::axis_x, palette::axis_y,
                                             palette::axis_z};
    constexpr std::array<const char*, 3> axis_names{"x", "y", "z"};
    std::array<std::size_t, 3> order{0, 1, 2}; // farthest first
    std::sort(order.begin(), order.end(), [&overlay](std::size_t a, std::size_t b) {
        return overlay.axes[a].z < overlay.axes[b].z;
    });
    const bool room_for_axes = 2.0F * reach <= floor - r.y && r.w >= px(300.0F);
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
        const float width = widgets::text_width(axis_names[i], widgets::small_size);
        const float high = widgets::line_height(widgets::small_size);
        const ImVec2 name(origin.x + static_cast<float>(axis.x) * (arm + px(10.0F)) -
                              width * 0.5F,
                          origin.y - static_cast<float>(axis.y) * (arm + px(10.0F)) -
                              high * 0.5F);
        widgets::world_text(list, name, axis_names[i], axis_colors[i]);
    }

    // In the lower left corner, and only all of it: a part would leave the rest
    // unexplained. That something is hidden is said alone where the rest has no room.
    std::vector<const char*> lines = legend(run);
    const float row = widgets::line_height(widgets::small_size) + px(1.0F);
    const auto takes = [&] {
        const float high = row * static_cast<float>(lines.size());
        const float top = floor - high - px(12.0F);
        const bool by_tools =
            !layout_.rail.empty() && top < layout_.rail.y + layout_.rail.h + px(4.0F);
        return Rect{by_tools ? layout_.rail.x + layout_.rail.w : r.x, top, 0.0F, high};
    };
    const auto fits = [&] {
        legend_ = takes();
        return legend_.h <= (floor - r.y) * 0.3F &&
               std::all_of(lines.begin(), lines.end(), [&](const char* entry) {
                   return legend_.x - r.x + widgets::text_width(entry, widgets::small_size) +
                              (room_for_axes ? 2.0F * reach : 0.0F) + px(28.0F) <=
                          r.w;
               });
    };
    if (!fits())
    {
        // What must be said comes first.
        lines.resize((hidden_here(run.run->worlds()) > 0 ? 1U : 0U) +
                     (run.run->worlds().pipes() != nullptr ? 1U : 0U));
        if (!fits())
        {
            lines.clear();
        }
    }
    const float from = legend_.x;
    float y = legend_.y;
    for (const char* entry : lines)
    {
        legend_.w = std::max(legend_.w, px(14.0F) +
                                            widgets::text_width(entry, widgets::small_size));
        widgets::world_text(list, ImVec2(from + px(14.0F), y), entry, palette::secondary,
                            widgets::small_size, Weight::Regular);
        y += row;
    }
    list.PopClipRect();
}

// --- the bar ------------------------------------------------------------------------

void Interface::bar(const RunView* run, Actions& actions)
{
    Ground ground;
    ground.round = 0.0F;
    ground.solid = true;
    begin_region("Bar", layout_.bar, ground);
    bar_run(run, actions);
    bar_end(run);
    note_focus(Part::Bar);
    ImGui::EndChild();
    timeline(run, actions);
}

// The run: back to the start, play and pause, one step, the time, and the speed.
void Interface::bar_run(const RunView* run, Actions& actions)
{
    const bool loaded = run != nullptr;
    const bool can_step = loaded && run->run->can_step();
    const bool moving = loaded && run->run->moving();
    const auto key = [this](const char* name) { return single_keys_ ? name : nullptr; };
    const float side = px(widgets::bar_button);
    const float y = layout_.bar.y + px(timeline_height) + (px(bar_height) - side) * 0.5F;
    float x = px(8.0F);
    const auto next = [&](float gap = 2.0F) {
        widgets::place(x, y);
        x += side + px(gap);
    };

    next();
    focus_requested(Part::Bar);
    if (widgets::icon_button({"Start", Icon::Start, key("R"), "Back to step 0", widgets::bar_button,
                              loaded && (run->run->tick() > 0 || moving)}))
    {
        actions.go_to = 0;
        actions.pause = true;
    }
    next();
    if (loaded && focus_play_ && !any_popup())
    {
        focus_play_ = false;
        // Shown to a person who came here by the keys, and quietly to one with a mouse.
        widgets::focus_next_item(ImGui::GetIO().NavVisible);
    }
    // One control that plays and pauses, so it keeps its place and the focus.
    if (widgets::icon_button({moving ? "Pause###play" : "Play###play",
                              moving ? Icon::Pause : Icon::Play, key("Space"), nullptr,
                              widgets::bar_button, moving || can_step, false, true}))
    {
        (moving ? actions.pause : actions.play) = true;
    }
    next(10.0F);
    ImGui::PushItemFlag(ImGuiItemFlags_ButtonRepeat, true);
    if (widgets::icon_button({"One step", Icon::Step, key("N"), nullptr, widgets::bar_button,
                              can_step}))
    {
        actions.step = true;
    }
    ImGui::PopItemFlag();
    bar_time(run, x, y);
    bar_speed(run, actions, x, y);
    bar_tools(run, x, y);
}

// The time, and the step under it. Each keeps its width, so nothing moves while it
// counts.
void Interface::bar_time(const RunView* run, float& x, float y)
{
    if (run == nullptr)
    {
        return;
    }
    const Playback& now = *run->run;
    const std::string clock = now.clock_text();
    const std::string time = clock.empty() ? steady_time(now.time(), now.dt()) : clock;
    const std::string unit = clock.empty() ? now.unit(run_layer::dimension::time) : std::string{};
    const std::string step = "step " + grouped(now.tick());
    const float width = std::max(
        widgets::text_width(time, widgets::group_size, Weight::SemiBold),
        widgets::text_width(clock.empty() ? "000.000" : "00 h 00 min", widgets::group_size,
                            Weight::SemiBold));
    words_at(x, y + px(12.0F), time, widgets::group_size, palette::text, Weight::SemiBold);
    words_at(x + widgets::text_width(time, widgets::group_size, Weight::SemiBold) + px(5.0F),
             y + px(12.5F), unit, widgets::small_size, palette::secondary);
    words_at(x, y + px(30.0F), step, widgets::tiny_size, palette::secondary);
    const float wide =
        std::max(width + px(5.0F) + widgets::text_width(unit, widgets::small_size),
                 std::max(widgets::text_width("step 000,000", widgets::tiny_size),
                          widgets::text_width(step, widgets::tiny_size)));
    x += wide + px(14.0F);
}

// How much time of the scene passes for each second of waiting.
void Interface::bar_speed(const RunView* run, Actions& actions, float& x, float y)
{
    if (run == nullptr)
    {
        return;
    }
    const int exponent = run->run->speed_exponent();
    const std::string speed = run->run->speed_text() + " a second";
    const std::string widest = run->run->clock_text().empty()
                                   ? "1/64 " + run->run->unit(run_layer::dimension::time)
                                   : std::string{"15.6 years"};
    const float words = widgets::text_width(widest + " a second");
    const float side = px(widgets::icon_size);
    const float end = layout_.bar.w - bar_end_width(layout_);
    if (x + 2.0F * side + words + px(20.0F) > end)
    {
        return; // the keys still change it
    }
    const auto key = [this](const char* name) { return single_keys_ ? name : nullptr; };
    ImGui::GetWindowDrawList()->AddLine(ImVec2(x, y + px(6.0F)),
                                        ImVec2(x, y + px(34.0F)), widgets::color(palette::line));
    x += px(10.0F);
    const float middle = y + px(widgets::bar_button) * 0.5F;
    widgets::place(x, middle - side * 0.5F);
    if (widgets::icon_button({"Slower", Icon::Slower, key("["), nullptr, widgets::icon_size,
                              exponent > -max_speed_exponent}))
    {
        actions.speed_exponent = exponent - 1;
    }
    x += side;
    const float shown = widgets::text_width(speed);
    words_at(x + (words - shown) * 0.5F, middle, speed, widgets::text_size, palette::text);
    widgets::tip("Changes how fast it is shown. The step size stays the same.");
    x += words;
    widgets::place(x, middle - side * 0.5F);
    if (widgets::icon_button({"Faster", Icon::Faster, key("]"), nullptr, widgets::icon_size,
                              exponent < max_speed_exponent}))
    {
        actions.speed_exponent = exponent + 1;
    }
    x += side + px(10.0F);
}

// At the right: what opens a drawer or a card.
void Interface::bar_end(const RunView* run)
{
    const bool loaded = run != nullptr;
    const float side = px(widgets::bar_button);
    const float y = layout_.bar.y + px(timeline_height) + (px(bar_height) - side) * 0.5F;
    float x = layout_.bar.w - bar_end_width(layout_);
    const auto next = [&] {
        widgets::place(x, y);
        x += side + px(2.0F);
    };
    next();
    const bool column = !layout_.list.empty();
    const bool things = column || drawer_ == Drawer::Things;
    if (widgets::icon_button({"Things in this scene", Icon::Things, nullptr, nullptr,
                              widgets::bar_button, loaded, things}))
    {
        reveal_selection_ = true;
        if (column)
        {
            focus_request_ = Part::List; // it is there already
        }
        else
        {
            drawer_ = things ? Drawer::None : Drawer::Things;
        }
        if (layout_.narrow)
        {
            scenes_open_ = false; // one at a time
        }
    }
    if (layout_.tiny)
    {
        return; // the rest is in the menu
    }
    const auto opens = [&](const char* name, Icon icon, Card which) {
        next();
        if (widgets::icon_button(
                {name, icon, nullptr, nullptr, widgets::bar_button, loaded, card_ == which}))
        {
            card_ = card_ == which ? Card::None : which;
        }
    };
    opens("What is shown", Icon::Shown, Card::Shown);
    opens("Camera", Icon::Camera, Card::Camera);
    next();
    if (widgets::icon_button({"Help", Icon::Help, "F1", nullptr, widgets::bar_button}))
    {
        help_open_ = true;
    }
}

Interface::Marks Interface::change_marks(const Playback& now) const
{
    Marks marks;
    const std::vector<malloy::scene::TimedChange>& changes = now.scene().changes();
    std::uint64_t group = 0;
    for (std::size_t i = 0; i < changes.size(); ++i)
    {
        if (changes[i].group == group)
        {
            continue;
        }
        group = changes[i].group;
        const double part = static_cast<double>(changes[i].tick) /
                            static_cast<double>(std::max<std::uint64_t>(timeline_end_, 1));
        const float x = static_cast<float>(std::clamp(part, 0.0, 1.0)) * layout_.timeline.w;
        if (marks.all.empty() || x - marks.all.back().x >= px(12.0F))
        {
            marks.all.push_back({x, {}});
        }
        marks.all.back().changes.push_back(i);
    }
    return marks;
}

// Where the run is, along the upper edge of the bar. Dragging it, or the arrow keys on
// it, go to another moment.
void Interface::timeline(const RunView* run, Actions& actions)
{
    const Rect& r = layout_.timeline;
    const float top = layout_.bar.y;
    const float bottom = top + px(timeline_height);
    const auto along = [&](float from, float to, const Rgb& c) {
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(from, top), ImVec2(to, bottom), widgets::color(c));
    };
    if (run == nullptr)
    {
        along(0.0F, r.w, palette::line);
        return;
    }
    const Playback& now = *run->run;
    Ground ground;
    ground.cover = 0.0F;
    ground.round = 0.0F;
    const bool tall = !layout_.track.empty();
    ground.solid = tall;
    begin_region("Timeline region", tall ? layout_.track : r, ground);
    widgets::place(r.x, r.y);
    ImGui::InvisibleButton("Timeline", ImVec2(r.w, r.h), ImGuiButtonFlags_EnableNav);
    const bool held = ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left);
    const bool lit = held || ImGui::IsItemHovered();
    // The scale stands still while the handle is held. It would otherwise grow with the
    // step that is asked for, and ask for a later one, in every frame.
    if (!held)
    {
        timeline_end_ = now.end();
    }
    const std::uint64_t end = timeline_end_;
    const auto place_of = [&](std::uint64_t tick) {
        const double part = end > 0 ? static_cast<double>(tick) / static_cast<double>(end) : 1.0;
        return static_cast<float>(std::clamp(part, 0.0, 1.0)) * r.w;
    };
    const auto step_at = [&](float x) {
        const double part = std::clamp(static_cast<double>(x - r.x) / std::max(r.w, 1.0F), 0.0, 1.0);
        return static_cast<std::uint64_t>(std::llround(part * static_cast<double>(end)));
    };
    const float mouse = ImGui::GetIO().MousePos.x;
    if (held)
    {
        actions.go_to = step_at(mouse);
    }
    if (widgets::focused_item_owns({ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_PageUp,
                                    ImGuiKey_PageDown, ImGuiKey_Home, ImGuiKey_End,
                                    ImGuiKey_Space}))
    {
        timeline_focused_ = true;
        const auto pressed = [](ImGuiKey k) { return ImGui::IsKeyPressed(k, true); };
        const std::uint64_t here = now.going_to().value_or(now.tick());
        const std::uint64_t far = std::max<std::uint64_t>(end / 20, 1);
        const auto back = [&](std::uint64_t by) { actions.go_to = here - std::min(by, here); };
        if (pressed(ImGuiKey_LeftArrow))
        {
            back(1);
        }
        else if (pressed(ImGuiKey_RightArrow))
        {
            actions.go_to = here + 1;
        }
        else if (pressed(ImGuiKey_PageDown))
        {
            back(far);
        }
        else if (pressed(ImGuiKey_PageUp))
        {
            actions.go_to = std::max(std::min(here + far, end), here);
        }
        else if (pressed(ImGuiKey_Home))
        {
            actions.go_to = 0;
        }
        else if (pressed(ImGuiKey_End))
        {
            actions.go_to = now.scene().reached();
        }
        if (!single_keys_ && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        {
            (now.moving() ? actions.pause : actions.play) = true;
        }
    }
    const Marks marks = change_marks(now);
    if (lit)
    {
        const std::uint64_t tick = step_at(mouse);
        const std::string clock = now.clock_text(tick);
        std::string words = "Step " + grouped(tick) + ", " +
                            (!clock.empty() ? clock
                                            : run_layer::format_number(now.time_at(tick)) + ' ' +
                                                  now.unit(run_layer::dimension::time));
        for (const Marks::Mark& mark : marks.all)
        {
            if (std::abs(mark.x - (mouse - r.x)) > px(6.0F))
            {
                continue;
            }
            constexpr std::size_t most = 5;
            for (std::size_t i = 0; i < std::min(mark.changes.size(), most); ++i)
            {
                // As it stood when the hand left it, and where it was begun.
                const auto& changes = now.scene().changes();
                std::size_t last = mark.changes[i];
                while (last + 1 < changes.size() && changes[last + 1].group == changes[last].group)
                {
                    ++last;
                }
                words += "\nChanged at step " + grouped(changes[mark.changes[i]].tick) + ": " +
                         now.scene().describe(changes[last].change);
            }
            if (mark.changes.size() > most)
            {
                words += "\nand " + grouped(mark.changes.size() - most) + " more";
            }
        }
        ImGui::SetTooltip("%s", words.c_str());
    }
    note_focus(Part::Bar);
    if (tall)
    {
        along(0.0F, layout_.bar.w, palette::panel); // the thin line has no place here
        track(now, marks, lit);
        ImGui::EndChild();
        return;
    }
    ImDrawList& over = *ImGui::GetWindowDrawList();
    along(0.0F, r.w, palette::line);
    along(0.0F, place_of(now.scene().reached()), palette::reached);
    const float knob = place_of(now.tick());
    along(0.0F, knob, palette::focus);
    const float radius = px(lit ? 7.0F : 6.0F);
    const ImVec2 middle(std::clamp(knob, radius, std::max(r.w - radius, radius)),
                        (top + bottom) * 0.5F);
    over.PushClipRect(ImVec2(0.0F, r.y - px(8.0F)), ImVec2(r.w, r.y + r.h + px(2.0F)));
    for (const Marks::Mark& mark : marks.all)
    {
        // A small flag that points at the line, with a dark edge for a bright world.
        const float x = std::clamp(mark.x, px(5.0F), std::max(r.w - px(5.0F), px(5.0F)));
        const auto flag = [&](float grow, const Rgb& c) {
            const float half = px(4.0F + grow);
            const float high = top - px(7.0F + grow);
            const std::array<ImVec2, 5> points{
                ImVec2(x - half, high), ImVec2(x + half, high), ImVec2(x + half, top - px(2.0F)),
                ImVec2(x, top + px(3.0F + grow)), ImVec2(x - half, top - px(2.0F))};
            over.AddConvexPolyFilled(points.data(), static_cast<int>(points.size()),
                                     widgets::color(c));
        };
        flag(1.5F, palette::panel);
        flag(0.0F, palette::warning);
    }
    over.AddCircleFilled(middle, radius + px(1.5F), widgets::color(palette::panel));
    over.AddCircleFilled(middle, radius, widgets::color(palette::text));
    over.PopClipRect();
    ImGui::EndChild();
}
} // namespace viewer
