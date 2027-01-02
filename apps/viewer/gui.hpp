#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scenario/history.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/view3d/pick.hpp>

#include "layout.hpp"
#include "picker.hpp"
#include "run.hpp"
#include "stage.hpp"
#include "world_picture.hpp"

// The interface (issue #81, docs/11), built with Dear ImGui (ADR 0017): the run
// bar, the panels and the dialogs around the 3D view. It is handed values to
// show and hands back what the person asked for. It never sees a world, so
// nothing in it can change one, and this header names no toolkit type.
namespace viewer
{
namespace widgets
{
class Flow;
}

// What there is to show of the current run. The pointers are good for the call
// they are given to.
struct RunView
{
    const malloy::scenario::Scenario* scenario{nullptr}; // the one that runs
    const malloy::scenario::Scenario* file{nullptr};     // as it was loaded
    bool modified{false}; // whether the settings of the two differ
    std::string path;
    std::string description; // the file's opening comment

    RunState state{RunState::Ready};
    std::uint64_t tick{0};
    std::uint64_t end_tick{0};
    malloy::math::Real time{0.0}; // at `tick`
    int speed_exponent{0};
    bool behind{false};
    malloy::sim_core::StepStatus failure{malloy::sim_core::StepStatus::Ok};
    std::size_t dropped{0}; // objects the last picture had to leave out

    std::uint64_t values_tick{0}; // the tick the rows below were read at
    const std::vector<malloy::scenario::Quantity>* readouts{nullptr};
    const std::vector<std::string>* changes{nullptr}; // of the readouts since tick 0
    const std::vector<malloy::scenario::Quantity>* walls{nullptr};
    const std::vector<malloy::scenario::Quantity>* selected{nullptr};
    const malloy::scenario::History* history{nullptr};

    bool leaves_trails{false};
    bool auto_fit{true};
    bool following{false}; // the camera looks at the selected object
    Detail detail{Detail::Simple}; // how the last picture was drawn
    bool can_draw_full{true};      // false where OpenGL refuses the full look
};

// What the person asked for in one frame.
struct Actions
{
    bool quit{false};
    bool play{false};
    bool pause{false};
    bool step{false};
    bool reset{false};
    bool refit{false};
    bool toggle_auto_fit{false};
    bool toggle_follow{false};
    std::optional<Angle> look_from;
    bool open_file{false}; // show the system's open dialog, or ask_path()
    std::optional<int> speed_exponent;
    // Start again at tick 0 with this scenario, which has been checked: the
    // current one with changed settings.
    std::optional<malloy::scenario::Scenario> apply;

    // The camera: logical pixels of a drag, radians from the arrow keys.
    double orbit_dx{0.0};
    double orbit_dy{0.0};
    double orbit_yaw{0.0};
    double orbit_pitch{0.0};
    double pan_dx{0.0};
    double pan_dy{0.0};
    double zoom{0.0};

    std::optional<malloy::math::Vec2> click; // in the 3D view, in NDC
};

// What is drawn over the picture, once the camera it was made with is known.
struct Overlay
{
    std::optional<malloy::view3d::Outline> outline; // of the selected object
    std::array<malloy::math::Vec3, 3> axes{};       // view_axes() of the camera
};

// How much of the full look a person wants.
enum class LookChoice
{
    Automatic, // as much as the computer keeps up with
    Full,
    Simple,
};

// Settings of the toolkit that do not depend on a window. Call once, when its
// context exists and before the first frame.
void configure_toolkit();

class Interface
{
public:
    using Entity = malloy::scenario::Entity;

    explicit Interface(std::string template_directory);

    // Before the toolkit starts a frame: the look follows the display's scale
    // and the person's own.
    void prepare(float display_scale);

    // One frame of everything but the overlay. `fps` is for the status bar.
    Actions update(const RunView* run, double fps);
    void draw_overlay(const Overlay& overlay, const RunView* run);

    const Rect& view() const { return layout_.view; } // the 3D view's, in window pixels
    const Layout& layout() const { return layout_; }
    float scale() const { return scale_; }

    const std::optional<Entity>& selection() const { return selection_; }
    void select(const std::optional<Entity>& entity);
    bool trails() const { return trails_; }
    bool true_size() const { return true_size_; }
    LookChoice look_choice() const { return look_choice_; }
    void choose_look(LookChoice choice) { look_choice_ = choice; }

    // Loading. request() is for a path from outside the picker: the command
    // line, the system's dialog, a dropped file. A file that fails opens the
    // picker with the reason.
    void request(const std::string& path);
    void refuse(Problem problem); // a path that was never tried
    void ask_path();              // where there is no system dialog
    // A system dialog has been up in the middle of a frame and has had the
    // events meanwhile: whatever was held down then has been let go of.
    void forget_held_keys();
    void open_picker();
    std::optional<Loaded> take_loaded() { return picker_.take(); }
    // A scenario has replaced the run: back to what docs/11 section 4 asks for.
    void run_replaced();

    // For the tests.
    const Picker& picker() const { return picker_; }
    bool picker_open() const { return picker_open_; }
    bool help_open() const { return help_open_; }
    bool path_open() const { return path_open_; }
    bool single_keys() const { return single_keys_; }
    int ui_percent() const { return ui_percent_; }

private:
    enum class Panel
    {
        RunBar,
        Objects,
        View,
        Right,
        Bottom,
    };

    // gui.cpp
    void shortcuts(const RunView* run, Actions& actions);
    bool focus_requested(Panel panel);
    void note_focus(Panel panel);
    void move_focus(int direction);
    void run_bar(const RunView* run, Actions& actions);
    void scenario_row(const RunView* run, Actions& actions, widgets::Flow& flow);
    void run_row(const RunView* run, Actions& actions, widgets::Flow& flow);
    void run_progress(const RunView& run, widgets::Flow& flow);
    void run_messages(const RunView& run, widgets::Flow& flow);
    void view_menu();
    void view_area(const RunView* run, Actions& actions);
    void view_controls(const RunView& run, Actions& actions);
    void look_menu(Actions& actions);
    void start_cue(const RunView& run);
    void camera_keys(const RunView& run, Actions& actions);
    std::vector<const char*> legend(const RunView& run);
    void status_bar(const RunView* run, double fps);
    void splitters();
    void set_ui_percent(int percent);

    // gui_panels.cpp
    void objects(const RunView* run, bool named);
    void right_panel(const RunView* run, Actions& actions);
    void inspector(const RunView* run, Actions& actions);
    void scenario_tab(const RunView* run, Actions& actions);
    void settings_form(const RunView& run, Actions& actions);
    void setting_field(const malloy::scenario::Setting& used,
                       const malloy::scenario::Setting& file, std::size_t which);
    bool setting_values(const malloy::scenario::Setting& used,
                        const malloy::scenario::Setting& file, std::size_t which, bool refused);
    void apply_settings(const RunView& run, Actions& actions);
    bool settings_changed(const RunView& run) const;
    // Whether loading another scenario would lose something a person did.
    bool discards() const { return discards_progress_ || discards_settings_; }
    void bottom_panel(const RunView* run);
    void bottom_halves(const RunView* run);
    void bottom_tabs(const RunView* run);
    void plot_head(const std::function<void(float)>& choice);
    void fold(bool open);
    void hold_fold_focus();
    void readouts(const RunView& run);
    void plots(const RunView& run);

    // gui_dialogs.cpp
    void dialogs(const RunView* run, Actions& actions);
    void picker_dialog(Actions& actions);
    void picker_details();
    void problem_area();
    void path_dialog();
    void confirm_dialog();
    void help_dialog();

    Picker picker_;
    Layout layout_;
    PanelSizes sizes_;
    std::optional<PanelSizes> drag_from_;
    bool show_left_{true};
    bool show_right_{true};
    bool show_bottom_{true};
    std::optional<bool> open_bottom_;
    float run_bar_height_{0.0F};
    float status_height_{0.0F};

    float display_scale_{1.0F};
    int ui_percent_{100};
    float scale_{0.0F}; // what the style was last built for

    std::optional<Entity> selection_;
    bool reveal_selection_{false};
    std::string index_filter_;
    bool trails_{true};
    bool true_size_{false}; // points as marks, and not as balls
    LookChoice look_choice_{LookChoice::Automatic};
    bool single_keys_{true};
    std::string plotted_; // the channel's label

    bool picker_open_{false};
    bool reveal_choice_{false};
    bool path_open_{false};
    bool path_just_opened_{false};
    std::string path_;
    bool confirm_shown_{false};
    bool help_open_{false};

    std::optional<Panel> focus_request_;
    Panel focused_panel_{Panel::RunBar};
    bool focus_play_{false};
    int focus_fold_{0}; // frames until the moved fold control takes the focus
    bool was_busy_{false}; // a field was being edited or a popup was open
    bool discards_progress_{false};
    std::uint64_t dialog_tick_{0};
    bool discards_settings_{false};
    bool pause_wanted_{false};  // something came up that the run has to wait for
    bool scene_focused_{false}; // the keyboard is on the 3D view itself
    std::optional<std::uint64_t> plot_tick_; // the sample the arrow keys are on

    // The settings as they stand in the form; the run has its own until they
    // are applied. Empty: read them from the run again.
    std::vector<malloy::scenario::Setting> form_;
    std::vector<malloy::scenario::SettingError> form_errors_;
    std::string form_error_; // what the last Apply came to, until the next one
    std::optional<std::size_t> focus_setting_;
    int runs_{0}; // how many scenarios there have been

    bool played_{false};          // whether a run has been started by now
    bool form_drawn_{false};      // the settings were on show in this frame
    bool form_shown_{false};      // and in the one before
    bool modified_shown_{false};  // the scenario's row had room to say so
    bool pending_shown_{false};   // and that edited settings are not applied
    float view_controls_width_{0.0F}; // window pixels, from the view's left edge
    float view_controls_height_{0.0F};
    // Whether a body of this scenario has no collision shape, found once a run.
    std::optional<bool> shapeless_;

    bool dragging_{false}; // a press in the 3D view that has moved 4 pixels
};
} // namespace viewer
