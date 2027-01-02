#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/nodes/rebuild.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/view3d/pick.hpp>

#include "hands.hpp"
#include "layout.hpp"
#include "node_desk.hpp"
#include "own_nodes.hpp"
#include "picker.hpp"
#include "playback.hpp"
#include "script_desk.hpp"
#include "stage.hpp"
#include "world_picture.hpp"

// The interface (issue #81, docs/11), built with Dear ImGui (ADR 0017): the groups at
// the top, the bar with its timeline, the drawers and the lab, over the world. It is
// handed a run to read and hands back what the person asked for, so nothing in it can
// change one. This header names no toolkit type.
namespace viewer
{
namespace widgets
{
class Flow;
}
struct ShelfItem; // shelf.hpp
class Gallery;

// What there is to show of the current run. The pointers are good for the call they
// are given to.
struct RunView
{
    const Playback* run{nullptr};
    const malloy::scenario::Scenario* scenario{nullptr}; // what it was started from
    const malloy::scenario::Scenario* file{nullptr};     // and as the file has it
    bool modified{false}; // whether the settings of the two differ
    std::string path; // empty for a scene that has no file yet
    std::string name;
    std::string description; // the file's opening comment
    std::uint64_t saved_tick{0}; // where the run stood when it was opened or saved
    bool behind{false};
    std::size_t dropped{0}; // objects the last picture had to leave out
    bool has_points{false}; // bodies without a size of their own
    const Shown* shown{nullptr};
    double reach{1.0}; // the radius of a ball round all of it

    bool auto_fit{true};
    bool following{false}; // the camera looks at the selected object
    Detail detail{Detail::Simple}; // how the last picture was drawn
    bool can_draw_full{true};      // false where OpenGL refuses the full look
    const std::vector<ShelfItem>* to_add{nullptr};
    bool script_last{false}; // the last change is what the script added
};

// What a file is for.
enum class SaveKind
{
    Scene,
    Numbers, // the recorded ones, as a table
    Script,
    Node, // one of somebody's own, for somebody else
};

// A file name to begin with, for the dialog that asks where it goes.
struct SaveAs
{
    std::string name;
    SaveKind kind{SaveKind::Scene};
};

// Where to put it, and whether a file that is there may go.
struct SaveTo
{
    std::string path;
    bool replace{false};
    SaveKind kind{SaveKind::Scene};
};

// What the person asked for in one frame.
struct Actions
{
    bool quit{false};
    bool play{false};
    bool pause{false};
    bool step{false};
    std::optional<std::uint64_t> go_to; // a step
    bool refit{false};
    bool toggle_auto_fit{false};
    bool toggle_follow{false};
    std::optional<Angle> look_from;
    bool open_file{false}; // show the system's open dialog, or ask_path()
    std::optional<SaveAs> save_as; // show the dialog for a new file
    std::optional<SaveTo> save_to;
    std::optional<int> speed_exponent;
    // A change of the run, and what the hand that makes it is on (Playback::change()).
    struct Edit
    {
        std::vector<malloy::scene::Change> group;
        std::string field;
    };
    std::optional<Edit> edit;
    // One in a frame. What is there first stands, so that nothing takes the place of Delete.
    void ask_edit(Edit wanted)
    {
        if (!edit)
        {
            edit = std::move(wanted);
        }
    }
    bool end_field{false}; // the hand has left it
    std::optional<Grip> grip; // a hand on a handle of the tool
    bool undo{false};
    bool redo{false};
    std::optional<std::size_t> open_copy;
    // Start again at step 0 with this scenario, which has been checked: the current
    // one with changed settings.
    std::optional<malloy::scenario::Scenario> apply;

    // The camera: logical pixels of a drag, radians from the arrow keys.
    double orbit_dx{0.0};
    double orbit_dy{0.0};
    double orbit_yaw{0.0};
    double orbit_pitch{0.0};
    double pan_dx{0.0};
    double pan_dy{0.0};
    double zoom{0.0};

    std::optional<malloy::math::Vec2> click; // in the world, in NDC
    // A thing from the shelf, and where it was let go of in the world, if it was dragged there.
    struct Put
    {
        std::string id;
        std::optional<malloy::math::Vec2> at;
    };
    std::optional<Put> put;
    // What the script made, to be added as one change, or in place of what it added last.
    struct AddScript
    {
        std::vector<malloy::script::Made> made;
        bool again{false};
    };
    std::optional<AddScript> add_script;
    // A graph of nodes as it was edited, or a new one, which has no number yet. Several edits
    // of one frame are all in the last of them.
    std::optional<NodeDesk::Edit> edit_nodes;
    std::optional<malloy::scene::Id> remove_nodes;
    std::optional<malloy::scene::Id> build_nodes;
};

// With more bodies than this no names stand over the world: nobody could read them.
inline constexpr std::size_t most_names = 60;
// Whether there is room for the names of all of them. Those of pipes are shown too.
bool names_fit(const malloy::scene::Worlds& worlds);

// What is drawn over the picture, once the camera it was made with is known.
struct Overlay
{
    std::optional<malloy::view3d::Outline> outline; // of the selected object
    std::array<malloy::math::Vec3, 3> axes{};       // view_axes() of the camera
    struct Name
    {
        malloy::scene::Id id{malloy::scene::no_id};
        malloy::math::Vec2 at{}; // the top of the object, in NDC
        bool too_far{false};     // marked as too far out to be calculated well
        std::string value{};     // the one number that says most about it, after its name
    };
    std::string value; // the same of the selected object
    std::vector<Name> names;
    ToolMarks tool;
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
    using Id = malloy::scene::Id;

    // `own` is where what somebody made for every scene is kept.
    explicit Interface(std::string scenarios, std::string scenes = {}, std::string scripts = {},
                       std::string own = {});

    // Before the toolkit starts a frame: the look follows the display's scale and the
    // person's own.
    void prepare(float display_scale);

    // One frame of everything but the overlay.
    Actions update(const RunView* open, double fps);
    void draw_overlay(const Overlay& overlay, const RunView& run);

    const Rect& view() const { return layout_.view; } // the world's, in window pixels
    const Layout& layout() const { return layout_; }
    float scale() const { return scale_; }

    Id selection() const { return selection_; }
    void select(Id id); // and shows its numbers
    // Things that are not drawn. The run knows nothing of it.
    const std::set<Id>& hidden() const { return hidden_; }
    bool names() const { return names_; }
    bool trails() const { return trails_; }
    bool true_size() const { return true_size_; }
    LookChoice look_choice() const { return look_choice_; }
    Tool tool() const { return tool_; }
    void choose_look(LookChoice choice) { look_choice_ = choice; }
    void show(Tab tab) { tab_ = tab; }
    // What became of the change that was asked for: why it was not made, or nothing.
    void take_answer(const std::vector<malloy::scene::Problem>& problems);

    // And of a thing that was to be added: the first of what it became, or why it is not there.
    void take_put(Id first, const std::vector<malloy::scene::Problem>& problems);
    // And of what the script made: how many things are there now, or why none.
    void take_script(std::size_t added, std::vector<malloy::script::Error> errors);
    const ScriptDesk& desk() const { return desk_; }
    // A graph of nodes has been added, or why it or an edit of one was refused.
    void take_nodes(Id recipe, const std::vector<malloy::scene::Problem>& problems);
    // What became of building it.
    void take_built(const malloy::nodes::BuiltInto& built);
    // And once something was undone or redone, for what was built may be gone.
    void take_back() { nodes_said_ = Said{}; }
    const NodeDesk& node_desk() const { return node_desk_; }
    const OwnNodes& own_nodes() const { return own_nodes_; }
    const std::string& node_text() const { return node_text_; } // to be saved (SaveKind::Node)
    // How wide the pictures on the shelf are, in window pixels, or 0 while it is not there.
    int shelf_picture_side() const;

    // Loading. request() is for a path from outside the drawer: the command line, the
    // system's dialog, a dropped file. A file that fails opens the drawer with the
    // reason.
    void request(const std::string& path);
    void refuse(Problem problem); // a path that was never tried, or a scene that is none
    void ask_path();              // where there is no system dialog
    void ask_save_path(const SaveAs& wanted);
    // What became of it: the reason why it could not be saved, or nothing.
    void take_saved(const SaveTo& where, const std::string& error);
    void saving_canceled() { after_saving_ = false; }
    // The window's own close button: true when there is nothing to ask first.
    bool may_close();
    // A system dialog has been up in the middle of a frame and has had the events
    // meanwhile: whatever was held down then has been let go of.
    void forget_held_keys();
    void open_scenes();
    std::optional<Loaded> take_loaded() { return picker_.take(); }
    // Where the pictures of scenes come from. Without one there are none.
    void show_pictures(Gallery* gallery) { gallery_ = gallery; }
    // Another scene has taken the place of the run: back to what docs/11 section 4
    // asks for. One that is there to be filled begins with the things to add.
    void run_replaced(const malloy::scenario::Scenario& scenario, bool to_fill = false);

    // For the tests.
    const Picker& picker() const { return picker_; }
    Tab tab() const { return tab_; }
    bool scenes_open() const { return scenes_open_; }
    bool start_shown() const { return !layout_.start.empty() || start_open_; }
    bool shelf_open() const { return shelf_open_; }
    bool carries() const { return carried_.has_value(); }
    bool help_open() const { return help_open_; }
    bool path_open() const { return path_open_; }
    bool asks_to_quit() const { return quit_asked_; }
    bool things_open() const { return drawer_ == Drawer::Things; }
    bool thing_open() const { return drawer_ == Drawer::Thing; }
    bool single_keys() const { return single_keys_; }
    int ui_percent() const { return ui_percent_; }
    bool on_handle() const { return press_ == Press::Handle; }
    const ToolMarks& tool_marks() const { return tool_marks_; }

private:
    // The parts of the window that F6 goes through.
    enum class Part
    {
        Top,
        World,
        Rail,
        Left,
        List,
        Right,
        Card,
        Shelf,
        Lab,
        Script,
        Nodes,
        Divide,
        Start,
        Bar,
    };
    // What the right drawer shows.
    enum class Drawer
    {
        None,
        Things,
        Thing,
    };
    // What lies over the world near the button that opens it. One at a time.
    enum class Card
    {
        None,
        Shown,
        Camera,
        Settings,
        Copies,
    };

    // gui.cpp
    void shortcuts(const RunView* run, Actions& actions);
    void close_newest();
    bool focus_requested(Part part);
    void note_focus(Part part);
    void move_focus(int direction, const RunView* run);
    bool menu_covered() const;
    void top(const RunView* run, Actions& actions);
    void top_left(const RunView* run, Actions& actions);
    void tabs();
    float tabs_left() const;
    void top_right(const RunView& run, Actions& actions);
    void menu(const RunView* run, Actions& actions);
    void size_menu();
    void world(const RunView& run, Actions& actions);
    void notices(const RunView& run);
    void cue(const RunView& run);
    void handle_pressed(Actions& actions);
    bool can_use(Tool tool, const RunView* run) const;
    malloy::math::Vec2 in_view(float x, float y) const; // a pixel, in NDC
    void draw_tool(const ToolMarks& marks);
    void camera_keys(const RunView& run, Actions& actions);
    std::vector<const char*> legend(const RunView& run);
    void bar(const RunView* run, Actions& actions);
    void bar_run(const RunView* run, Actions& actions);
    void bar_time(const RunView* run, float& x, float y);
    void bar_speed(const RunView* run, Actions& actions, float& x, float y);
    void bar_tools(const RunView* run, float x, float y);
    void tool_rows(const RunView& run);
    void tool_button(Tool tool, const RunView* run);
    bool can_hide(const Playback& now, Id id) const;
    void hide(Id id); // or shows it again
    std::size_t hidden_here(const malloy::scene::Worlds& worlds) const;
    void bar_end(const RunView* run);
    void timeline(const RunView* run, Actions& actions);
    // Where something was changed. Changes that are undone together have one mark, where the
    // hand began, and marks too close to tell apart become one.
    struct Marks
    {
        struct Mark
        {
            float x{0.0F}; // from the left end of the line
            std::vector<std::size_t> changes; // places in the list, one for each time
        };
        std::vector<Mark> all;
    };
    Marks change_marks(const Playback& now) const;
    void set_ui_percent(int percent);

    // gui_drawers.cpp
    void left_drawer(Actions& actions);
    void scene_kinds();
    void scene_details();
    void problem_area();
    void right_drawer(const RunView& run, Actions& actions);
    void things(const RunView& run, bool column = false); // or in a drawer of their own
    void thing(const RunView& run, Actions& actions);
    void card(const RunView& run, Actions& actions);
    void name_field(const Playback& now, Actions& actions);
    void object_fields(const RunView& run, Actions& actions);
    // A few numbers that belong together, each to drag or to type over.
    struct Numbers
    {
        malloy::scene::Id id{malloy::scene::no_id}; // of the thing or the science
        std::string field;                          // as a Problem names it
        std::string label;
        std::string note;
        std::string unit;
        std::vector<double> values;
        std::vector<std::string> letters;
        double step{0.01};
        std::string start; // what it was at the start, in words, when that is another value
        bool share{false}; // from 0 to 1, like a pedal
    };
    struct RowEdit
    {
        std::optional<std::size_t> part; // the one of them that was changed
        double value{0.0};
        bool held{false}; // the hand is on one of them
    };
    RowEdit numbers_row(const Numbers& numbers, int index, Actions& actions);
    bool live_settings(const RunView& run, Actions& actions); // false when it has none
    void copies_card(const RunView& run, Actions& actions);
    void shown_card(const RunView& run);
    void camera_card(const RunView& run, Actions& actions);
    void settings_card(const RunView& run, Actions& actions);
    void setting_field(const RunView& run, const malloy::scenario::Setting& used,
                       const malloy::scenario::Setting& file, std::size_t which);
    bool setting_values(const malloy::scenario::Setting& used,
                        const malloy::scenario::Setting& file, std::size_t which, bool refused);
    void apply_settings(const RunView& run, Actions& actions);
    bool settings_changed(const RunView& run) const;
    // Whether opening another scene would lose something a person did.
    bool discards() const
    {
        return discards_progress_ || discards_settings_ || unsaved_ ||
               discards_copies_;
    }

    // gui_build.cpp
    void rail(const RunView& run);
    void build_column(const RunView& run, Actions& actions);
    void whole_scene(const RunView& run, Actions& actions);
    // What was changed of one thing, or of everything here, each a way to its step: the last
    // `most` of them. False when there is nothing.
    bool changes_of(const Playback& now, Id of, std::size_t most, Actions& actions);
    void track(const Playback& now, const Marks& marks, bool lit);

    // gui_shelf.cpp
    void open_shelf(bool open);
    void shelf(const RunView& run, Actions& actions);
    void shelf_header(const RunView& run, const std::vector<std::string>& groups);
    void carry(Actions& actions);

    // gui_start.cpp
    void open_start();
    void start(const RunView* open, Actions& actions);
    void start_side(const RunView* open, Actions& actions);
    void start_rows(const RunView* open, Actions& actions);
    void start_worlds(float width, float height);
    void start_foot(float height);
    void begin_new();

    // gui_lab.cpp
    void lab(const RunView* run, Actions& actions);
    void graph(const RunView& run, float height);
    void graph_of(const RunView& run, const malloy::scenario::History& history);
    void speed_graph(const RunView& run, const malloy::scene::SpeedRecord::Spread& spread,
                     float height);
    void speeds_of(const Playback& now, const malloy::scene::SpeedRecord::Spread& spread);
    void numbers(const RunView& run, Actions& actions);

    // gui_nodes.cpp
    struct NodeMap; // the boxes and wires as they are drawn, with the toolkit's part of it
    void nodes(const RunView& run, Actions& actions);
    void nodes_header(const RunView& run, Actions& actions);
    void nodes_said(float right, float middle, float width);
    void nodes_empty(const RunView& run, Actions& actions);
    void tidy_nodes(Actions& actions);
    const std::string& here() const { return node_desk_.where(); } // the graph that is shown
    std::vector<int> chosen_nodes() const;
    std::pair<double, double> free_place() const;
    std::pair<double, double> add_place() const;
    std::string add_end(malloy::nodes::Document& document, const std::string& where,
                        malloy::nodes::Link& wire) const;
    // gui_own_nodes.cpp
    void edge_box(bool comes_in);
    void place_edges(const malloy::nodes::Graph& graph);
    void make_node(const RunView& run, const std::vector<int>& group, Actions& actions);
    void make_formula(std::optional<std::pair<double, double>> at, Actions& actions);
    void about_node(const std::string& id, int node);
    void about_popup(Actions& actions);
    void about_inputs(const malloy::nodes::Definition& definition, Actions& actions);
    void about_kept(const malloy::nodes::Definition& definition, Actions& actions);
    void about_more(const malloy::nodes::Definition& definition, Actions& actions);
    void about_formulas(const malloy::nodes::Definition& definition, Actions& actions);
    // What can be typed on that card, of the node itself or of one of its dots.
    enum class CardField : unsigned char
    {
        Name,
        Line,
        Label,
        Unit,
        Start,
        Lowest,
        Highest,
        Formula,
    };
    void about_field(CardField field, int port, const char* hint, const std::string& shown,
                     float width, Actions& actions);
    std::string use_typed(CardField field, int port, const std::string& text, Actions& actions);
    void card_closed(Actions& actions);
    void own_node_menu(const malloy::nodes::Node& node, const malloy::nodes::Document& document,
                       Actions& actions);
    void save_node(const std::string& id, Actions& actions);
    void open_node_file(const std::string& path);
    void forget_coming_node(); // with the scene that it was opened for
    void take_node(const RunView& run, Actions& actions);
    bool differs_here(const malloy::nodes::Definitions& coming);
    void ask_about(malloy::nodes::Shared coming, bool wired);
    void coming_popup(Actions& actions);
    void bring_in(const malloy::nodes::Shared& shared, malloy::nodes::Choice choice,
                  Actions& actions, bool wired = false);
    void node_keys(Actions& actions);
    void take_out(const std::vector<int>& nodes, const std::vector<malloy::nodes::Link>& wires,
                  Actions& actions);
    void nodes_map(Actions& actions);
    void node_box(const malloy::nodes::Node& node, Actions& actions);
    void node_input(const malloy::nodes::Node& node, const malloy::nodes::Port& port, float y,
                    Actions& actions);
    void node_wires(Actions& actions);
    void node_popups(const RunView& run, Actions& actions);
    void node_graphs(const RunView& run, Actions& actions);
    void add_nodes(const RunView& run, Actions& actions);
    void node_menu(const RunView& run, Actions& actions);
    void node_sources(Actions& actions);
    bool change_nodes(Actions& actions,
                      const std::function<std::string(malloy::nodes::Document&)>& make,
                      const std::string& field = {});
    void nodes_divide();
    // The world goes on behind the groups at the top.
    bool over_world() const { return tab_ == Tab::World || tab_ == Tab::Nodes; }

    // gui_script.cpp
    void script(const RunView& run, Actions& actions);
    void script_header(const RunView& run, Actions& actions);
    void script_choices(const RunView& run);
    void script_numbers();
    void script_said(const RunView& run, float height);
    void script_foot(const RunView& run, Actions& actions);
    void tend_script(const RunView& run);
    void load_script(std::string text, std::string path);
    void open_script(std::string text, std::string path); // or asks first
    void open_script_file(const std::string& path);
    void save_script(Actions& actions);
    void script_dialog(Actions& actions);

    // gui_dialogs.cpp
    void dialogs(const RunView* run, Actions& actions);
    void path_dialog(Actions& actions);
    void confirm_dialog(const RunView* run, Actions& actions);
    void save(const RunView& run, Actions& actions);
    void save_as(const RunView& run, Actions& actions);
    static std::string file_stem(const RunView& run); // a name for its files, with no ending
    void quit(Actions& actions);
    void clear_dialogs();
    bool asks() const { return (picker_.waiting() != nullptr || quit_asked_) && !after_saving_; }
    void help_dialog();

    Picker picker_;
    ScriptDesk desk_;
    NodeDesk node_desk_;
    OwnNodes own_nodes_;
    malloy::nodes::Allowed node_allowed_; // scripts in nodes, of which none may run yet
    std::string node_text_;               // of the node that is being saved
    std::optional<malloy::nodes::Shared> node_from_file_; // that was opened
    std::shared_ptr<NodeMap> node_map_; // from the first time it is shown
    float split_{0.46F};                // how much of the height is the world's over it
    bool nodes_focused_{false};         // the keyboard is in the panel of nodes
    bool nodes_build_{false};           // Ctrl+Enter was pressed
    std::string scripts_;         // where the examples are
    struct Example
    {
        std::string path;
        std::string words; // what it says of itself
        bool fits{false};  // this scene
    };
    std::vector<Example> examples_; // as they were when the list was opened
    int script_runs_{-1};         // the scene that it was last looked at for
    std::uint64_t script_version_{0};
    bool script_typing_{false};   // the keyboard is in its text
    // To be added as soon as it has run: true in place of what it added last.
    std::optional<bool> script_wanted_;
    bool script_back_{false};     // the keyboard goes back into its text
    std::size_t script_show_{0};  // a line to scroll to
    float script_foot_{0.0F};     // how high what is under its text was in the frame before
    std::vector<malloy::script::Error> script_errors_; // why what it made was not added
    Layout layout_;
    Rect legend_; // where the lines about colors and looks stand in the world
    Tab tab_{Tab::World};
    bool scenes_open_{false};
    bool start_open_{false}; // over a run that is open. Without one it is always there.
    bool start_seen_{false}; // since it came up
    std::size_t beginning_{0}; // which of scene::beginnings() is chosen
    Gallery* gallery_{nullptr};
    bool reveal_choice_{false};
    Drawer drawer_{Drawer::None};
    Card card_{Card::None};
    float notices_end_{0.0F};            // where the card of the settings can begin
    std::array<float, 5> card_heights_{}; // as their contents needed in the frame before

    float display_scale_{1.0F};
    int ui_percent_{100};
    float scale_{0.0F}; // what the style was last built for

    Id selection_{malloy::scene::no_id};
    std::set<Id> hidden_;
    std::string hidden_words_; // how many there are
    bool reveal_selection_{false};
    std::string filter_; // of the list of things
    // The things that match it, made again when one of these has changed. The labels
    // are made for all of them at once: one at a time takes a search for each.
    struct Matches
    {
        int run{-1};
        std::uint64_t version{0};
        std::string filter;
        std::size_t count{0};
        struct Label
        {
            Id id{malloy::scene::no_id};
            std::string text; // in lower case
        };
        std::vector<Label> all;
        std::vector<Id> ids;
    };
    Matches matches_;

    bool names_{false};
    bool trails_{true};
    bool true_size_{false}; // points as marks, and not as balls
    LookChoice look_choice_{LookChoice::Automatic};
    bool single_keys_{true};
    std::string plotted_; // the channel's label

    bool path_open_{false};
    bool path_just_opened_{false};
    std::string path_;
    std::optional<SaveKind> path_saves_; // what the path is for; a file to open without one
    std::string path_replaces_;   // the file that would be lost, once the person has been told
    bool confirm_shown_{false};
    bool unsaved_{false};
    bool quit_asked_{false};
    bool quit_now_{false};
    bool after_saving_{false}; // what was asked goes on once the scene is saved
    struct Said
    {
        std::string text;
        bool bad{false};
        double until{0.0}; // a reason stays until the next try
        bool unsaved{false}; // the file could not be written
    };
    Said said_;         // about the last scene that was written, or what was added
    Said numbers_said_; // about the last table of numbers
    Said script_said_;  // about the last script that was saved, or what it added
    bool nodes_refused_{false}; // since the button of the mouse went down
    Said nodes_said_;   // about the last time that nodes built something
    struct NextScript
    {
        std::string text;
        std::string path;
    };
    std::optional<NextScript> next_script_; // waits for what becomes of the one that is there
    bool help_open_{false};

    std::optional<Part> focus_request_;
    int focus_request_age_{0}; // in frames
    Part focused_part_{Part::Top};
    bool focus_play_{false};
    bool was_busy_{false}; // a field was being edited or a popup was open
    bool discards_progress_{false};
    std::uint64_t dialog_tick_{0};
    bool discards_settings_{false};
    std::size_t discards_edits_{0};
    bool discards_copies_{false};
    bool pause_wanted_{false};  // something came up that the run has to wait for
    bool world_focused_{false}; // the keyboard is on the world itself
    bool timeline_focused_{false};
    std::uint64_t timeline_end_{1}; // the step at its right end
    bool empty_search_{false}; // a drawer's search is being typed in, with nothing in it
    std::optional<std::uint64_t> plot_tick_; // the sample the arrow keys are on
    std::size_t speed_bar_{0};               // and the bar of the graph of speeds
    double fps_{0.0};

    // The settings as they stand in the form; the run has its own until they are
    // used. Empty: read them from the run again.
    std::vector<malloy::scenario::Setting> form_;
    std::vector<malloy::scenario::SettingError> form_errors_;
    std::string form_error_; // what the last attempt came to, until the next one
    std::optional<std::size_t> focus_setting_;
    int runs_{0}; // how many scenes there have been

    // The value a person last asked for, and why it could not be that. It stands in its
    // field until another one does.
    struct Attempt
    {
        Id id{malloy::scene::no_id};
        std::string field;
        std::size_t part{0};
        std::string typed; // empty when it was dragged there
        std::string reason;
        // Of a button: what the run was then. The reason goes when that is over.
        std::uint64_t version{0};
        double at{0.0}; // when it was pressed, in seconds of the window
    };
    Attempt attempt_;
    Id turned_{malloy::scene::no_id}; // the thing that the axis is of
    std::array<double, 3> axis_{};    // which it stands turned about, or will be
    bool turning_{false};             // the hand is on its turn
    double waiting_turn_{0.0};        // for an axis, while that is 0, 0, 0
    std::string name_;                // as it stands in its field
    std::string name_before_;         // when the hand went there
    Id named_{malloy::scene::no_id};
    std::uint64_t kept_{0};       // copies that have been spoken of
    double speak_until_{0.0};
    std::vector<malloy::scenario::Setting> live_; // the settings of this moment
    std::pair<int, std::uint64_t> live_of_{-1, 0};
    std::uint64_t version_{0};

    bool shelf_open_{false};
    std::string shelf_group_; // the one that is shown alone, or none
    bool shelf_finding_{false};
    bool shelf_just_finding_{false};
    std::string shelf_find_;
    struct Carried
    {
        std::string id;
        std::string name;
        std::uint64_t picture{0};
    };
    std::optional<Carried> carried_; // from the shelf into the world
    bool tile_done_{false}; // it was taken back with Esc, and the button is still down

    bool played_{false}; // whether a run has been started by now
    // Whether a body of this scene has no collision shape, found once a run.
    std::optional<bool> shapeless_;

    // What the button that is down in the world does.
    enum class Press
    {
        None,
        World,  // turns or moves the view, or selects
        Handle, // has hold of a thing
        Done,   // nothing more, until it is let go of
    };
    Press press_{Press::None};
    bool dragging_{false}; // a press in the world that has moved 4 pixels
    Tool tool_{Tool::Select};
    bool tools_in_bar_{true};
    bool add_in_bar_{true};
    malloy::view3d::Handle under_pointer_{malloy::view3d::Handle::None};
    ToolMarks tool_marks_; // as they were last drawn, which is what a person aims at
};
} // namespace viewer
