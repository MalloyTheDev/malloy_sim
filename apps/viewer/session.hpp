#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <malloy/scenario/scenario.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

#include "gui.hpp"
#include "picture.hpp"
#include "playback.hpp"
#include "program.hpp"
#include "stage.hpp"
#include "world_picture.hpp"

// One scene in the window, from the moment it is opened until another one, or the end
// of the program, takes its place.
namespace viewer
{
struct PixelReport;

class Session
{
public:
    // `run` was begun from `opened`, whose path is empty for a scene that has no file yet.
    Session(const Options& options, Loaded opened, Playback run);

    // Until the person quits or has opened another scene. `play` starts it at once, as
    // a path on the command line does.
    Ending run_interactive(Program& program, bool play);

    // Checks what is drawn by reading it back. Returns the exit code.
    int self_test(Program& program);

private:
    void restart_with(const malloy::scenario::Scenario& scenario, double now);
    void move_checks(const malloy::scenario::Scenario& to);
    void has_restarted(double now);
    void report_failure() const;
    void save(const SaveTo& where, Interface& gui);
    std::string name() const;
    void advance(double now, std::optional<double> budget);
    void start_view(const ViewSize& size);
    void join_first_car(const ViewSize& size, Interface& gui);
    std::optional<std::size_t> followed(malloy::scene::Id selection);
    RunView run_view() const;
    void apply(Actions actions, Interface& gui, const ViewSize& size, double now);
    bool script_is_last() const;
    void add_script(Actions::AddScript wanted, Interface& gui, double now);
    void put(const Actions::Put& wanted, Interface& gui, const ViewSize& size);
    void finish_frame(Program& program, std::vector<std::uint8_t>* pixels = nullptr);
    void build_frame();
    // Takes things out of a picture, and the planes among them only where asked.
    void leave_out(const std::set<malloy::scene::Id>& hidden, malloy::view3d::Frame& frame,
                   bool planes_too = true) const;
    void keep_axes_of(malloy::scene::Id chosen);
    void fit_to_road();
    std::optional<malloy::view3d::Outline> outline_of(const malloy::scenario::Entity& seat,
                                                      const ViewSize& size) const;
    Overlay overlay_of(const Interface& gui, const ViewSize& size) const;
    void read_water();
    WorldPicture full_picture(const TrailList& trails, const ViewSize& size);
    void draw(const TrailList& trails, const ViewSize& size, Program& program,
              std::vector<std::uint8_t>* pixels);

    // self_test()'s own.
    void draw_subjects(std::vector<std::uint8_t>* pixels);
    bool checked_frame(const char* when, std::vector<std::uint8_t>& pixels, PixelReport& total);
    bool checked_interface(Program& program);
    bool checked_look();

    const Options& options_;
    std::string path_;
    std::string description_;
    malloy::scenario::Scenario file_; // as it was opened, or last saved
    std::vector<malloy::scene::Check> checks_; // that came with the file, to go back into it
    std::uint64_t saved_tick_{0};              // where it stood then
    std::uint64_t script_group_{0};   // the change with which a script's things came, or 0
    bool modified_{false};            // whether the run was started with other settings
    Playback run_;
    bool behind_{false}; // whether the last frame ran late; the next one says so
    Shown shown_;
    Hands hands_;
    Stage stage_;
    std::uint64_t sized_for_{0}; // the version of the run its points were last sized and looked at for
    WorldLooks looks_;
    Landscape landscape_; // at a road
    std::map<malloy::scene::Id, std::size_t> paints_; // of the cars, in turn as they came
    malloy::scene::Id driven_{malloy::scene::no_id}; // the car the view goes along with
    Painter painter_;
    DrawList list_;
    malloy::view3d::Frame frame_; // the last picture, which a click is aimed at
    bool has_points_{false}; // in it, those that are hidden included
    Look look_;
    std::map<malloy::scene::Id, std::string> water_words_; // read_water()
    bool water_read_{false};
    std::uint64_t water_version_{0};
    std::uint64_t water_tick_{0};
    double water_at_{0.0};
    std::optional<malloy::view3d::Outline> outline_;
    Detail drawn_{Detail::Simple}; // how the last picture was drawn
};
} // namespace viewer
