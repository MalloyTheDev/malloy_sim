#pragma once

#include <cstdint>
#include <optional>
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
    // `run` was begun from `scenario`, which was read from `path`.
    Session(const Options& options, std::string path, malloy::scenario::Scenario scenario,
            Playback run);

    // Until the person quits or has opened another scene. `play` starts it at once, as
    // a path on the command line does.
    Ending run_interactive(Program& program, bool play);

    // Checks what is drawn by reading it back. Returns the exit code.
    int self_test(Program& program);

private:
    void restart_with(const malloy::scenario::Scenario& scenario, double now);
    void has_restarted(double now);
    void report_failure() const;
    void advance(double now, std::optional<double> budget);
    void start_view(const ViewSize& size);
    RunView run_view() const;
    void apply(Actions actions, Interface& gui, const ViewSize& size, double now);
    void finish_frame(Program& program, std::vector<std::uint8_t>* pixels = nullptr);
    void build_frame();
    void keep_axes_of(malloy::scene::Id chosen);
    Overlay overlay_of(const Interface& gui, const ViewSize& size) const;
    WorldPicture full_picture(const TrailList& trails, const ViewSize& size) const;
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
    malloy::scenario::Scenario file_; // as it was opened
    bool modified_{false};            // whether the run was started with other settings
    Playback run_;
    bool behind_{false}; // whether the last frame ran late; the next one says so
    Shown shown_;
    Hands hands_;
    Stage stage_;
    std::uint64_t sized_for_{0}; // the version of the run its points were last sized and looked at for
    WorldLooks looks_;
    Painter painter_;
    DrawList list_;
    malloy::view3d::Frame frame_; // the last picture, which a click is aimed at
    Look look_;
    std::optional<malloy::view3d::Outline> outline_;
    Detail drawn_{Detail::Simple}; // how the last picture was drawn
};
} // namespace viewer
