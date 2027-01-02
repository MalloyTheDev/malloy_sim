#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <malloy/scenario/scenario.hpp>

#include "gallery.hpp"
#include "gui.hpp"
#include "picker.hpp"
#include "shelf.hpp"
#include "world_picture.hpp"
#include "window.hpp"

// The program around the sessions: one window, one interface, and one scenario
// after another in it. It reaches the window only through window.hpp, so the
// tests run all of it over a window of their own.
namespace viewer
{
struct Options
{
    std::string path; // empty: begin with the start screen
    bool headless{false};
    bool self_test{false};
    bool paused{false};
    std::optional<double> frame_time;
    std::optional<std::uint64_t> stop_at;
    std::optional<std::uint64_t> frames;
};

// The frame rate as What is shown gives it: twice a second.
class FrameRate
{
public:
    double tick(double wall)
    {
        ++frames_;
        if (wall - since_ >= 0.5)
        {
            shown_ = static_cast<double>(frames_) / (wall - since_);
            since_ = wall;
            frames_ = 0;
        }
        return shown_;
    }

private:
    double since_{0.0};
    std::uint64_t frames_{0};
    double shown_{0.0};
};

// What outlives a session: the options, the interface and the frame count.
struct Program
{
    const Options& options;
    Interface gui;
    FrameRate rate{};
    std::uint64_t frames{0};
    DetailChooser pace{}; // what this computer keeps up with
    Shelf shelf{};        // with the pictures of what can be added
    Gallery gallery{};    // and those of scenes

    // How much to draw of the world: what the person chose, or what the computer
    // can do in time.
    Detail detail(Place place);
    // The same for a picture that is made once, which a slow computer can take its time for.
    Detail still_detail(Place place) const;
    // Starts the next frame, or returns false when it is time to stop. What was
    // dropped on the window is asked for here, so it works with no run as well.
    bool next_frame();

    // Seconds on the clock playback follows: the wall clock, or the frame count
    // times --frame-time.
    double clock() const
    {
        return options.frame_time ? static_cast<double>(frames) * *options.frame_time
                                  : wall_seconds();
    }

    // The rest of what the interface asked for that has nothing to do with a
    // run: the system's dialogs for files. Returns false on a quit.
    bool carry_out(Actions& actions);
};

// How a session in the window ended: with the scenario to go on with, or not.
struct Ending
{
    std::optional<Loaded> next;
    int exit_code{0}; // of the program, if it ends here
};

Viewport to_viewport(const Rect& r);

// The program in its window, from the start screen or the file on the
// command line until the person quits. Returns the exit code.
int run_interactive(Program& program);

// The two modes for which the scenario has to load (docs/11, section 4).
int run_headless(const Options& options, const malloy::scenario::Scenario& scenario);
int run_self_test(Program& program, Start start);
} // namespace viewer
