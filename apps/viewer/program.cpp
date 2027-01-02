#include "program.hpp"

#include <iostream>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/templates.hpp>

#include "file_dialog.hpp"
#include "session.hpp"

namespace viewer
{
namespace run = malloy::scenario;
using malloy::scenario::Scenario;
using malloy::scenario::ScenarioType;

Viewport to_viewport(const Rect& r)
{
    return Viewport{static_cast<int>(r.x), static_cast<int>(r.y), static_cast<int>(r.w),
                    static_cast<int>(r.h)};
}

Detail Program::detail()
{
    const LookChoice choice = gui.look_choice();
    if (choice == LookChoice::Simple || !can_draw_world())
    {
        return Detail::Simple;
    }
    if (choice == LookChoice::Full)
    {
        pace.reset(Detail::Full); // and try again when it is left to the computer
    }
    return pace.detail();
}

bool Program::next_frame()
{
    if ((options.frames && frames >= *options.frames) || close_requested())
    {
        return false;
    }
    ++frames;
    const std::vector<std::string> dropped = take_dropped_files();
    if (dropped.size() == 1)
    {
        gui.request(dropped[0]);
    }
    else if (dropped.size() > 1)
    {
        gui.refuse(Problem{{},
                            "Several files were dropped",
                            "Drop one scenario file at a time."});
    }
    gui.prepare(display_scale());
    begin_interface();
    return true;
}

bool Program::carry_out(const Actions& actions)
{
    if (actions.quit)
    {
        return false;
    }
    if (actions.open_file)
    {
        std::string path;
        const FileDialogResult result = open_file_dialog(window_handle(), path);
        gui.forget_held_keys();
        switch (result)
        {
        case FileDialogResult::Chosen:
            gui.request(path);
            break;
        case FileDialogResult::Canceled:
            break;
        case FileDialogResult::Unavailable:
            gui.ask_path();
            break;
        }
    }
    return true;
}

namespace
{
// Starts the session of the scenario's own type and hands `use` to it: one
// switch, one concrete world per type (ADR 0006). The 2D types are refused
// before this; the terminal app runs them.
template <typename Use>
auto with_session(const Options& options, std::string path, Scenario scenario, double now,
                  Use&& use)
{
    const auto start = [&]<typename World>(World (*make)(const Scenario&)) {
        Session<World> session{options, std::move(path), std::move(scenario), make, now};
        return use(session);
    };
    switch (scenario.type)
    {
    case ScenarioType::NBody3D:
        return start(run::make_nbody3d_world);
    case ScenarioType::Rigid3D:
        return start(run::make_rigid3d_world);
    case ScenarioType::Charges3D:
        return start(run::make_charge3d_world);
    case ScenarioType::Springs3D:
        return start(run::make_spring3d_world);
    case ScenarioType::Particles3D:
        return start(run::make_particle3d_world);
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
        break;
    }
    return decltype(start(run::make_nbody3d_world)){};
}

// The window with nothing loaded: the picker and the empty view, until the
// person has chosen a scenario or quits.
std::optional<Loaded> choose_scenario(Program& program)
{
    while (program.next_frame())
    {
        const Actions actions =
            program.gui.update(nullptr, program.rate.tick(wall_seconds()));
        const bool go_on = program.carry_out(actions);
        present(Shot{CameraSetup{}, DrawList{}}, to_viewport(program.gui.view()),
                background_color, true, nullptr);
        if (!go_on)
        {
            break;
        }
        if (std::optional<Loaded> next = program.gui.take_loaded())
        {
            return next;
        }
    }
    return std::nullopt;
}

} // namespace

// One scenario after another in the same window.
int run_interactive(Program& program)
{
    std::cout << "F1 in the window lists the keys.\n";
    std::optional<Loaded> next;
    bool play = false;
    if (program.options.path.empty())
    {
        program.gui.open_picker();
    }
    else
    {
        program.gui.request(program.options.path);
        next = program.gui.take_loaded();
        play = !program.options.paused;
        if (const auto& problem = program.gui.picker().problem())
        {
            std::cerr << problem->title << ": " << problem->message << '\n';
        }
    }
    while (true)
    {
        if (!next)
        {
            next = choose_scenario(program);
            if (!next)
            {
                return 0;
            }
        }
        set_window_title("MalloySim - " + run::title(run::file_name(next->path)));
        std::cout << "scenario: " << next->path << '\n';
        program.gui.run_replaced();
        Ending ending =
            with_session(program.options, std::move(next->path), std::move(next->scenario),
                         program.clock(),
                         [&](auto& session) { return session.run_interactive(program, play); });
        if (!ending.next)
        {
            return ending.exit_code;
        }
        next = std::move(ending.next);
        play = false; // what is chosen in the window waits for Play
    }
}

int run_headless(const Options& options, Scenario scenario)
{
    return with_session(options, options.path, std::move(scenario), 0.0,
                        [](auto& session) { return session.run_headless(); });
}

int run_self_test(Program& program, Scenario scenario)
{
    return with_session(program.options, program.options.path, std::move(scenario), 0.0,
                        [&](auto& session) { return session.self_test(program); });
}
} // namespace viewer
