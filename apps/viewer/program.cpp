#include "program.hpp"

#include <iostream>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/templates.hpp>

#include "file_dialog.hpp"
#include "headless.hpp"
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

Detail Program::detail(Place place)
{
    const LookChoice choice = gui.look_choice();
    if (choice == LookChoice::Simple || !can_draw_world(place))
    {
        return Detail::Simple;
    }
    if (choice == LookChoice::Full)
    {
        pace.reset(Detail::Full); // and try again when it is left to the computer
    }
    return pace.detail();
}

Detail Program::still_detail(Place place) const
{
    return gui.look_choice() == LookChoice::Simple || !can_draw_world(place) ? Detail::Simple
                                                                             : Detail::Full;
}

bool Program::next_frame()
{
    if ((options.frames && frames >= *options.frames) ||
        (close_requested() && gui.may_close()))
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
                            "Drop one file at a time."});
    }
    gui.prepare(display_scale());
    begin_interface();
    return true;
}

bool Program::carry_out(Actions& actions)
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
    if (actions.save_as)
    {
        std::string path = actions.save_as->name;
        const SaveKind kind = actions.save_as->kind;
        const FileDialogResult result = save_file_dialog(
            window_handle(), path,
            kind == SaveKind::Scene     ? FileType::Scene
            : kind == SaveKind::Numbers ? FileType::Table
            : kind == SaveKind::Node    ? FileType::Node
                                        : FileType::Script);
        gui.forget_held_keys();
        switch (result)
        {
        case FileDialogResult::Chosen:
            actions.save_to = SaveTo{std::move(path), true, kind}; // the system has asked about that
            break;
        case FileDialogResult::Canceled:
            gui.saving_canceled();
            break;
        case FileDialogResult::Unavailable:
            gui.ask_save_path(*actions.save_as);
            break;
        }
    }
    return true;
}

namespace
{
// The window with nothing open: the start screen, until the person has chosen something or
// quits.
std::optional<Loaded> choose_scene(Program& program)
{
    while (program.next_frame())
    {
        Actions actions =
            program.gui.update(nullptr, program.rate.tick(wall_seconds()));
        const bool go_on = program.carry_out(actions);
        program.gallery.draw_next([&program](Place place) { return program.still_detail(place); });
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

// One scene after another in the same window.
int run_interactive(Program& program)
{
    std::cout << "F1 in the window lists the keys.\n";
    std::optional<Loaded> next;
    bool play = false;
    program.gui.show_pictures(&program.gallery);
    if (!program.options.path.empty())
    {
        program.gui.request(program.options.path);
        next = program.gui.take_loaded();
        play = !program.options.paused;
        if (const auto& problem = program.gui.picker().problem())
        {
            std::cerr << problem->title << ": " << problem->message << '\n';
            play = false; // what is chosen in its place waits, as it does without a file
        }
    }
    while (true)
    {
        if (!next)
        {
            next = choose_scene(program);
            if (!next)
            {
                return 0;
            }
        }
        Playback::Begun begun =
            Playback::begin(next->start, program.options.stop_at, program.clock());
        if (!begun.run)
        {
            // Every file that loads can be run today. If one ever cannot, its reason
            // belongs where every other reason is.
            const Problem problem{next->path,
                                  run::file_name(next->path) + " could not be opened",
                                  begun.problem};
            std::cerr << problem.title << ": " << problem.message << '\n';
            program.gui.refuse(problem);
            next.reset();
            continue;
        }
        const std::string& called = next->start.file.record.start.name;
        const bool fresh = next->path.empty();
        const std::string name = !fresh           ? run::title(run::file_name(next->path))
                                 : called.empty() ? std::string{new_scene}
                                                  : called;
        set_window_title("MalloySim - " + name);
        std::cout << "scene: " << (fresh ? name : next->path) << '\n';
        program.gui.run_replaced(next->start.scenario, fresh && called.empty());
        Session session{program.options, std::move(*next), std::move(*begun.run)};
        Ending ending = session.run_interactive(program, play);
        if (!ending.next)
        {
            return ending.exit_code;
        }
        next = std::move(ending.next);
        play = false; // what is chosen in the window waits for Play
    }
}

// One switch and one concrete world per type (ADR 0006). The 2D types are refused
// before this; the terminal app runs them.
int run_headless(const Options& options, const Scenario& scenario)
{
    const auto go = [&](auto make) {
        return run_headless(options, scenario, make, std::cout, std::cerr);
    };
    switch (scenario.type)
    {
    case ScenarioType::NBody3D:
        return go(run::make_nbody3d_world);
    case ScenarioType::Rigid3D:
        return go(run::make_rigid3d_world);
    case ScenarioType::Charges3D:
        return go(run::make_charge3d_world);
    case ScenarioType::Springs3D:
        return go(run::make_spring3d_world);
    case ScenarioType::Particles3D:
        return go(run::make_particle3d_world);
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
    case ScenarioType::Cars: // in a scene file only, which the terminal app runs
    case ScenarioType::Pipes:
        break;
    }
    return 1;
}

int run_self_test(Program& program, Start start)
{
    Playback::Begun begun = Playback::begin(start, program.options.stop_at, 0.0);
    if (!begun.run)
    {
        std::cerr << program.options.path << ": " << begun.problem << '\n';
        return 1;
    }
    Session session{program.options, Loaded{program.options.path, std::move(start)},
                    std::move(*begun.run)};
    return session.self_test(program);
}
} // namespace viewer
