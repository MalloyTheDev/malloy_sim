// malloy_viewer (M41, issue #80; its interface, issue #81): the five 3D
// scenario types and cars on a road, chosen, run, changed and saved in a window.
//
// A client of the libraries and nothing more (rules 14 and 15). The run layer
// builds the world, formats the report line and words every value shown,
// malloy_view3d turns the world into a frame, frames it with a camera and paces
// the steps, gui.cpp lays out the panels, and window.cpp draws what it is
// handed. The physics advances only through the step of the world or the
// scene, one whole fixed step at a time, so every state the viewer shows is a
// state the terminal app reaches, and its report lines are the terminal app's
// lines.
//
//   malloy_viewer [scenario.scn | scene.mscene] [--paused] [--stop-at N]
//                 [--frames N] [--frame-time S] [--headless | --self-test]
//
//   no file        start with the start screen
//   --headless     no window and no OpenGL, for a scenario file: the same loop on
//                  a synthetic clock of --frame-time seconds a frame (default
//                  1/60), printing the report line at every report step, then
//                  exiting at the end
//   --frame-time S the clock advances S seconds a frame instead of following
//                  the wall clock (S may be written 1/60)
//   --stop-at N    end the run at tick N (or at the scenario's steps, if fewer)
//   --frames N     exit after N frames
//   --paused       start paused
//   --self-test    draw, read the pixels back and check them against the render
//                  model, run, reset, check the reset picture is the first one,
//                  and check the panels and the selection outline; exit 0 on a
//                  pass, 1 on a failure, 77 with no OpenGL
//
// A file given here starts at once, unless --paused; one chosen in the
// window waits for Play. F1 in the window lists the keys.

#include <charconv>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include <malloy/scenario/load.hpp>
#include <malloy/scene/file.hpp>

#include "file_dialog.hpp"
#include "gui.hpp"
#include "program.hpp"
#include "window.hpp"

namespace
{
namespace run = malloy::scenario;
using viewer::Options;

constexpr int kExitNoGl = 77; // the automake/CTest "skipped" convention

void print_usage(std::ostream& out)
{
    out << "usage: malloy_viewer [scenario.scn | scene.mscene] [--paused] [--stop-at N] [--frames N]\n"
           "                     [--frame-time S] [--headless | --self-test]\n";
}

std::optional<std::uint64_t> parse_count(std::string_view text)
{
    std::uint64_t value = 0;
    const auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (ec != std::errc{} || end != text.data() + text.size())
    {
        return std::nullopt;
    }
    return value;
}

std::optional<double> parse_real(std::string_view text)
{
    double value = 0;
    const auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (ec != std::errc{} || end != text.data() + text.size())
    {
        return std::nullopt;
    }
    return value;
}

// A positive, finite number of seconds, written as a decimal or as a/b.
std::optional<double> parse_seconds(std::string_view text)
{
    const std::size_t slash = text.find('/');
    std::optional<double> value;
    if (slash == std::string_view::npos)
    {
        value = parse_real(text);
    }
    else
    {
        const auto top = parse_real(text.substr(0, slash));
        const auto bottom = parse_real(text.substr(slash + 1));
        if (top && bottom && *bottom != 0)
        {
            value = *top / *bottom;
        }
    }
    if (!value || !std::isfinite(*value) || !(*value > 0))
    {
        return std::nullopt;
    }
    return value;
}

// The hand-rolled parser the design allows: one positional path and a few flags.
std::optional<Options> parse_options(int argc, char** argv)
{
    Options options;
    bool have_path = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string_view arg{argv[i]};
        const auto value = [&]() -> std::optional<std::string_view> {
            if (i + 1 >= argc)
            {
                std::cerr << "malloy_viewer: " << arg << " needs a value\n";
                return std::nullopt;
            }
            return std::string_view{argv[++i]};
        };
        if (arg == "--headless")
        {
            options.headless = true;
        }
        else if (arg == "--self-test")
        {
            options.self_test = true;
        }
        else if (arg == "--paused")
        {
            options.paused = true;
        }
        else if (arg == "--frame-time" || arg == "--stop-at" || arg == "--frames")
        {
            const auto text = value();
            if (!text)
            {
                return std::nullopt;
            }
            if (arg == "--frame-time")
            {
                options.frame_time = parse_seconds(*text);
                if (!options.frame_time)
                {
                    std::cerr << "malloy_viewer: --frame-time needs a positive number of "
                                 "seconds, such as 0.02 or 1/60\n";
                    return std::nullopt;
                }
            }
            else
            {
                const auto count = parse_count(*text);
                if (!count)
                {
                    std::cerr << "malloy_viewer: " << arg << " needs a whole number\n";
                    return std::nullopt;
                }
                (arg == "--stop-at" ? options.stop_at : options.frames) = count;
            }
        }
        else if (arg.size() >= 2 && arg.substr(0, 2) == "--")
        {
            std::cerr << "malloy_viewer: unknown option " << arg << '\n';
            return std::nullopt;
        }
        else if (have_path)
        {
            std::cerr << "malloy_viewer: one scenario path only\n";
            return std::nullopt;
        }
        else
        {
            options.path = std::string{arg};
            have_path = true;
        }
    }
    // Only a person at the window can choose one.
    if (!have_path && (options.headless || options.self_test))
    {
        std::cerr << "malloy_viewer: no scenario file given\n";
        return std::nullopt;
    }
    if (options.headless && options.self_test)
    {
        std::cerr << "malloy_viewer: --headless and --self-test exclude each other "
                     "(the self-test needs a window)\n";
        return std::nullopt;
    }
    return options;
}

// Loads the file the command line names, or says on stderr why not.
std::optional<viewer::Start> load_or_explain(const std::string& path)
{
    viewer::LoadedFile loaded = viewer::load_file(path);
    if (loaded.status == run::LoadStatus::ParseError || loaded.status == run::LoadStatus::Empty)
    {
        std::cerr << "scenario error: " << loaded.error << '\n';
        return std::nullopt;
    }
    // The dimension before the contents: a 2D file is not one the viewer could
    // draw if it were valid.
    if (!run::fits_a_scene(loaded.type))
    {
        std::cerr << "malloy_viewer: " << path << " is a 2D scenario (type "
                  << run::type_name(loaded.type)
                  << "); the viewer draws the 3D types only (nbody3d, particles3d, rigid3d, "
                     "springs3d, charges3d). Run it with malloy_nbody_terminal.\n";
        return std::nullopt;
    }
    if (!loaded.start)
    {
        std::cerr << path << ": invalid configuration\n";
        return std::nullopt;
    }
    return std::move(loaded.start);
}

} // namespace

int main(int argc, char** argv)
{
    std::cout << "MalloySim viewer\n";
    const std::optional<Options> options = parse_options(argc, argv);
    if (!options)
    {
        print_usage(std::cerr);
        return 1;
    }

    // Without a person to choose another file, a bad one ends the program.
    std::optional<viewer::Start> start;
    if (options->headless || options->self_test)
    {
        start = load_or_explain(options->path);
        if (!start)
        {
            return 1;
        }
    }
    if (options->headless)
    {
        if (malloy::scene::is_scene_file(options->path))
        {
            std::cerr << "malloy_viewer: --headless runs scenario files (.scn). "
                         "malloy_nbody_terminal runs a scene.\n";
            return 1;
        }
        return viewer::run_headless(*options, start->scenario);
    }

    viewer::WindowOptions window;
    if (options->self_test)
    {
        // Exact colours for the pixel checks: no multisampling, no waiting for
        // the display, and a window of the same size everywhere.
        window.msaa = false;
        window.vsync = false;
        window.resizable = false;
        window.fit_display = false;
    }
    if (!viewer::open_window("MalloySim", window))
    {
        std::cerr << "malloy_viewer: no OpenGL 3.3 context could be created "
                     "(no display, or no OpenGL 3.3 driver)\n";
        return options->self_test ? kExitNoGl : 1;
    }
    viewer::start_interface();
    viewer::configure_toolkit();
    int code = 0;
    {
        viewer::Program program{*options,
                                viewer::Interface{viewer::program_directory() + "scenarios",
                                                  viewer::program_directory() + "scenes",
                                                  viewer::program_directory() + "scripts",
                                                  options->self_test ? std::string{}
                                                                     : viewer::user_folder()}};
        code = options->self_test ? viewer::run_self_test(program, std::move(*start))
                                  : viewer::run_interactive(program);
    }
    viewer::stop_interface();
    viewer::close_window();
    return code;
}
