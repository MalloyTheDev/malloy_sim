#include "script_desk.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <system_error>
#include <utility>

#include "scenes.hpp"

namespace viewer
{
namespace script = malloy::script;
using malloy::scenario::ScenarioType;

namespace
{
constexpr double rest = 0.35; // seconds after the last key

// A file name of ours is UTF-8 wherever it came from.
std::filesystem::path path_of(const std::string& path)
{
    return std::filesystem::path{std::u8string{path.begin(), path.end()}};
}
} // namespace

void ScriptDesk::stop()
{
    if (stop_)
    {
        stop_->store(true, std::memory_order_relaxed);
    }
}

void ScriptDesk::again()
{
    stop();
    due_ = true;
    rest_until_ = 0.0;
}

void ScriptDesk::edited(double now)
{
    stop();
    due_ = true;
    rest_until_ = now + rest;
}

void ScriptDesk::load(std::string script, std::string path)
{
    text = std::move(script);
    saved_ = text;
    path_ = std::move(path);
    ++loads_;
    parameters_.clear();
    chosen_.clear();
    result_.reset();
    behind_ = false;
    again();
}

void ScriptDesk::mark_saved(std::string path)
{
    saved_ = text;
    path_ = std::move(path);
}

void ScriptDesk::choose(const std::string& name, double value)
{
    std::erase_if(chosen_, [&name](const script::Chosen& c) { return c.name == name; });
    bool own = false; // what the script has itself
    for (script::Parameter& parameter : parameters_)
    {
        if (parameter.name == name)
        {
            parameter.value = value; // what it says until the script has run with it
            own = value == parameter.start;
        }
    }
    if (!own)
    {
        chosen_.push_back({name, value});
    }
    again();
}

void ScriptDesk::put_back()
{
    chosen_.clear();
    for (script::Parameter& parameter : parameters_)
    {
        parameter.value = parameter.start;
    }
    again();
}

void ScriptDesk::look_at(const std::string& scene)
{
    if (scene_ != scene)
    {
        scene_ = scene;
        again();
    }
}

void ScriptDesk::collect()
{
    if (!running_.valid() ||
        running_.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
    {
        return;
    }
    script::Result result;
    try
    {
        result = running_.get();
    }
    catch (const std::exception& failed) // no memory
    {
        result.errors.push_back({0, false, failed.what()});
    }
    if (stop_->load(std::memory_order_relaxed))
    {
        return; // of a text, a number or a scene that is no more
    }
    // One with an error may not have come to all its numbers, or to any. Then the boxes stay.
    if (result.ok() || result.parameters.size() >= parameters_.size())
    {
        parameters_ = result.parameters;
    }
    if (result.ok())
    {
        std::erase_if(chosen_, [this](const script::Chosen& c) {
            return std::none_of(parameters_.begin(), parameters_.end(),
                                [&c](const script::Parameter& p) { return p.name == c.name; });
        });
    }
    result_ = std::move(result);
    behind_ = false;
}

void ScriptDesk::start(const Scene& scene, double now)
{
    due_ = false;
    started_ = behind_ ? started_ : now;
    behind_ = true;
    try
    {
        stop_ = std::make_shared<std::atomic<bool>>(false);
        running_ = std::async(std::launch::async,
                              [source = text, scene, chosen = chosen_, stopped = stop_] {
                                  script::Limits limits;
                                  limits.stop = stopped.get();
                                  return script::run_script(source, scene, chosen, limits);
                              });
    }
    catch (const std::system_error& failed) // no thread
    {
        result_ = script::Result{};
        result_->errors.push_back({0, false, failed.what()});
    }
}

std::string first_script(const malloy::scene::Scene& scene)
{
    const std::string start =
        "-- A script makes things for this scene. Press Add below and they are in it.\n"
        "-- A number in param() can be changed in the boxes over this text.\n\n";
    switch (scene.science.settings.type)
    {
    case ScenarioType::NBody3D:
        if (scene.units == malloy::scene::Units::SI)
        {
            return start + "-- Rocks that go round the Sun between Mars and Jupiter.\n"
                           "local count = param(\"Rocks\", 60, 1, 300)\n"
                           "local near = param(\"Nearest (Earth distances)\", 2.2, 0.1, 50.0)\n"
                           "local far = param(\"Farthest (Earth distances)\", 3.2, 0.1, 50.0)\n"
                           "local sun = 1.98841e30    -- kg\n"
                           "local unit = 1.495978707e11 -- m\n\n"
                           "local any = random(1)\n"
                           "for i = 1, count do\n"
                           "  local r = unit * any(near, far)\n"
                           "  local turn = any(0, 2 * math.pi)\n"
                           "  local speed = math.sqrt(scene.g * sun / r)\n"
                           "  body {\n"
                           "    mass = 1e15,\n"
                           "    at = {r * math.cos(turn), r * math.sin(turn), 0},\n"
                           "    velocity = {-speed * math.sin(turn), speed * math.cos(turn), 0},\n"
                           "  }\n"
                           "end\n";
        }
        return start + "local count = param(\"Moons\", 8, 1, 60)\n"
                       "local far = param(\"Distance\", 2.0, 0.1)\n"
                       "local g = scene.g\n\n"
                       "local middle = body { mass = 1, at = {0, 0, 0} }\n\n"
                       "for i = 1, count do\n"
                       "  local turn = 2 * math.pi * i / count\n"
                       "  local speed = math.sqrt(g * middle.mass / far)\n"
                       "  body {\n"
                       "    mass = 0.000001,\n"
                       "    at = {far * math.cos(turn), far * math.sin(turn), 0},\n"
                       "    velocity = {-speed * math.sin(turn), speed * math.cos(turn), 0},\n"
                       "  }\n"
                       "end\n";
    case ScenarioType::Particles3D:
        return start + "local count = param(\"Balls\", 5, 1, 100)\n\n"
                       "local walls = scene.bounds\n"
                       "local wide = walls.max_x - walls.min_x\n"
                       "for i = 1, count do\n"
                       "  particle {\n"
                       "    mass = 1,\n"
                       "    radius = 0.1,\n"
                       "    at = {walls.min_x + wide * i / (count + 1), 0, walls.max_z - 0.2},\n"
                       "    velocity = {0, 0, -1},\n"
                       "  }\n"
                       "end\n";
    case ScenarioType::Springs3D:
        return start + "local count = param(\"Beads\", 8, 2, 200)\n\n"
                       "local last = bead { mass = 1, at = {0, 0, 0} }\n"
                       "for i = 2, count do\n"
                       "  local next = bead { mass = 1, at = {i - 1, 0, 0}, velocity = {0, 0, 0.2} }\n"
                       "  spring { a = last, b = next, stiffness = 50, damping = 0.1 }\n"
                       "  last = next\n"
                       "end\n";
    case ScenarioType::Charges3D:
        return start + "local count = param(\"Charges\", 6, 1, 60)\n"
                       "local far = param(\"Distance\", 2.0, 0.1)\n\n"
                       "for i = 1, count do\n"
                       "  local turn = 2 * math.pi * i / count\n"
                       "  charge {\n"
                       "    mass = 1,\n"
                       "    charge = 1,\n"
                       "    at = {far * math.cos(turn), far * math.sin(turn), 0},\n"
                       "  }\n"
                       "end\n";
    case ScenarioType::Pipes: // nothing in malloy_script makes any of it
        return "-- A script cannot make tanks and pipes yet. Add, in the bar below, has them.\n"
               "print(\"nothing is made\")\n";
    case ScenarioType::Cars:
        return start + "local hills = param(\"Hills\", 3, 1, 20)\n"
                       "local climb = param(\"Climb\", 0.05, 0, 0.3)\n\n"
                       "for i = 1, hills do\n"
                       "  stretch { length = 40, grade = climb }\n"
                       "  stretch { length = 40, grade = -climb }\n"
                       "end\n";
    default:
        return start + "local count = param(\"Boxes\", 12, 3, 60)\n"
                       "local radius = param(\"Radius\", 3.0, 1.0, 50.0)\n\n"
                       "for i = 1, count do\n"
                       "  local angle = 360 * i / count\n"
                       "  box {\n"
                       "    mass = 1,\n"
                       "    size = {0.2, 0.6, 1},\n"
                       "    at = {radius * math.cos(math.rad(angle)),\n"
                       "          radius * math.sin(math.rad(angle)), 0.5},\n"
                       "    angle = angle,\n"
                       "  }\n"
                       "end\n";
    }
}

bool script_fits(const std::string& text, const malloy::scene::Scene& scene)
{
    script::Limits limits;
    limits.instructions = 2'000'000;
    limits.seconds = 0.2;
    return script::run_script(text, scene, {}, limits).ok();
}

ScriptFile read_script(const std::string& path)
{
    ScriptFile out;
    std::ifstream file(path_of(path), std::ios::binary);
    std::error_code unknown;
    if (!file || std::filesystem::is_directory(path_of(path), unknown))
    {
        out.error = "the file cannot be opened";
        return out;
    }
    const std::size_t most = script::Limits{}.source;
    std::string text(most + 1, '\0');
    file.read(text.data(), static_cast<std::streamsize>(text.size()));
    text.resize(static_cast<std::size_t>(file.gcount()));
    if (text.size() > most)
    {
        out.error = "a script holds at most 256 KB";
    }
    else if (text.find('\0') != std::string::npos)
    {
        out.error = "this is no text";
    }
    else
    {
        std::erase(text, '\r'); // of a file that was written on Windows
        out.text = std::move(text);
    }
    return out;
}

bool is_script_path(const std::string& path)
{
    return has_ending(path, ".lua");
}

std::vector<std::string> script_files(const std::string& folder)
{
    std::vector<std::string> out;
    std::error_code failed;
    std::filesystem::directory_iterator at(path_of(folder), failed);
    for (; !failed && at != std::filesystem::directory_iterator{}; at.increment(failed))
    {
        const std::u8string name = at->path().u8string();
        std::string path{name.begin(), name.end()};
        if (is_script_path(path))
        {
            out.push_back(std::move(path));
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}
} // namespace viewer
