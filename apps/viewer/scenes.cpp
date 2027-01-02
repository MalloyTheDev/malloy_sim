#include "scenes.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string_view>
#include <system_error>
#include <utility>

#include <malloy/scenario/draft.hpp>
#include <malloy/scene/scene.hpp>

namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;

namespace
{
constexpr std::size_t most_reasons = 5; // of a file that cannot be run

std::string joined(const std::vector<std::string>& reasons)
{
    std::string text;
    for (std::size_t i = 0; i < std::min(reasons.size(), most_reasons); ++i)
    {
        text += (i == 0 ? "" : "\n") + reasons[i];
    }
    if (reasons.size() > most_reasons)
    {
        text += "\nAnd " + std::to_string(reasons.size() - most_reasons) + " more.";
    }
    return text;
}

run_layer::TemplateInfo scene_info(const std::string& path)
{
    run_layer::TemplateInfo info;
    info.path = path;
    info.file_name = run_layer::file_name(path);
    std::ifstream input{path, std::ios::binary};
    const scene::SceneRead read = scene::read_scene(input);
    if (!read.ok())
    {
        info.error = read.error;
        return info;
    }
    const scene::Scene& start = read.file.record.start;
    info.description = first_paragraph(start.notes);
    if (info.description.empty())
    {
        info.description = start.name;
    }
    info.type = start.science.settings.type;
    info.dt = start.science.settings.simulation.dt;
    info.steps = start.science.settings.steps;
    info.duration = info.dt * static_cast<double>(info.steps);
    info.entities = static_cast<std::size_t>(
        std::count_if(start.things.begin(), start.things.end(), [](const scene::Thing& thing) {
            return run_layer::entity_kind(thing.object.kind) == run_layer::EntityKind::Body;
        }));
    return info;
}
} // namespace

bool came_with_the_program(const std::string& path, const std::string& within)
{
    const auto as_path = [](const std::string& text) {
        return std::filesystem::path{std::u8string{text.begin(), text.end()}};
    };
    std::error_code unknown;
    if (within.empty())
    {
        return false;
    }
    const std::filesystem::path here = std::filesystem::absolute(as_path(path), unknown);
    const std::filesystem::path folder = as_path(within);
    if (std::filesystem::equivalent(here.parent_path(), folder, unknown))
    {
        return true;
    }
    const auto text = [](const std::filesystem::path& file) {
        std::ostringstream all;
        all << std::ifstream{file, std::ios::binary}.rdbuf();
        return all.str();
    };
    const std::filesystem::path shipped = folder / here.filename();
    const auto size = std::filesystem::file_size(here, unknown);
    return !unknown && std::filesystem::file_size(shipped, unknown) == size && !unknown &&
           text(here) == text(shipped);
}

bool is_scene_path(const std::string& path)
{
    return has_ending(path, ".mscene");
}

bool has_ending(const std::string& path, std::string_view ending)
{
    return path.size() > ending.size() &&
           std::equal(ending.begin(), ending.end(), path.end() - static_cast<std::ptrdiff_t>(ending.size()),
                      [](char a, char b) {
                          return a == (b >= 'A' && b <= 'Z' ? static_cast<char>(b - 'A' + 'a') : b);
                      });
}

std::string first_paragraph(const std::string& notes)
{
    std::string text;
    std::size_t at = 0;
    while (at < notes.size())
    {
        const std::size_t end = std::min(notes.find('\n', at), notes.size());
        const std::string line = notes.substr(at, end - at);
        at = end + 1;
        if (line.find_first_not_of(" \t\r") == std::string::npos)
        {
            if (text.empty())
            {
                continue;
            }
            break;
        }
        text += (text.empty() ? "" : " ") + line;
    }
    return text;
}

Start start_of(const run_layer::Scenario& scenario)
{
    Start start{scenario, {}};
    start.file.record.start = scene::open_draft(run_layer::make_draft(scenario));
    return start;
}

std::optional<Start> start_of(scene::SceneFile file)
{
    run_layer::DraftCheck checked =
        run_layer::check(scene::to_draft(file.record.start).draft, true);
    if (!checked.scenario)
    {
        return std::nullopt;
    }
    return Start{std::move(*checked.scenario), std::move(file)};
}

bool has_picture(run_layer::ScenarioType type)
{
    return type != run_layer::ScenarioType::Pipes; // ADR 0026
}

LoadedFile load_file(const std::string& path)
{
    LoadedFile out;
    if (!scene::is_scene_file(path))
    {
        run_layer::LoadResult read = run_layer::load_scenario_file(path);
        out.status = read.status;
        out.error = std::move(read.error);
        out.type = read.type;
        if (read.ok() && run_layer::fits_a_scene(read.type))
        {
            out.start = start_of(read.scenario);
            // What its opening comment says stays with it when it is saved as a scene. What
            // came through a pipe has been read, and would be waited for.
            std::error_code unknown;
            const std::u8string text{path.begin(), path.end()};
            if (std::filesystem::is_regular_file(std::filesystem::path{text}, unknown))
            {
                std::ifstream again{path};
                const run_layer::OpeningComment comment = run_layer::read_opening_comment(again);
                out.start->file.record.start.notes =
                    comment.name + (comment.notes.empty() ? "" : "\n\n" + comment.notes);
            }
        }
        return out;
    }
    scene::OpenedScene opened = scene::open_scene_file(path);
    if (!opened.run)
    {
        out.error = joined(opened.errors);
        return out;
    }
    out.type = opened.run->worlds().type();
    if (!has_picture(out.type))
    {
        out.error = "tanks and pipes have no picture here yet. malloy_nbody_terminal runs them";
        return out;
    }
    out.start = start_of(std::move(opened.file));
    if (out.start)
    {
        out.status = run_layer::LoadStatus::Ok;
    }
    else
    {
        out.error = "the scene could not be read as a whole"; // what begins can be checked
    }
    return out;
}

std::vector<run_layer::TemplateInfo> list_scene_files(const std::string& directory)
{
    std::vector<run_layer::TemplateInfo> all;
    // As list_templates() has it: a name that is no text in this system's own encoding
    // throws, and cannot be opened by one either.
    try
    {
        std::error_code failed;
        const std::u8string folder{directory.begin(), directory.end()};
        std::filesystem::directory_iterator at{std::filesystem::path{folder}, failed};
        for (; !failed && at != std::filesystem::directory_iterator{}; at.increment(failed))
        {
            std::error_code unknown;
            if (at->path().extension() == ".mscene" && at->is_regular_file(unknown))
            {
                const std::u8string path = at->path().generic_u8string();
                all.push_back(scene_info(std::string{path.begin(), path.end()}));
            }
        }
    }
    catch (const std::exception&)
    {
        // The ones before it are still good.
    }
    std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) {
        return a.file_name < b.file_name;
    });
    return all;
}
} // namespace viewer
