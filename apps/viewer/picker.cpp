#include "picker.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <utility>

namespace viewer
{
namespace run = malloy::scenario;

void Picker::refresh()
{
    templates_ = run::list_templates(directory_);
    if (!scenes_.empty())
    {
        for (run::TemplateInfo& info : list_scene_files(scenes_))
        {
            templates_.push_back(std::move(info));
        }
        // By domain, and the files with an error last, as the two lists are.
        std::stable_sort(templates_.begin(), templates_.end(), [](const auto& a, const auto& b) {
            const auto place = [](const run::TemplateInfo& info) {
                return std::pair{!info.error.empty(),
                                 info.error.empty() ? run::domain_of(info.type) : run::Domain{}};
            };
            return place(a) < place(b);
        });
    }
    build_rows();
}

void Picker::set_search(std::string search)
{
    search_ = std::move(search);
    build_rows();
}

void Picker::set_kind(const Kind& kind)
{
    kind_ = kind;
    build_rows();
}

void Picker::build_rows()
{
    rows_.clear();
    std::string group;
    bool still_there = false;
    for (std::size_t i = 0; i < templates_.size(); ++i)
    {
        const run::TemplateInfo& info = templates_[i];
        const bool readable = info.error.empty();
        const bool flat = readable && !run::fits_a_scene(info.type);
        const bool listed =
            flat == kind_.flat &&
            (!kind_.domain || (readable && run::domain_of(info.type) == *kind_.domain));
        if (!listed || !run::matches(info, search_))
        {
            continue;
        }
        const std::string heading =
            readable ? run::domain_name(run::domain_of(info.type)) : "Files with an error";
        if (heading != group)
        {
            group = heading;
            rows_.push_back(Row{heading, {}, std::nullopt});
        }
        const char* const detail = !readable ? "Error" : run::fits_a_scene(info.type) ? "" : "2D";
        rows_.push_back(Row{run::title(info.file_name), detail, i});
        still_there = still_there || info.path == chosen_;
    }
    if (!still_there)
    {
        chosen_.clear();
        for (std::size_t r = 0; r < rows_.size() && chosen_.empty(); ++r)
        {
            choose_row(r);
        }
    }
}

std::optional<std::size_t> Picker::chosen_row() const
{
    for (std::size_t r = 0; r < rows_.size(); ++r)
    {
        if (rows_[r].entry && templates_[*rows_[r].entry].path == chosen_)
        {
            return r;
        }
    }
    return std::nullopt;
}

void Picker::choose_row(std::size_t row)
{
    if (row < rows_.size() && rows_[row].entry)
    {
        chosen_ = templates_[*rows_[row].entry].path;
    }
}

const run::TemplateInfo* Picker::chosen() const
{
    const std::optional<std::size_t> row = chosen_row();
    return row ? &templates_[*rows_[*row].entry] : nullptr;
}

std::string Picker::refusal() const
{
    const run::TemplateInfo* info = chosen();
    if (info == nullptr)
    {
        return "Choose a scenario to load.";
    }
    if (!info->error.empty())
    {
        return "This file has an error and cannot be loaded.";
    }
    if (!run::fits_a_scene(info->type))
    {
        return "2D: run with malloy_nbody_terminal";
    }
    return {};
}

bool Picker::ships(const std::string& path) const
{
    const auto as_path = [](const std::string& text) {
        return std::filesystem::path{std::u8string{text.begin(), text.end()}};
    };
    std::error_code unknown;
    if (scenes_.empty())
    {
        return false;
    }
    const std::filesystem::path here = as_path(path);
    const std::filesystem::path folder = as_path(scenes_);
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

void Picker::request(const std::string& path, bool discards_progress)
{
    problem_.reset();
    waiting_.reset();
    ready_.reset();
    LoadedFile result = load_file(path);
    const std::string file = run::file_name(path);
    Problem problem{path, file + " could not be loaded", {}};

    // The dimension before the contents, as on the command line: a 2D file is
    // not one the viewer could draw if it were valid.
    const bool read = result.status != run::LoadStatus::ParseError &&
                      result.status != run::LoadStatus::Empty;
    if (read && !run::fits_a_scene(result.type))
    {
        problem.message = "This is a 2D scenario (type " + std::string{run::type_name(result.type)} +
                          "). The viewer draws 3D scenarios only. Run it with "
                          "malloy_nbody_terminal.";
        problem_ = std::move(problem);
        return;
    }
    switch (result.status)
    {
    case run::LoadStatus::Ok:
        (discards_progress ? waiting_ : ready_) = Loaded{path, std::move(*result.start)};
        return;
    case run::LoadStatus::ParseError:
        problem.message = result.error;
        break;
    case run::LoadStatus::Empty:
        problem.message =
            "The file defines nothing to simulate (no bodies, particles, charges or springs).";
        break;
    case run::LoadStatus::InvalidSettings:
        problem.message = file + ": invalid configuration. Invalid settings.";
        break;
    case run::LoadStatus::InvalidState:
        problem.message = file + ": invalid configuration. Invalid state.";
        break;
    }
    problem_ = std::move(problem);
}

void Picker::offer(Loaded scene, bool discards_progress)
{
    problem_.reset();
    waiting_.reset();
    ready_.reset();
    (discards_progress ? waiting_ : ready_) = std::move(scene);
}

void Picker::confirm()
{
    if (waiting_)
    {
        ready_ = std::move(waiting_);
        waiting_.reset();
    }
}

std::optional<Loaded> Picker::take()
{
    std::optional<Loaded> out = std::move(ready_);
    ready_.reset();
    return out;
}
} // namespace viewer
