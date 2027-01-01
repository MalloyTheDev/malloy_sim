#include "picker.hpp"

#include <utility>

namespace viewer
{
namespace run = malloy::scenario;

void Picker::refresh()
{
    templates_ = run::list_templates(directory_);
    build_rows();
}

void Picker::set_search(std::string search)
{
    search_ = std::move(search);
    build_rows();
}

void Picker::set_show_2d(bool show)
{
    show_2d_ = show;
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
        if ((readable && !run::is_3d(info.type) && !show_2d_) || !run::matches(info, search_))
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
        const char* const detail = !readable ? "Error" : run::is_3d(info.type) ? "" : "2D";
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
    if (!run::is_3d(info->type))
    {
        return "2D: run with malloy_nbody_terminal";
    }
    return {};
}

void Picker::request(const std::string& path, bool discards_progress)
{
    problem_.reset();
    waiting_.reset();
    ready_.reset();
    run::LoadResult result = run::load_scenario_file(path);
    const std::string file = run::file_name(path);
    Problem problem{path, file + " could not be loaded", {}};

    // The dimension before the contents, as on the command line: a 2D file is
    // not one the viewer could draw if it were valid.
    const bool read = result.status != run::LoadStatus::ParseError &&
                      result.status != run::LoadStatus::Empty;
    if (read && !run::is_3d(result.type))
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
        (discards_progress ? waiting_ : ready_) = Loaded{path, std::move(result.scenario)};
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
