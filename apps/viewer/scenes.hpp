#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scenario/templates.hpp>
#include <malloy/scene/file.hpp>

// The two kinds of file a person can open: a scenario (.scn), and a scene (.mscene), which
// also holds names, units and what was changed on the way (docs/14). In the viewer either
// becomes the same thing, a scene to run. No window and no drawing.
namespace viewer
{
// What one is called that has neither a name nor a file.
inline constexpr const char* new_scene = "New scene";

// What a run begins from.
struct Start
{
    // Its settings and what it starts with. One with cars has no text (ADR 0024).
    malloy::scenario::Scenario scenario;
    // The same as a scene, with the changes of its run, and where that stood.
    malloy::scene::SceneFile file;
};

// A file that loaded and is ready to run.
struct Loaded
{
    std::string path;
    Start start;
};

// A scenario as the start of a run in which nothing has been changed.
Start start_of(const malloy::scenario::Scenario& scenario);
// A scene as one, or nothing when it cannot run.
std::optional<Start> start_of(malloy::scene::SceneFile file);

// A file that was read, or why it cannot be run. Both kinds answer in the same words.
struct LoadedFile
{
    malloy::scenario::LoadStatus status{malloy::scenario::LoadStatus::ParseError};
    std::string error;
    malloy::scenario::ScenarioType type{malloy::scenario::ScenarioType::NBody};
    std::optional<Start> start; // when it is Ok, and the type fits a scene
};
LoadedFile load_file(const std::string& path);

// Whether the viewer can draw a science yet. It lists the files of one that it cannot draw, and
// says what runs them.
bool has_picture(malloy::scenario::ScenarioType type);

// The line of a list for each scene file of a folder, by name, as list_templates() has one
// for each scenario file.
std::vector<malloy::scenario::TemplateInfo> list_scene_files(const std::string& directory);

// The first paragraph of a scene's notes, on one line.
std::string first_paragraph(const std::string& notes);

// Whether a name ends so, in whatever case. `ending` is in lower case.
bool has_ending(const std::string& path, std::string_view ending);

// Whether a name ends as the name of a scene file does.
bool is_scene_path(const std::string& path);

// Whether a file is in a folder that comes with the program, or is an unchanged copy of one in
// it. Each build makes those folders anew, so nothing of a person's is saved there.
bool came_with_the_program(const std::string& path, const std::string& folder);
} // namespace viewer
