#include <malloy/scene/model_files.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <set>
#include <string_view>
#include <system_error>
#include <utility>

#include <malloy/math/quat.hpp>
#include <malloy/scenario/draft.hpp>

namespace malloy::scene
{
namespace
{
namespace fs = std::filesystem;
using math::Vec3;

constexpr const char* folder_name = "models";

fs::path path_of(const std::string& utf8)
{
    return fs::path{std::u8string{utf8.begin(), utf8.end()}};
}

std::string text_of(const fs::path& path)
{
    const std::u8string utf8 = path.u8string();
    return {utf8.begin(), utf8.end()};
}

// "models/Ship-3f2a9c01.glb", for a person.
std::string called(const ModelFile& model) { return std::string{folder_name} + '/' + model.file; }

// Beside the scene file, and where that is a link, beside what it leads to, which is where
// scenario::save_text() writes.
fs::path folder_of(const std::string& scene_path)
{
    const fs::path scene = path_of(scene_path);
    std::error_code error;
    const fs::path real = fs::canonical(scene, error);
    return (error ? scene : real).parent_path() / folder_name;
}

// Why nothing can be read from or written to the folder. One that is not there is no reason.
std::string folder_problem(const fs::path& folder)
{
    std::error_code error;
    const fs::file_type type = fs::symlink_status(folder, error).type();
    return type == fs::file_type::directory || type == fs::file_type::not_found
               ? ""
               : "What is called models beside the scene is no folder of its own, or is closed to "
                 "this program. So no file of a model is read from it or put into it.";
}

// Why a model cannot be looked for: a name that leads elsewhere, or no hash to know it by.
std::string unusable(const ModelFile& model)
{
    const std::vector<Problem> found = problems(model);
    return found.empty() ? "" : "A model cannot be used: " + describe(found.front()) + '.';
}

enum class State
{
    Right,
    Missing,
    Other, // it has other contents
    Unreadable,
};

// Reads the file of a model, whose name has been judged.
State read_file(const fs::path& path, const ModelFile& model, std::vector<std::uint8_t>& out)
{
    std::error_code error;
    const fs::file_type type = fs::symlink_status(path, error).type();
    if (type == fs::file_type::not_found)
    {
        return State::Missing;
    }
    if (type != fs::file_type::regular)
    {
        return State::Unreadable; // a link could lead anywhere, and a device might never end
    }
    const std::uintmax_t size = fs::file_size(path, error);
    if (error)
    {
        return State::Unreadable;
    }
    if (size != model.bytes)
    {
        return State::Other;
    }
    std::ifstream input(path, std::ios::binary);
    out.resize(static_cast<std::size_t>(size));
    input.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(out.size()));
    if (!input)
    {
        return State::Unreadable;
    }
    return sha256(out) == model.hash ? State::Right : State::Other;
}

// What to add to the names in a sentence: "a", "a, b".
void list(std::string& names, const std::string& name)
{
    names += (names.empty() ? "" : ", ") + name;
}

std::string save_all(const std::string& scene_path, const std::vector<ModelFile>& models,
                     const ModelBytes& bytes)
{
    const fs::path folder = folder_of(scene_path);
    if (std::string problem = folder_problem(folder); !problem.empty())
    {
        return problem;
    }
    std::vector<const ModelFile*> files; // one of each, since two scales share a file
    std::vector<const ModelFile*> to_write;
    std::string missing;
    for (const ModelFile& model : models)
    {
        if (std::string problem = unusable(model); !problem.empty())
        {
            return problem;
        }
        bool again = false;
        for (const ModelFile* const other : files)
        {
            if (!clash(*other, model).empty())
            {
                return "Two models have different files of one name: " + called(model) + '.';
            }
            again = again || other->file == model.file;
        }
        if (again)
        {
            continue;
        }
        files.push_back(&model);

        std::vector<std::uint8_t> there;
        switch (read_file(folder / path_of(model.file), model, there))
        {
        case State::Right:
            break;
        case State::Other:
            return called(model) + " is there already with other contents, and is left as it is. "
                                   "Move it away and save again.";
        case State::Unreadable:
            return called(model) + " is there already and cannot be read.";
        case State::Missing:
            if (const auto handed = bytes.find(model.hash); handed == bytes.end())
            {
                list(missing, model.file);
            }
            else if (handed->second.size() != model.bytes || sha256(handed->second) != model.hash)
            {
                return "What is open as " + model.file + " is not the file of that model.";
            }
            else
            {
                to_write.push_back(&model);
            }
            break;
        }
    }
    if (!missing.empty())
    {
        return "These files of models are not beside the scene and not open: " + missing + '.';
    }
    if (to_write.empty())
    {
        return {};
    }
    std::error_code error;
    fs::create_directory(folder, error);
    if (error)
    {
        return "The folder models cannot be made beside the scene.";
    }
    for (const ModelFile* const model : to_write)
    {
        const std::span<const std::uint8_t> handed = bytes.at(model->hash);
        const std::string problem = scenario::save_text(
            text_of(folder / path_of(model->file)),
            std::string_view{reinterpret_cast<const char*>(handed.data()), handed.size()}, false);
        // Another save may have put the same file there a moment ago.
        if (std::vector<std::uint8_t> there;
            !problem.empty() &&
            read_file(folder / path_of(model->file), *model, there) != State::Right)
        {
            return called(*model) + " cannot be saved: " + problem + '.';
        }
    }
    return {};
}
} // namespace

std::string file_name_for(const std::string& picked_name, const std::string& hash)
{
    const std::string ending = '-' + hash.substr(0, 8) + ".glb";
    std::string_view rest = picked_name;
    if (const std::size_t folder = rest.find_last_of("/\\"); folder != std::string_view::npos)
    {
        rest.remove_prefix(folder + 1);
    }
    if (rest.size() >= 4 && rest[rest.size() - 4] == '.' &&
        std::equal(rest.end() - 3, rest.end(), "glb",
                   [](char a, char b) { return (a | 0x20) == b; }))
    {
        rest.remove_suffix(4);
    }

    // One character after the other, with _ for each byte that no name can have.
    std::string name;
    while (!rest.empty())
    {
        std::size_t length = 1;
        while (length < 4 && length < rest.size() &&
               !name_error(std::string{rest.substr(0, length)}).empty())
        {
            ++length;
        }
        std::string one{rest.substr(0, length)};
        if (!name_error(one).empty() || one.find_first_of(":*?\"<>|") != std::string::npos)
        {
            one = "_";
            length = 1;
        }
        if (name.size() + one.size() + ending.size() > max_file_name)
        {
            break;
        }
        name += one;
        rest.remove_prefix(length);
    }
    const auto plain = [](char c) { return c != ' ' && c != '.'; };
    name.erase(std::find_if(name.rbegin(), name.rend(), plain).base(), name.end());
    name.erase(name.begin(), std::find_if(name.begin(), name.end(), plain));
    // "con.old" would still be the screen to Windows, whatever comes after it.
    return name.empty() || !file_name_error(name + ending).empty() ? "Model" + ending
                                                                   : name + ending;
}

std::string save_models(const std::string& scene_path, const std::vector<ModelFile>& models,
                        const ModelBytes& bytes)
{
    if (models.empty())
    {
        return {};
    }
    try
    {
        return save_all(scene_path, models, bytes);
    }
    catch (const std::exception&) // no memory, or a path that is none on this system
    {
        return "The files of the models cannot be saved beside the scene.";
    }
}

OpenedModel open_model(const std::string& scene_path, const ModelFile& model)
{
    OpenedModel out;
    out.problem = unusable(model);
    if (!out.ok())
    {
        return out;
    }
    State state = State::Unreadable;
    try
    {
        const fs::path folder = folder_of(scene_path);
        out.problem = folder_problem(folder);
        if (!out.ok())
        {
            return out;
        }
        state = read_file(folder / path_of(model.file), model, out.bytes);
    }
    catch (const std::exception&)
    {
        state = State::Unreadable;
    }
    switch (state)
    {
    case State::Right:
        break;
    case State::Missing:
        out.problem = "The file of this model is not there: " + called(model) +
                      ". It belongs beside the scene file.";
        break;
    case State::Other:
        out.problem = called(model) + " is not the file that the scene was made with. It was "
                                      "changed or cut short, or another one has its name.";
        break;
    case State::Unreadable:
        out.problem = called(model) + " cannot be read.";
        break;
    }
    if (!out.ok())
    {
        out.bytes.clear();
    }
    return out;
}

ModelBody make_body(const rigid::MassProperties3D& properties, std::span<const Vec3> points,
                    Id model, std::vector<std::uint32_t> parts, const Vec3& place)
{
    const auto refuse = [](std::string problem)
    {
        ModelBody none;
        none.problem = std::move(problem);
        return none;
    };
    if (!(properties.mass > Real{0}))
    {
        return refuse("This model has no mass, so it cannot be a body.");
    }
    if (!math::is_finite(properties.center_of_mass) || !math::is_unit(properties.orientation))
    {
        return refuse("Where this model balances is not known, so it cannot be a body.");
    }
    const math::Quat turn = math::normalize(properties.orientation);
    Vec3 half{};
    for (const Vec3& point : points)
    {
        const Vec3 from_middle =
            math::rotate(math::conjugate(turn), point - properties.center_of_mass);
        if (!math::is_finite(from_middle))
        {
            return refuse("This model has a point that is nowhere, so it cannot be a body.");
        }
        half.x = std::max(half.x, std::abs(from_middle.x));
        half.y = std::max(half.y, std::abs(from_middle.y));
        half.z = std::max(half.z, std::abs(from_middle.z));
    }
    const Real least = std::max({half.x, half.y, half.z}) / Real{1000};
    if (!(least > Real{0}))
    {
        return refuse("This model has no size, so it cannot be a body.");
    }

    rigid::RigidBody3D body = rigid::rigid_body_from(properties);
    body.orientation = turn;
    body.position = place + properties.center_of_mass;
    body.half_extents =
        Vec3{std::max(half.x, least), std::max(half.y, least), std::max(half.z, least)};
    ModelBody out;
    out.object = scenario::shape_object(body);
    out.shown = Shown{model, std::move(parts), properties.center_of_mass, turn};

    // The same judges as for a body that somebody typed.
    scenario::Draft draft;
    draft.settings.type = scenario::ScenarioType::Rigid3D;
    scenario::add(draft, out.object);
    if (const auto check = scenario::check(draft); !check.problems.empty())
    {
        return refuse("This model cannot be a body: " + check.problems.front().reason + '.');
    }
    return out;
}
} // namespace malloy::scene
