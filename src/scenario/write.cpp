#include <malloy/scenario/draft.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <istream>
#include <limits>
#include <sstream>
#include <string_view>
#include <system_error>
#include <utility>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

namespace malloy::scenario
{
namespace
{
// Builds the text a line at a time and counts the lines.
class Writer
{
public:
    void line(std::string_view text)
    {
        out_ += text;
        out_ += '\n';
        ++lines_;
    }

    template <typename... Values>
    void setting(const char* name, Values... values)
    {
        std::string text{name};
        ((text += ' ' + format_exact(values)), ...);
        line(text);
    }

    void setting(const char* name, const math::Vec2& v) { setting(name, v.x, v.y); }
    void setting(const char* name, const math::Vec3& v) { setting(name, v.x, v.y, v.z); }

    std::size_t lines() const { return lines_; }
    std::string take() { return std::move(out_); }

private:
    std::string out_;
    std::size_t lines_{0};
};

bool control(char c)
{
    return static_cast<unsigned char>(c) < 0x20 || c == 0x7f;
}

std::string_view without_spaces(std::string_view text)
{
    const auto space = [](char c) { return c == ' ' || control(c); };
    while (!text.empty() && space(text.front()))
    {
        text.remove_prefix(1);
    }
    while (!text.empty() && space(text.back()))
    {
        text.remove_suffix(1);
    }
    return text;
}

// Whether a comment line with this text would claim to be one of the template
// library's checks: its first word is "check", in any case.
bool claims_check(std::string_view text)
{
    constexpr std::string_view word = "check";
    text = without_spaces(text);
    return text.size() >= word.size() &&
           std::equal(word.begin(), word.end(), text.begin(),
                      [](char a, char b) { return a == (b | 0x20); }) &&
           (text.size() == word.size() || text[word.size()] == ' ' ||
            control(text[word.size()]));
}

// One line of a name or of the notes as comment lines. Control characters become
// spaces, and a line longer than the parser reads is cut at a space, or between
// two characters when it has none. No piece of it may claim to be a check.
void comment(Writer& out, std::string_view text)
{
    constexpr std::size_t longest = 1000; // bytes; the parser stops at 4096
    std::string clean;
    for (const char c : text)
    {
        clean += control(c) ? ' ' : c;
    }
    std::string_view rest{clean};
    do
    {
        std::size_t end = rest.size();
        if (end > longest)
        {
            end = rest.rfind(' ', longest);
            if (end == std::string_view::npos || end == 0)
            {
                end = longest;
                // Not inside a UTF-8 sequence, which is at most four bytes.
                while (end > longest - 3 &&
                       (static_cast<unsigned char>(rest[end]) & 0xC0) == 0x80)
                {
                    --end;
                }
            }
        }
        std::string_view piece = rest.substr(0, end);
        rest.remove_prefix(end);
        while (!piece.empty() && piece.back() == ' ')
        {
            piece.remove_suffix(1);
        }
        out.line(piece.empty() ? std::string{"#"}
                               : (claims_check(piece) ? "# Note: " : "# ") + std::string{piece});
        rest.remove_prefix(!rest.empty() && rest.front() == ' ' ? 1 : 0);
    } while (!rest.empty());
}

void write_comment(Writer& out, const Draft& draft)
{
    const std::string_view notes = draft.notes;
    const bool has_notes = !without_spaces(notes).empty();
    std::string name{without_spaces(draft.name)};
    if (name.empty() && !has_notes)
    {
        return;
    }
    std::replace(name.begin(), name.end(), '\n', ' ');
    comment(out, "MalloySim scenario: " + (name.empty() ? "untitled" : name));
    if (has_notes)
    {
        out.line("#");
        std::string_view rest = notes;
        while (!rest.empty())
        {
            const std::size_t end = rest.find('\n');
            comment(out, rest.substr(0, end));
            rest.remove_prefix(end == std::string_view::npos ? rest.size() : end + 1);
        }
    }
    out.line("");
}

void write_wall(Writer& out, const char* wall, math::Real temperature)
{
    // 0 is a wall that is not thermal, and the default. -0 is one too, and is
    // written to come back as it was.
    if (temperature != math::Real{0} || std::signbit(temperature))
    {
        out.line(std::string{"wall_temperature "} + wall + ' ' + format_exact(temperature));
    }
}

void write_settings(Writer& out, const Scenario& s)
{
    out.line(std::string{"type "} + type_name(s.type));
    out.line("");
    out.setting("dt", s.simulation.dt);
    out.line("steps " + std::to_string(s.steps));
    out.line("output_every " + std::to_string(s.output_every));
    switch (s.type)
    {
    case ScenarioType::NBody:
    case ScenarioType::NBody3D:
        out.line("");
        out.setting("g", s.nbody_settings.g);
        out.setting("softening", s.nbody_settings.softening);
        break;
    case ScenarioType::Particles:
    {
        const particles::ParticleSettings& p = s.particle_settings;
        out.line("");
        out.setting("bounds", p.bounds.min.x, p.bounds.min.y, p.bounds.max.x, p.bounds.max.y);
        out.setting("gravity", p.gravity);
        out.setting("restitution", p.restitution);
        out.setting("friction", p.friction);
        write_wall(out, "min_x", p.wall_temperature.min_x);
        write_wall(out, "max_x", p.wall_temperature.max_x);
        write_wall(out, "min_y", p.wall_temperature.min_y);
        write_wall(out, "max_y", p.wall_temperature.max_y);
        out.line("seed " + std::to_string(p.seed));
        break;
    }
    case ScenarioType::Particles3D:
    {
        const particles::ParticleSettings3D& p = s.particle3d_settings;
        out.line("");
        out.setting("bounds3", p.bounds.min.x, p.bounds.min.y, p.bounds.min.z, p.bounds.max.x,
                    p.bounds.max.y, p.bounds.max.z);
        out.setting("gravity3", p.gravity);
        out.setting("restitution", p.restitution);
        out.setting("friction", p.friction);
        write_wall(out, "min_x", p.wall_temperature.min_x);
        write_wall(out, "max_x", p.wall_temperature.max_x);
        write_wall(out, "min_y", p.wall_temperature.min_y);
        write_wall(out, "max_y", p.wall_temperature.max_y);
        write_wall(out, "min_z", p.wall_temperature.min_z);
        write_wall(out, "max_z", p.wall_temperature.max_z);
        out.line("seed " + std::to_string(p.seed));
        break;
    }
    case ScenarioType::Rigid:
        out.line("");
        out.setting("gravity", s.rigid_settings.gravity);
        out.setting("restitution", s.rigid_settings.restitution);
        out.setting("friction", s.rigid_settings.friction);
        break;
    case ScenarioType::Rigid3D:
        out.line("");
        out.setting("gravity3", s.rigid3d_settings.gravity);
        out.setting("force", s.rigid3d_settings.force);
        out.setting("torque", s.rigid3d_settings.torque);
        out.setting("restitution", s.rigid3d_settings.restitution);
        out.setting("friction", s.rigid3d_settings.friction);
        break;
    case ScenarioType::Charges:
        out.line("");
        out.setting("coulomb", s.charge_settings.k);
        out.setting("softening", s.charge_settings.softening);
        out.setting("efield", s.charge_settings.electric);
        out.setting("bfield", s.charge_settings.magnetic);
        break;
    case ScenarioType::Charges3D:
        out.line("");
        out.setting("coulomb", s.charge3d_settings.k);
        out.setting("softening", s.charge3d_settings.softening);
        out.setting("efield3", s.charge3d_settings.electric);
        out.setting("bfield3", s.charge3d_settings.magnetic);
        break;
    case ScenarioType::Springs:
    case ScenarioType::Springs3D:
        break; // everything else belongs to a node or a spring
    case ScenarioType::Cars:
    case ScenarioType::Pipes:
        break; // write_draft() has turned it away
    }
}

// "# rigid_box3d <mass> <hx> <hy> <hz> ...", the way the format is documented.
std::string legend(const char* key, std::span<const Field> fields)
{
    std::string text = std::string{"# "} + key;
    for (const Field& field : fields)
    {
        std::string_view names{field.names};
        while (!names.empty())
        {
            const std::size_t end = names.find(' ');
            text += " <" + std::string{names.substr(0, end)} + '>';
            names.remove_prefix(end == std::string_view::npos ? names.size() : end + 1);
        }
    }
    return text;
}

// A node's number, which the parser reads as a whole number and so not with the
// exponent the shortest form of 100000 has. A number past the largest the parser
// reads is written as that one, since no scenario has either node. Anything else
// is written as it is, and check() says what is wrong with it.
std::string node_number(math::Real value)
{
    constexpr math::Real past_largest = 18446744073709551616.0; // 2^64
    if (!(value >= 0) || value != std::floor(value))
    {
        return format_exact(value);
    }
    return std::to_string(value < past_largest ? static_cast<std::uint64_t>(value)
                                               : std::numeric_limits<std::uint64_t>::max());
}

void write_object(Writer& out, const Object& object)
{
    std::string text = key(object.kind);
    std::size_t at = 0;
    for (const Field& field : fields(object.kind))
    {
        for (std::size_t i = 0; i < field.count; ++i, ++at)
        {
            const math::Real value = at < object.values.size() ? object.values[at] : field.start;
            text += ' ' + (field.index ? node_number(value) : format_exact(value));
        }
        // A ball's moments of inertia go between its mass and its radius.
        if (object.kind == ObjectKind::Sphere3 && at == 1 && object.values.size() > 1)
        {
            const std::string moment =
                ' ' + format_exact(ball_inertia(object.values[0], object.values[1]));
            text += moment + moment + moment;
        }
    }
    out.line(text);
}

void write_objects(Writer& out, const std::vector<Object>& objects,
                   std::vector<std::size_t>* lines)
{
    if (objects.empty())
    {
        return;
    }
    out.line("");
    std::string_view last;
    std::vector<ObjectKind> explained;
    for (const Object& object : objects)
    {
        // Two kinds share rigid_body3d; the one with typed inertia has all its fields.
        const ObjectKind kind =
            object.kind == ObjectKind::Sphere3 ? ObjectKind::RigidBody3 : object.kind;
        if (key(kind) != last &&
            std::find(explained.begin(), explained.end(), kind) == explained.end())
        {
            out.line(legend(key(kind), fields(kind)));
            explained.push_back(kind);
        }
        last = key(kind);
        write_object(out, object);
        if (lines != nullptr)
        {
            lines->push_back(out.lines());
        }
    }
}

std::filesystem::path path_of(const std::string& utf8)
{
    return std::filesystem::path{std::u8string{utf8.begin(), utf8.end()}};
}
} // namespace

std::string write_draft(const Draft& draft, SourceLines* lines)
{
    Writer out;
    if (lines != nullptr)
    {
        *lines = {};
    }
    if (draft.settings.type == ScenarioType::Cars || draft.settings.type == ScenarioType::Pipes)
    {
        return {};
    }
    write_comment(out, draft);
    write_settings(out, draft.settings);
    write_objects(out, draft.planes, lines != nullptr ? &lines->planes : nullptr);
    write_objects(out, draft.bodies, lines != nullptr ? &lines->bodies : nullptr);
    write_objects(out, draft.springs, lines != nullptr ? &lines->springs : nullptr);
    return out.take();
}

std::string write_scenario(const Scenario& scenario, const std::string& name,
                           const std::string& notes)
{
    return write_draft(make_draft(scenario, name, notes));
}

OpeningComment read_opening_comment(std::istream& input)
{
    constexpr std::size_t max_head_bytes = 64U * 1024U; // as describe() reads
    std::string head(max_head_bytes, '\0');
    input.read(head.data(), static_cast<std::streamsize>(head.size()));
    head.resize(static_cast<std::size_t>(input.gcount()));

    OpeningComment result;
    {
        std::istringstream text(head);
        result.name = describe(text);
    }

    std::string_view rest{head};
    if (rest.starts_with("\xEF\xBB\xBF"))
    {
        rest.remove_prefix(3);
    }
    enum class Part
    {
        Before,
        Name,
        Notes,
    };
    Part part = Part::Before;
    std::string notes;
    while (!rest.empty())
    {
        const std::size_t end = rest.find('\n');
        std::string_view line = rest.substr(0, end);
        rest.remove_prefix(end == std::string_view::npos ? rest.size() : end + 1);
        const std::string_view bare = without_spaces(line);
        if (bare.empty() && part == Part::Before)
        {
            continue;
        }
        if (bare.empty() || bare.front() != '#')
        {
            break;
        }
        line = line.substr(line.find('#') + 1);
        if (line.starts_with(' '))
        {
            line.remove_prefix(1);
        }
        const std::string_view words = without_spaces(line);
        if (part == Part::Before && !words.empty())
        {
            part = Part::Name;
            // describe() gives a list a capital to start with. What was typed stays.
            constexpr std::string_view prefix = "MalloySim scenario:";
            const std::string_view typed =
                without_spaces(words.starts_with(prefix) ? words.substr(prefix.size()) : words);
            if (!typed.empty() && !result.name.empty())
            {
                result.name.front() = typed.front();
            }
        }
        else if (part == Part::Name && words.empty())
        {
            part = Part::Notes;
        }
        else if (part == Part::Notes && !claims_check(line))
        {
            for (const char c : line)
            {
                notes += control(c) ? ' ' : c;
            }
            while (!notes.empty() && notes.back() == ' ')
            {
                notes.pop_back();
            }
            notes += '\n';
        }
    }
    while (!notes.empty() && notes.back() == '\n')
    {
        notes.pop_back();
    }
    notes.erase(0, std::min(notes.find_first_not_of('\n'), notes.size()));
    result.notes = std::move(notes);
    return result;
}

std::string suggested_file_name(const std::string& name)
{
    constexpr std::size_t longest = 60;
    std::string stem;
    for (const char c : name)
    {
        const char small = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
        const bool kept = (small >= 'a' && small <= 'z') || (small >= '0' && small <= '9');
        if (kept)
        {
            stem += small;
        }
        else if (!stem.empty() && stem.back() != '_')
        {
            stem += '_';
        }
        if (stem.size() == longest)
        {
            break;
        }
    }
    while (!stem.empty() && stem.back() == '_')
    {
        stem.pop_back();
    }
    // Windows keeps these for devices, whatever follows the point.
    constexpr std::array<std::string_view, 4> devices{"con", "prn", "aux", "nul"};
    const bool numbered = stem.size() == 4 && (stem.starts_with("com") || stem.starts_with("lpt"));
    if (stem.empty())
    {
        stem = "scenario";
    }
    else if (numbered || std::find(devices.begin(), devices.end(), stem) != devices.end())
    {
        stem += "_scenario";
    }
    return stem + ".scn";
}

std::string save_text(const std::string& path, const std::string& text, bool replace)
{
    namespace fs = std::filesystem;
    try
    {
        fs::path target = path_of(path);
        std::error_code error;
        const bool exists = fs::exists(target, error);
        if (exists && !replace)
        {
            return "a file with this name already exists: " + path;
        }
        if (exists && !fs::is_regular_file(target, error))
        {
            return "this is not a file that can be replaced: " + path;
        }
        if (exists)
        {
            const fs::path real = fs::canonical(target, error);
            target = error ? target : real;
        }
        fs::path temporary;
        for (int tries = 1; tries == 1 || fs::exists(fs::symlink_status(temporary, error));
             ++tries)
        {
            temporary = target;
            temporary += ".saving" + (tries == 1 ? std::string{} : std::to_string(tries));
        }
        {
            std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
            file.write(text.data(), static_cast<std::streamsize>(text.size()));
            file.close();
            if (!file)
            {
                fs::remove(temporary, error);
                return "cannot write the file: " + path;
            }
        }
        fs::rename(temporary, target, error);
        if (error)
        {
            std::error_code ignored;
            fs::remove(temporary, ignored);
            return "cannot write the file: " + path;
        }
        return {};
    }
    catch (const std::exception&)
    {
        // A name that is not valid UTF-8 cannot be made into a path on Windows.
        return "cannot write the file: " + path;
    }
}
} // namespace malloy::scenario
