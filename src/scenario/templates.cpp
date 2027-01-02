#include <malloy/scenario/templates.hpp>

#include <algorithm>
#include <exception>
#include <filesystem>
#include <fstream>
#include <istream>
#include <string_view>
#include <system_error>
#include <tuple>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>

namespace malloy::scenario
{
namespace
{
constexpr std::size_t max_head_bytes = 64U * 1024U;

// A space or a control character.
bool blank(char c)
{
    return static_cast<unsigned char>(c) <= 0x20 || c == 0x7f;
}

std::string_view trimmed(std::string_view text)
{
    while (!text.empty() && blank(text.front()))
    {
        text.remove_prefix(1);
    }
    while (!text.empty() && blank(text.back()))
    {
        text.remove_suffix(1);
    }
    return text;
}

// U+0080 to U+009F, the control characters past ASCII: C2 80 to C2 9F.
bool wide_control(std::string_view text, std::size_t i)
{
    return i + 1 < text.size() && static_cast<unsigned char>(text[i]) == 0xC2 &&
           static_cast<unsigned char>(text[i + 1]) >= 0x80 &&
           static_cast<unsigned char>(text[i + 1]) <= 0x9F;
}

// Appends text with every run of blanks as one space.
void append_words(std::string& out, std::string_view text)
{
    for (std::size_t i = 0; i < text.size(); ++i)
    {
        const bool wide = wide_control(text, i);
        if (wide)
        {
            ++i; // both of its bytes
        }
        if (!wide && !blank(text[i]))
        {
            out.push_back(text[i]);
        }
        else if (!out.empty() && out.back() != ' ')
        {
            out.push_back(' ');
        }
    }
}

char lower(char c)
{
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
}

// ASCII only, so a byte of a UTF-8 character is never changed.
void capitalize(std::string& text)
{
    if (!text.empty() && text.front() >= 'a' && text.front() <= 'z')
    {
        text.front() = static_cast<char>(text.front() - 'a' + 'A');
    }
}

// The path in UTF-8, which is what the parser opens: the front ends' manifest
// makes UTF-8 the narrow code page on Windows (issue #33).
std::string utf8(const std::filesystem::path& path)
{
    const std::u8string text = path.u8string();
    return std::string{text.begin(), text.end()};
}

std::filesystem::path from_utf8(const std::string& text)
{
    return std::filesystem::path{std::u8string{text.begin(), text.end()}};
}
} // namespace

std::string file_name(const std::string& path)
{
    const std::size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

std::string title(const std::string& name)
{
    std::string_view stem{name};
    for (const std::string_view extension : {std::string_view{".scn"}, std::string_view{".mscene"}})
    {
        if (stem.ends_with(extension))
        {
            stem.remove_suffix(extension.size());
            break;
        }
    }

    std::string text;
    for (const char c : stem)
    {
        if (c != '_' && c != ' ')
        {
            text.push_back(c);
        }
        else if (!text.empty() && text.back() != ' ')
        {
            text.push_back(' ');
        }
    }
    if (!text.empty() && text.back() == ' ')
    {
        text.pop_back();
    }
    if (text.empty())
    {
        return name;
    }

    // "12d" is a word with a number in it, not the second dimension.
    const std::size_t n = text.size();
    if (n >= 2 && (text[n - 2] == '2' || text[n - 2] == '3') && lower(text[n - 1]) == 'd' &&
        (n == 2 || text[n - 3] < '0' || text[n - 3] > '9'))
    {
        text[n - 1] = 'D';
        if (n > 2 && text[n - 3] != ' ')
        {
            text.insert(n - 2, 1, ' ');
        }
    }
    capitalize(text);
    return text;
}

std::string describe(std::istream& input)
{
    std::string head(max_head_bytes, '\0');
    input.read(head.data(), static_cast<std::streamsize>(head.size()));
    head.resize(static_cast<std::size_t>(input.gcount()));

    std::string_view rest{head};
    if (rest.substr(0, 3) == "\xEF\xBB\xBF") // the parser skips it too (issue #32)
    {
        rest.remove_prefix(3);
    }

    std::string text;
    while (!rest.empty())
    {
        const std::size_t end = rest.find('\n');
        std::string_view line = trimmed(rest.substr(0, end));
        rest.remove_prefix(end == std::string_view::npos ? rest.size() : end + 1);
        if (line.empty() && text.empty())
        {
            continue; // blank lines before the comment
        }
        if (line.empty() || line.front() != '#')
        {
            break;
        }
        line = trimmed(line.substr(1));
        if (line.empty())
        {
            if (text.empty())
            {
                continue; // a bare '#' above the first paragraph
            }
            break;
        }
        constexpr std::string_view prefix = "MalloySim scenario:";
        if (text.empty() && line.substr(0, prefix.size()) == prefix)
        {
            line = trimmed(line.substr(prefix.size()));
        }
        if (!text.empty())
        {
            text.push_back(' ');
        }
        append_words(text, line);
    }
    std::string description{trimmed(text)};
    capitalize(description);
    return description;
}

TemplateInfo read_template(const std::string& path)
{
    TemplateInfo info;
    info.path = path;
    info.file_name = file_name(path);
    {
        std::ifstream file(path, std::ios::binary);
        if (file)
        {
            info.description = describe(file);
        }
    }
    const ScenarioParseResult parsed = parse_scenario_file(path);
    if (!parsed.ok)
    {
        info.error = parsed.error;
        return info;
    }
    const Scenario& s = parsed.scenario;
    info.type = s.type;
    info.dt = s.simulation.dt;
    info.steps = s.steps;
    info.duration = s.simulation.dt * static_cast<math::Real>(s.steps);
    info.entities = entity_count(s);
    info.seed = seed_text(s);
    return info;
}

std::vector<TemplateInfo> list_templates(const std::string& directory)
{
    namespace fs = std::filesystem;
    std::vector<TemplateInfo> list;
    // The error_code forms do not throw for a file system error, but on Windows
    // converting a name can, when it is not valid UTF-8 or UTF-16. Such a name
    // cannot be opened by a narrow path either: there is nothing to list.
    fs::path folder;
    try
    {
        folder = from_utf8(directory);
    }
    catch (const std::exception&)
    {
        return list;
    }
    std::error_code error;
    fs::directory_iterator entry{folder, error};
    for (; !error && entry != fs::directory_iterator{}; entry.increment(error))
    {
        std::error_code kind;
        if (entry->path().extension() != fs::path{".scn"} || !entry->is_regular_file(kind))
        {
            continue;
        }
        std::string path;
        try
        {
            path = utf8(entry->path());
        }
        catch (const std::exception&)
        {
            continue;
        }
        list.push_back(read_template(path));
    }
    std::sort(list.begin(), list.end(), [](const TemplateInfo& a, const TemplateInfo& b) {
        const auto key = [](const TemplateInfo& t) {
            return std::tuple{!t.error.empty(), t.error.empty() ? domain_of(t.type) : Domain{},
                              std::string_view{t.file_name}};
        };
        return key(a) < key(b);
    });
    return list;
}

bool matches(const TemplateInfo& info, const std::string& search)
{
    const auto contains = [&search](const std::string& text) {
        return search.empty() ||
               std::search(text.begin(), text.end(), search.begin(), search.end(),
                           [](char a, char b) { return lower(a) == lower(b); }) != text.end();
    };
    return contains(info.file_name) || contains(title(info.file_name)) ||
           contains(info.description);
}
} // namespace malloy::scenario
