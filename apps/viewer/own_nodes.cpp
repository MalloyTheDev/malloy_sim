#include "own_nodes.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string_view>
#include <utility>

#include <malloy/nodes/change.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/scenario/draft.hpp>

#include "scenes.hpp"

namespace viewer
{
namespace nodes = malloy::nodes;

namespace
{
constexpr const char* file_name = "my_nodes.txt";
constexpr std::size_t most = 16U * 1024U * 1024U; // bytes; far more than anybody types

std::filesystem::path path_of(const std::string& text)
{
    return std::filesystem::path(std::u8string(text.begin(), text.end()));
}

struct Text
{
    std::string text;
    std::string error;
};
Text text_of(const std::filesystem::path& path)
{
    std::ifstream file(path, std::ios::binary);
    std::error_code unknown;
    if (!file || std::filesystem::is_directory(path, unknown))
    {
        return {{}, "the file cannot be opened"};
    }
    std::string text;
    std::string part(65536, '\0');
    while (file.read(part.data(), static_cast<std::streamsize>(part.size())) || file.gcount() > 0)
    {
        text.append(part, 0, static_cast<std::size_t>(file.gcount()));
        if (text.size() > most)
        {
            return {{}, "the file is too large"};
        }
    }
    return {std::move(text), {}};
}
} // namespace

OwnNodes::OwnNodes(std::string folder) : folder_{std::move(folder)}
{
    read();
}

void OwnNodes::read()
{
    if (folder_.empty())
    {
        return;
    }
    const std::filesystem::path path = path_of(folder_) / file_name;
    std::error_code unknown;
    if (!std::filesystem::exists(path, unknown) && !unknown)
    {
        unreadable_.clear();
        all_.clear();
        return;
    }
    const Text text = text_of(path);
    nodes::Document document;
    unreadable_ = text.error.empty() ? nodes::read_document(text.text, document) : text.error;
    if (unreadable_.empty())
    {
        all_ = std::move(document.definitions);
    }
}

std::string OwnNodes::keep(const nodes::Definitions& from, const std::string& id)
{
    read();
    if (!unreadable_.empty())
    {
        return "My nodes could not be read, and so nothing is written over them: " + unreadable_;
    }
    nodes::Definitions changed = all_;
    const nodes::Shared copy = nodes::copy_of(from, id);
    // It was asked for this one. What it uses inside may be kept in another version, which other
    // nodes use too.
    for (const nodes::Compared& each : nodes::compare(all_, copy.definitions, {}))
    {
        if (each.found == nodes::Found::Different && each.id != id)
        {
            return each.name + ", which it uses inside, is another version in My nodes. Look " +
                   "inside, open the card of " + each.name + ", and say there which of the two " +
                   "to have.";
        }
    }
    const nodes::Taken taken = nodes::take_in(changed, copy, nodes::Choice::UseNew);
    return taken.error.empty() ? write(changed) : taken.error;
}

std::string OwnNodes::take_out(const std::string& id)
{
    read();
    if (!unreadable_.empty())
    {
        return "My nodes could not be read, and so nothing is written over them: " + unreadable_;
    }
    for (const auto& [other, definition] : all_)
    {
        if (other != id && nodes::all_inside(all_, other).contains(id))
        {
            return definition.name + " in My nodes uses it. Take that one out first.";
        }
    }
    nodes::Definitions changed = all_;
    return changed.erase(id) == 0 ? "It is not in My nodes." : write(changed);
}

std::string OwnNodes::write(const nodes::Definitions& changed)
{
    const std::string text = nodes::write(nodes::Document{changed, {}});
    // What could not be read again would take all of them with it.
    nodes::Document again;
    if (const std::string error = nodes::read_document(text, again); !error.empty())
    {
        return "My nodes cannot have this one too: " + error;
    }
    if (!folder_.empty())
    {
        std::error_code failed;
        std::filesystem::create_directories(path_of(folder_), failed);
        const std::u8string path = (path_of(folder_) / file_name).u8string();
        const std::string error = malloy::scenario::save_text(
            std::string{path.begin(), path.end()}, text, true);
        if (!error.empty())
        {
            return "My nodes could not be saved: " + error;
        }
    }
    all_ = changed;
    return {};
}

NodeFile read_node(const std::string& path)
{
    NodeFile file;
    const Text text = text_of(path_of(path));
    file.error = text.error.empty() ? nodes::read_shared(text.text, file.shared) : text.error;
    return file;
}

bool is_node_path(const std::string& path)
{
    return has_ending(path, ".mnode");
}

std::string node_file_name(const std::string& name)
{
    std::string out;
    for (const char c : name)
    {
        const bool letter = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
        const bool large = c >= 'A' && c <= 'Z';
        if (letter || large)
        {
            out += large ? static_cast<char>(c - 'A' + 'a') : c;
        }
        else if (!out.empty() && out.back() != '_')
        {
            out += '_';
        }
    }
    while (!out.empty() && out.back() == '_')
    {
        out.pop_back();
    }
    // Windows keeps these for devices, whatever follows the point.
    constexpr std::array<std::string_view, 4> devices{"con", "prn", "aux", "nul"};
    const bool numbered = out.size() == 4 && (out.starts_with("com") || out.starts_with("lpt"));
    if (out.empty() || numbered || std::find(devices.begin(), devices.end(), out) != devices.end())
    {
        out += out.empty() ? "node" : "_node";
    }
    return out + ".mnode";
}
} // namespace viewer
