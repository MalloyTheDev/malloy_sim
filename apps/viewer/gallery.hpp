#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "stills.hpp"

// Pictures of whole scenes as they begin: those in files, and those that a new scene can
// begin with (docs/12, section 8). Each is made when it is first asked for, one in a frame,
// so a long list fills up while it is looked at.
namespace viewer
{
class Gallery
{
public:
    // The number the interface shows one by, or 0 while there is none, and for a file that
    // cannot be run. Sizes are in window pixels. When the size or the file changes, the old
    // one is shown until there is a new one.
    std::uint64_t of_file(const std::string& path, int width, int height)
    {
        return ask({false, path}, width, height);
    }
    std::uint64_t of_beginning(const std::string& id, int width, int height)
    {
        return ask({true, id}, width, height);
    }

    // Makes one that was asked for, and drops those that nobody has for a while. Once a
    // frame, before present().
    void draw_next(const std::function<Detail(Place)>& detail);
    std::size_t size() const { return pictures_.size(); }

private:
    using Key = std::pair<bool, std::string>; // a beginning, or a file
    struct Picture
    {
        std::uint64_t number{0};
        bool made{false};
        std::uint64_t asked{0}; // the last frame it was
        int width{0};
        int height{0};
        std::uint64_t sized{0}; // the frame since which it has had this size
        std::filesystem::file_time_type written{}; // the file, when it was last looked at
    };
    std::uint64_t ask(const Key& key, int width, int height);

    std::map<Key, Picture> pictures_;
    std::vector<std::uint64_t> replaced_; // and still in the frame that is being made
    std::uint64_t frame_{1};
    Stills stills_;
};
} // namespace viewer
