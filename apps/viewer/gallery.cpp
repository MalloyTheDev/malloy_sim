#include "gallery.hpp"

#include <algorithm>
#include <optional>
#include <system_error>
#include <utility>

#include <malloy/scene/starts.hpp>
#include <malloy/scene/timeline.hpp>

#include "scenes.hpp"

namespace viewer
{
namespace scene = malloy::scene;

namespace
{
constexpr std::uint64_t forgotten = 600; // frames
constexpr std::uint64_t look_again = 30; // at whether the file is still the one
constexpr std::uint64_t settled = 12;    // while a window is pulled larger none is made

std::optional<scene::Scene> scene_of(bool beginning, const std::string& name)
{
    if (beginning)
    {
        return scene::begin_with(name);
    }
    LoadedFile file = load_file(name);
    return file.start ? std::optional{std::move(file.start->file.record.start)} : std::nullopt;
}

// When the file was written, or the same for every one where that cannot be told.
std::filesystem::file_time_type written_at(const std::string& path)
{
    std::error_code error;
    const auto at = std::filesystem::last_write_time(
        std::filesystem::path{std::u8string{path.begin(), path.end()}}, error);
    return error ? std::filesystem::file_time_type{} : at;
}
} // namespace

std::uint64_t Gallery::ask(const Key& key, int width, int height)
{
    Picture& picture = pictures_[key];
    if (!key.first && (picture.asked == 0 || frame_ % look_again == 0))
    {
        const auto written = written_at(key.second);
        if (written != picture.written)
        {
            picture.written = written;
            picture.made = false;
        }
    }
    if (width != picture.width || height != picture.height)
    {
        picture.sized = picture.asked == 0 ? 0 : frame_;
        picture.width = width;
        picture.height = height;
        picture.made = false;
    }
    picture.asked = frame_;
    return picture.number;
}

void Gallery::draw_next(const std::function<Detail(Place)>& detail)
{
    for (const std::uint64_t old : replaced_)
    {
        drop_still(old);
    }
    replaced_.clear();
    const auto next = std::find_if(pictures_.begin(), pictures_.end(), [this](const auto& one) {
        const Picture& p = one.second;
        return !p.made && p.asked == frame_ && (p.sized == 0 || p.sized + settled < frame_);
    });
    if (next != pictures_.end())
    {
        const auto& [beginning, name] = next->first;
        Picture& picture = next->second;
        picture.made = true;
        if (picture.number != 0)
        {
            replaced_.push_back(std::exchange(picture.number, 0));
        }
        if (std::optional<scene::Scene> start = scene_of(beginning, name))
        {
            const scene::Timeline::Begun begun = scene::Timeline::begin(std::move(*start));
            if (begun.run)
            {
                StillLook look;
                const Place place = place_of(begun.run->worlds());
                look.raise = place == Place::Road ? -0.2 : 0.0;
                picture.number = stills_.draw(*begun.run, look, picture.width, picture.height,
                                              detail(place));
            }
        }
    }
    // What is dropped here was not in the frame that is being made.
    std::erase_if(pictures_, [this](const auto& one) {
        const bool old = one.second.asked + forgotten < frame_;
        if (old && one.second.number != 0)
        {
            drop_still(one.second.number);
        }
        return old;
    });
    ++frame_;
}
} // namespace viewer
