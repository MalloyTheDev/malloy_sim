#include "shelf.hpp"

#include <algorithm>
#include <array>
#include <utility>

#include <malloy/cars/real_cars.hpp>

#include "window.hpp"

namespace viewer
{
namespace scene = malloy::scene;
using malloy::math::Vec3;
using malloy::scenario::ScenarioType;
using malloy::scenario::Units;

std::optional<Surface> surface_of(const std::string& id)
{
    constexpr std::array<std::pair<const char*, Surface>, 8> looks{
        {{"ocean_world", Surface::Ocean},
         {"red_world", Surface::Desert},
         {"cloud_world", Surface::Cloud},
         {"ringed_giant", Surface::Giant},
         {"ice_giant", Surface::Ice},
         {"star", Surface::Star},
         {"moon", Surface::Rock},
         {"comet", Surface::Rock}}};
    const auto found = std::find_if(looks.begin(), looks.end(),
                                    [&](const auto& one) { return id == one.first; });
    return found == looks.end() ? std::nullopt : std::optional{found->second};
}

std::size_t paint_of(const std::string& id)
{
    const auto cars = malloy::cars::real_cars();
    const auto listed =
        std::find_if(cars.begin(), cars.end(), [&](const auto& car) { return car.id == id; });
    return listed == cars.end() ? 0 : static_cast<std::size_t>(listed - cars.begin()) + 1;
}

std::optional<Sample> sample_of(ScenarioType type, Units units, const std::string& id)
{
    const scene::Scene empty = scene::blank_scene(type, units);
    const bool ground = id == "floor" || id == "slope" || id == "wall";
    scene::Timeline::Begun begun = scene::Timeline::begin(empty);
    if (!begun.run)
    {
        return std::nullopt;
    }
    Sample sample{std::move(*begun.run), {}};
    const auto add = [&sample](std::string_view what, const Vec3& at) {
        const scene::Making made =
            scene::make_ready(sample.run, what, scene::Spot{at, true, scene::no_id});
        return made.first != scene::no_id && sample.run.change(made.changes).empty();
    };
    if (ground)
    {
        // With something that stands on it or beside it.
        add("box", Vec3{0.0, 0.0, 0.5});
        add("ball", Vec3{0.3, 1.3, 0.5});
    }
    if (!add(id, Vec3{}))
    {
        return std::nullopt;
    }
    sample.look.surface = surface_of(id);
    switch (type)
    {
    case ScenarioType::NBody3D:
        sample.look.nearer = id == "star" || id == "sun"               ? 4.0
                             : id == "ringed_giant" || id == "saturn" ? 9.0
                             : id == "comet"        ? 7.0
                                                    : 13.0;
        break;
    case ScenarioType::Cars:
        if (!sample.run.worlds().cars()->cars().empty())
        {
            sample.look = {{}, paint_of(id), 0.25, -0.2, 0.0};
        }
        break;
    default:
        // What is smaller than the others looks it.
        sample.look.nearer = id == "small_box"                ? -4.0
                             : id == "heavy_ball" || ground ? -3.0
                                                            : 0.0;
        if (id == "slope")
        {
            sample.look.turn = 0.7; // from where one sees it come out of the floor
            sample.look.raise = -0.1;
        }
        break;
    }
    return sample;
}

void Shelf::stock(const Playback& run)
{
    const Units units = run.scene().start().units;
    if (type_ == run.type() && units_ == units && !items_.empty())
    {
        return;
    }
    type_ = run.type();
    units_ = units;
    items_.clear();
    for (scene::Ready& thing : scene::ready_things(run.scene()))
    {
        items_.push_back({std::move(thing), 0});
    }
}

void Shelf::draw_next(int side, Detail detail)
{
    for (const std::uint64_t picture : old_)
    {
        drop_still(picture);
    }
    old_.clear();
    const bool simple = detail == Detail::Simple;
    if (side != side_ || simple != simple_)
    {
        for (const auto& [key, picture] : pictures_)
        {
            old_.push_back(picture);
        }
        pictures_.clear();
        side_ = side;
        simple_ = simple;
    }
    bool made = false;
    for (ShelfItem& item : items_)
    {
        const std::string key =
            std::to_string(static_cast<int>(*type_)) + (units_ == Units::SI ? " SI " : " ") +
            item.thing.id;
        auto found = pictures_.find(key);
        if (found == pictures_.end() && !made)
        {
            made = true;
            const std::optional<Sample> sample = sample_of(*type_, units_, item.thing.id);
            found = pictures_
                        .emplace(key, sample ? stills_.draw(sample->run, sample->look, side, side,
                                                            detail)
                                             : 0)
                        .first;
        }
        item.picture = found == pictures_.end() ? 0 : found->second;
    }
}
} // namespace viewer
