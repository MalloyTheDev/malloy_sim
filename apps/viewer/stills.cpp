#include "stills.hpp"

#include <algorithm>

#include <malloy/scenario/inspect.hpp>

#include "playback.hpp"
#include "stage.hpp"
#include "window.hpp"

namespace viewer
{
namespace view3d = malloy::view3d;
using malloy::scenario::EntityKind;

Place place_of(const malloy::scene::Worlds& worlds)
{
    return worlds.nbody() != nullptr  ? Place::Space
           : worlds.cars() != nullptr ? Place::Road
                                      : Place::Workshop;
}

std::uint64_t Stills::draw(const malloy::scene::Timeline& run, const StillLook& look, int width,
                           int height, Detail detail)
{
    const malloy::scene::Worlds& worlds = run.worlds();
    const Place place = place_of(worlds);
    const ViewSize size{static_cast<double>(width), static_cast<double>(height), 1.0};
    const std::vector<malloy::scene::Id>& bodies = worlds.ids(EntityKind::Body);
    Stage stage;
    stage.start(build_frame(worlds, view3d::Bounds{}), size, bodies);
    stage.orbit_by(look.turn, look.raise);
    stage.zoom(look.nearer);
    view3d::Frame frame = build_frame(worlds, stage.bounds());
    stage.size_points(frame);
    Look seen = stage.look_at(frame, size);
    if (detail == Detail::Simple || !can_draw_world(place))
    {
        painter_.paint(frame, seen, {}, false, list_);
        return make_still(Shot{camera_setup(seen.camera), list_}, width, height, background_color);
    }

    WorldChoices choices;
    choices.place = place;
    choices.bounds = stage.bounds();
    choices.ids = bodies;
    choices.units = run.start().units;
    if (look.surface)
    {
        choices.surfaces.assign(bodies.size(), *look.surface);
    }
    if (const auto* const cars = worlds.cars())
    {
        choices.cars = cars;
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            choices.turns.push_back(look.paint.value_or(i));
        }
        landscape_.round(*cars, seen.camera);
        view3d::Vec3& eye = seen.camera.position;
        eye.z = std::max(eye.z, landscape_.height(*cars, eye.x, eye.y) + 0.9); // over the ground
        choices.land = &landscape_.round(*cars, seen.camera);
    }
    // The axes of a body are for the selected one.
    std::erase_if(frame.segments, [](const view3d::Segment& s) {
        return s.role == view3d::Role::AxisX || s.role == view3d::Role::AxisY ||
               s.role == view3d::Role::AxisZ;
    });
    list_.clear();
    const WorldPicture picture = world_picture(frame, seen, choices);
    return make_still(Shot{camera_setup(seen.camera), list_, &picture}, width, height,
                      background_color);
}
} // namespace viewer
