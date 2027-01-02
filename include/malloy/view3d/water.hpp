#pragma once

#include <cstddef>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/pipes/pipe_world.hpp>
#include <malloy/view3d/view3d.hpp>

namespace malloy::view3d
{
// Tanks, pipes and pumps as a picture shows them (ADR 0026). To the simulation a tank is a
// ground area and some heights, and a pipe is a length and a width between two of them. So where
// things are on the ground comes from the scene, every height and depth is the world's own, and
// the rest is a choice of the picture:
//
// - A tank is round, with the ground area it has.
// - A pipe runs straight from one mouth to the other, whatever its length. One that is too thin
//   to be seen from here is drawn wider, and so is all that sits on it.
// - An end in the open air is as far out as the length of the pipe allows, on the side where
//   there is the most room.
// - A lake that stands for the main of a town (`pipes::is_main()`) is a wide pipe in the ground.
// - Any other lake has a bed, which the water knows nothing of. All the pipes of a main start at it, at
//   the height of the highest of their mouths.
// - What runs out falls as anything does that leaves with that speed, and is not part of the
//   run any more.
// - Everything stands on a floor below it, on legs where it is higher. The floor is at height 0,
//   or lower where something is, or near the lowest of it where all of it is far up, as it is when
//   heights are counted from the sea.

// From where a vessel is, which is the middle of its floor or surface, to the middle of what is
// drawn of it.
Vec3 to_shown(const pipes::PipeWorld& world, std::size_t vessel);

// `places` is where each vessel is on the ground, one for each. A Tube with the role
//
//   Tank      its wall, from the floor to the rim, and Water for what is in it
//   Lake      its water, and Mains for the main of a town
//   Pipe      and on it Pump and Motor, Valve (a handwheel, where it is not fully open) and
//             Flow, marks that are carried along as far as the water has come
//   Jet       pieces of what runs out into the air
//   Stand     a leg
//
// a Sphere for each Junction, and the floor as a Patch whose source is `no_source`. The source
// of the first two, a junction and a leg is the vessel, and that of the others the pipe.
Frame build_frame(const pipes::PipeWorld& world, const std::vector<math::Vec2>& places,
                  const Bounds& view);
} // namespace malloy::view3d
