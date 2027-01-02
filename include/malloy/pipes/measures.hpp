#pragma once

#include <optional>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/pipe_settings.hpp>
#include <malloy/pipes/vessel.hpp>

namespace malloy::pipes
{
// --- Water ---

// Density and viscosity from IAPWS SR6-08, vapor pressure from Wagner and Pruss 1993, for
// 0 C to 99.97 C, where it boils. Gravity and air pressure are left at their defaults. Nothing
// outside that range.
std::optional<PipeSettings> water_at(math::Real celsius);

// --- Water at rest. Pressures are gauge: above that of the air ---

math::Real pressure_at_depth(const PipeSettings& settings, math::Real depth);

// The push of still water on a flat wall whose wet part is a rectangle.
struct WallPush
{
    math::Real force{0.0}; // N, square to the wall
    math::Real along{0.0}; // m from the top edge down the wall, to where it acts
};
// `top` is the depth of the upper edge, `slant` the length down the wall, and `tilt` the
// angle from upright, in radians. Nothing when the wall would rise out of the water.
std::optional<WallPush> wall_push(const PipeSettings& settings, math::Real top, math::Real slant,
                                  math::Real width, math::Real tilt = 0.0);

// The stretch in the wall of a thin round pipe, Pa.
math::Real hoop_stress(math::Real pressure, math::Real diameter, math::Real wall);

// The highest that the air can push water up, m.
math::Real suction_limit(const PipeSettings& settings);

// --- Water in pipes ---

// The Darcy friction factor. 64 / Re up to 2000, Colebrook from 4000, and between them a
// cubic that meets both with their slopes: there real pipes do as they please. Infinite
// Reynolds numbers are allowed. `roughness` is the bumps over the diameter.
math::Real friction_factor(math::Real reynolds, math::Real roughness);

math::Real flow_speed(const Pipe& pipe, math::Real flow);
math::Real reynolds_number(const PipeSettings& settings, const Pipe& pipe, math::Real flow);

// What a pump lifts at a flow, m. Below 0 past the flow where it lifts nothing.
math::Real pump_lift(const Pipe& pipe, math::Real flow);
// The power that its shaft takes at a flow of 0 or above, W. A pump that runs takes some at no
// flow too, and heats its water with it. With the curve from a nameplate, water driven through
// faster than it can lift leaves the shaft as it was at its last lift, which is a guess. With a
// best flow above half of the last, the power falls to 0 there, which no real pump does.
math::Real pump_power(const PipeSettings& settings, const Pipe& pipe, math::Real flow);

// The K of a valve that leaves this share of the bore's area open. Infinite when it is shut.
// Rough: within 18 % of Weisbach's measurements from 0.2 to 0.6. Above that it is ever more too
// low: by a third at 0.74, by half at 0.86, and only a fifth of the real one at 0.95.
math::Real valve_loss(math::Real opening);

// The speed of the stream as it leaves at `to`.
math::Real jet_speed(const Pipe& pipe, math::Real flow);
// The push of a stream that hits a flat wall square on.
math::Real jet_force(const PipeSettings& settings, math::Real flow, math::Real speed);

// How much a pressure wave adds when this speed is stopped at once in a stiff pipe, Pa. This
// library has no such waves. It is here to warn with. `sound` is the speed of sound, m/s.
math::Real hammer_pressure(const PipeSettings& settings, math::Real speed,
                           math::Real sound = 1480.0);

// --- A lake that stands for the main of a town ---

// Towns say how many bar they give, and here that is a lake so high over its mouths. Where they
// are this deep or deeper its surface stands for a pressure, and for no water that one could see.
inline constexpr math::Real main_depth = 10.0; // m

// The height of the ground: 0, or that of the lowest tank or junction where all of them are more
// than 50 m up, as they are when heights are counted from the sea.
math::Real ground_height(const std::vector<Vessel>& vessels);
// How deep the mouths in a lake are, the highest of them: for a main the height of water that
// makes its pressure. Down to the ground where no pipe goes into it.
math::Real mouth_depth(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes,
                       std::size_t lake);
bool is_main(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes,
             std::size_t vessel);

// --- What is stored, J and m3 ---

math::Real stored_volume(const std::vector<Vessel>& vessels);
math::Real potential_energy(const PipeSettings& settings, const std::vector<Vessel>& vessels);
math::Real kinetic_energy(const PipeSettings& settings, const std::vector<Pipe>& pipes);
} // namespace malloy::pipes
