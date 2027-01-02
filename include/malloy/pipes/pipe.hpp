#pragma once

#include <cstddef>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/pipes/vessel.hpp>

namespace malloy::pipes
{
// The open air, in place of the index of a vessel.
inline constexpr std::size_t kOutside = static_cast<std::size_t>(-1);

// One end of a pipe. `height` is where its mouth sits: above the floor of a tank, or, in a lake
// and in the air, from the level that the world shares. At a junction it has to be 0. So
// - a mouth in a lake has to be put under its surface, or it draws nothing, and
// - who moves a tank up or down also has to move the ends in the air of its holes and taps.
struct End
{
    std::size_t vessel{kOutside};
    math::Real height{0.0};
};

// A pipe, and all that can sit in one. A hole, a nozzle, a valve and a pump are pipes
// with some of these fields set. It is always full of water.
struct Pipe
{
    End from;
    End to;
    math::Real length{1.0};          // m, above 0: how much water has to be set moving
    math::Real diameter{0.1};        // m, of the bore
    math::Real roughness{0.0};       // m, the height of the bumps of the wall. At most
                                     // 5 % of the diameter, where the measurements end
    math::Real wall_friction{1.0};   // times what the friction law gives. 0 is a hole
    math::Real loss{0.0};            // K of the bends and the way in, times v^2 / 2g
    math::Real opening{1.0};         // of a valve: the share of the bore that is open. 0 is shut
    math::Real jet_diameter{0.0};    // m, of the stream as it leaves at `to`. 0 is the bore
    math::Real pump_head{0.0};       // m, at full speed and no flow. 0 is no pump
    math::Real pump_flow{0.0};       // m3/s, where a pump at full speed lifts no more
    math::Real pump_exponent{2.0};   // how its curve bends, 1 or above: the lift is
                                     // pump_head (1 - (flow / pump_flow)^pump_exponent)
    math::Real pump_speed{1.0};      // as a share of full speed. Water driven through faster than
                                     // it lifts, or while it stands still, finds it in the way
    math::Real pump_efficiency{1.0}; // water power over shaft power, at its best
    math::Real pump_best_flow{0.0};  // m3/s, where that is, at full speed. At other flows it
                                     // falls off as a parabola. 0 is as good at every flow
    bool one_way{false};             // a check valve. A pipe with a pump has one in any case
    math::Real flow{0.0};            // m3/s from `from` to `to`. State

    math::Real bore() const; // m2
    bool has_pump() const { return pump_head > math::Real{0}; }
    bool is_one_way() const { return one_way || has_pump(); }
    // Whether the pipe is fit for use by itself. The world also asks about its ends.
    bool is_valid() const;
};

// What a pipe has counted since it joined. In J, and the volumes in m3.
struct PipeTally
{
    math::Real volume{0.0};         // moved from `from` to `to`, less what came back
    math::Real pump_work{0.0};      // given to the water
    math::Real pump_input{0.0};     // taken from the shaft for it, also against a shut valve. What
                                    // is switched off has a speed of 0
    math::Real wall_heat{0.0};      // friction along the wall
    math::Real fitting_heat{0.0};   // bends, valves, and the swirl where a pipe ends in water
    math::Real fall_heat{0.0};      // the fall from a mouth to the surface below it
    math::Real starved_heat{0.0};   // at a mouth that has no water left to take
    math::Real air_volume{0.0};     // left into the air
    math::Real air_energy{0.0};     // the height energy of that water
    math::Real jet_energy{0.0};     // and the energy of its speed
    math::Real stopped_energy{0.0}; // of water that was stopped or jolted when a valve was shut,
                                    // a tap turned or a pipe joined on. No shorter step saves it
    math::Real step_loss{0.0};      // energy lost to the size of the step (PipeWorld::step)
};

// A hole with a sharp edge, in a wall that is thin beside it. `discharge` is the flow over
// what the full hole would pass at the speed of a free fall: about 0.61 from 25 mm up, and up
// to 0.72 at 3 mm. Into the air the stream narrows by that much and loses next to nothing. Into
// water or a pipe it loses what makes the same flow, both ways. A discharge that is not above 0
// and up to 1 gives a pipe that is not valid.
Pipe hole(End from, End to, math::Real diameter, math::Real discharge = 0.61);
// A hole in the wall of a tank, this far above its floor. Works out the height of the end in the
// air.
Pipe drill(const std::vector<Vessel>& vessels, std::size_t tank, math::Real height,
           math::Real diameter, math::Real discharge = 0.61);

// Gives the pipe a pump from the one point on its nameplate. The rest of the curve is a guess,
// the one that EPANET makes: it lifts 4/3 of the rated head at no flow, and nothing at twice
// the rated flow, and is at its best at the rated one.
void fit_pump(Pipe& pipe, math::Real rated_head, math::Real rated_flow,
              math::Real efficiency = 1.0);

struct PumpPoint
{
    math::Real flow{0.0}; // m3/s
    math::Real head{0.0}; // m
};
// Gives it the curve through its head at no flow and two more points, as EPANET does with
// three. The efficiency is then the same at every flow, until pump_best_flow is set. False, and
// nothing changed, when no curve of the kind above goes through them.
bool fit_pump(Pipe& pipe, math::Real head_at_no_flow, PumpPoint middle, PumpPoint far);
} // namespace malloy::pipes
