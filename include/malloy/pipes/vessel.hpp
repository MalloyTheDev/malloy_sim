#pragma once

#include <malloy/math/real.hpp>

namespace malloy::pipes
{
enum class VesselKind
{
    Tank,     // upright walls, open to the air, a level that changes
    Junction, // pipes meet here. It holds no water
    Lake,     // a surface that stays where it is: a lake, the sea, or the town's
              // mains
};

// A place where pipes end. SI units, and every height is measured from one level that
// the whole world shares. A field that a kind does not use has to stay 0.
struct Vessel
{
    VesselKind kind{VesselKind::Tank};
    math::Real elevation{0.0}; // m. The floor of a tank, a junction, the surface of a lake
    math::Real area{0.0};      // m2, tank only
    math::Real height{0.0};    // m from the floor to the rim, tank only
    math::Real level{0.0};     // m of water above the floor, tank only. State. What
                               // stands above the rim spills in the next step
    math::Real inflow{0.0};    // m3/s from outside, not for a lake. Below 0 is taken out,
                               // and only while there is water (tank) or pressure (junction)

    // The surface of a tank or a lake.
    math::Real surface() const { return elevation + level; }
    bool is_valid() const;
};

// What a vessel has counted since it joined. Volumes in m3, energies in J.
struct VesselTally
{
    math::Real inflow_volume{0.0};  // brought by `inflow`, below 0 when it was taken
    math::Real inflow_energy{0.0};  // the height energy of that water
    math::Real spilled_volume{0.0}; // over the rim
    math::Real spilled_energy{0.0};
    math::Real lake_volume{0.0}; // that flowed into a lake, below 0 when it gave
    math::Real lake_energy{0.0};
    math::Real step_loss{0.0}; // energy lost to the size of the step (PipeWorld::step)
};
} // namespace malloy::pipes
