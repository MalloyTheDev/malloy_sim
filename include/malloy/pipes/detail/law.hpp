#pragma once

#include <algorithm>
#include <cmath>

#include <malloy/pipes/measures.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/pipe_settings.hpp>

// What a pipe asks of the water that goes through it. Not part of the public interface.
namespace malloy::pipes::detail
{
// A number and how fast it changes.
struct Curve
{
    math::Real value{0.0};
    math::Real slope{0.0};
};

// The friction factor and its change with the Reynolds number, above 0.
Curve friction(math::Real reynolds, math::Real roughness);

// The head that one direction of flow costs, for a flow of y >= 0.
struct Resistance
{
    Resistance(const PipeSettings& settings, const Pipe& pipe, bool forwards, bool into_junction);

    Curve wall(math::Real y) const;
    math::Real fittings(math::Real y) const { return fitting * y * y; }
    math::Real leaving(math::Real y) const { return exit * y * y; }
    // Everything but the lift of a pump at no flow.
    Curve total(math::Real y) const;
    // The flow y >= 0 with inertia y + total(y) = push, for inertia above 0 and push not below.
    math::Real flow_for(math::Real inertia, math::Real push, math::Real guess) const;

    math::Real reynolds_per_flow{0.0}; // infinite without viscosity
    math::Real rough{0.0};
    math::Real wall_factor{0.0}; // wall loss = wall_factor f y^2
    math::Real fitting{0.0};     // loss = fitting y^2
    math::Real exit{0.0};
    Curve pump(math::Real y) const; // what the pump lifts less than at no flow
    math::Real pump_rest{0.0};      // which is this
    math::Real pump_factor{0.0};    // pump = pump_factor y^pump_exponent up to pump_ends,
    math::Real pump_ends{0.0};      // and from there on pump_square y^2 and a constant
    math::Real pump_square{0.0};
    math::Real pump_exponent{2.0};
};
} // namespace malloy::pipes::detail
