#pragma once

#include <malloy/math/real.hpp>

namespace malloy::pipes
{
// One liquid at one temperature, and the air over it. The numbers are for water at 20 C.
struct PipeSettings
{
    math::Real gravity{9.80665};       // m/s2, above 0
    math::Real density{998.2071};      // kg/m3
    math::Real viscosity{1.0016e-3};   // Pa s. 0 is a liquid without friction at smooth walls
    math::Real vapor_pressure{2339.0}; // Pa, absolute. Only for warnings
    math::Real air_pressure{101325.0}; // Pa, absolute. Only for warnings

    bool is_valid() const;
};
} // namespace malloy::pipes
