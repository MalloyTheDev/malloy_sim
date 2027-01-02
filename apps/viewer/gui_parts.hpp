#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <malloy/scenario/load.hpp>

#include "layout.hpp"
#include "palette.hpp"
#include "stage.hpp"

// What the gui*.cpp files share and nobody else needs.
namespace viewer
{
// How a part of the window is set off from the world.
struct Ground
{
    float cover{palette::panel_cover}; // of the world behind it
    bool solid{false};
    float round{8.0F}; // logical pixels
    float pad{0.0F};
    bool edge{false};
    bool scrolls{false};
};

// A part of the window as a child of the one that holds everything. Flattened, so that
// the Tab key walks through all of them as one window. ImGui::EndChild() ends it.
bool begin_region(const char* id, const Rect& r, const Ground& ground);

bool any_popup(); // a menu, or a dialog

struct NamedAngle
{
    const char* name;
    Angle angle;
};
// In the order of their keys, 1 to 4.
inline constexpr std::array<NamedAngle, 4> named_angles{
    NamedAngle{"Top", Angle::Top}, NamedAngle{"Front", Angle::Front},
    NamedAngle{"Side", Angle::Side}, NamedAngle{"Corner", Angle::Angled}};

// A count with a comma between thousands: "12,000".
std::string grouped(std::uint64_t count);

// A time that keeps its width while it counts.
std::string steady_time(double time, double dt);

// The word for the scenes of a science, where there is room for one: "Space".
const char* kind_word(malloy::scenario::Domain domain);

// How much of the bar its right end takes, in window pixels.
float bar_end_width(const Layout& layout);
} // namespace viewer
