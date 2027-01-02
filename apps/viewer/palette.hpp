#pragma once

#include <algorithm>
#include <cmath>

#include "window.hpp"

// The interface's colors (docs/12, section 4). Text keeps a contrast of at least 4.5
// to 1 on every background it is drawn on, and a control's edge or a focus mark at
// least 3 to 1. The tests compute both, so a new color cannot quietly break them.
namespace viewer::palette
{
inline constexpr Rgb text{0xEE, 0xF1, 0xF6};
inline constexpr Rgb secondary{0xB4, 0xBE, 0xCD};
inline constexpr Rgb disabled{0x84, 0x90, 0xA3};
inline constexpr Rgb focus{0x8E, 0xC5, 0xFF}; // and the selection, and what was played
inline constexpr Rgb edge{0x7F, 0x8F, 0xA8};
inline constexpr Rgb warning{0xFF, 0xD1, 0x66};
inline constexpr Rgb error{0xFF, 0x9E, 0x9E};
inline constexpr Rgb primary_text{0xFF, 0xFF, 0xFF};

inline constexpr Rgb panel{0x10, 0x15, 0x1E};
inline constexpr Rgb control{0x1F, 0x28, 0x36};
inline constexpr Rgb line{0x2C, 0x36, 0x47}; // between parts: seen, not needed
inline constexpr Rgb hovered{0x2A, 0x35, 0x47};
inline constexpr Rgb pressed{0x34, 0x41, 0x56};
inline constexpr Rgb selected{0x1E, 0x3A, 0x63};
inline constexpr Rgb primary{0x2A, 0x6F, 0xD0};
inline constexpr Rgb primary_hovered{0x2F, 0x73, 0xD3};
inline constexpr Rgb primary_pressed{0x22, 0x5D, 0xB2};
inline constexpr Rgb filled{0x30, 0x55, 0x8C}; // of a number that has two ends
inline constexpr Rgb reached{0x6F, 0x93, 0xC4}; // of the timeline: worked out, not played

// Panels over the world let a little of it through. Over a white world this is the
// lightest their ground gets, and everything on them is readable on it.
inline constexpr float panel_cover = 0.93F;
inline constexpr Rgb panel_over_white{0x21, 0x25, 0x2E};

// The two tones of a mark on the world itself, a name or an outline: the light one
// reads on a dark world, its dark edge on a light one.
inline constexpr Rgb outline_light{0xFF, 0xFF, 0xFF};
inline constexpr Rgb outline_dark{0x05, 0x08, 0x0E};

// The axes of the world, in the corner and on the handles, always with their letters; the
// arrow of a throw, and the way that a thing will take.
inline constexpr Rgb axis_x{255, 138, 138};
inline constexpr Rgb axis_y{140, 224, 161};
inline constexpr Rgb axis_z{142, 197, 255};
inline constexpr Rgb known{0x86, 0xE8, 0x9E}; // what theory says
inline constexpr Rgb arrow{0xFF, 0xCF, 0x5C};
inline constexpr Rgb path{0x9F, 0xDB, 0xFF};

// The title of a node says what it does: it gives a number, makes things, does something with
// things, or hands them to the scene. Its name is white on all of them. A wire has the color of
// what goes along it, and so has the dot that it ends in.
inline constexpr Rgb node{0x1A, 0x22, 0x30};
inline constexpr Rgb node_number{0x55, 0x61, 0x75};
inline constexpr Rgb node_maker{0x2A, 0x6A, 0xB5};
inline constexpr Rgb node_doer{0x6B, 0x52, 0xB3};
inline constexpr Rgb node_end{0x49, 0x53, 0x66};
inline constexpr Rgb node_own{0x1D, 0x6D, 0xA6};
inline constexpr Rgb node_edge{0x14, 0x2E, 0x45}; // what comes in and goes out, inside one
inline constexpr Rgb wire_things{0x7A, 0xB8, 0xFF};
inline constexpr Rgb wire_number{0xC3, 0xCB, 0xDA};

// The relative luminance and contrast ratio WCAG 2.2 defines.
inline double luminance(const Rgb& c)
{
    const auto channel = [](double v) {
        v /= 255.0;
        return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
    };
    return 0.2126 * channel(c.r) + 0.7152 * channel(c.g) + 0.0722 * channel(c.b);
}

inline double contrast(const Rgb& a, const Rgb& b)
{
    const double la = luminance(a);
    const double lb = luminance(b);
    return (std::max(la, lb) + 0.05) / (std::min(la, lb) + 0.05);
}
} // namespace viewer::palette
