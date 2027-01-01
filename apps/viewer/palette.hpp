#pragma once

#include <algorithm>
#include <cmath>

#include "window.hpp"

// The interface's colours (docs/11, section 10). Text keeps a contrast of at
// least 4.5 to 1 on every background it is drawn on, and a control's edge or a
// focus mark at least 3 to 1; the tests compute both, so a new colour cannot
// quietly break them.
namespace viewer::palette
{
inline constexpr Rgb text{0xE6, 0xE8, 0xEE};
inline constexpr Rgb secondary{0xB8, 0xC0, 0xCC};
inline constexpr Rgb disabled{0x8A, 0x93, 0xA3};
inline constexpr Rgb focus{0x8E, 0xC5, 0xFF}; // and links
inline constexpr Rgb edge{0x8F, 0xA0, 0xB5};
inline constexpr Rgb warning{0xFF, 0xD1, 0x66};
inline constexpr Rgb error{0xFF, 0x9E, 0x9E};
inline constexpr Rgb primary_text{0xFF, 0xFF, 0xFF};

inline constexpr Rgb panel{0x1B, 0x1F, 0x27};
inline constexpr Rgb control{0x27, 0x2D, 0x38};
inline constexpr Rgb line{0x3A, 0x44, 0x55}; // between panels: seen, not needed
inline constexpr Rgb hovered{0x30, 0x38, 0x46};
inline constexpr Rgb pressed{0x3A, 0x44, 0x55};
inline constexpr Rgb selected{0x24, 0x3F, 0x63};
inline constexpr Rgb primary{0x1F, 0x5F, 0xAD};
inline constexpr Rgb primary_hovered{0x26, 0x69, 0xBA};
inline constexpr Rgb primary_pressed{0x18, 0x4F, 0x92};

// The two tones of the selection outline: the light line reads on a dark
// scene, its dark edge on a light object.
inline constexpr Rgb outline_light{0xFF, 0xFF, 0xFF};
inline constexpr Rgb outline_dark{0x08, 0x0A, 0x0E};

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
