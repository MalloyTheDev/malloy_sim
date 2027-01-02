#pragma once

#include <array>
#include <cstddef>
#include <string_view>

#include <malloy/formula/formula.hpp>

// What the reader of units and the reader of formulas share.
namespace malloy::formula::detail
{
// ASCII only, whatever the country of the program is.
inline bool is_digit(char c) { return c >= '0' && c <= '9'; }
inline bool is_letter(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}
inline bool is_space(char c) { return c == ' ' || c == '\t'; }

// The bytes of the character at a place, all of them when it is UTF-8.
inline std::string_view character(std::string_view text, std::size_t at)
{
    std::size_t end = at + 1;
    while (end < text.size() && end < at + 4 &&
           (static_cast<unsigned char>(text[end]) & 0xC0U) == 0x80U)
    {
        ++end;
    }
    return text.substr(at, end - at);
}

// In the order a unit is written in.
inline constexpr std::array<math::Real Unit::*, 5> bases{&Unit::kg, &Unit::m, &Unit::s,
                                                         &Unit::C, &Unit::K};
inline constexpr math::Real max_exponent = 100.0;
} // namespace malloy::formula::detail
