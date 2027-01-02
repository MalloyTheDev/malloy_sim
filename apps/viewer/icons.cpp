#include "icons.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

namespace viewer
{
namespace
{
// Each icon is a few strokes with a semicolon between them: a letter, and numbers.
//   L width, x y ...       a line through the points
//   P x y ...              a filled outline
//   D x y radius           a filled circle
//   O width, x y radius    a circle
//   B x y w h round        a filled box
//   R width, x y w h round a box
constexpr std::array<const char*, icon_count> drawings{
    "",
    "L1.8 2 4 16 4;L1.8 2 9 16 9;L1.8 2 14 16 14",
    "R1.5 1.5 1.5 6 6 1.5;R1.5 10.5 1.5 6 6 1.5;R1.5 1.5 10.5 6 6 1.5;R1.5 10.5 10.5 6 6 1.5",
    "L1.6 1.5 15 1.5 3 6.6 3 8.6 5.4 16.5 5.4 16.5 15 1.5 15;L1.4 1.5 8.6 16.5 8.6",
    "L1.7 3 3 15 3;L1.7 3 9 15 9;L1.7 3 15 11 15;D7 3 2.2;D12 9 2.2;D6 15 2.2",
    "R1.6 1.5 9 7.5 7.5 1.5;L1.7 9 9 15 3;P17 1 16 7.4 10.6 2",
    "P10.5 0.5 3 10.4 8 10.4 6.6 17.5 15 7 9.6 7",
    "O1.5 9 9 7.4;L1.7 6.6 7 6.9 5.6 8 4.7 9.4 4.6 10.7 5.2 11.4 6.4 11.2 7.7 10.2 8.7 9.2 "
    "9.5 9 10.8;D9 13.3 1.1",
    "L1.9 4 4 14 14;L1.9 14 4 4 14",
    "O1.7 7.6 7.6 5.2;L2 11.6 11.6 16.2 16.2",
    "B2 3 2.4 12 1;P15 3 15 15 6 9",
    "P4 2 4 16 15 9",
    "B3 2 4 14 1;B11 2 4 14 1",
    "P3 3 3 15 11 9;B12 3 3 12 1",
    "P8.5 3 8.5 15 1 9;P17 3 17 15 9.5 9",
    "P1 3 1 15 8.5 9;P9.5 3 9.5 15 17 9",
    "D3 4 1.5;L1.8 7 4 16.5 4;D3 9 1.5;L1.8 7 9 16.5 9;D3 14 1.5;L1.8 7 14 16.5 14",
    "L1.4 1 9 5 5 9 3.8 13 5 17 9 13 13 9 14.2 5 13 1 9;D9 9 2.6",
    "R1.6 1 4.5 16 11 2.5;O1.6 9 10 3;L1.5 6 4.5 7.4 2.4 10.6 2.4 12 4.5",
    "P4 6 14 6 9 12",
    "P5 3 5 15 13 9",
    "L1.8 3.5 6.5 11 6.5 13.6 7.6 14.8 10 13.6 12.4 11 13.5 6 13.5;P7.2 2 2 6.5 7.2 11",
    "L1.8 14.5 6.5 7 6.5 4.4 7.6 3.2 10 4.4 12.4 7 13.5 12 13.5;P10.8 2 16 6.5 10.8 11",
    "R1.6 5.5 5.5 11 11 2;L1.6 2.5 12 2.5 2.5 12 2.5",
    "P4 1.5 4 15 7.4 11.8 9.8 17 12.2 15.9 9.8 10.9 14.4 10.6",
    "L1.7 9 3 9 15;L1.7 3 9 15 9;P9 0.5 6.3 4 11.7 4;P9 17.5 6.3 14 11.7 14;"
    "P0.5 9 4 6.3 4 11.7;P17.5 9 14 6.3 14 11.7",
    "L1.8 11.6 3.1 9 2.6 6 3.4 3.7 5.5 2.6 8.5 3 11.6 4.9 14.2 7.8 15.4 11 15.1 13.6 13.3 "
    "15.1 10.6;P16.9 11.2 14 5.9 11.2 10.4",
    "D4.5 13.5 3;L1.9 6.5 11.5 12.5 5.5;P16.5 1.5 9.8 3.4 14.6 8.2",
    "L1.8 9 1.5 9 9;P4.8 7.4 13.2 7.4 9 12.4;L1.7 2 11 2 15.8 16 15.8 16 11",
    "L2 9 2.5 9 15.5;L2 2.5 9 15.5 9",
    "D9 9 5;L1.5 1 13 17 5",
    "L1.5 9 1.5 16 5 16 13 9 16.5 2 13 2 5 9 1.5;L1.5 2 5 9 8.7 16 5;L1.5 9 8.7 9 16.5",
    "L1.6 5 5 17 5 13 13 1 13 5 5",
    "L1.5 1.5 12 1.5 9 4 8 6 5 11.5 5 14 8 16.5 9 16.5 12 1.5 12;D5 12.5 2;D13 12.5 2",
    "L1.5 2 16 3.5 8 3 2 8 2 7.5 8 9 16 2 16;L1.5 9 9 13 6 13 9 16.5 6 16.5 16 9 16",
    "L1.6 1 6 4 4 7 6 10 4 13 6 17 4;L1.6 1 12 4 10 7 12 10 10 13 12 17 10",
    "R1.7 1.5 9.5 7 7 1;L1.8 9.5 8.5 13.5 4.5;P16.5 1.5 10.4 2.9 15.1 7.6",
    "L1.4 1 9 5 5 9 3.8 13 5 17 9 13 13 9 14.2 5 13 1 9;L1.7 3 16 15 2",
    "L1.7 9 2 16.5 15.5 1.5 15.5 9 2;L1.9 9 7 9 10.6;D9 13 1.1",
    "R1.5 1.5 3 6.5 5.5 1.5;R1.5 10 9.5 6.5 5.5 1.5;L1.5 4.7 8.5 4.7 12.2 10 12.2",
    "D3.6 9 1.6;D9 9 1.6;D14.4 9 1.6",
    "P9 1 10.9 7.1 17 9 10.9 10.9 9 17 7.1 10.9 1 9 7.1 7.1",
    "L2 15 9 3 9;L2 8 3.5 2.5 9 8 14.5",
};

struct Stroke
{
    char kind{'L'};
    float width{1.0F};
    std::vector<float> numbers;
};

std::vector<Stroke> read(const char* drawing)
{
    std::vector<Stroke> strokes;
    std::istringstream all{drawing};
    for (std::string one; std::getline(all, one, ';');)
    {
        Stroke stroke;
        stroke.kind = one[0];
        std::istringstream numbers{one.substr(1)};
        if (stroke.kind == 'L' || stroke.kind == 'O' || stroke.kind == 'R')
        {
            numbers >> stroke.width;
        }
        for (float number = 0.0F; numbers >> number;)
        {
            stroke.numbers.push_back(number);
        }
        strokes.push_back(std::move(stroke));
    }
    return strokes;
}

const std::vector<Stroke>& strokes_of(Icon icon)
{
    static const auto all = [] {
        std::array<std::vector<Stroke>, icon_count> made;
        std::transform(drawings.begin(), drawings.end(), made.begin(), read);
        return made;
    }();
    return all[static_cast<std::size_t>(icon)];
}
} // namespace

bool icon_is_whole(Icon icon)
{
    const std::vector<Stroke>& strokes = strokes_of(icon);
    return !strokes.empty() &&
           std::all_of(strokes.begin(), strokes.end(), [](const Stroke& s) {
               const std::size_t n = s.numbers.size();
               switch (s.kind)
               {
               case 'L':
                   return n >= 4 && n % 2 == 0;
               case 'P':
                   return n >= 6 && n % 2 == 0;
               case 'D':
               case 'O':
                   return n == 3;
               case 'B':
               case 'R':
                   return n == 5;
               default:
                   return false;
               }
           });
}

void draw_icon(ImDrawList& list, Icon icon, const ImVec2& at, float size, ImU32 ink)
{
    const float z = size / 18.0F;
    for (const Stroke& s : strokes_of(icon))
    {
        const std::vector<float>& n = s.numbers;
        const auto point = [&](std::size_t i) { return ImVec2(at.x + n[i] * z, at.y + n[i + 1] * z); };
        if (s.kind == 'L' || s.kind == 'P')
        {
            std::vector<ImVec2> points;
            for (std::size_t i = 0; i + 1 < n.size(); i += 2)
            {
                points.push_back(point(i));
            }
            const int count = static_cast<int>(points.size());
            if (s.kind == 'L')
            {
                list.AddPolyline(points.data(), count, ink, ImDrawFlags_None, s.width * z);
                continue;
            }
            // The toolkit wants the points of a filled outline in one direction.
            float around = 0.0F;
            for (std::size_t i = 0; i < points.size(); ++i)
            {
                const ImVec2& a = points[i];
                const ImVec2& b = points[(i + 1) % points.size()];
                around += a.x * b.y - b.x * a.y;
            }
            if (around < 0.0F)
            {
                std::reverse(points.begin(), points.end());
            }
            list.AddConcavePolyFilled(points.data(), count, ink);
            continue;
        }
        if (s.kind == 'D')
        {
            list.AddCircleFilled(point(0), n[2] * z, ink);
            continue;
        }
        if (s.kind == 'O')
        {
            list.AddCircle(point(0), n[2] * z, ink, 0, s.width * z);
            continue;
        }
        const ImVec2 end(at.x + (n[0] + n[2]) * z, at.y + (n[1] + n[3]) * z);
        if (s.kind == 'B')
        {
            list.AddRectFilled(point(0), end, ink, n[4] * z);
        }
        else
        {
            list.AddRect(point(0), end, ink, n[4] * z, ImDrawFlags_None, s.width * z);
        }
    }
}
} // namespace viewer
