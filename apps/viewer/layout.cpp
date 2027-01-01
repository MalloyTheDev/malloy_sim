#include "layout.hpp"

#include <algorithm>
#include <cmath>

namespace viewer
{
namespace
{
float clamped(float value, float low, float high, float fallback)
{
    return std::isfinite(value) ? std::clamp(value, low, high) : fallback;
}
} // namespace

PanelSizes clamp_sizes(const PanelSizes& sizes)
{
    const PanelSizes standard;
    PanelSizes out;
    out.left = clamped(sizes.left, 140.0F, 480.0F, standard.left);
    out.right = clamped(sizes.right, 240.0F, 640.0F, standard.right);
    out.bottom = clamped(sizes.bottom, 110.0F, 600.0F, standard.bottom);
    return out;
}

Layout make_layout(const LayoutInput& in)
{
    Layout out;
    const float scale = in.scale > 0.0F && std::isfinite(in.scale) ? in.scale : 1.0F;
    const float width = std::max(in.width, 0.0F);
    const float height = std::max(in.height, 0.0F);
    const float gap = splitter_size * scale;
    const PanelSizes sizes = clamp_sizes(in.sizes);

    // The bars first: they hold the run controls, which must always be there.
    out.run_bar = Rect{0.0F, 0.0F, width, std::clamp(in.run_bar_height, 0.0F, height)};
    const float below_bar = out.run_bar.h;
    const float status = std::clamp(in.status_height, 0.0F, height - below_bar);
    out.status = Rect{0.0F, height - status, width, status};
    float middle = height - below_bar - status;

    // The bottom panel, across the whole width.
    if (in.show_bottom)
    {
        out.bottom_open = in.open_bottom.value_or(height >= low_height * scale);
        const float spare = std::max(middle - min_view_height * scale - gap, 0.0F);
        const float tabs = std::clamp(in.tab_strip_height, 0.0F, middle);
        out.bottom_can_open = spare > tabs;
        if (out.bottom_open && out.bottom_can_open)
        {
            const float h = std::min(sizes.bottom * scale, spare);
            out.bottom = Rect{0.0F, below_bar + middle - h, width, h};
            out.bottom_splitter = Rect{0.0F, out.bottom.y - gap, width, gap};
            middle -= h + gap;
        }
        else if (!out.bottom_can_open)
        {
            out.bottom_open = false; // tabs that cannot open would only take room
        }
        else
        {
            out.bottom_open = false;
            out.bottom = Rect{0.0F, below_bar + middle - tabs, width, tabs};
            middle -= tabs;
        }
    }

    out.bottom_split = out.bottom_open && width >= split_width * scale;

    // The side panels. The right one gives way before the view does, and the
    // left one is a tab of the right one in a narrow window.
    out.objects_in_right = in.show_left && width < narrow_width * scale;
    float left = 0.0F;
    float right = 0.0F;
    float spare = std::max(width - min_view_width * scale, 0.0F);
    if (in.show_right || out.objects_in_right)
    {
        right = std::min(sizes.right * scale, std::max(spare - gap, 0.0F));
        spare -= right > 0.0F ? right + gap : 0.0F;
    }
    if (in.show_left && !out.objects_in_right)
    {
        left = std::min(sizes.left * scale, std::max(spare - gap, 0.0F));
    }
    float x = 0.0F;
    float view_width = width;
    if (left > 0.0F)
    {
        out.left = Rect{0.0F, below_bar, left, middle};
        out.left_splitter = Rect{left, below_bar, gap, middle};
        x = left + gap;
        view_width -= x;
    }
    if (right > 0.0F)
    {
        out.right = Rect{width - right, below_bar, right, middle};
        out.right_splitter = Rect{width - right - gap, below_bar, gap, middle};
        view_width -= right + gap;
    }
    out.view = Rect{x, below_bar, std::max(view_width, 0.0F), middle};
    return out;
}
} // namespace viewer
