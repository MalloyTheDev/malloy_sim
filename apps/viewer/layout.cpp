#include "layout.hpp"

#include <algorithm>
#include <cmath>

namespace viewer
{
Layout make_layout(const LayoutInput& input)
{
    Layout out;
    const float width = std::isfinite(input.width) ? std::max(input.width, 0.0F) : 0.0F;
    const float height = std::isfinite(input.height) ? std::max(input.height, 0.0F) : 0.0F;
    const float scale = std::isfinite(input.scale) && input.scale > 0.0F ? input.scale : 1.0F;
    const auto px = [scale](float logical) { return std::floor(logical * scale); };

    out.narrow = width < px(narrow_width);
    out.tiny = width < px(tiny_width);

    if (input.start)
    {
        out.top = std::min(px(top_gap + top_height), height);
        const float column = width >= px(side_from) ? px(side_width) : 0.0F;
        const bool covers = width - px(drawer_width) < px(min_view_width);
        const float taken = !input.left_open ? column : covers ? width : px(drawer_width);
        (input.left_open ? out.left : out.side) = Rect{0.0F, 0.0F, taken, height};
        out.start = Rect{taken, 0.0F, width - taken, height};
        out.view = Rect{0.0F, 0.0F, width, height}; // behind it
        return out;
    }

    // The bar stands at the bottom, its timeline along its upper edge.
    const float bar = std::min(px(bar_height + timeline_height), height);
    const float floor = height - bar;
    out.bar = Rect{0.0F, floor, width, bar};
    const float line = std::min(px(timeline_reach), height);
    const float line_at = std::max(floor - px((timeline_reach - timeline_height) * 0.5F), 0.0F);
    out.timeline = Rect{0.0F, line_at, width, std::min(line, height - line_at)};

    const float groups = std::min(px(top_gap + top_height), floor);
    const bool lab = input.tab == Tab::Lab;
    const float strip = lab ? std::min(px(strip_height), floor) : 0.0F;
    out.top = lab ? strip : groups;

    // A drawer begins at the top of the window in the world. In a narrow window it
    // leaves the groups at the top free, and so it does in the lab.
    const float drawer_top = lab || out.narrow ? std::max(groups + px(top_gap), strip) : 0.0F;
    const float drawer_height = std::max(floor - std::min(drawer_top, floor), 0.0F);
    const bool covers = width - px(drawer_width) < px(min_view_width);
    const float drawer = covers ? width : px(drawer_width);
    const bool right = input.right_open;
    const bool left = input.left_open && !(right && out.narrow);
    if (left)
    {
        out.left = Rect{0.0F, floor - drawer_height, drawer, drawer_height};
    }
    if (right)
    {
        out.right = Rect{width - drawer, floor - drawer_height, drawer, drawer_height};
    }

    // What the drawers leave free.
    const float from = left && !covers ? drawer : 0.0F;
    const float to = right && !covers ? width - drawer : width;
    if (!lab)
    {
        out.view = Rect{from, 0.0F, std::max(to - from, 0.0F), floor};
        const float gap = px(top_gap);
        const float high = std::min(px(shelf_height), floor - groups - 2.0F * gap);
        const bool hidden = covers && (left || right);
        if (input.shelf_open && !hidden && high >= px(least_shelf) &&
            out.view.w >= px(min_view_width))
        {
            out.shelf = Rect{from + gap, floor - gap - high, out.view.w - 2.0F * gap, high};
        }
        return out;
    }
    // The lab: the world at the left and the numbers at the right, or under it where
    // there is no room beside it. A drawer stands beside both while they have room.
    const float room = floor - strip;
    if (!out.narrow)
    {
        const bool beside = to - from >= px(min_lab_width);
        const float first = beside ? from : 0.0F;
        const float free = beside ? to - from : width;
        const float world = std::floor(free * 0.44F);
        out.view = Rect{first, strip, world, room};
        out.lab = Rect{first + world, strip, free - world, room};
        return out;
    }
    const bool beside = to - from >= px(min_numbers_width); // the drawer, or it lies over them
    const float first = beside ? from : 0.0F;
    const float free = beside ? to - from : width;
    const float world = std::min(std::max(std::floor(room * 0.4F), px(min_view_height)), room);
    out.view = Rect{first, strip, free, world};
    out.lab = Rect{first, strip + world, free, room - world};
    return out;
}
} // namespace viewer
