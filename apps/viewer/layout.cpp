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
        out.low = height;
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
    const bool lab = input.tab == Tab::Lab || input.tab == Tab::Script;
    const bool build = input.tab == Tab::Build;
    const float strip = lab || build ? std::min(px(strip_height), floor) : 0.0F;
    out.top = lab || build ? strip : groups;

    // Build has a tall timeline over the bar, where that leaves enough of the world.
    out.low = floor;
    if (build && floor - strip >= px(min_view_height + track_height))
    {
        out.low = floor - px(track_height);
        out.track = Rect{0.0F, out.low, width, floor - out.low};
        const float words = std::min(out.narrow ? px(track_end) : px(track_words), width);
        out.timeline = Rect{words, out.low, std::max(width - words - px(track_end), 0.0F),
                            floor - out.low};
    }
    const float low = out.low;

    // A drawer begins at the top of the window in the world. In a narrow window it
    // leaves the groups at the top free, and so it does under a solid top.
    const float drawer_top =
        lab || build || out.narrow ? std::max(groups + px(top_gap), strip) : 0.0F;
    const float drawer_height = std::max(low - std::min(drawer_top, low), 0.0F);
    const bool covers = width - px(drawer_width) < px(min_view_width);
    const float drawer = covers ? width : px(drawer_width);
    // In Build the list and the numbers are always there, where both have room.
    const bool column =
        build && !out.narrow && drawer_height >= px(min_list_height + min_thing_height);
    const bool right = input.right_open || column;
    const bool left = input.left_open && !(right && out.narrow);
    if (left)
    {
        out.left = Rect{0.0F, low - drawer_height, drawer, drawer_height};
    }
    if (right)
    {
        out.right = Rect{width - drawer, low - drawer_height, drawer, drawer_height};
    }

    if (column)
    {
        const float list = std::max(std::floor(drawer_height * 0.37F), px(min_list_height));
        out.list = Rect{out.right.x, out.right.y, drawer, list};
        out.right.y += list;
        out.right.h -= list;
    }

    // What the drawers leave free.
    const float from = left && !covers ? drawer : 0.0F;
    const float to = right && !covers ? width - drawer : width;
    if (!lab)
    {
        float under = low; // what the world stands on
        if (input.tab == Tab::Nodes)
        {
            // The nodes lie under the world, and the drawers beside both of them.
            const float least = std::min(px(min_view_height), floor * 0.5F);
            const float most = std::max(floor - px(min_nodes_height), least);
            under = std::round(std::clamp(floor * input.split, least, most));
            out.lab = Rect{from, under, std::max(to - from, 0.0F), floor - under};
            if (!out.lab.empty())
            {
                const float reach = std::min(px(divide_reach), out.lab.h);
                out.divide = Rect{from, under - reach * 0.5F, out.lab.w, reach};
            }
        }
        out.view = Rect{from, strip, std::max(to - from, 0.0F), under - strip};
        const float gap = px(top_gap);
        const float high =
            std::min(px(shelf_height), under - std::max(groups, strip) - 2.0F * gap);
        const bool hidden = covers && (left || right);
        if (build && !hidden && out.view.w >= px(min_view_width) &&
            out.view.h >= px(rail_height) + 2.0F * gap)
        {
            out.rail = Rect{from + gap, strip + gap, px(rail_width), px(rail_height)};
        }
        if (input.shelf_open && !hidden && high >= px(least_shelf) &&
            out.view.w >= px(min_view_width))
        {
            const float y = under - gap - high;
            // Beside the tools where it would be over them.
            const bool beside = !out.rail.empty() && out.rail.y + out.rail.h > y;
            const float x = beside ? out.rail.x + out.rail.w + gap : from + gap;
            out.shelf = Rect{x, y, std::max(out.view.x + out.view.w - gap - x, 0.0F), high};
        }
        return out;
    }
    // The lab and the script: the world at the left and they at the right, or under it where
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
