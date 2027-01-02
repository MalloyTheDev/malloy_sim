#pragma once

// Where everything in the window goes (docs/12, section 1): plain arithmetic over the
// window's size, so the sizes a person can reach are all tested without a window.
// Everything is in window pixels.
namespace viewer
{
struct Rect
{
    float x{0.0F};
    float y{0.0F};
    float w{0.0F};
    float h{0.0F};

    bool empty() const { return !(w > 0.0F) || !(h > 0.0F); }
    bool contains(float px, float py) const
    {
        return px >= x && px < x + w && py >= y && py < y + h;
    }
};

// The ways of looking at the one scene that is open.
enum class Tab
{
    World,
    Build,
    Nodes,
    Lab,
    Script,
};

struct LayoutInput
{
    float width{0.0F}; // of the window
    float height{0.0F};
    float scale{1.0F}; // window pixels per logical pixel
    Tab tab{Tab::World};
    bool left_open{false}; // the drawers
    bool right_open{false};
    bool shelf_open{false}; // not beside the numbers or the script
    bool start{false};      // the start screen takes all of it
    float split{0.46F};     // how much of the height is the world's over the nodes
};

struct Layout
{
    Rect view;     // of the world that no drawer covers; the picture fills it
    Rect lab;      // what stands beside the world: the numbers of the lab, the script, or the nodes
    Rect divide;   // the edge between the world and the nodes, which can be moved
    Rect left;     // the drawers, where they are open
    Rect right;
    Rect list;     // in Build: the things of the scene, over `right` with the numbers of one
    Rect rail;     // and the tools, over the left edge of the view
    Rect track;    // and the ground of its tall timeline
    Rect shelf;    // of things to add, over the lower edge of the view
    Rect timeline; // what takes a press; the line itself is thinner. In Build it is in the track
    Rect start;    // what a new scene can begin with, on the start screen
    Rect side;     // and the column at its left, or nothing where that is under it
    Rect bar;      // under the timeline, to the bottom of the window
    float top{0.0F};    // where the groups at the top end
    float low{0.0F};    // what the world and the drawers stand on: the track, or the bar
    bool narrow{false}; // one drawer at a time, and names left out of the bar
    bool tiny{false};   // the tabs and the right end of the bar are in the menu
};

// The world fills what the bar leaves. A drawer takes its side of it and covers all of
// it in a window too narrow for both. No rectangle is ever negative or reaches outside
// the window.
Layout make_layout(const LayoutInput& input);

inline constexpr float bar_height = 52.0F;      // logical pixels, as the rest
inline constexpr float timeline_height = 6.0F;  // of the line
inline constexpr float timeline_reach = 14.0F;  // of what takes a press
inline constexpr float drawer_width = 300.0F;
inline constexpr float side_width = 280.0F;   // of the start screen
inline constexpr float side_from = 900.0F;    // how wide a window has room for it
inline constexpr float shelf_height = 178.0F;
inline constexpr float least_shelf = 90.0F; // or it is not shown
inline constexpr float top_gap = 8.0F;          // over the groups at the top
inline constexpr float top_height = 36.0F;
inline constexpr float strip_height = 52.0F;    // of the solid top, where there is one
inline constexpr float track_height = 64.0F;
inline constexpr float track_words = 146.0F;    // at its left, in a window that is not narrow
inline constexpr float track_end = 20.0F;       // and what it leaves free at the right
inline constexpr float rail_width = 48.0F;
inline constexpr float rail_height = 218.0F;
inline constexpr float min_list_height = 170.0F;
inline constexpr float min_thing_height = 190.0F; // under it, or there is no column
inline constexpr float narrow_width = 1000.0F;
inline constexpr float tiny_width = 700.0F;
inline constexpr float min_view_width = 240.0F;
inline constexpr float min_view_height = 160.0F;
inline constexpr float min_lab_width = 640.0F; // the world and the numbers side by side
inline constexpr float min_nodes_height = 150.0F;
inline constexpr float divide_reach = 10.0F; // what takes a press, over and under the edge
inline constexpr float min_numbers_width = 420.0F; // the numbers beside a drawer
} // namespace viewer
