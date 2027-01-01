#pragma once

#include <optional>

// Where everything in the window goes (docs/11, section 3): plain arithmetic
// over the window's size, so the sizes a person can reach are all tested
// without a window. Input and output are in window pixels, except the panel
// sizes a person drags, which are in logical pixels so that they survive a
// change of scale.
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

struct PanelSizes // logical pixels
{
    float left{200.0F};
    float right{372.0F}; // three numbers side by side
    float bottom{200.0F};
};

struct LayoutInput
{
    float width{0.0F}; // of the window
    float height{0.0F};
    float scale{1.0F};          // window pixels per logical pixel
    float run_bar_height{0.0F}; // as their wrapped text needs, in window pixels
    float status_height{0.0F};
    float tab_strip_height{0.0F}; // of a bottom panel that shows only its tabs
    bool show_left{true};
    bool show_right{true};
    bool show_bottom{true};
    // Whether the bottom panel shows its contents. Unset until the person says,
    // and then it depends on the height of the window.
    std::optional<bool> open_bottom;
    PanelSizes sizes{};
};

struct Layout
{
    Rect run_bar;
    Rect left;
    Rect view;
    Rect right;
    Rect bottom;
    Rect status;
    // The gaps a person drags to resize a panel; empty when it has no size.
    Rect left_splitter;
    Rect right_splitter;
    Rect bottom_splitter;
    bool objects_in_right{false}; // the window is too narrow for a left panel
    bool bottom_open{false};
    bool bottom_can_open{false}; // the window has room for its contents; without it
                                 // the whole panel is left out
    bool bottom_split{false};    // readouts and plot side by side, and not as tabs
};

// The panels take their sizes, held to limits, and the 3D view takes the rest.
// In a small window the panels give way first: the view keeps at least
// min_view_width by min_view_height logical pixels while the window has them,
// and no rectangle is ever negative or reaches outside the window.
Layout make_layout(const LayoutInput& input);

// The sizes held to what make_layout uses, for a drag to start from.
PanelSizes clamp_sizes(const PanelSizes& sizes);

inline constexpr float splitter_size = 8.0F;     // logical pixels
inline constexpr float narrow_width = 1000.0F;   // below it, no left panel
inline constexpr float low_height = 600.0F;      // below it, the bottom starts closed
inline constexpr float split_width = 1200.0F;    // from it, readouts beside the plot
inline constexpr float min_view_width = 240.0F;
inline constexpr float min_view_height = 160.0F;
} // namespace viewer
