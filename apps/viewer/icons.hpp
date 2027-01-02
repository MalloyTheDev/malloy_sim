#pragma once

#include <imgui.h>

// The interface's icons, drawn from lines in a square of 18 by 18 (docs/12, section 5).
// Included by the gui*.cpp files only.
namespace viewer
{
enum class Icon
{
    None,
    Menu,
    Scenes,
    Open,
    Settings,
    Size,
    Keys,
    Help,
    Close,
    Search,
    Start,
    Play,
    Pause,
    Step,
    Slower,
    Faster,
    Things,
    Shown,
    Camera,
    Down,
    Right,
    Undo,
    Redo,
    Copies,
    Select,
    Move,
    Turn,
    Throw,
    Save,
    Add,
    Planet,
    Box,
    Ground,
    Car,
    Plant,
    Waves,
    Resize,
    Hidden,
    TooFar,
    Nodes,
    More,
    Mine,
    Back,
};
inline constexpr int icon_count = static_cast<int>(Icon::Back) + 1;

// With its upper left corner at `at`, its square `size` window pixels wide.
void draw_icon(ImDrawList& list, Icon icon, const ImVec2& at, float size, ImU32 ink);
// Whether what it is drawn from can be read, for the tests.
bool icon_is_whole(Icon icon);
} // namespace viewer
