#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include <imgui.h>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// The tools of the world (docs/11, section 7.3): the buttons in the bar, the handles over the
// world, and what the mouse does with them. What a drag comes to is worked out in hands.cpp.
namespace viewer
{
namespace run_layer = malloy::scenario;
using malloy::math::Vec2;
using malloy::view3d::Handle;
using widgets::px;

namespace
{
struct ToolName
{
    Tool tool;
    const char* name;
    Icon icon;
    const char* key;
    const char* meaning;
    const char* cue; // with a thing to use it on
};
constexpr std::array<ToolName, 5> all_tools{
    ToolName{Tool::Select, "Select", Icon::Select, "5", "Click a thing to see its numbers", ""},
    ToolName{Tool::Move, "Move", Icon::Move, "6", "Put the selected thing somewhere else",
             "Drag an arrow, or the ring in the middle"},
    ToolName{Tool::Turn, "Turn", Icon::Turn, "7", "Turn the selected thing",
             "Drag a ring to turn it"},
    ToolName{Tool::Throw, "Throw", Icon::Throw, "8", "Give the selected thing a speed",
             "Drag the end of the arrow"},
    ToolName{Tool::Size, "Size", Icon::Resize, "9",
             "Make the selected thing larger or smaller. Its mass stays",
             "Drag a square to pull that side, or the ring for all of it. Its mass stays"},
};
constexpr const char* cannot_turn = "Only solid bodies can be turned";
constexpr const char* stands_still = "Tanks and pipes stand still. They can be moved, and no more";
constexpr const char* no_size = "Only solid bodies and the balls of a gas have a size";

const ToolName& about(Tool tool)
{
    return all_tools[static_cast<std::size_t>(tool)];
}

Rgb color_of(Handle part, Tool tool)
{
    switch (part)
    {
    case Handle::X:
        return palette::axis_x;
    case Handle::Y:
        return palette::axis_y;
    case Handle::Z:
        return palette::axis_z;
    case Handle::None:
    case Handle::Free:
        break;
    }
    return tool == Tool::Throw ? palette::arrow : palette::outline_light;
}

const char* letter_of(Handle part)
{
    return part == Handle::X ? "x" : part == Handle::Y ? "y" : part == Handle::Z ? "z" : "";
}

// The part of a line inside a rectangle, as how far along it that begins and ends; empty
// when the first is not below the second.
std::pair<float, float> inside(const ImVec2& a, const ImVec2& b, const Rect& r)
{
    float from = 0.0F;
    float to = 1.0F;
    const auto side = [&](float start, float step, float low, float high) {
        if (step == 0.0F)
        {
            to = start < low || start > high ? -1.0F : to;
            return;
        }
        const float one = (low - start) / step;
        const float other = (high - start) / step;
        from = std::max(from, std::min(one, other));
        to = std::min(to, std::max(one, other));
    };
    side(a.x, b.x - a.x, r.x, r.x + r.w);
    side(a.y, b.y - a.y, r.y, r.y + r.h);
    return {from, to};
}

void dashed(ImDrawList& list, const std::vector<ImVec2>& line, const Rect& view, ImU32 ink,
            float width)
{
    const float dash = px(8.0F);
    const float whole = dash + px(6.0F);
    float gone = 0.0F; // along the line
    for (std::size_t i = 0; i + 1 < line.size(); ++i)
    {
        const ImVec2& a = line[i];
        const ImVec2 by(line[i + 1].x - a.x, line[i + 1].y - a.y);
        const float length = std::hypot(by.x, by.y);
        const auto [from, to] = inside(a, line[i + 1], view);
        const float end = gone + to * length;
        for (float start = std::floor((gone + from * length) / whole) * whole;
             from < to && length > 0.0F && start < end; start += whole)
        {
            const float first = (std::max(start, gone + from * length) - gone) / length;
            const float last = (std::min(start + dash, end) - gone) / length;
            if (first < last)
            {
                list.AddLine(ImVec2(a.x + by.x * first, a.y + by.y * first),
                             ImVec2(a.x + by.x * last, a.y + by.y * last), ink, width);
            }
        }
        gone = std::fmod(gone + length, whole);
    }
}

// A thing at rest has no arrow, only the ring that one is drawn out of.
bool shows_arrow(const ToolMarks& marks)
{
    return std::any_of(marks.handles.begin(), marks.handles.end(),
                       [](const auto& shape) { return shape.arrow; });
}

void head(ImDrawList& list, const ImVec2& from, const ImVec2& tip, float size, ImU32 ink)
{
    const float length = std::max(std::hypot(tip.x - from.x, tip.y - from.y), 1e-3F);
    const ImVec2 on((tip.x - from.x) / length, (tip.y - from.y) / length);
    const ImVec2 base(tip.x - on.x * size, tip.y - on.y * size);
    const float half = size * 0.55F;
    list.AddTriangleFilled(tip, ImVec2(base.x - on.y * half, base.y + on.x * half),
                           ImVec2(base.x + on.y * half, base.y - on.x * half), ink);
}
} // namespace

bool Interface::can_use(Tool tool, const RunView* run) const
{
    if (run == nullptr)
    {
        return false;
    }
    const bool solid = run->run->type() == run_layer::ScenarioType::Rigid3D;
    if (run->run->type() == run_layer::ScenarioType::Pipes)
    {
        return tool == Tool::Select || tool == Tool::Move; // what holds water stands still
    }
    return tool == Tool::Turn   ? solid
           : tool == Tool::Size ? solid || run->run->type() == run_layer::ScenarioType::Particles3D
                                : true;
}

// A piece of road is part of the land, which is drawn in one.
bool Interface::can_hide(const Playback& now, Id id) const
{
    const auto seat = now.worlds().seat(id);
    return seat && (now.worlds().cars() == nullptr || seat->kind == run_layer::EntityKind::Body);
}

void Interface::hide(Id id)
{
    if (hidden_.erase(id) == 0)
    {
        hidden_.insert(id);
    }
}

// One that was deleted comes back hidden with Undo, and does not count until then.
std::size_t Interface::hidden_here(const malloy::scene::Worlds& worlds) const
{
    return static_cast<std::size_t>(std::count_if(
        hidden_.begin(), hidden_.end(), [&worlds](Id id) { return worlds.has(id); }));
}

// The button went down in the world. On a handle it takes hold of the thing.
void Interface::handle_pressed(Actions& actions)
{
    press_ = Press::World;
    if (!ImGui::IsMouseClicked(ImGuiMouseButton_Left) || ImGui::IsMouseDown(ImGuiMouseButton_Right))
    {
        return;
    }
    const Vec2 at = in_view(ImGui::GetIO().MousePos.x, ImGui::GetIO().MousePos.y);
    const Handle part = malloy::view3d::handle_at(tool_marks_.handles, tool_marks_.view, at);
    if (part != Handle::None)
    {
        press_ = Press::Handle;
        actions.grip = Grip{Grip::Act::Take, part, at, ImGui::GetIO().KeyShift};
    }
}

Vec2 Interface::in_view(float x, float y) const
{
    const Rect& r = layout_.view;
    return Vec2{2.0 * (x - r.x) / r.w - 1.0, 1.0 - 2.0 * (y - r.y) / r.h};
}

// A few words over the bar: how to start, for someone who has not yet, and what the tool
// waits for.
void Interface::cue(const RunView& run)
{
    const Rect& r = layout_.view;
    played_ = played_ || run.run->state() == RunState::Running;
    std::string words;
    if (press_ == Press::Handle)
    {
        words = tool_ == Tool::Throw ? "Time holds while you aim" : "Time holds while you have it";
        words += ". Shift: in steps. Esc: as it was";
    }
    else if (tool_ != Tool::Select)
    {
        const auto seat = run.run->worlds().seat(selection_);
        std::string verb = about(tool_).name;
        verb[0] = static_cast<char>(verb[0] - 'A' + 'a');
        words = !seat && tool_ == Tool::Size ? std::string{"Click a thing to change its size"}
                : !seat ? "Click a thing to " + verb + " it"
                : hidden_.contains(selection_)
                    ? std::string{single_keys_ ? "That is hidden. Show it first (H)"
                                               : "That is hidden. Show it first"}
                : seat->kind == run_layer::EntityKind::Spring
                    ? std::string{run.run->worlds().pipes() != nullptr
                                      ? "A pipe goes where its ends go. Click one of those"
                                      : "A spring goes where its ends go. Click one of those"}
                : seat->kind == run_layer::EntityKind::Plane
                    ? std::string{"That stays where it is. Click something else"}
                : tool_ == Tool::Size && !malloy::scene::size_of(run.run->worlds(), selection_)
                    ? std::string{"That has no size of its own. Click something else"}
                : run.run->worlds().cars() != nullptr && tool_ == Tool::Move
                    ? std::string{"Drag the arrow to move it along the road"}
                : run.run->worlds().cars() != nullptr
                    ? std::string{"Drag the ring: how fast it goes along the road"}
                : tool_ == Tool::Throw && !shows_arrow(tool_marks_)
                    ? std::string{"Drag the ring to throw it"}
                    : about(tool_).cue;
    }
    else if (!played_ && run.run->state() == RunState::Ready && tab_ == Tab::World)
    {
        words = single_keys_ ? "Press Play, or Space, to start" : "Press Play to start";
    }
    const ImVec2 size(widgets::text_width(words) + 2.0F * px(10.0F),
                      widgets::line_height(widgets::text_size) + 2.0F * px(7.0F));
    const float free = layout_.shelf.empty() ? r.y + r.h - px(56.0F) : layout_.shelf.y - px(10.0F);
    ImVec2 at(r.x + (r.w - size.x) * 0.5F, free - size.y);
    if (at.x < legend_.x + legend_.w + px(8.0F))
    {
        at.y = std::min(at.y, legend_.y - size.y - px(8.0F)); // not over what colors mean
    }
    if (words.empty() || size.x > r.w || at.y < r.y + r.h * 0.4F)
    {
        return; // the world needs the room more
    }
    ImGui::GetWindowDrawList()->AddRectFilled(
        at, ImVec2(at.x + size.x, at.y + size.y),
        widgets::color(palette::panel, palette::panel_cover), px(8.0F));
    widgets::words_at(at.x + px(10.0F), at.y + size.y * 0.5F, words, widgets::text_size,
                      palette::text);
}

// The handles of the tool on the selected thing, the way it will take, and what the hand
// has come to.
void Interface::draw_tool(const ToolMarks& marks)
{
    tool_marks_ = marks;
    const Rect& r = layout_.view;
    ImDrawList& list = *ImGui::GetBackgroundDrawList();
    const auto at = [&r](const Vec2& ndc) {
        return ImVec2(r.x + static_cast<float>((std::clamp(ndc.x, -50.0, 50.0) + 1.0) * 0.5) * r.w,
                      r.y + static_cast<float>((1.0 - std::clamp(ndc.y, -50.0, 50.0)) * 0.5) * r.h);
    };
    const auto points_of = [&at](const std::vector<Vec2>& line) {
        std::vector<ImVec2> points;
        points.reserve(line.size());
        std::transform(line.begin(), line.end(), std::back_inserter(points), at);
        return points;
    };
    for (const std::vector<Vec2>& line : marks.path)
    {
        const std::vector<ImVec2> points = points_of(line);
        dashed(list, points, r, widgets::color(palette::outline_dark, 0.6F), px(4.0F));
        dashed(list, points, r, widgets::color(palette::path), px(2.0F));
    }

    const bool holds = marks.held != Handle::None;
    for (const malloy::view3d::HandleShape& shape : marks.handles)
    {
        const bool taken = holds ? shape.part == marks.held : shape.part == under_pointer_;
        if (holds && !taken && shape.part != Handle::None)
        {
            continue; // the others only stand in the way
        }
        if (tool_ == Tool::Throw && shape.part == Handle::Free && shows_arrow(marks))
        {
            continue; // the head of the arrow says where it is
        }
        const std::vector<ImVec2> points = points_of(shape.points);
        const Rgb ink = color_of(shape.part, tool_);
        const bool strong =
            taken || (tool_ == Tool::Throw && (holds || under_pointer_ == Handle::Free));
        const float width = strong ? 4.0F : 2.5F;
        const float size = px(tool_ == Tool::Throw ? 17.0F : strong ? 15.0F : 13.0F);
        std::vector<ImVec2> shaft = points;
        if (shape.arrow)
        {
            // It ends inside the head.
            const ImVec2& tip = points.back();
            const ImVec2& from = points.front();
            const float length = std::max(std::hypot(tip.x - from.x, tip.y - from.y), 1e-3F);
            const float part = std::max(1.0F - size * 0.8F / length, 0.0F);
            shaft.back() = ImVec2(from.x + (tip.x - from.x) * part, from.y + (tip.y - from.y) * part);
        }
        const float block = px(strong ? 6.5F : 5.5F); // half a side of the square
        const auto stroke = [&](const Rgb& c, float wide, float more) {
            list.AddPolyline(shaft.data(), static_cast<int>(shaft.size()), widgets::color(c),
                             shape.closed ? ImDrawFlags_Closed : ImDrawFlags_None, px(wide));
            if (shape.arrow)
            {
                head(list, points.front(), points.back(), size + more, widgets::color(c));
            }
            if (shape.square)
            {
                const ImVec2& tip = points.back();
                const float half = block + more;
                list.AddRectFilled(ImVec2(tip.x - half, tip.y - half),
                                   ImVec2(tip.x + half, tip.y + half), widgets::color(c), px(1.5F));
            }
        };
        stroke(palette::outline_dark, width + 2.5F, px(2.0F));
        stroke(ink, width, 0.0F);
        if (const char* letter = letter_of(shape.part); *letter != '\0')
        {
            // Past the head of an arrow, and where a ring is nearest to the eye.
            const bool ends = shape.arrow || shape.square;
            const ImVec2& end = ends ? points.back() : points[points.size() / 2];
            const ImVec2& before = points.front();
            ImVec2 on(end.x + px(8.0F), end.y + px(2.0F));
            if (ends)
            {
                const float length = std::max(std::hypot(end.x - before.x, end.y - before.y), 1e-3F);
                on = ImVec2(end.x + (end.x - before.x) / length * px(14.0F) - px(4.0F),
                            end.y + (end.y - before.y) / length * px(14.0F) -
                                widgets::line_height(widgets::small_size) * 0.5F);
            }
            widgets::world_text(list, on, letter, ink, widgets::small_size, Weight::SemiBold);
        }
    }

    if (marks.words.empty())
    {
        return;
    }
    const ImVec2 pointer = ImGui::GetIO().MousePos;
    const ImVec2 size(widgets::text_width(marks.words, widgets::text_size, Weight::SemiBold) +
                          2.0F * px(9.0F),
                      widgets::line_height(widgets::text_size) + 2.0F * px(5.0F));
    const ImVec2 corner(
        std::clamp(pointer.x + px(18.0F), r.x + px(4.0F),
                   std::max(r.x + r.w - size.x - px(4.0F), r.x + px(4.0F))),
        std::clamp(pointer.y + px(16.0F), r.y + px(4.0F),
                   std::max(r.y + r.h - size.y - px(4.0F), r.y + px(4.0F))));
    list.AddRectFilled(corner, ImVec2(corner.x + size.x, corner.y + size.y),
                       widgets::color(palette::panel, palette::panel_cover), px(6.0F));
    widgets::world_text(list, ImVec2(corner.x + px(9.0F), corner.y + px(5.0F)), marks.words,
                        marks.refused ? palette::error
                        : tool_ == Tool::Throw ? palette::arrow
                                               : palette::text,
                        widgets::text_size, Weight::SemiBold);
}

// In the middle of the bar, or in the menu where there is no room for them. The button that
// adds a thing stays longest.
void Interface::bar_tools(const RunView* run, float x, float y)
{
    const float side = px(widgets::bar_button);
    const float gap = px(2.0F);
    const float add = widgets::add_button_width();
    const float tools = static_cast<float>(all_tools.size()) * (side + gap) + px(10.0F);
    const float from = x + px(10.0F);
    const float end = layout_.bar.w - bar_end_width(layout_) - px(10.0F);
    add_in_bar_ = run != nullptr && from + add <= end;
    tools_in_bar_ = run != nullptr && layout_.rail.empty() && from + tools + add <= end;
    const float wide = (tools_in_bar_ ? tools : 0.0F) + add;
    float at = std::max(from, std::round((layout_.bar.w - wide) * 0.5F));
    at = std::min(at, end - wide);
    if (add_in_bar_)
    {
        widgets::place(at + wide - add, y);
        if (widgets::add_button(!layout_.shelf.empty(), true, single_keys_ ? "Shift+A" : nullptr))
        {
            open_shelf(layout_.shelf.empty());
        }
    }
    if (!tools_in_bar_)
    {
        return;
    }
    for (const ToolName& tool : all_tools)
    {
        widgets::place(at, y);
        at += side + gap;
        tool_button(tool.tool, run);
    }
}

void Interface::tool_button(Tool which, const RunView* run)
{
    const ToolName& tool = about(which);
    const bool can = can_use(which, run);
    if (widgets::icon_button({tool.name, tool.icon, single_keys_ ? tool.key : nullptr,
                              can ? tool.meaning
                              : run != nullptr && run->run->type() == run_layer::ScenarioType::Pipes
                                  ? stands_still
                              : which == Tool::Size ? no_size
                                                    : cannot_turn, widgets::bar_button, can,
                              tool_ == which}))
    {
        tool_ = which;
    }
}

void Interface::tool_rows(const RunView& run)
{
    for (const ToolName& tool : all_tools)
    {
        if (widgets::menu_row(tool.name, tool.icon,
                              tool_ == tool.tool ? "on" : single_keys_ ? tool.key : "",
                              can_use(tool.tool, &run)))
        {
            tool_ = tool.tool;
            ImGui::CloseCurrentPopup();
        }
    }
}
} // namespace viewer
