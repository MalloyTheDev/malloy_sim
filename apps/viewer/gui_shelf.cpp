#include "gui.hpp"

#include <algorithm>
#include <cctype>
#include <string>
#include <utility>
#include <vector>

#include <imgui.h>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"
#include "shelf.hpp"

// The shelf of things to add (docs/11, section 7.5), over the bar: a click puts one where
// there is room near the middle of the view, and a drag puts it where it is let go of.
namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

namespace
{
constexpr float pad = 12.0F; // logical pixels, as the rest
constexpr float picture_side = 76.0F;
constexpr float tile_width = 104.0F;
constexpr float header_height = 44.0F;

const char* title_of(run_layer::ScenarioType type)
{
    switch (type)
    {
    case run_layer::ScenarioType::NBody3D:
        return "Things for space";
    case run_layer::ScenarioType::Cars:
        return "Things for a road";
    case run_layer::ScenarioType::Particles3D:
        return "Things for a gas";
    case run_layer::ScenarioType::Springs3D:
        return "Things for springs";
    case run_layer::ScenarioType::Charges3D:
        return "Things for charges";
    case run_layer::ScenarioType::Pipes:
        return "Things for water";
    default:
        return "Things for a workshop";
    }
}

std::string lower(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}
} // namespace

int Interface::shelf_picture_side() const
{
    return layout_.shelf.empty() ? 0 : static_cast<int>(px(picture_side));
}

// It lies over the world, and the numbers of the lab leave no room for it.
void Interface::open_shelf(bool open)
{
    shelf_open_ = open;
    carried_.reset();
    shelf_finding_ = false;
    shelf_find_.clear();
    shelf_group_.clear();
    if (!open)
    {
        return;
    }
    tab_ = tab_ == Tab::Lab || tab_ == Tab::Script ? Tab::World : tab_;
    focus_request_ = Part::Shelf;
    if (layout_.narrow)
    {
        scenes_open_ = false; // one at a time
        drawer_ = Drawer::None;
    }
}

void Interface::take_put(malloy::scene::Id first,
                         const std::vector<malloy::scene::Problem>& problems)
{
    if (!problems.empty())
    {
        said_ = Said{"That could not be added. " + sentence(problems.front().reason), true, 0.0};
        return;
    }
    if (said_.bad)
    {
        said_ = Said{};
    }
    selection_ = first;
    reveal_selection_ = true;
    if (!layout_.narrow)
    {
        drawer_ = Drawer::Thing; // in a narrow window its numbers would hide the shelf
    }
}

void Interface::shelf(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.shelf;
    Ground ground;
    ground.edge = true;
    begin_region("Shelf", r, ground);
    const std::vector<std::string> groups = [&run] {
        std::vector<std::string> out;
        for (const ShelfItem& item : *run.to_add)
        {
            if (out.empty() || out.back() != item.thing.group)
            {
                out.push_back(item.thing.group);
            }
        }
        return out;
    }();
    shelf_header(run, groups);

    // The tiles in one row, which goes on to the right where there are more than fit.
    const float top = r.y + px(header_height);
    ImGui::SetCursorScreenPos(ImVec2(r.x + px(pad) * 0.5F, top));
    ImGui::BeginChild("Tiles", ImVec2(std::max(r.w - px(pad), 1.0F), std::max(r.y + r.h - top - px(4.0F), 1.0F)),
                      ImGuiChildFlags_NavFlattened,
                      ImGuiWindowFlags_HorizontalScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                          ImGuiWindowFlags_NoBackground);
    if (const float wheel = ImGui::GetIO().MouseWheel + ImGui::GetIO().MouseWheelH;
        wheel != 0.0F && ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem))
    {
        ImGui::SetScrollX(ImGui::GetScrollX() - wheel * px(tile_width));
    }
    const std::string find = lower(shelf_find_);
    bool any = false;
    for (const ShelfItem& item : *run.to_add)
    {
        const malloy::scene::Ready& thing = item.thing;
        if ((!shelf_group_.empty() && thing.group != shelf_group_) ||
            lower(thing.name + ' ' + thing.group).find(find) == std::string::npos)
        {
            continue;
        }
        if (any)
        {
            ImGui::SameLine(0.0F, 0.0F);
        }
        else if (!shelf_finding_)
        {
            focus_requested(Part::Shelf);
        }
        any = true;
        const bool pressed =
            widgets::tile({thing.name.c_str(), thing.note.c_str(), item.picture, tile_width,
                           picture_side, carried_ && carried_->id == thing.id});
        if (ImGui::IsItemActive() && !tile_done_ &&
            ImGui::IsMouseDragging(ImGuiMouseButton_Left, px(4.0F)))
        {
            carried_ = Carried{thing.id, thing.name, item.picture};
        }
        if (pressed && !carried_ && !tile_done_)
        {
            actions.put = Actions::Put{thing.id, {}};
        }
    }
    if (!any)
    {
        ImGui::Dummy(ImVec2(0.0F, px(8.0F)));
        widgets::wrapped("Nothing here is called \"" + shelf_find_ + "\".", palette::secondary);
    }
    ImGui::EndChild();
    note_focus(Part::Shelf);
    ImGui::EndChild();
    carry(actions);
}

// What is on its way from the shelf hangs at the pointer, and goes where that lets go of it.
void Interface::carry(Actions& actions)
{
    const bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
    tile_done_ = tile_done_ && down;
    if (!carried_)
    {
        return;
    }
    const ImVec2 at = ImGui::GetIO().MousePos;
    const Rect& view = layout_.view;
    const bool over = ImGui::IsMousePosValid() && view.contains(at.x, at.y) &&
                      !layout_.shelf.contains(at.x, at.y);
    if (!down || any_popup())
    {
        if (over && !any_popup())
        {
            actions.put = Actions::Put{carried_->id, in_view(at.x, at.y)};
        }
        carried_.reset();
        tile_done_ = down;
        return;
    }
    ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    ImDrawList& list = *ImGui::GetForegroundDrawList();
    const float side = px(56.0F);
    const ImVec2 from(at.x + px(14.0F), at.y + px(10.0F));
    const ImVec2 to(from.x + side, from.y + side);
    if (carried_->picture != 0)
    {
        list.AddImageRounded(static_cast<ImTextureID>(carried_->picture), from, to, ImVec2(0, 0),
                             ImVec2(1, 1), widgets::color(palette::text, over ? 1.0F : 0.5F),
                             px(6.0F));
    }
    list.AddRect(from, to, widgets::color(over ? palette::focus : palette::line), px(6.0F), 0,
                 px(1.5F));
    widgets::world_text(list, ImVec2(to.x + px(6.0F), from.y + px(4.0F)),
                        over ? "Let go to put it here" : carried_->name, palette::text);
}

// What it is for, the groups to choose from, and the search in their place.
void Interface::shelf_header(const RunView& run, const std::vector<std::string>& groups)
{
    const Rect& r = layout_.shelf;
    const float side = px(widgets::icon_size);
    const float middle = r.y + px(header_height) * 0.5F;
    const float end = r.x + r.w - px(6.0F) - 2.0F * side;
    float x = r.x + px(pad);
    const std::string title = title_of(run.run->type());
    const float words = widgets::text_width(title, widgets::group_size, Weight::SemiBold);
    float chips = widgets::chip_width("All");
    for (const std::string& group : groups)
    {
        chips += widgets::chip_width(group.c_str());
    }
    const bool can_choose = groups.size() > 1;
    // The title goes first where there is no room for both.
    if (x + words + px(14.0F) + (can_choose ? chips : 0.0F) <= end || !can_choose)
    {
        widgets::words_at(x, middle, widgets::elided(title, end - x, widgets::group_size, Weight::SemiBold),
                          widgets::group_size, palette::text, Weight::SemiBold);
        x += words + px(14.0F);
    }
    if (shelf_finding_)
    {
        widgets::place(x, middle - ImGui::GetFrameHeight() * 0.5F);
        if (shelf_just_finding_)
        {
            shelf_just_finding_ = false;
            ImGui::SetKeyboardFocusHere();
        }
        widgets::text_field("##find to add", "Find a thing to add", shelf_find_,
                            std::min(std::max(end - x - px(8.0F), px(60.0F)), px(280.0F)));
        empty_search_ = empty_search_ || (ImGui::IsItemActive() && shelf_find_.empty());
    }
    else if (can_choose)
    {
        const auto chip = [&](const char* name, const std::string& group) {
            const float wide = widgets::chip_width(name);
            if (x + wide > end)
            {
                return; // all of them are under All
            }
            widgets::place(x, middle - px(widgets::chip_height) * 0.5F);
            if (widgets::chip(name, shelf_group_ == group))
            {
                shelf_group_ = group;
            }
            x += wide;
        };
        chip("All", {});
        for (const std::string& group : groups)
        {
            chip(group.c_str(), group);
        }
    }
    widgets::place(end, middle - side * 0.5F);
    if (widgets::icon_button({"Find a thing to add", Icon::Search, nullptr, nullptr,
                              widgets::icon_size, true, shelf_finding_}))
    {
        shelf_finding_ = !shelf_finding_;
        shelf_just_finding_ = shelf_finding_;
        shelf_find_.clear();
        shelf_group_.clear();
    }
    widgets::place(end + side, middle - side * 0.5F);
    if (widgets::icon_button({"Close the shelf", Icon::Close}))
    {
        open_shelf(false);
    }
}
} // namespace viewer
