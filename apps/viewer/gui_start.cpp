#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>

#include <imgui.h>

#include <malloy/scene/starts.hpp>

#include "gallery.hpp"
#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// The start screen (docs/11, section 4): what kind of world a new scene is, what it begins
// with, and a few scenes to try. It is there while nothing is open, and over the open scene
// when somebody wants a new one.
namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;
using scene::World;
using widgets::px;

namespace
{
constexpr float heading_size = 26.0F;
constexpr float pad = 28.0F; // round the worlds
constexpr float gap = 14.0F; // between two of them
constexpr float foot = 118.0F;

struct Kind
{
    std::optional<World> world; // none for one that is only planned
    const char* name;
    const char* note;
    Icon icon;
};
constexpr std::array kinds{
    Kind{World::Space, "Space", "Planets, moons, stars and orbits", Icon::Planet},
    Kind{World::Workshop, "Workshop", "Balls and boxes, springs, charges or gas", Icon::Box},
    Kind{World::Empty, "Empty", "A floor and nothing else", Icon::Ground},
    Kind{World::Road, "Road", "Cars, hills, rolling and braking", Icon::Car},
    Kind{World::Water, "Tanks, pipes and pumps", "Water under pressure", Icon::Waves},
    Kind{std::nullopt, "Factory or plant", "Machines, heat, steam and power", Icon::Plant},
};

// A few of the scenes that ship, one of each look. Those that are not there are left out.
constexpr std::array tries{"inclined_orbits.scn", "box_stack.scn",
                           "car_over_a_hill.mscene", "hard_sphere_gas.scn",
                           "water_rain_barrel.mscene"};

int whole(float length)
{
    return static_cast<int>(std::lround(length));
}
} // namespace

void Interface::open_start()
{
    start_open_ = true;
    scenes_open_ = false;
    card_ = Card::None; // it would be behind this
    clear_dialogs();
    pause_wanted_ = true;
}

void Interface::begin_new()
{
    const scene::Beginning& chosen = scene::beginnings()[beginning_];
    scene::SceneFile file;
    file.record.start = *scene::begin_with(chosen.id);
    if (std::optional<Start> start = start_of(std::move(file)))
    {
        clear_dialogs();
        picker_.offer(Loaded{{}, std::move(*start)}, discards());
    }
}

void Interface::start(const RunView* open, Actions& actions)
{
    if (!start_seen_)
    {
        start_seen_ = true;
        picker_.refresh();
        focus_request_ = focus_request_ ? focus_request_ : Part::Start;
    }
    if (!layout_.side.empty())
    {
        start_side(open, actions);
    }
    const Rect& r = layout_.start;
    if (r.empty())
    {
        return; // the scenes cover it
    }
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    begin_region("Start", r, ground);

    // The worlds scroll where the window is too low for them. What begins one stays in sight.
    const float high = std::min(px(foot), r.h * 0.5F);
    const float edge = r.w < px(700.0F) ? px(12.0F) : px(pad);
    const float top = layout_.side.empty() && layout_.left.empty() ? layout_.top + px(8.0F)
                                                                   : px(22.0F);
    ImGui::SetCursorScreenPos(ImVec2(r.x + edge, r.y + top));
    ImGui::BeginChild("Worlds", ImVec2(r.w - edge, std::max(r.h - high - top, 1.0F)),
                      ImGuiChildFlags_NavFlattened);
    start_worlds(r.w - 2.0F * edge, r.h - high - top);
    if (layout_.side.empty() && layout_.left.empty())
    {
        widgets::group_gap();
        start_rows(open, actions);
    }
    ImGui::EndChild();

    ImGui::GetWindowDrawList()->AddLine(ImVec2(r.x, r.y + r.h - high),
                                        ImVec2(r.x + r.w, r.y + r.h - high),
                                        widgets::color(palette::line));
    ImGui::SetCursorScreenPos(ImVec2(r.x + edge, r.y + r.h - high + px(10.0F)));
    ImGui::BeginChild("Begin with", ImVec2(r.w - 2.0F * edge, std::max(high - px(12.0F), 1.0F)),
                      ImGuiChildFlags_NavFlattened);
    start_foot(high);
    ImGui::EndChild();
    note_focus(Part::Start);
    ImGui::EndChild();
}

// The kinds of world, as many beside each other as fit.
void Interface::start_worlds(float width, float height)
{
    {
        const widgets::Sized sized(width < px(560.0F) ? widgets::title_size : heading_size,
                                   Weight::SemiBold);
        widgets::wrapped("What do you want to work with?", palette::text);
    }
    widgets::wrapped("A scene holds one kind of world so far. This sets the ground, the light and "
                     "what there is to add.",
                     palette::secondary);
    ImGui::Dummy(ImVec2(0.0F, px(4.0F)));

    const int columns = width >= px(760.0F) ? 3 : width >= px(480.0F) ? 2 : 1;
    const int rows = (static_cast<int>(kinds.size()) + columns - 1) / columns;
    const float scroll = ImGui::GetStyle().ScrollbarSize;
    const float wide =
        std::max(std::floor((width - scroll - px(gap) * static_cast<float>(columns - 1)) /
                            static_cast<float>(columns)),
                 px(40.0F));
    // All of them in sight, if that leaves the pictures a good size.
    const float left = height - ImGui::GetCursorPosY() - px(30.0F);
    const float each = left / static_cast<float>(rows) - px(widgets::world_tile_words + gap);
    const float high = std::floor(std::clamp(each, std::min(px(110.0F), wide * 0.6F), wide * 0.7F));

    const ImVec2 from = ImGui::GetCursorScreenPos();
    const std::span<const scene::Beginning> all = scene::beginnings();
    for (std::size_t i = 0; i < kinds.size(); ++i)
    {
        const Kind& kind = kinds[i];
        const auto column = static_cast<float>(static_cast<int>(i) % columns);
        const auto row = static_cast<float>(static_cast<int>(i) / columns);
        widgets::place(from.x + column * (wide + px(gap)),
                       from.y + row * (high + px(widgets::world_tile_words + gap)));
        widgets::WorldTile tile{kind.name, kind.note, kind.icon, 0, ImVec2(wide, high)};
        tile.planned = !kind.world;
        if (!kind.world)
        {
            widgets::world_tile(tile);
            continue;
        }
        // Each shows what it begins with: the chosen one of the chosen world.
        const auto first = std::find_if(all.begin(), all.end(), [&](const scene::Beginning& one) {
            return one.world == *kind.world;
        });
        tile.chosen = all[beginning_].world == *kind.world;
        const scene::Beginning& shown = tile.chosen ? all[beginning_] : *first;
        if (gallery_ != nullptr)
        {
            tile.picture =
                gallery_->of_beginning(std::string{shown.id}, whole(wide), whole(high));
        }
        if (tile.chosen)
        {
            focus_requested(Part::Start);
        }
        const bool pressed = widgets::world_tile(tile);
        // Enter on the chosen one begins it, or the second of two clicks. Space does not, since
        // it is what plays a run.
        const bool by_key = pressed && (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
                                        ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false));
        if (tile.chosen && (by_key || (ImGui::IsItemHovered() &&
                                       ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))))
        {
            begin_new();
        }
        else if (pressed && !tile.chosen)
        {
            beginning_ = static_cast<std::size_t>(first - all.begin());
        }
    }
    widgets::place(from.x,
                   from.y + static_cast<float>(rows) * (high + px(widgets::world_tile_words + gap)));
    widgets::small_wrapped("Materials and chemistry are planned, and join every kind of world.");
}

// What the chosen world begins with, and the button that begins it.
void Interface::start_foot(float height)
{
    const std::span<const scene::Beginning> all = scene::beginnings();
    const World world = all[beginning_].world;
    const auto name = std::find_if(kinds.begin(), kinds.end(),
                                   [world](const Kind& kind) { return kind.world == world; });
    const std::string label = std::string{"Start with "} + name->name + "###Begin";
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float width = ImGui::GetContentRegionAvail().x;
    const float button = widgets::button_width(label.c_str());
    const bool beside = width - button > px(420.0F);
    const float room = beside ? width - button - px(20.0F) : width;

    widgets::place(at.x + width - button, at.y + px(beside ? 2.0F : 0.0F));
    if (widgets::button(label.c_str(), true, widgets::ButtonKind::Primary))
    {
        begin_new();
    }

    // The choices in one row, and what the chosen one is under them. A low window leaves the
    // button alone.
    const float chips = beside ? 0.0F : px(38.0F);
    if (height < px(80.0F) + chips)
    {
        return;
    }
    widgets::place(at.x, at.y + chips);
    ImGui::BeginChild("Beginnings",
                      ImVec2(room, px(widgets::chip_height) + ImGui::GetStyle().ScrollbarSize),
                      ImGuiChildFlags_NavFlattened,
                      ImGuiWindowFlags_HorizontalScrollbar | ImGuiWindowFlags_NoBackground);
    bool any = false;
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        if (all[i].world != world)
        {
            continue;
        }
        if (any)
        {
            ImGui::SameLine(0.0F, px(4.0F));
        }
        any = true;
        if (widgets::chip(std::string{all[i].name}.c_str(), i == beginning_))
        {
            beginning_ = i;
        }
    }
    ImGui::EndChild();
    widgets::place(at.x, at.y + chips + px(widgets::chip_height + 8.0F));
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + room);
    {
        const widgets::Sized sized(widgets::small_size);
        widgets::text(all[beginning_].note, palette::secondary);
    }
    ImGui::PopTextWrapPos();
}

void Interface::start_side(const RunView* open, Actions& actions)
{
    const Rect& r = layout_.side;
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    ground.pad = 12.0F;
    ground.scrolls = true;
    begin_region("Start side", r, ground);
    ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(r.x + r.w - 1.0F, r.y),
                                              ImVec2(r.x + r.w, r.y + r.h),
                                              widgets::color(palette::line));
    ImGui::Dummy(ImVec2(0.0F, layout_.top - px(4.0F)));
    start_rows(open, actions);
    note_focus(Part::Left);
    ImGui::EndChild();
}

// Other ways to begin: a scene that is there, or back to the one that is open.
void Interface::start_rows(const RunView* open, Actions& actions)
{
    focus_requested(Part::Left);
    if (open != nullptr)
    {
        const std::string back =
            widgets::elided("Back to " + open->name, ImGui::GetContentRegionAvail().x - px(84.0F));
        if (widgets::menu_row((back + "###Back").c_str(), Icon::Close, "Esc", true))
        {
            start_open_ = false;
        }
        widgets::group_gap();
    }
    bool any = false;
    for (const char* const file : tries)
    {
        const auto& all = picker_.templates();
        const auto found = std::find_if(all.begin(), all.end(), [file](const auto& one) {
            return one.file_name == file && one.error.empty() && run_layer::fits_a_scene(one.type);
        });
        if (found == all.end())
        {
            continue;
        }
        if (!any)
        {
            widgets::small("Try one of these");
        }
        any = true;
        const std::string name = run_layer::title(found->file_name);
        widgets::SceneRow row{name.c_str(), kind_word(run_layer::domain_of(found->type))};
        if (gallery_ != nullptr)
        {
            row.picture =
                gallery_->of_file(found->path, whole(px(widgets::scene_picture_width)),
                                  whole(px(widgets::scene_picture_height)));
        }
        if (widgets::scene_row(row))
        {
            request(std::string{found->path});
            break; // the list may have been read again
        }
    }
    if (any)
    {
        widgets::group_gap();
    }
    if (widgets::menu_row("All scenes", Icon::Scenes, "Ctrl+T", true))
    {
        open_scenes();
    }
    if (widgets::menu_row("Open a file", Icon::Open, "Ctrl+O", true))
    {
        actions.open_file = true;
    }
    widgets::menu_row("Bring in a model", Icon::Save, "planned", false);
    if (widgets::menu_row("Help", Icon::Help, "F1", true))
    {
        help_open_ = true;
    }
}
} // namespace viewer
