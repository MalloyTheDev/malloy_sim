#include "gui.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iterator>
#include <utility>

#include <imgui.h>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// What opens over the world (docs/12, section 1): the scenes at the left, the things in
// this scene and the numbers of one of them at the right, and the cards above the bar.
// They lay out rows that the run layer made; no number is computed here.
namespace viewer
{
namespace run_layer = malloy::scenario;
using malloy::scene::no_id;
using run_layer::EntityKind;
using run_layer::Setting;
using widgets::px;

namespace
{
constexpr std::size_t short_list = 12; // things that are all in sight

bool same_texts(const Setting& a, const Setting& b)
{
    return std::equal(a.values.begin(), a.values.end(), b.values.begin(), b.values.end(),
                      [](const auto& x, const auto& y) { return x.text == y.text; });
}

// A value of a setting in no more than 13 characters. A longer whole number
// shows its two ends.
std::string short_text(run_layer::SettingKind kind, const std::string& text)
{
    if (kind != run_layer::SettingKind::Real)
    {
        return text.size() <= 13 ? text
                                 : text.substr(0, 5) + "..." + text.substr(text.size() - 5);
    }
    double number = 0.0;
    std::from_chars(text.data(), text.data() + text.size(), number); // format_exact() made it
    return run_layer::format_number(number);
}

// All the values of a setting on one line.
std::string short_texts(const Setting& setting)
{
    std::string out;
    for (const run_layer::SettingValue& value : setting.values)
    {
        out += (out.empty() ? "" : ", ") + short_text(setting.kind, value.text);
    }
    return out;
}

// A letter of an axis, or "min X" for the setting's "min_x".
std::string axis_name(const char* axis)
{
    std::string name{axis};
    if (name.size() > 4 && name[3] == '_')
    {
        name[3] = ' ';
        name[4] = static_cast<char>(name[4] - 'x' + 'X');
    }
    return name;
}

// The title of a drawer or a card, and the button at the end of its line that closes it.
// Returns whether that was pressed.
bool title_row(const std::string& title, float title_size = widgets::title_size)
{
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float width = ImGui::GetContentRegionAvail().x;
    const float side = px(widgets::icon_size);
    const float end = at.x + width - side + px(6.0F);
    const std::string shown =
        widgets::elided(title, end - at.x, title_size, Weight::SemiBold);
    widgets::place(end, at.y - px(6.0F));
    const bool closed = widgets::icon_button({"Close", Icon::Close, "Esc"});
    {
        const widgets::Sized sized(title_size, Weight::SemiBold);
        widgets::place(at.x, at.y);
        widgets::text(shown);
    }
    if (shown != title)
    {
        widgets::tip(title.c_str());
    }
    // An item at the end, so that a drawer can end here too.
    widgets::place(at.x, at.y + side - px(4.0F) - ImGui::GetStyle().ItemSpacing.y);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
    return closed;
}

// The ground of a drawer: it goes to the edge of the window, so its corners are square.
// Solid in the lab, where a drawer can lie over words.
constexpr Ground drawer_ground(Tab tab)
{
    return Ground{palette::panel_cover, tab == Tab::Lab, 0.0F, 14.0F, false, false};
}

// The quiet line along the side of a drawer that the world is on.
void drawer_edge(const Rect& r, bool at_right)
{
    const float x = at_right ? r.x + r.w - 1.0F : r.x;
    ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(x, r.y), ImVec2(x + 1.0F, r.y + r.h),
                                              widgets::color(palette::line));
}
} // namespace

std::string grouped(std::uint64_t count)
{
    std::string s = std::to_string(count);
    for (std::ptrdiff_t at = std::ssize(s) - 3; at > 0; at -= 3)
    {
        s.insert(static_cast<std::size_t>(at), 1, ',');
    }
    return s;
}

float bar_end_width(const Layout& layout)
{
    const float buttons = layout.tiny ? 1.0F : 4.0F;
    return buttons * px(widgets::bar_button + 2.0F) + px(6.0F);
}

// --- the scenes ------------------------------------------------------------------

void Interface::left_drawer(Actions& actions)
{
    const Rect& r = layout_.left;
    begin_region("Scenes drawer", r, drawer_ground(tab_));
    drawer_edge(r, true);
    if (title_row("Scenes"))
    {
        scenes_open_ = false;
    }
    std::string search = picker_.search();
    focus_requested(Part::Left);
    bool open = false;
    if (widgets::text_field("##search", "Find by name or by what it shows", search,
                            ImGui::GetContentRegionAvail().x, &open))
    {
        picker_.set_search(search);
        reveal_choice_ = true;
    }
    empty_search_ = empty_search_ || (ImGui::IsItemActive() && search.empty());

    // Below the list: what the chosen scene is, or why a file was not opened, and then
    // the buttons. A low window keeps the buttons, and the reason, and gives up the rest.
    const float line = widgets::line_height(widgets::small_size);
    const float room = ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeight() - px(20.0F);
    const float least = px(100.0F); // of the list
    const bool refused = picker_.problem().has_value();
    const float toggle = px(28.0F) + px(6.0F);
    const bool has_toggle = room - toggle >= (refused ? px(150.0F) : 0.0F) + least;
    const float rest = std::max(room - (has_toggle ? toggle : 0.0F), 0.0F);
    float about = refused ? std::min(px(150.0F), rest)
                          : std::clamp(rest - least, 0.0F, 7.0F * line);
    about = about < 2.0F * line ? 0.0F : about;
    const float list = rest - about;
    std::vector<std::size_t> rows; // without the headings: each row names its kind
    for (std::size_t i = 0; i < picker_.rows().size(); ++i)
    {
        if (picker_.rows()[i].entry)
        {
            rows.push_back(i);
        }
    }
    if (list < px(40.0F))
    {
        open = false; // only the reason fits
    }
    else if (!picker_.found_any() || rows.empty())
    {
        ImGui::BeginChild("no scenes", ImVec2(0.0F, list), ImGuiChildFlags_NavFlattened);
        ImGui::Spacing();
        if (!picker_.found_any())
        {
            widgets::wrapped("No scenes were found in " + picker_.directory() +
                                 ". Open a file instead.",
                             palette::text);
        }
        else
        {
            widgets::wrapped("No scene matches \"" + picker_.search() + "\".", palette::text);
            if (widgets::button("Clear search"))
            {
                picker_.set_search({});
            }
        }
        ImGui::EndChild();
        open = false;
    }
    else
    {
        const auto chosen_row = picker_.chosen_row();
        const auto here = chosen_row ? std::find(rows.begin(), rows.end(), *chosen_row)
                                     : rows.end();
        widgets::ListState state{reveal_choice_};
        const widgets::ListResult picked = widgets::list_box(
            "##scenes", ImVec2(0.0F, list), rows.size(),
            here == rows.end() ? std::nullopt
                               : std::optional<std::size_t>{
                                     static_cast<std::size_t>(here - rows.begin())},
            [&](std::size_t i) {
                const Picker::Row& row = picker_.rows()[rows[i]];
                const run_layer::TemplateInfo& info = picker_.templates()[*row.entry];
                const std::string kind =
                    !info.error.empty() ? std::string{"Error"}
                                        : std::string{run_layer::domain_name(
                                              run_layer::domain_of(info.type))} +
                                              (row.detail.empty() ? "" : ", " + row.detail);
                return widgets::ListItem{
                    row.text,
                    info.description.empty() ? info.file_name : info.description,
                    false, kind};
            },
            state, widgets::high_row);
        reveal_choice_ = false;
        if (picked.chosen)
        {
            picker_.choose_row(rows[*picked.chosen]);
        }
        open = open || picked.activated;
    }
    ImGui::Spacing();
    if (about > 0.0F)
    {
        if (ImGui::BeginChild("about the scene", ImVec2(0.0F, about),
                              ImGuiChildFlags_NavFlattened))
        {
            if (refused)
            {
                problem_area();
            }
            else
            {
                scene_details();
            }
        }
        widgets::end_text_area();
    }

    bool show_2d = picker_.show_2d();
    if (has_toggle &&
        widgets::toggle("Also list 2D scenes", show_2d, "They run in the terminal app"))
    {
        picker_.set_show_2d(show_2d);
        reveal_choice_ = true;
    }
    const std::string refusal = picker_.refusal();
    if (widgets::button("Open this scene", refusal.empty(), widgets::ButtonKind::Primary) || open)
    {
        if (refusal.empty() && picker_.chosen() != nullptr)
        {
            request(picker_.chosen()->path);
        }
    }
    ImGui::SameLine();
    if (widgets::button("Open a file"))
    {
        actions.open_file = true;
        actions.pause = true;
    }
    widgets::tip("A scenario file (Ctrl+O)");
    note_focus(Part::Left);
    ImGui::EndChild();
}

void Interface::scene_details()
{
    const run_layer::TemplateInfo* info = picker_.chosen();
    if (info == nullptr)
    {
        return; // the list is empty, and says so
    }
    const widgets::Sized sized(widgets::small_size);
    if (!info->error.empty())
    {
        widgets::wrapped("Error: this file cannot be read. " + info->error, palette::error);
        return;
    }
    const bool is_3d = run_layer::is_3d(info->type);
    if (!is_3d)
    {
        widgets::wrapped("2D scenes run in the terminal app and not here.", palette::warning);
    }
    if (!info->description.empty())
    {
        widgets::wrapped(info->description, palette::text);
    }
    std::string noun = info->entities == 1 ? run_layer::body_noun(info->type)
                       : is_3d ? run_layer::plural(info->type, EntityKind::Body)
                               : "bodies";
    noun[0] = static_cast<char>(noun[0] >= 'A' && noun[0] <= 'Z' ? noun[0] - 'A' + 'a' : noun[0]);
    widgets::wrapped(grouped(info->entities) + ' ' + noun + ", " +
                         grouped(static_cast<std::uint64_t>(std::max(info->steps, 0))) +
                         (info->steps == 1 ? " step, " : " steps, ") +
                         run_layer::format_number(info->duration) + ' ' +
                         run_layer::unit_label(run_layer::dimension::time) + ". " +
                         info->file_name,
                     palette::secondary);
}

void Interface::problem_area()
{
    const Problem problem = *picker_.problem();
    widgets::wrapped("Error: " + problem.title, palette::error);
    widgets::wrapped(problem.message, palette::text);
    if (widgets::button("Copy error"))
    {
        ImGui::SetClipboardText((problem.title + '\n' + problem.message).c_str());
    }
    if (!problem.path.empty())
    {
        widgets::same_line_if_fits(widgets::button_width("Try again"));
        if (widgets::button("Try again"))
        {
            request(problem.path);
        }
    }
    widgets::same_line_if_fits(widgets::button_width("Dismiss"));
    if (widgets::button("Dismiss"))
    {
        picker_.dismiss_problem();
    }
}

// --- the things in the scene ---------------------------------------------------------

void Interface::right_drawer(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.right;
    begin_region(drawer_ == Drawer::Things ? "Things drawer" : "Thing drawer", r, drawer_ground(tab_));
    drawer_edge(r, false);
    focus_requested(Part::Right);
    if (drawer_ == Drawer::Things)
    {
        things(run);
    }
    else
    {
        thing(run, actions);
    }
    note_focus(Part::Right);
    ImGui::EndChild();
}

void Interface::things(const RunView& run)
{
    if (title_row("Things in this scene"))
    {
        drawer_ = Drawer::None;
    }
    const Playback& now = *run.run;
    const malloy::scene::Worlds& worlds = now.worlds();
    constexpr std::array<EntityKind, 3> kinds{EntityKind::Body, EntityKind::Spring,
                                              EntityKind::Plane};
    std::size_t all = 0;
    for (const EntityKind kind : kinds)
    {
        all += worlds.count(kind);
    }
    if (all == 0)
    {
        widgets::wrapped("This scene is empty.", palette::text);
        return;
    }
    bool entered = false;
    if (all > short_list)
    {
        const bool typed = widgets::text_field("##find", "Find by name or number", filter_,
                                               ImGui::GetContentRegionAvail().x, &entered);
        empty_search_ = empty_search_ || (ImGui::IsItemActive() && filter_.empty());
        reveal_selection_ = reveal_selection_ || typed;
        ImGui::Spacing();
    }
    // The names are looked through only when something has changed.
    if (!filter_.empty() &&
        (matches_.run != runs_ || matches_.filter != filter_ || matches_.count != all))
    {
        const auto lower = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](char c) {
                return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            });
            return s;
        };
        if (matches_.run != runs_ || matches_.count != all)
        {
            matches_.all.clear();
            for (const malloy::scene::Thing& thing : worlds.things(now.scene().names()))
            {
                matches_.all.push_back({thing.id, lower(malloy::scene::label(thing))});
            }
        }
        matches_.run = runs_;
        matches_.filter = filter_;
        matches_.count = all;
        matches_.ids.clear();
        const std::string wanted = lower(filter_);
        for (const Matches::Label& thing : matches_.all)
        {
            if (thing.text.find(wanted) != std::string::npos)
            {
                matches_.ids.push_back(thing.id);
            }
        }
    }
    if (!filter_.empty() && matches_.ids.empty())
    {
        widgets::wrapped("Nothing here is called \"" + filter_ + "\".", palette::text);
        return;
    }

    // A heading and the things of each kind, or only what was found.
    struct Group
    {
        std::string heading;
        const std::vector<Id>* ids;
        std::size_t first; // the row of its heading, or of its first thing without one
    };
    std::vector<Group> groups;
    std::size_t rows = 0;
    if (!filter_.empty())
    {
        groups.push_back({{}, &matches_.ids, 0});
        rows = matches_.ids.size();
    }
    else
    {
        for (const EntityKind kind : kinds)
        {
            if (worlds.count(kind) > 0)
            {
                groups.push_back({std::string{run_layer::plural(now.type(), kind)} + " (" +
                                      grouped(worlds.count(kind)) + ')',
                                  &worlds.ids(kind), rows});
                rows += worlds.count(kind) + 1;
            }
        }
    }
    const auto id_of = [&](std::size_t row) {
        auto group = groups.end() - 1;
        while (row < group->first)
        {
            --group;
        }
        const std::size_t heading = group->heading.empty() ? 0 : 1;
        return row < group->first + heading ? no_id : (*group->ids)[row - group->first - heading];
    };
    const auto row_of = [&](Id id) -> std::optional<std::size_t> {
        for (const Group& group : groups)
        {
            const auto found = std::find(group.ids->begin(), group.ids->end(), id);
            if (found != group.ids->end())
            {
                return group.first + (group.heading.empty() ? 0U : 1U) +
                       static_cast<std::size_t>(found - group.ids->begin());
            }
        }
        return std::nullopt;
    };
    widgets::ListState state{reveal_selection_};
    const float foot = ImGui::GetFrameHeight() + widgets::line_height(widgets::small_size) +
                       px(20.0F);
    const widgets::ListResult picked = widgets::list_box(
        "##things", ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - foot, px(80.0F))),
        rows, selection_ != no_id ? row_of(selection_) : std::nullopt,
        [&](std::size_t row) {
            const Id id = id_of(row);
            if (id == no_id)
            {
                auto group = std::find_if(groups.begin(), groups.end(),
                                          [row](const Group& g) { return g.first == row; });
                return widgets::ListItem{group->heading, {}, true, {}};
            }
            return widgets::ListItem{now.scene().label(id), {}, false, {}};
        },
        state);
    reveal_selection_ = false;
    if (picked.chosen)
    {
        selection_ = id_of(*picked.chosen);
    }
    if (entered && !filter_.empty())
    {
        selection_ = matches_.ids.front();
    }
    ImGui::Spacing();
    widgets::small_wrapped("Click to select. Double click for its numbers.");
    if (widgets::button("Open its numbers", selection_ != no_id) || picked.activated)
    {
        select(selection_);
    }
}

void Interface::thing(const RunView& run, Actions& actions)
{
    const Playback& now = *run.run;
    if (title_row(now.scene().label(selection_)))
    {
        select(no_id);
        return;
    }
    const Shown& shown = *run.shown;
    const std::optional<run_layer::Entity> seat = now.worlds().seat(selection_);
    if (!seat || shown.selected().empty())
    {
        return; // chosen in this frame: its rows come with the next one
    }
    if (seat->kind == EntityKind::Body)
    {
        if (widgets::choice(run.following ? "Following###follow" : "Follow###follow",
                            run.following, widgets::button_width("Following")))
        {
            actions.toggle_follow = true;
        }
        widgets::tip("Keep the camera on it while it moves");
        ImGui::SameLine();
    }
    if (widgets::button("Copy"))
    {
        ImGui::SetClipboardText((now.scene().label(selection_) + ", step " +
                                 std::to_string(shown.tick()) + '\n' +
                                 run_layer::copy_text(shown.selected(), now.scene().start().units))
                                    .c_str());
    }
    widgets::tip("Copy these numbers in full");
    if (seat->kind == EntityKind::Spring)
    {
        // What it joins, each a way to that one.
        const std::optional<run_layer::Object> spring = now.worlds().object(selection_);
        for (const char* end : {"a", "b"})
        {
            const Id other = static_cast<Id>(run_layer::values_of(*spring, end)[0]);
            const std::string label = now.scene().label(other);
            widgets::same_line_if_fits(widgets::button_width(label.c_str()));
            if (widgets::button((label + "##" + end).c_str()))
            {
                select(other);
            }
        }
    }
    ImGui::Spacing();
    widgets::small("At step " + grouped(shown.tick()));
    widgets::divider();
    if (ImGui::BeginChild("rows", ImVec2(0.0F, 0.0F), ImGuiChildFlags_NavFlattened))
    {
        ImGui::Spacing();
        widgets::quantity_rows(shown.selected(), now.scene().start().units);
    }
    ImGui::EndChild();
}

// --- the cards ------------------------------------------------------------------------

void Interface::card(const RunView& run, Actions& actions)
{
    // Over the bar at the right, next to an open drawer, or under the menu.
    const float gap = px(8.0F);
    const bool settings = card_ == Card::Settings;
    const float wide = px(settings ? 330.0F : 296.0F);
    const float drawer = layout_.right.w < ImGui::GetIO().DisplaySize.x * 0.6F
                             ? layout_.right.w
                             : 0.0F;
    const float right = layout_.bar.w - drawer - gap;
    const float left = settings && (layout_.left.empty() || layout_.left.w >= right - wide)
                           ? gap
                           : std::max(settings ? layout_.left.w + gap : right - wide, gap);
    const float top = settings ? std::max(layout_.top + gap, notices_end_) : layout_.top + gap;
    const float room = std::max(layout_.bar.y - top - gap, px(80.0F));
    const float width = std::min(wide, layout_.bar.w - 2.0F * gap);
    ImGui::PushStyleColor(
        ImGuiCol_ChildBg,
        widgets::color(palette::panel, tab_ == Tab::Lab ? 1.0F : palette::panel_cover));
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    // As high as its contents, which are known after its first frame.
    float& known = card_heights_[static_cast<std::size_t>(card_)];
    const bool whole = known <= room;
    const float high = known > 0.0F && whole ? known : room;
    const float y = settings ? top : layout_.bar.y - gap - high;
    widgets::place(left, y);
    ImGui::BeginChild("Card", ImVec2(width, high),
                      ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding |
                          ImGuiChildFlags_NavFlattened,
                      // A scroll bar for one frame would take width, and words with less
                      // width take more height, and so on.
                      whole ? ImGuiWindowFlags_NoScrollbar : ImGuiWindowFlags_None);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor(2);
    focus_requested(Part::Card);
    switch (card_)
    {
    case Card::Shown:
        shown_card(run);
        break;
    case Card::Camera:
        camera_card(run, actions);
        break;
    case Card::Settings:
        settings_card(run, actions);
        break;
    case Card::None:
        break;
    }
    known = std::ceil(ImGui::GetCursorPosY() + ImGui::GetStyle().WindowPadding.y -
                      ImGui::GetStyle().ItemSpacing.y);
    note_focus(Part::Card);
    ImGui::EndChild();
}

void Interface::shown_card(const RunView& run)
{
    if (title_row("What is shown", widgets::group_size))
    {
        card_ = Card::None;
    }
    // Only what does something here: a switch that changed nothing would be a riddle.
    if (run.run->worlds().count(EntityKind::Body) <= most_names)
    {
        widgets::toggle("Names", names_);
    }
    if (run.run->leaves_trails())
    {
        widgets::toggle("Trails", trails_,
                        single_keys_ ? "Lines where each of them has been (T)"
                                     : "Lines where each of them has been");
    }
    if (run.has_points)
    {
        widgets::toggle("True size", true_size_,
                        "A point has no size. With this it is only a dot, and without it a "
                        "ball, larger for more mass.");
    }
    widgets::group_gap();
    widgets::small("How it is drawn");
    struct Choice
    {
        const char* name;
        LookChoice choice;
        const char* meaning;
    };
    constexpr std::array<Choice, 3> looks{
        Choice{"Automatic", LookChoice::Automatic, "Simpler when this computer is too slow"},
        Choice{"Full", LookChoice::Full, "Light, shadows and a sky, however slow it gets"},
        Choice{"Simple", LookChoice::Simple, "Plain shapes on a plain background"}};
    for (const Choice& c : looks)
    {
        if (widgets::choice(c.name, look_choice_ == c.choice, 0.0F))
        {
            look_choice_ = c.choice;
        }
        widgets::tip(c.meaning);
        if (c.choice != LookChoice::Simple)
        {
            ImGui::SameLine(0.0F, px(6.0F));
        }
    }
    ImGui::Spacing();
    widgets::small(std::to_string(static_cast<int>(std::lround(std::clamp(fps_, 0.0, 99999.0)))) +
                   " pictures a second");
    const widgets::Sized sized(widgets::small_size);
    widgets::wrapped("This changes the picture only, never the run.", palette::secondary);
}

void Interface::camera_card(const RunView& run, Actions& actions)
{
    if (title_row("Camera", widgets::group_size))
    {
        card_ = Card::None;
    }
    if (widgets::button("Fit everything"))
    {
        actions.refit = true;
    }
    widgets::tip(single_keys_ ? "Show all of it (F)" : "Show all of it");
    const std::optional<run_layer::Entity> seat = run.run->worlds().seat(selection_);
    if (seat && seat->kind == EntityKind::Body)
    {
        ImGui::SameLine();
        const float room = ImGui::GetContentRegionAvail().x;
        const std::string label = widgets::elided(
            (run.following ? "Following " : "Follow ") + run.run->scene().label(selection_),
            room - 2.0F * ImGui::GetStyle().FramePadding.x, widgets::text_size, Weight::Medium);
        if (widgets::choice((label + "###follow it").c_str(), run.following, room))
        {
            actions.toggle_follow = true;
        }
    }
    widgets::group_gap();
    widgets::small("Look from");
    const float gap = px(6.0F);
    const float each = (ImGui::GetContentRegionAvail().x - 3.0F * gap) / 4.0F;
    for (std::size_t i = 0; i < named_angles.size(); ++i)
    {
        if (i > 0)
        {
            ImGui::SameLine(0.0F, gap);
        }
        if (widgets::button(named_angles[i].name, true, widgets::ButtonKind::Plain, Icon::None,
                            each))
        {
            actions.look_from = named_angles[i].angle;
        }
        if (single_keys_)
        {
            widgets::tip(("Key " + std::to_string(i + 1)).c_str());
        }
    }
    ImGui::Spacing();
    bool auto_fit = run.auto_fit;
    if (widgets::toggle("Keep everything in view", auto_fit,
                        single_keys_ ? "While it moves (A)" : "While it moves"))
    {
        actions.toggle_auto_fit = true;
    }
    ImGui::Spacing();
    const widgets::Sized sized(widgets::small_size);
    widgets::wrapped("Drag to turn. Right drag to move. Scroll to come closer.",
                     palette::secondary);
}

// --- the settings of the scene ----------------------------------------------------------

bool Interface::settings_changed(const RunView& run) const
{
    if (form_.empty())
    {
        return false;
    }
    const std::vector<Setting> used = run_layer::settings(*run.scenario);
    return !std::equal(form_.begin(), form_.end(), used.begin(), used.end(), same_texts);
}

// Changing the settings of the whole scene (docs/11, section 4). The form is a copy; the
// run keeps its own settings until it starts again with these, and the file is never
// written.
void Interface::settings_card(const RunView& run, Actions& actions)
{
    if (title_row("Scene settings", widgets::group_size))
    {
        card_ = Card::None;
    }
    if (form_.empty())
    {
        form_ = run_layer::settings(*run.scenario);
    }
    const std::vector<Setting> used = run_layer::settings(*run.scenario);
    const std::vector<Setting> file = run_layer::settings(*run.file);
    std::size_t changed = 0;
    for (std::size_t i = 0; i < form_.size() && i < used.size(); ++i)
    {
        changed += same_texts(form_[i], used[i]) ? 0U : 1U;
    }
    const bool from_file =
        std::equal(form_.begin(), form_.end(), file.begin(), file.end(), same_texts);
    {
        // One line whatever it says, so that typing moves no field.
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped(changed > 1    ? std::to_string(changed) + " changes are not used yet"
                         : changed == 1 ? std::string{"One change is not used yet"}
                         : from_file    ? std::string{"As in the file"}
                                        : std::string{"Changed from the file"},
                         changed > 0 ? palette::warning : palette::secondary);
    }
    if (widgets::button("Start again with these", changed > 0, widgets::ButtonKind::Primary))
    {
        apply_settings(run, actions);
    }
    widgets::tip("Starts the run again at step 0. The file is not changed.");
    widgets::same_line_if_fits(widgets::button_width("Put back"));
    if (widgets::button("Put back", !from_file))
    {
        form_ = file;
        form_errors_.clear();
        form_error_.clear();
    }
    widgets::tip("What the file says");
    if (!form_error_.empty())
    {
        widgets::wrapped("Error: not used. " + form_error_ + '.', palette::error);
    }
    ImGui::Spacing();
    // The toolkit keeps the text of the field being edited by its name. Each scene has
    // fields of its own, so that it is not put into the next one.
    ImGui::PushID(runs_);
    for (std::size_t i = 0; i < form_.size() && i < used.size() && i < file.size(); ++i)
    {
        setting_field(run, used[i], file[i], i);
    }
    ImGui::PopID();
    widgets::divider();
    ImGui::Spacing();
    if (!run.description.empty())
    {
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped(run.description, palette::secondary);
        ImGui::Spacing();
    }
    if (widgets::button("Open the file again"))
    {
        request(run.path);
    }
    widgets::tip(run.path.c_str());
}

void Interface::setting_field(const RunView& run, const Setting& used, const Setting& file,
                              std::size_t which)
{
    const Setting& setting = form_[which];
    const auto refused = [&] {
        return std::any_of(form_errors_.begin(), form_errors_.end(),
                           [which](const auto& e) { return e.setting == which; });
    };
    // The label, and the unit at the other end of its line when it fits there.
    const std::string unit = run.run->unit(setting.dimension);
    const float left = ImGui::GetCursorScreenPos().x;
    const float top = ImGui::GetCursorScreenPos().y;
    const float width = ImGui::GetContentRegionAvail().x;
    const float unit_width =
        unit == "dimensionless" ? 0.0F : widgets::text_width(unit, widgets::small_size);
    widgets::note_label(setting.label, setting.note, static_cast<int>(which) + 1,
                        std::max(width - unit_width - px(8.0F), px(80.0F)));
    const float below = ImGui::GetItemRectMax().y + px(3.0F);
    if (unit_width > 0.0F)
    {
        widgets::place(left + width - unit_width, top);
        widgets::small(unit);
    }
    widgets::place(left, below);
    if (setting_values(used, file, which, refused()))
    {
        // What was said about the value before says nothing about this one.
        std::erase_if(form_errors_, [which](const auto& e) { return e.setting == which; });
    }

    // Under its fields, where there is always a line for it: why it was refused,
    // what it replaces, or what the file says instead.
    const float note = ImGui::GetItemRectMax().y + px(3.0F);
    const float line = widgets::line_height(widgets::small_size);
    widgets::place(left, note);
    for (const run_layer::SettingError& error : form_errors_)
    {
        if (error.setting == which)
        {
            const widgets::Sized sized(widgets::small_size);
            widgets::wrapped("Error: " + error.message, palette::error);
        }
    }
    const bool pending = !same_texts(setting, used);
    if (pending || !same_texts(used, file))
    {
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped(pending ? "In this run: " + short_texts(used)
                                 : "In the file: " + short_texts(file),
                         pending ? palette::warning : palette::secondary);
    }
    const float end = std::max(note + line, ImGui::GetItemRectMax().y) + px(6.0F);
    widgets::place(left, end - ImGui::GetStyle().ItemSpacing.y);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
}

// The fields of one setting, side by side where its numbers fit. True when one
// of them was edited.
bool Interface::setting_values(const Setting& used, const Setting& file, std::size_t which,
                               bool refused)
{
    Setting& setting = form_[which];
    const std::size_t count = setting.values.size();
    const float left = ImGui::GetCursorScreenPos().x;
    const float top = ImGui::GetCursorScreenPos().y;
    const float width = ImGui::GetContentRegionAvail().x;
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    float names = 0.0F;
    // By the values that are applied, so that typing a longer one moves nothing.
    float longest = px(64.0F);
    for (std::size_t i = 0; i < count; ++i)
    {
        names = std::max(names, widgets::text_width(axis_name(setting.values[i].axis),
                                                    widgets::small_size));
        longest = std::max({longest, widgets::text_width(used.values[i].text),
                            widgets::text_width(file.values[i].text)});
    }
    names += names > 0.0F ? px(6.0F) : 0.0F;
    const float needed = names + longest + 2.0F * ImGui::GetStyle().FramePadding.x;
    std::size_t columns = count == 6 ? 2 : count; // a minimum and its maximum
    while (columns > 1 && (width - gap * static_cast<float>(columns - 1)) /
                                  static_cast<float>(columns) <
                              needed)
    {
        columns = count == 3 ? 1 : columns - 1;
    }
    const float cell = (width - gap * static_cast<float>(columns - 1)) /
                       static_cast<float>(columns);
    const float line = ImGui::GetFrameHeight();
    bool edited = false;
    for (std::size_t i = 0; i < count; ++i)
    {
        run_layer::SettingValue& value = setting.values[i];
        const float x = left + static_cast<float>(i % columns) * (cell + gap);
        const float y = top + static_cast<float>(i / columns) * (line + px(4.0F));
        if (names > 0.0F)
        {
            widgets::place(x, y + (line - widgets::line_height(widgets::small_size)) * 0.5F);
            widgets::small(axis_name(value.axis));
        }
        widgets::place(x + names, y);
        if (i == 0 && focus_setting_ == which)
        {
            focus_setting_.reset();
            widgets::focus_next_item();
        }
        const widgets::FieldState state = refused ? widgets::FieldState::Refused
                                          : value.text != used.values[i].text
                                              ? widgets::FieldState::Edited
                                              : widgets::FieldState::Plain;
        const std::string id = "##" + setting.label + ' ' + value.axis;
        edited = widgets::form_field(id.c_str(), value.text, cell - names, state) || edited;
    }
    return edited;
}

void Interface::apply_settings(const RunView& run, Actions& actions)
{
    run_layer::SettingsResult result = run_layer::with_settings(*run.scenario, form_);
    form_errors_ = std::move(result.errors);
    form_error_ = std::move(result.error);
    if (!form_errors_.empty())
    {
        form_error_ = "A setting is not accepted";
        focus_setting_ = form_errors_.front().setting;
        return;
    }
    if (form_error_.empty())
    {
        form_ = run_layer::settings(result.scenario); // in the run's own spelling
        actions.apply = std::move(result.scenario);
        focus_play_ = true;
    }
}

} // namespace viewer
