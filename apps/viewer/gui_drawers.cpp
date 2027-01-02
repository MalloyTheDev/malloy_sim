#include "gui.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iterator>
#include <utility>

#include <imgui.h>

#include <malloy/pipes/measures.hpp>
#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "gallery.hpp"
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
constexpr double degree = 3.14159265358979323846 / 180.0;

// What a pixel of a drag is worth for values like these: a hundredth of the largest, or
// of one where they are all 0.
double step_for(std::span<const double> values)
{
    double most = 0.0;
    for (const double v : values)
    {
        most = std::max(most, std::abs(v));
    }
    return most > 0.0 && std::isfinite(most) ? most * 0.01 : 0.01;
}

// A setting that is part of how a run starts, and that nothing changes on the way.
bool only_at_the_start(const Setting& setting)
{
    return setting.name == "dt" || setting.name == "steps" || setting.name == "output_every" ||
           setting.name == "seed";
}

std::vector<double> numbers_of(const Setting& setting)
{
    std::vector<double> out;
    for (const run_layer::SettingValue& value : setting.values)
    {
        out.push_back(widgets::read_number(value.text).value_or(0.0)); // format_exact() made it
    }
    return out;
}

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
    return Ground{palette::panel_cover, tab != Tab::World && tab != Tab::Nodes, 0.0F, 14.0F,
                  false,                false};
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

const char* kind_word(run_layer::Domain domain)
{
    switch (domain)
    {
    case run_layer::Domain::Gravity:
        return "Space";
    case run_layer::Domain::Particles:
        return "Gas";
    case run_layer::Domain::Rigid:
        return "Solids";
    case run_layer::Domain::Springs:
        return "Springs";
    case run_layer::Domain::Charges:
        return "Charges";
    case run_layer::Domain::Cars:
        return "Road";
    case run_layer::Domain::Pipes:
        return "Water";
    }
    return "";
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
    scene_kinds();

    // Below the list: what the chosen scene is, or why a file was not opened, and then
    // the buttons. A low window keeps the buttons, and the reason, and gives up the rest.
    const float line = widgets::line_height(widgets::small_size);
    const float room = ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeight() - px(20.0F);
    const float least = px(100.0F); // of the list
    const bool refused = picker_.problem().has_value();
    const float rest = std::max(room, 0.0F);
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
            widgets::wrapped(picker_.search().empty()
                                 ? std::string{"There is none of this kind."}
                                 : "No scene matches \"" + picker_.search() + "\".",
                             palette::text);
            if (widgets::button("Show all"))
            {
                picker_.set_search({});
                picker_.set_kind({});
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
                                        : std::string{kind_word(run_layer::domain_of(info.type))} +
                                              (row.detail.empty() ? "" : ", " + row.detail);
                // What it shows is under the list for the chosen one.
                widgets::ListItem item;
                item.text = row.text;
                item.detail = kind;
                if (gallery_ != nullptr && info.error.empty() &&
                    run_layer::fits_a_scene(info.type))
                {
                    item.picture = gallery_->of_file(
                        info.path,
                        static_cast<int>(std::lround(px(widgets::scene_picture_width))),
                        static_cast<int>(std::lround(px(widgets::scene_picture_height))));
                }
                return item;
            },
            state, widgets::picture_row);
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
    widgets::tip("A scene or a scenario (Ctrl+O)");
    note_focus(Part::Left);
    ImGui::EndChild();
}

// One kind of scene alone, in rows of as many as fit.
void Interface::scene_kinds()
{
    using run_layer::Domain;
    const auto all = [] {
        std::vector<std::pair<const char*, Picker::Kind>> out{{"All", {}}};
        for (const Domain domain : {Domain::Gravity, Domain::Rigid, Domain::Springs,
                                    Domain::Charges, Domain::Particles, Domain::Cars,
                                    Domain::Pipes})
        {
            out.push_back({kind_word(domain), {domain, false}});
        }
        out.push_back({"2D", {std::nullopt, true}});
        return out;
    }();
    ImGui::Dummy(ImVec2(0.0F, px(1.0F)));
    widgets::Flow flow(px(widgets::chip_height), 0.0F);
    for (const auto& [name, kind] : all)
    {
        flow.next(widgets::chip_width(name));
        if (widgets::chip(name, picker_.kind() == kind))
        {
            picker_.set_kind(kind);
            reveal_choice_ = true;
        }
        if (kind.flat)
        {
            widgets::tip("They run in the terminal app");
        }
    }
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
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
    const bool runs_here = run_layer::fits_a_scene(info->type);
    if (!runs_here)
    {
        widgets::wrapped("2D scenes run in the terminal app and not here.", palette::warning);
    }
    if (!info->description.empty())
    {
        widgets::wrapped(info->description, palette::text);
    }
    std::string noun = info->entities == 1 ? run_layer::body_noun(info->type)
                       : runs_here ? run_layer::plural(info->type, EntityKind::Body)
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

void Interface::things(const RunView& run, bool column)
{
    if (!column && title_row("Things in this scene"))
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
        (matches_.run != runs_ || matches_.filter != filter_ ||
         matches_.version != now.version()))
    {
        const auto lower = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](char c) {
                return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            });
            return s;
        };
        if (matches_.run != runs_ || matches_.version != now.version())
        {
            matches_.all.clear();
            for (const malloy::scene::Thing& thing : worlds.things(now.scene().names()))
            {
                matches_.all.push_back({thing.id, lower(malloy::scene::label(thing))});
            }
        }
        matches_.run = runs_;
        matches_.filter = filter_;
        matches_.version = now.version();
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
    const float foot = column ? 0.0F
                              : ImGui::GetFrameHeight() +
                                    widgets::line_height(widgets::small_size) + px(20.0F);
    const widgets::ListResult picked = widgets::list_box(
        "##things", ImVec2(0.0F, std::max(ImGui::GetContentRegionAvail().y - foot, px(column ? 40.0F : 80.0F))),
        rows, selection_ != no_id ? row_of(selection_) : std::nullopt,
        [&](std::size_t row) {
            const Id id = id_of(row);
            if (id == no_id)
            {
                auto group = std::find_if(groups.begin(), groups.end(),
                                          [row](const Group& g) { return g.first == row; });
                return widgets::ListItem{group->heading, {}, true, {}, 0, {}, {}};
            }
            widgets::ListItem item{now.scene().label(id), {}, false, {}, 0, {}, {}};
            if (can_hide(now, id))
            {
                item.eye = !hidden_.contains(id);
            }
            if (const auto far = run.shown->too_far_out().find(id);
                far != run.shown->too_far_out().end())
            {
                item.warning = item.text + ' ' + far->second;
            }
            return item;
        },
        state);
    reveal_selection_ = false;
    if (picked.eye)
    {
        hide(id_of(*picked.eye));
    }
    if (picked.chosen)
    {
        selection_ = id_of(*picked.chosen);
    }
    if (entered && !filter_.empty())
    {
        selection_ = matches_.ids.front();
    }
    if (column)
    {
        // Its numbers are under it, and stay when the tab is changed.
        drawer_ = drawer_ == Drawer::None && selection_ != no_id ? Drawer::Thing : drawer_;
        return;
    }
    ImGui::Spacing();
    widgets::small_wrapped("Click to select. Double click for its numbers.");
    if (widgets::button("Open its numbers", selection_ != no_id) || picked.activated)
    {
        select(selection_);
    }
}

// What an Attempt is called that no field made, but a button under the name of the thing.
constexpr const char* by_button = "button";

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
    if (seat->kind == EntityKind::Body && now.worlds().pipes() == nullptr) // those stand still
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
    if (can_hide(now, selection_))
    {
        widgets::same_line_if_fits(widgets::button_width("Hide"));
        const bool gone = hidden_.contains(selection_);
        if (widgets::button(gone ? "Show" : "Hide"))
        {
            hide(selection_);
        }
        widgets::tip(((gone ? "Draw it again" : "Do not draw it. It goes on as before") +
                      std::string(single_keys_ ? " (H)" : ""))
                         .c_str());
    }
    if (std::vector<malloy::scene::Change> pump = malloy::scene::with_pump(now.worlds(), selection_);
        !pump.empty())
    {
        widgets::same_line_if_fits(widgets::button_width("Put a pump in"));
        if (widgets::button("Put a pump in"))
        {
            actions.ask_edit({std::move(pump), {}});
            attempt_ = Attempt{selection_, by_button, 0, {}, {}, now.version(), ImGui::GetTime()};
        }
        widgets::tip("One that lifts 20 m at 3 L/s. The rest of its curve is a guess. A most lift of "
                     "0 takes it out again.");
    }
    if (const auto* const water = now.worlds().pipes();
        water != nullptr && seat->kind == EntityKind::Body &&
        water->vessels()[seat->index].kind == malloy::pipes::VesselKind::Tank)
    {
        for (const auto& [name, volume] : {std::pair{"Pour a bucket in", malloy::scene::bucket},
                                           std::pair{"Take a bucket out", -malloy::scene::bucket}})
        {
            widgets::same_line_if_fits(widgets::button_width(name));
            if (widgets::button(name))
            {
                actions.ask_edit({{malloy::scene::Pour{selection_, volume}}, {}});
                attempt_ = Attempt{selection_, by_button, 0, {}, {}, now.version(), ImGui::GetTime()};
            }
            widgets::tip("10 L, at this step. It counts as water from outside, so the books of the "
                         "run still add up.");
        }
    }
    widgets::same_line_if_fits(widgets::button_width("Delete"));
    if (widgets::button("Delete"))
    {
        actions.ask_edit({now.worlds().removal(selection_), {}});
    }
    widgets::tip("Take it out of the scene (Delete). Undo brings it back.");
    if (seat->kind == EntityKind::Spring)
    {
        // What it joins, each a way to that one.
        const std::optional<run_layer::Object> spring = now.worlds().object(selection_);
        for (const char* end : run_layer::end_names(spring->kind))
        {
            const Id other = static_cast<Id>(run_layer::values_of(*spring, end)[0]);
            if (other == malloy::scene::no_id)
            {
                continue; // the open air
            }
            const std::string label = now.scene().label(other);
            widgets::same_line_if_fits(widgets::button_width(label.c_str()));
            if (widgets::button((label + "##" + end).c_str()))
            {
                select(other);
            }
        }
    }
    if (attempt_.field == by_button &&
        (attempt_.id != selection_ || attempt_.version != now.version() ||
         (now.moving() && ImGui::GetTime() - attempt_.at > 5.0)))
    {
        attempt_ = Attempt{};
    }
    if (attempt_.field == by_button && !attempt_.reason.empty())
    {
        widgets::wrapped("Error: " + attempt_.reason + '.', palette::error);
    }
    ImGui::Spacing();
    widgets::small("At step " + grouped(shown.tick()));
    if (const auto far = shown.too_far_out().find(selection_); far != shown.too_far_out().end())
    {
        ImGui::Spacing();
        widgets::wrapped(now.scene().label(selection_) + ' ' + far->second, palette::warning);
    }
    widgets::divider();
    if (ImGui::BeginChild("rows", ImVec2(0.0F, 0.0F), ImGuiChildFlags_NavFlattened))
    {
        ImGui::Spacing();
        ImGui::PushID(runs_);
        ImGui::PushID(static_cast<int>(selection_));
        name_field(now, actions);
        object_fields(run, actions);
        ImGui::PopID();
        ImGui::PopID();
        // What is worked out from those, and can only be read.
        std::vector<run_layer::Quantity> rest;
        const auto fields = shown.object() ? run_layer::fields(shown.object()->kind)
                                           : std::span<const run_layer::Field>{};
        for (const run_layer::Quantity& row : shown.selected())
        {
            const bool a_field = row.label == "Half-extents (body frame)" ||
                                 std::any_of(fields.begin(), fields.end(), [&](const auto& f) {
                                     return row.label == f.label;
                                 });
            if (!a_field)
            {
                rest.push_back(row);
            }
        }
        if (!rest.empty())
        {
            widgets::divider();
            widgets::quantity_rows(rest, now.scene().start().units);
        }
        changes_of(now, selection_, 30, actions);
    }
    ImGui::EndChild();
}

void Interface::name_field(const Playback& now, Actions& actions)
{
    const malloy::scene::Names& names = now.scene().names();
    const auto found = names.find(selection_);
    const std::string given = found == names.end() ? std::string{} : found->second;
    const float left = ImGui::GetCursorScreenPos().x;
    const float top = ImGui::GetCursorScreenPos().y;
    const float right = left + ImGui::GetContentRegionAvail().x;
    const float width = std::min(px(190.0F), (right - left) * 0.7F);
    widgets::place(left, top + (ImGui::GetFrameHeight() -
                                widgets::line_height(widgets::small_size)) * 0.5F);
    widgets::small("Name");
    widgets::place(right - width, top);
    if (named_ != selection_)
    {
        named_ = selection_;
        name_ = given;
        attempt_ = attempt_.field == "name" ? Attempt{} : attempt_;
    }
    widgets::text_field("##name", "None", name_, width);
    if (ImGui::IsItemActivated())
    {
        name_before_ = name_;
    }
    const bool refused =
        attempt_.id == selection_ && attempt_.field == "name" && !attempt_.reason.empty();
    if (ImGui::IsItemDeactivated() && name_ != name_before_ && name_ != given)
    {
        attempt_ = Attempt{selection_, "name", 0, name_, {}};
        actions.ask_edit({{malloy::scene::SetName{selection_, name_}}, {}});
    }
    else if (ImGui::IsItemDeactivated() && refused)
    {
        attempt_ = Attempt{}; // it has been left without another one
        name_ = given;
    }
    else if (!ImGui::IsItemActive() && !refused)
    {
        name_ = given;
    }
    if (refused)
    {
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped("Error: " + attempt_.reason + '.', palette::error);
    }
}

// The values of a thing that the person can change, in the order of a scenario file.
void Interface::object_fields(const RunView& run, Actions& actions)
{
    const Playback& now = *run.run;
    const std::optional<run_layer::Object>& object = run.shown->object();
    if (!object)
    {
        return;
    }
    const malloy::scene::Thing* const begun =
        malloy::scene::find(now.scene().start(), selection_);
    const std::string key = std::to_string(selection_) + ' ';
    int index = 0;
    const auto hand_in = [&](const std::string& name, std::vector<double> values) {
        // A tank goes up with its taps, as it does under a hand. The height of a main is its
        // pressure, and its pipes stay in the ground.
        if (const auto* const water = now.worlds().pipes(); name == "elevation" && water != nullptr)
        {
            const std::optional<run_layer::Entity> seat = now.worlds().seat(selection_);
            if (seat && !malloy::pipes::is_main(water->vessels(), water->pipes(), seat->index))
            {
                actions.ask_edit({now.worlds().lifting(selection_, values[0]), key + name});
                return;
            }
        }
        actions.ask_edit({{malloy::scene::Set{selection_, name, std::move(values)}}, key + name});
    };
    // The values on screen can be a tenth of a second old. What goes with a changed one is
    // what the thing has now.
    const auto current = [&](const std::string& name) {
        const std::optional<run_layer::Object> there = now.worlds().object(selection_);
        const std::span<const double> values =
            run_layer::values_of(there ? *there : *object, name);
        return std::vector<double>(values.begin(), values.end());
    };
    // How far it is turned about axis_, in radians. An axis and its opposite are the same
    // turn the other way, and the one that is shown stays on its side.
    const auto turned = [&](const run_layer::Object& thing) {
        const std::span<const double> axis = run_layer::values_of(thing, "axisx");
        const double angle = run_layer::values_of(thing, "angle")[0];
        const double side = axis[0] * axis_[0] + axis[1] * axis_[1] + axis[2] * axis_[2];
        return turned_ == selection_ && side < 0.0 ? -angle : angle;
    };
    bool turning = false;
    // An axis is typed one number after the other, and can be 0, 0, 0 on the way. That is no
    // axis, and the turn waits for one.
    const bool no_axis = attempt_.id == selection_ && attempt_.field == "turn axis" &&
                         !attempt_.reason.empty() && axis_ == std::array{0.0, 0.0, 0.0};
    // The pedals first, since those are what a driver has a foot on, and of a pipe its valve.
    const auto pedal = [](const run_layer::Field& field) {
        const std::string_view name{field.names};
        return name == "throttle" || name == "brake" || name == "opening";
    };
    // What a pipe has only with a pump in it, or only where it ends in the open air. And what
    // nobody knows of a pipe without having measured it.
    const bool pipe = object->kind == run_layer::ObjectKind::Pipe;
    const auto idle = [&](std::string_view name) {
        return pipe && ((name.starts_with("pump_") &&
                         !(run_layer::values_of(*object, "pump_head")[0] > 0.0)) ||
                        (name == "jet_diameter" &&
                         run_layer::values_of(*object, "to")[0] != malloy::scene::no_id));
    };
    const auto guess = [&](std::string_view name) {
        return pipe && (name == "roughness" || name == "loss" || name == "pump_exponent" ||
                        name == "pump_efficiency" || name == "pump_best_flow");
    };
    const std::span<const run_layer::Field> in_file = run_layer::fields(object->kind);
    std::vector<run_layer::Field> ordered(in_file.begin(), in_file.end());
    std::stable_partition(ordered.begin(), ordered.end(), pedal);
    for (const run_layer::Field& field : ordered)
    {
        if (field.index)
        {
            continue; // the ends of a spring, which have buttons of their own
        }
        const std::string names{field.names};
        const std::string name = names.substr(0, names.find(' '));
        if (idle(name))
        {
            continue;
        }
        const std::span<const double> values = run_layer::values_of(*object, name);
        Numbers row;
        row.id = selection_;
        row.field = name;
        row.label = field.label;
        row.note = field.note;
        row.values.assign(values.begin(), values.end());
        if (values.size() == 3)
        {
            row.letters = {"X", "Y", "Z"};
        }
        const std::string unit = now.unit(field.dimension);
        row.unit = unit == "dimensionless" ? std::string{} : unit;
        // People give the width of a pipe in mm, whatever the run counts in.
        const auto daily = run_layer::daily_unit(object->kind, field);
        const double in_one = daily ? daily->in_one : 1.0;
        if (daily)
        {
            row.unit = daily->name;
            for (double& v : row.values)
            {
                v *= in_one;
            }
        }
        if (guess(name))
        {
            row.label += " (a guess)";
        }
        row.step = field.dimension == run_layer::dimension::length && !daily
                       ? std::max(run.reach * 0.004, 1e-300)
                       : step_for(row.values);

        if (name == "axisx" || name == "angle")
        {
            // A turn is set whole, and a world that is not turned knows no axis.
            const std::span<const double> exact = run_layer::values_of(*object, "axisx");
            const malloy::math::Vec3 axis =
                run_layer::readable_axis({exact[0], exact[1], exact[2]});
            const double angle = no_axis ? waiting_turn_ : turned(*object);
            const bool none =
                angle == 0.0 || (axis.x == 0.0 && axis.y == 0.0 && axis.z == 0.0);
            if (turned_ != selection_)
            {
                axis_ = none ? std::array{0.0, 0.0, 1.0} : std::array{axis.x, axis.y, axis.z};
                turned_ = selection_;
                attempt_ = attempt_.field == "turn axis" ? Attempt{} : attempt_;
            }
            else if (!none && !turning_ && !no_axis)
            {
                const double side = angle < 0.0 ? -1.0 : 1.0;
                axis_ = {side * axis.x, side * axis.y, side * axis.z};
            }
            row.field = "turn";
            if (name == "axisx")
            {
                row.label = "Turned about (world)";
                row.note.clear();
                row.values.assign(axis_.begin(), axis_.end());
                row.step = 0.01;
                row.field = "turn axis";
            }
            else
            {
                row.label = "Turned by";
                row.unit = "degrees";
                row.values = {run_layer::degrees_of(angle)};
                row.step = 0.5;
            }
            const RowEdit edit = numbers_row(row, index++, actions);
            turning = turning || edit.held;
            if (edit.part)
            {
                const std::optional<run_layer::Object> there = now.worlds().object(selection_);
                double turn = no_axis ? waiting_turn_ : turned(there ? *there : *object);
                if (name == "axisx")
                {
                    axis_[*edit.part] = edit.value;
                }
                else
                {
                    turn = edit.value * degree;
                }
                if (axis_ == std::array{0.0, 0.0, 0.0})
                {
                    waiting_turn_ = turn;
                    attempt_ = Attempt{selection_, "turn axis", edit.part.value(), {},
                                       "The axis must not be 0, 0, 0"};
                }
                else
                {
                    hand_in("turn", {axis_[0], axis_[1], axis_[2], turn});
                }
            }
            continue;
        }

        // What does not change by itself says what it was.
        const bool moves = name == "px" || name == "vx" || name == "wx" || name == "position" ||
                           name == "velocity" || name == "level" || name == "flow";
        if (begun != nullptr && !moves)
        {
            const std::span<const double> first = run_layer::values_of(begun->object, name);
            if (!std::equal(first.begin(), first.end(), values.begin(), values.end()))
            {
                for (const double v : first)
                {
                    row.start += (row.start.empty() ? "" : ", ") + run_layer::format_number(v * in_one);
                }
                row.start += (row.unit.empty() ? "" : " " + row.unit) + " at the start";
            }
        }
        row.share = pedal(field);
        const RowEdit edit = numbers_row(row, index++, actions);
        if (edit.part)
        {
            std::vector<double> wanted = current(name);
            wanted[*edit.part] = edit.value / in_one;
            hand_in(name, std::move(wanted));
        }
    }
    turning_ = turning;
}

Interface::RowEdit Interface::numbers_row(const Numbers& n, int index, Actions& actions)
{
    const float left = ImGui::GetCursorScreenPos().x;
    const float top = ImGui::GetCursorScreenPos().y;
    const float width = ImGui::GetContentRegionAvail().x;
    const float frame = ImGui::GetFrameHeight();
    const float gap = px(6.0F);
    const std::size_t count = n.values.size();
    const bool tried = attempt_.id == n.id && attempt_.field == n.field;
    const bool refused = tried && !attempt_.reason.empty();

    // One number stands beside its label with its unit in it. Several stand under it, three
    // or two to a line, and the unit is at the end of the label's.
    const bool alone = count == 1;
    const float wide = alone ? std::min(px(132.0F), width * 0.5F) : 0.0F;
    const float label = alone ? width - wide - gap
                              : width - widgets::text_width(n.unit, widgets::small_size) - gap;
    // A long unit would leave the number no room, and goes under the label instead.
    const bool unit_under =
        alone && widgets::text_width(n.unit, widgets::tiny_size) > wide * 0.42F;
    const float line = widgets::line_height(widgets::small_size);
    float words = 0.0F;
    {
        const widgets::Sized sized(widgets::small_size);
        words = ImGui::CalcTextSize(widgets::marked_label(n.label, n.note, label).c_str(), nullptr,
                                    false, label)
                    .y +
                (unit_under ? line : 0.0F);
    }
    widgets::place(left, top + (alone ? std::max((frame - words) * 0.5F, 0.0F) : 0.0F));
    widgets::note_label(n.label, n.note, index, label);
    if (unit_under)
    {
        widgets::place(left, ImGui::GetItemRectMax().y);
        widgets::small(n.unit);
    }
    float y = top;
    if (!alone)
    {
        const float below = ImGui::GetItemRectMax().y + px(2.0F);
        if (!n.unit.empty())
        {
            widgets::place(left + width - widgets::text_width(n.unit, widgets::small_size), top);
            widgets::small(n.unit);
        }
        y = below;
    }
    const float lowest = ImGui::GetItemRectMax().y;
    // Large numbers are written with an exponent, which three in a row leave no room for.
    const bool long_ones = std::any_of(n.values.begin(), n.values.end(),
                                       [](double v) { return std::abs(v) >= 1e6; });
    const std::size_t columns =
        alone ? 1 : (count == 3 && width >= px(220.0F) && !long_ones) ? 3 : 2;
    const float cell = alone ? wide
                             : (width - gap * static_cast<float>(columns - 1)) /
                                   static_cast<float>(columns);
    RowEdit wanted;
    for (std::size_t i = 0; i < count; ++i)
    {
        const float x = alone ? left + width - wide
                              : left + static_cast<float>(i % columns) * (cell + gap);
        widgets::place(x, y + static_cast<float>(i / columns) * (frame + px(4.0F)));
        widgets::NumberField field;
        const std::string id = "##" + n.field + ' ' + std::to_string(i);
        field.id = id.c_str();
        field.letter = i < n.letters.size() ? n.letters[i].c_str() : "";
        field.unit = alone && !unit_under ? n.unit.c_str() : "";
        field.value = n.values[i];
        field.share = n.share;
        field.step = n.share ? 1.0 / static_cast<double>(wide / px(1.0F)) : n.step;
        field.digits = alone ? 6 : 4;
        field.width = cell;
        const bool this_one = refused && attempt_.part == i;
        field.state = this_one            ? widgets::FieldState::Refused
                      : !n.start.empty() ? widgets::FieldState::Edited
                                         : widgets::FieldState::Plain;
        field.instead = this_one && !attempt_.typed.empty() ? &attempt_.typed : nullptr;
        const widgets::NumberEdit edit = widgets::number_field(field);
        if (edit.begun)
        {
            actions.end_field = true; // whatever comes now is a change of its own
        }
        if (edit.done && edit.typed.empty() && !edit.value && this_one)
        {
            attempt_ = Attempt{}; // the hand let go of it
        }
        if (edit.value)
        {
            attempt_ = Attempt{n.id, n.field, i, edit.typed, {}};
            wanted.part = i;
            wanted.value = *edit.value;
        }
        else if (!edit.typed.empty())
        {
            attempt_ = Attempt{n.id, n.field, i, edit.typed, "This is not a number"};
        }
        actions.end_field = actions.end_field || edit.done;
        wanted.held = wanted.held || edit.held;
    }
    float end = std::max(ImGui::GetItemRectMax().y, lowest);
    const auto under = [&](const std::string& s, const Rgb& c) {
        widgets::place(left, end + px(2.0F));
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped(s, c);
        end = ImGui::GetItemRectMax().y;
    };
    if (refused)
    {
        under("Error: " + attempt_.reason + '.', palette::error);
    }
    if (!n.start.empty())
    {
        under(n.start, palette::warning);
    }
    widgets::place(left, end + px(8.0F) - ImGui::GetStyle().ItemSpacing.y);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
    return wanted;
}

// --- the cards ------------------------------------------------------------------------

void Interface::card(const RunView& run, Actions& actions)
{
    // Over the bar at the right, next to an open drawer, or under the menu.
    const float gap = px(8.0F);
    const bool settings = card_ == Card::Settings || card_ == Card::Copies; // under the menu
    const float wide = px(settings ? 330.0F : 296.0F);
    const float drawer = layout_.right.w < ImGui::GetIO().DisplaySize.x * 0.6F
                             ? layout_.right.w
                             : 0.0F;
    const float right = layout_.bar.w - drawer - gap;
    const float tools = layout_.rail.empty() ? 0.0F : layout_.rail.x + layout_.rail.w;
    const float left = settings && (layout_.left.empty() || layout_.left.w >= right - wide)
                           ? tools + gap
                           : std::max(settings ? std::max(layout_.left.w, tools) + gap
                                               : right - wide,
                                      gap);
    const float top = settings ? std::max(layout_.top + gap, notices_end_) : layout_.top + gap;
    const float room = std::max(layout_.low - top - gap, px(80.0F));
    const float width = std::min(wide, layout_.bar.w - 2.0F * gap);
    ImGui::PushStyleColor(
        ImGuiCol_ChildBg,
        widgets::color(palette::panel, over_world() ? palette::panel_cover : 1.0F));
    ImGui::PushStyleColor(ImGuiCol_Border, widgets::color(palette::line));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, px(8.0F));
    // As high as its contents, which are known after its first frame.
    float& known = card_heights_[static_cast<std::size_t>(card_)];
    const bool whole = known <= room;
    const float high = known > 0.0F && whole ? known : room;
    const float y = settings ? top : layout_.low - gap - high;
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
    case Card::Copies:
        copies_card(run, actions);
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
    if (names_fit(run.run->worlds()))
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
    if (const std::size_t gone = hidden_here(run.run->worlds()); gone > 0)
    {
        ImGui::Spacing();
        if (widgets::button(gone == 1 ? "Show the hidden thing"
                                      : ("Show the " + grouped(gone) + " hidden things").c_str()))
        {
            hidden_.clear();
        }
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
    if (seat && seat->kind == EntityKind::Body && run.run->worlds().pipes() == nullptr)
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

// The settings that a running scene can take, each changed at once like anything else.
bool Interface::live_settings(const RunView& run, Actions& actions)
{
    const Playback& now = *run.run;
    const malloy::scene::Timeline& scene = now.scene();
    const std::pair<int, std::uint64_t> key{runs_, now.version()};
    if (live_of_ != key)
    {
        live_of_ = key;
        live_ = run_layer::settings(now.worlds().moment());
    }
    const std::vector<Setting> first = run_layer::settings(scene.start().science.settings);
    int index = 100;
    bool any = false;
    for (std::size_t i = 0; i < live_.size() && i < first.size(); ++i)
    {
        const Setting& setting = live_[i];
        if (only_at_the_start(setting))
        {
            continue;
        }
        any = true;
        Numbers row;
        row.id = now.worlds().science();
        row.field = setting.name;
        row.label = setting.label;
        row.note = setting.note;
        const std::string unit = now.unit(setting.dimension);
        row.unit = unit == "dimensionless" ? std::string{} : unit;
        row.values = numbers_of(setting);
        for (const run_layer::SettingValue& value : setting.values)
        {
            row.letters.push_back(axis_name(value.axis));
        }
        row.step = setting.dimension == run_layer::dimension::length
                       ? std::max(run.reach * 0.004, 1e-300)
                       : step_for(row.values);
        if (!same_texts(setting, first[i]))
        {
            row.start = short_texts(first[i]) + (row.unit.empty() ? "" : " " + row.unit) +
                        " at the start";
        }
        const RowEdit edit = numbers_row(row, index++, actions);
        if (edit.part)
        {
            std::vector<double> wanted = row.values;
            wanted[*edit.part] = edit.value;
            actions.ask_edit({{malloy::scene::SetSetting{row.id, setting.name, std::move(wanted)}},
                              "setting " + setting.name});
        }
    }
    return any;
}

// Runs as they were before later changes of them were dropped.
void Interface::copies_card(const RunView& run, Actions& actions)
{
    if (title_row("Kept copies", widgets::group_size))
    {
        card_ = Card::None;
    }
    {
        const widgets::Sized sized(widgets::small_size);
        widgets::wrapped("A change made after going back takes the place of the later ones. The "
                         "run as it was is kept here, until MalloySim closes or another scene is "
                         "opened.",
                         palette::secondary);
    }
    const std::vector<Playback::Copy>& copies = run.run->copies();
    if (copies.empty())
    {
        card_ = Card::None;
        return;
    }
    for (std::size_t i = copies.size(); i-- > 0;)
    {
        const Playback::Copy& copy = copies[i];
        ImGui::PushID(static_cast<int>(i));
        ImGui::Spacing();
        const std::size_t count = copy.edits;
        widgets::text(count == 1 ? std::string{"One change"} : grouped(count) + " changes");
        widgets::small_wrapped("The last is at step " + grouped(copy.changed) + ": " + copy.last);
        if (widgets::button("Go back to it"))
        {
            actions.open_copy = i;
            // Only what was there from the start is the same thing in both: a copy can have
            // given the other numbers to things of its own.
            std::erase_if(hidden_, [&run](Id id) {
                return malloy::scene::find(run.run->scene().start(), id) == nullptr;
            });
            card_ = Card::None;
            form_.clear(); // it may have been started with other settings
            form_errors_.clear();
            form_error_.clear();
        }
        widgets::tip("The run there is now is kept in its place, if you changed something in it");
        ImGui::PopID();
    }
}

// The settings of the whole scene (docs/11, section 4). What a running scene can take is
// changed at once. The rest is a copy, which the run takes when it starts again; the file is
// never written.
void Interface::settings_card(const RunView& run, Actions& actions)
{
    if (title_row("Scene settings", widgets::group_size))
    {
        card_ = Card::None;
    }
    if (live_settings(run, actions))
    {
        widgets::divider();
        ImGui::Spacing();
        widgets::heading("How it starts");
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
    widgets::tip("Starts the run again at step 0. What you changed on the way is changed again "
                 "at the same times, and the file stays as it is.");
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
        if (only_at_the_start(used[i]))
        {
            setting_field(run, used[i], file[i], i);
        }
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
