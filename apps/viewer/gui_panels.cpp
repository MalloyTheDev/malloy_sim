#include "gui.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <utility>

#include <imgui.h>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "gui_widgets.hpp"
#include "palette.hpp"
#include "plot.hpp"

// The panels around the 3D view: objects, inspector, scenario, readouts and plot
// (docs/11, sections 6 and 7). They lay out rows that the run layer
// made; no number is computed here.
namespace viewer
{
namespace run_layer = malloy::scenario;
using run_layer::Entity;
using run_layer::EntityKind;
using run_layer::Setting;
using widgets::px;

namespace
{
constexpr std::size_t short_list = 12; // objects that are all in sight

constexpr ImGuiChildFlags region_flags =
    ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_NavFlattened;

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

// A button that ends at the right edge of the panel, on the line that begins at
// `top`, a screen position.
bool button_at_end(const char* label, float top)
{
    const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    widgets::place(right - widgets::button_width(label), top);
    return widgets::button(label);
}

std::optional<std::size_t> parse_index(const std::string& text)
{
    std::size_t value = 0;
    const auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (ec != std::errc{} || end != text.data() + text.size())
    {
        return std::nullopt;
    }
    return value;
}

// The object list as rows: a heading and then the objects of each kind the
// scenario has, or only the ones with one index.
class ObjectRows
{
public:
    ObjectRows(const run_layer::Scenario& scenario, const std::optional<std::size_t>& index)
        : scenario_{scenario}, index_{index}
    {
        for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
        {
            const std::size_t all = run_layer::count(scenario, kind);
            const std::size_t shown = index ? (*index < all ? 1U : 0U) : all;
            if (shown > 0)
            {
                groups_.push_back(Group{kind, all, shown, size_});
                size_ += shown + 1;
            }
        }
    }

    std::size_t size() const { return size_; }

    std::optional<Entity> entity(std::size_t row) const
    {
        const Group& g = group_of(row);
        if (row == g.first)
        {
            return std::nullopt;
        }
        return Entity{g.kind, index_.value_or(row - g.first - 1)};
    }

    std::optional<std::size_t> row_of(const Entity& e) const
    {
        for (const Group& g : groups_)
        {
            if (g.kind == e.kind && e.index < g.all && (!index_ || *index_ == e.index))
            {
                return g.first + 1 + (index_ ? 0 : e.index);
            }
        }
        return std::nullopt;
    }

    widgets::ListItem item(std::size_t row) const
    {
        const std::optional<Entity> e = entity(row);
        if (!e)
        {
            const Group& g = group_of(row);
            const std::string noun = run_layer::plural(scenario_.type, g.kind);
            return {noun + " (" + std::to_string(g.all) + ")", {}, true};
        }
        return {run_layer::name(scenario_.type, *e), run_layer::summary(scenario_, *e), false};
    }

private:
    struct Group
    {
        EntityKind kind;
        std::size_t all;
        std::size_t shown;
        std::size_t first; // its heading's row
    };

    const Group& group_of(std::size_t row) const
    {
        auto g = groups_.end() - 1;
        while (g != groups_.begin() && row < g->first)
        {
            --g;
        }
        return *g;
    }

    const run_layer::Scenario& scenario_;
    std::optional<std::size_t> index_;
    std::vector<Group> groups_;
    std::size_t size_{0};
};
} // namespace

void Interface::objects(const RunView* run, bool named)
{
    if (named) // its tab says it otherwise
    {
        widgets::heading("Objects");
    }
    if (run == nullptr)
    {
        widgets::wrapped("No scenario loaded.", palette::secondary);
        return;
    }
    std::size_t all = 0;
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        all += run_layer::count(*run->scenario, kind);
    }
    bool entered = false;
    if (all > short_list)
    {
        const bool typed = widgets::text_field("##index", "Find by number", index_filter_,
                                               ImGui::GetContentRegionAvail().x, &entered, true);
        reveal_selection_ = reveal_selection_ || typed;
    }

    std::optional<std::size_t> index;
    if (!index_filter_.empty())
    {
        index = parse_index(index_filter_);
        if (!index)
        {
            widgets::wrapped("Warning: type a whole number.", palette::warning);
            return;
        }
    }
    const ObjectRows rows{*run->scenario, index};
    if (rows.size() == 0)
    {
        widgets::wrapped("Warning: no object has the number " + index_filter_ + ".", palette::warning);
        return;
    }
    if (entered && index)
    {
        selection_ = rows.entity(1); // the first under the first heading
    }
    widgets::ListState state{reveal_selection_};
    const widgets::ListResult picked = widgets::list_box(
        "##objects", ImVec2(0.0F, 0.0F), rows.size(),
        selection_ ? rows.row_of(*selection_) : std::nullopt,
        [&rows](std::size_t row) { return rows.item(row); }, state);
    reveal_selection_ = false;
    if (picked.chosen)
    {
        selection_ = rows.entity(*picked.chosen);
        // The list has just put the row on show; no second scroll is needed
        // unless an arrow key moved past the edge, which it handles itself.
    }
}

void Interface::right_panel(const RunView* run, Actions& actions)
{
    const Rect& r = layout_.right;
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    if (ImGui::BeginChild("Right panel", ImVec2(r.w, r.h), region_flags))
    {
        focus_requested(Panel::Right);
        // Narrower tabs in a narrow panel, so that their names fit side by side.
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                            ImVec2(px(r.w < px(320.0F) ? 4.0F : 10.0F),
                                   ImGui::GetStyle().FramePadding.y));
        const bool tabs =
            ImGui::BeginTabBar("right tabs", ImGuiTabBarFlags_NoCloseWithMiddleMouseButton |
                                                 ImGuiTabBarFlags_FittingPolicyShrink);
        if (tabs)
        {
            // Each tab scrolls on its own, under tabs that stay put.
            const auto tab = [](const char* name, auto&& contents) {
                if (ImGui::BeginTabItem(name))
                {
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(px(10.0F), px(8.0F)));
                    if (ImGui::BeginChild(name, ImVec2(0.0F, 0.0F),
                                          ImGuiChildFlags_NavFlattened))
                    {
                        contents();
                    }
                    ImGui::EndChild();
                    ImGui::PopStyleVar();
                    ImGui::EndTabItem();
                }
            };
            if (layout_.objects_in_right)
            {
                tab("Objects", [&] { objects(run, false); });
            }
            if (show_right_)
            {
                tab("Inspector", [&] { inspector(run, actions); });
                tab("Scenario", [&] { scenario_tab(run, actions); });
            }
            ImGui::EndTabBar();
        }
        ImGui::PopStyleVar();
    }
    note_focus(Panel::Right);
    ImGui::EndChild();
}

void Interface::inspector(const RunView* run, Actions& actions)
{
    if (run == nullptr)
    {
        widgets::wrapped("No scenario loaded. Press Scenarios to choose one.",
                         palette::secondary);
        return;
    }
    if (!selection_)
    {
        widgets::wrapped("Click an object in the view, or choose one in the Objects list, to see "
                         "its numbers.",
                         palette::text);
        return;
    }
    const Entity chosen = *selection_;
    const std::string name = run_layer::name(run->scenario->type, chosen);
    const float top = ImGui::GetCursorScreenPos().y;
    const float left = ImGui::GetCursorScreenPos().x;
    widgets::place(left, top + px(4.0F));
    widgets::title(name);
    if (run->selected == nullptr || run->selected->empty())
    {
        return; // chosen in this frame: its rows come with the next one
    }
    widgets::place(left, top);
    if (button_at_end("Copy##inspector", top))
    {
        ImGui::SetClipboardText((name + ", step " + std::to_string(run->values_tick) + '\n' +
                                 run_layer::copy_text(*run->selected))
                                    .c_str());
    }
    widgets::tip("Copy these numbers in full");

    // Which step they are from, and the camera on this object.
    const float second = ImGui::GetCursorScreenPos().y;
    widgets::place(left, second + px(9.0F));
    widgets::small("at step " + std::to_string(run->values_tick));
    if (chosen.kind == EntityKind::Body)
    {
        const float right = left + ImGui::GetContentRegionAvail().x;
        const float box = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x +
                          ImGui::CalcTextSize("Follow").x;
        widgets::place(right - box, second);
        bool following = run->following;
        if (widgets::checkbox("Follow", following))
        {
            actions.toggle_follow = true;
        }
        widgets::tip("Keep the camera on this object while it moves");
    }
    if (chosen.kind == EntityKind::Spring)
    {
        // The two ends, each a way to that node.
        const auto& springs = run->scenario->spring_network3d.springs();
        if (chosen.index < springs.size())
        {
            ImGui::AlignTextToFramePadding();
            widgets::small("Go to");
            for (const std::size_t end : {springs[chosen.index].a, springs[chosen.index].b})
            {
                const Entity node{EntityKind::Body, end};
                const std::string label = run_layer::name(run->scenario->type, node);
                widgets::same_line_if_fits(widgets::button_width(label.c_str()));
                if (widgets::button(label.c_str()))
                {
                    select(node);
                }
            }
        }
    }
    widgets::divider();
    widgets::quantity_rows(*run->selected);
}

void Interface::scenario_tab(const RunView* run, Actions& actions)
{
    if (run == nullptr)
    {
        widgets::wrapped("No scenario loaded. Press Scenarios to choose one.",
                         palette::secondary);
        return;
    }
    const run_layer::Scenario& s = *run->scenario;
    const std::string file = run_layer::file_name(run->path);
    widgets::title(run_layer::title(file));
    widgets::small(file);
    if (!run->description.empty())
    {
        widgets::wrapped(run->description, palette::text);
    }
    widgets::group_gap();
    settings_form(*run, actions);
    widgets::group_gap();
    widgets::title("File");
    if (widgets::button("Copy run details"))
    {
        ImGui::SetClipboardText(run_layer::run_details(s, *run->file, file, run->tick).c_str());
    }
    widgets::tip("What it takes to get to this state again");
    widgets::same_line_if_fits(widgets::button_width("Reload file"));
    if (widgets::button("Reload file"))
    {
        actions.pause = true;
        request(run->path);
    }
    std::string holds;
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        const std::size_t n = run_layer::count(s, kind);
        if (n > 0)
        {
            holds += (holds.empty() ? "" : ", ") + std::string{run_layer::plural(s.type, kind)} +
                     ": " + std::to_string(n);
        }
    }
    widgets::note_label(holds, {}, 0);
}

bool Interface::settings_changed(const RunView& run) const
{
    if (form_.empty())
    {
        return false;
    }
    const std::vector<Setting> used = run_layer::settings(*run.scenario);
    return !std::equal(form_.begin(), form_.end(), used.begin(), used.end(), same_texts);
}

// Changing the settings of the whole scenario (docs/11, section 4). The form is
// a copy; the run keeps its own settings until Apply and restart, and the file
// is never written.
void Interface::settings_form(const RunView& run, Actions& actions)
{
    form_drawn_ = true;
    widgets::title("Settings");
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
    // One line whatever it says, so that typing moves no field.
    widgets::wrapped(changed > 1    ? std::to_string(changed) + " changes, not applied"
                     : changed == 1 ? std::string{"1 change, not applied"}
                     : from_file    ? std::string{"As in the file"}
                                    : std::string{"Changed from the file"},
                     changed > 0 ? palette::warning : palette::secondary);
    if (widgets::button("Apply and restart", changed > 0, widgets::ButtonKind::Primary))
    {
        apply_settings(run, actions);
    }
    widgets::same_line_if_fits(widgets::button_width("Revert to file"));
    if (widgets::button("Revert to file", !from_file))
    {
        form_ = file;
        form_errors_.clear();
        form_error_.clear();
    }
    widgets::note_label("Apply starts the run again at step 0. The file is not changed.", {}, 0);
    if (!form_error_.empty())
    {
        widgets::wrapped("Error: not applied. " + form_error_ + '.', palette::error);
    }
    // The toolkit keeps the text of the field being edited by its name. Each
    // scenario has fields of its own, so that it is not put into the next one.
    ImGui::PushID(runs_);
    for (std::size_t i = 0; i < form_.size() && i < used.size() && i < file.size(); ++i)
    {
        setting_field(used[i], file[i], i);
    }
    ImGui::PopID();
}

void Interface::setting_field(const Setting& used, const Setting& file, std::size_t which)
{
    const Setting& setting = form_[which];
    const auto refused = [&] {
        return std::any_of(form_errors_.begin(), form_errors_.end(),
                           [which](const auto& e) { return e.setting == which; });
    };
    // The label, and the unit at the other end of its line when it fits there.
    const std::string unit = run_layer::unit_label(setting.dimension);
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
    const float line = px(widgets::small_size);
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
            widgets::place(x, y + (line - px(widgets::small_size)) * 0.5F);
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

void Interface::bottom_panel(const RunView* run)
{
    const Rect& r = layout_.bottom;
    ImGui::SetCursorScreenPos(ImVec2(r.x, r.y));
    if (ImGui::BeginChild("Bottom panel", ImVec2(r.w, r.h), region_flags,
                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
    {
        focus_requested(Panel::Bottom);
        if (layout_.bottom_split)
        {
            bottom_halves(run);
        }
        else
        {
            bottom_tabs(run);
        }
    }
    if (!layout_.bottom_open)
    {
        widgets::panel_edge(r, true);
    }
    note_focus(Panel::Bottom);
    ImGui::EndChild();
}

// The numbers on the left and the plot on the right, in a window that has room
// for both.
void Interface::bottom_halves(const RunView* run)
{
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float between = px(25.0F);
    const float left = std::floor((room.x - between) * 0.5F);
    const auto half = [&](const char* id, float x, float width,
                          void (Interface::*contents)(const RunView&)) {
        widgets::place(x, at.y);
        if (ImGui::BeginChild(id, ImVec2(width, room.y), ImGuiChildFlags_NavFlattened,
                              ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
        {
            if (run != nullptr)
            {
                (this->*contents)(*run);
            }
            else if (contents == &Interface::readouts)
            {
                widgets::place(x, at.y + px(8.0F));
                widgets::heading("Readouts");
                widgets::place(x, at.y + px(8.0F) + 2.0F * ImGui::GetTextLineHeight());
                widgets::wrapped("No scenario loaded.", palette::secondary);
            }
            else
            {
                plot_head({});
                widgets::place(x, at.y + px(8.0F) + 2.0F * ImGui::GetTextLineHeight());
                widgets::wrapped("No scenario loaded.", palette::secondary);
            }
        }
        ImGui::EndChild();
    };
    half("Readouts", at.x, left, &Interface::readouts);
    const float middle = at.x + left + between * 0.5F;
    const Rect& r = layout_.bottom;
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(ImVec2(middle - px(0.5F), r.y), ImVec2(middle + px(0.5F), r.y + r.h),
                       widgets::color(palette::line));
    half("Plots", at.x + left + between, room.x - left - between, &Interface::plots);
}

void Interface::bottom_tabs(const RunView* run)
{
    if (!ImGui::BeginTabBar("bottom tabs"))
    {
        return;
    }
    const auto tab = [this, run](const char* name,
                                 void (Interface::*contents)(const RunView&)) {
        if (ImGui::BeginTabItem(name))
        {
            if (layout_.bottom_open)
            {
                if (ImGui::BeginChild(name, ImVec2(0.0F, 0.0F), ImGuiChildFlags_NavFlattened))
                {
                    if (run != nullptr)
                    {
                        (this->*contents)(*run);
                    }
                    else
                    {
                        widgets::wrapped("No scenario loaded.", palette::secondary);
                    }
                }
                ImGui::EndChild();
            }
            ImGui::EndTabItem();
        }
    };
    tab("Readouts", &Interface::readouts);
    tab("Plot", &Interface::plots);
    if (layout_.bottom_can_open) // not in a window too low to open the panel in
    {
        hold_fold_focus();
        if (ImGui::TabItemButton(layout_.bottom_open ? "Collapse###fold" : "Expand###fold",
                                 ImGuiTabItemFlags_Trailing))
        {
            fold(!layout_.bottom_open);
        }
    }
    ImGui::EndTabBar();
}

// The first line over the plot: its name, the choice of what it shows, which is
// handed the width there is for it, and the control that folds the panel away.
// The tabs of a narrower window have a name and a control of their own.
void Interface::plot_head(const std::function<void(float)>& choice)
{
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float end = at.x + ImGui::GetContentRegionAvail().x;
    float taken = 0.0F;
    if (layout_.bottom_split)
    {
        widgets::place(at.x, at.y + px(8.0F));
        widgets::heading("Plot");
        ImGui::SameLine(0.0F, px(12.0F));
        widgets::place(ImGui::GetCursorScreenPos().x, at.y);
        taken = widgets::button_width("Collapse") + px(12.0F);
    }
    if (choice)
    {
        choice(end - taken - ImGui::GetCursorScreenPos().x);
    }
    if (layout_.bottom_split)
    {
        widgets::place(at.x, at.y);
        hold_fold_focus();
        if (button_at_end("Collapse###fold", at.y))
        {
            fold(false);
        }
        widgets::tip("Hide the readouts and the plot");
    }
}

// The control that folds the panel away stands elsewhere when it is folded.
// Used with the keyboard it takes the focus along, so it can be used again.
void Interface::fold(bool open)
{
    open_bottom_ = open;
    focus_fold_ = ImGui::GetIO().NavVisible ? 2 : 0; // tabs are not there in their first frame
}

void Interface::hold_fold_focus()
{
    if (focus_fold_ > 0 && open_bottom_ == layout_.bottom_open && --focus_fold_ == 0)
    {
        widgets::focus_next_item();
    }
}

void Interface::readouts(const RunView& run)
{
    if (run.readouts == nullptr)
    {
        return;
    }
    const ImVec2 at = ImGui::GetCursorScreenPos();
    if (layout_.bottom_split) // a tab says it otherwise
    {
        widgets::place(at.x, at.y + px(8.0F));
        widgets::heading("Readouts");
        ImGui::SameLine(0.0F, px(12.0F));
    }
    widgets::place(ImGui::GetCursorScreenPos().x, at.y + px(9.5F));
    widgets::small("at step " + std::to_string(run.values_tick));
    widgets::place(at.x, at.y);
    if (button_at_end("Copy##readouts", at.y))
    {
        std::string copied =
            "Step " + std::to_string(run.values_tick) + '\n' + run_layer::copy_text(*run.readouts);
        if (run.walls != nullptr)
        {
            copied += run_layer::copy_text(*run.walls);
        }
        ImGui::SetClipboardText(copied.c_str());
    }
    widgets::tip("Copy these numbers in full");
    if (ImGui::BeginChild("readout rows", ImVec2(0.0F, 0.0F), ImGuiChildFlags_NavFlattened))
    {
        widgets::readout_rows(*run.readouts, run.changes != nullptr
                                                 ? std::span<const std::string>{*run.changes}
                                                 : std::span<const std::string>{});
        if (run.walls != nullptr && !run.walls->empty())
        {
            widgets::group_gap();
            widgets::heading("Impulse from each wall since the start");
            ImGui::PushID("walls");
            widgets::readout_rows(*run.walls, {});
            ImGui::PopID();
        }
    }
    ImGui::EndChild();
}

void Interface::plots(const RunView& run)
{
    if (run.history == nullptr || run.history->channels().empty())
    {
        plot_head({});
        widgets::wrapped("Nothing has been recorded yet.", palette::secondary);
        return;
    }
    const std::vector<run_layer::History::Channel>& channels = run.history->channels();
    const std::vector<double>& times = run.history->times();
    auto shown = std::find_if(channels.begin(), channels.end(),
                              [this](const auto& c) { return c.label == plotted_; });
    if (shown == channels.end())
    {
        shown = channels.begin(); // the energy, or what the last scenario showed
    }

    plot_head([&](float width) {
        ImGui::SetNextItemWidth(std::max(std::min(px(380.0F), width), px(80.0F)));
        if (ImGui::BeginCombo("##quantity", shown->label.c_str(), ImGuiComboFlags_HeightLarge))
        {
            for (const auto& c : channels)
            {
                if (ImGui::Selectable(c.label.c_str(), c.label == shown->label))
                {
                    plotted_ = c.label;
                }
            }
            ImGui::EndCombo();
        }
    });
    const std::vector<double>& values = shown->values;
    const std::string unit = run_layer::unit_label(shown->dimension);
    const auto value_text = [&](std::size_t i) {
        return std::isfinite(values[i])
                   ? run_layer::format_number(values[i]) + (unit == "dimensionless" ? "" : ' ' + unit)
                   : std::string{"no value"};
    };
    // The unit over its axis, and the newest value at the other end.
    const widgets::Sized sized(widgets::small_size);
    const ImVec2 above = ImGui::GetCursorScreenPos();
    const float end = above.x + ImGui::GetContentRegionAvail().x;
    const std::string latest = "Latest: " + value_text(values.size() - 1) + " at step " +
                               std::to_string(run.history->ticks().back());
    const float latest_width = ImGui::CalcTextSize(latest.c_str()).x;
    if (unit != "dimensionless" &&
        ImGui::CalcTextSize(unit.c_str()).x + px(16.0F) + latest_width <= end - above.x)
    {
        widgets::text(unit, palette::secondary);
    }
    widgets::place(std::max(end - latest_width, above.x), above.y);
    widgets::text(latest, palette::secondary);

    // The plot takes what is left, and no less than it needs to be read.
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(room.x, px(160.0F)), std::max(room.y, px(70.0F)));
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("plot", size, ImGuiButtonFlags_EnableNav);
    const bool hovered = ImGui::IsItemHovered();
    const bool focused = widgets::focused_item_owns(
        {ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_Home, ImGuiKey_End});
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float line = ImGui::GetTextLineHeight();
    const AxisRange across = axis_range(times);
    const AxisRange up = axis_range(values);
    const std::string time_label =
        "Time (" + run_layer::unit_label(run_layer::dimension::time) + ")";

    const ImU32 quiet = widgets::color(palette::secondary);
    const ImU32 edge = widgets::color(palette::edge);
    const float top = corner.y + px(2.0F);
    const float bottom = corner.y + size.y - line - px(4.0F);
    // Two marks at least where five would fit close together (plot.hpp).
    const float tall = bottom - top;
    const std::vector<double> up_marks = axis_marks(
        up, tall >= 5.0F * line ? std::clamp(static_cast<int>(tall / (line * 2.0F)), 5, 8) : 2);
    float gutter = px(20.0F);
    for (const double m : up_marks)
    {
        gutter = std::max(gutter, ImGui::CalcTextSize(run_layer::format_number(m).c_str()).x);
    }
    const float left = corner.x + gutter + px(8.0F);
    const float right = corner.x + size.x - px(12.0F);
    if (right <= left || bottom <= top)
    {
        return;
    }
    const auto x_of = [&](double t) {
        return left + static_cast<float>(across.fraction(t)) * (right - left);
    };
    const auto y_of = [&](double v) {
        return bottom - static_cast<float>(up.fraction(v)) * (bottom - top);
    };
    for (const double m : up_marks)
    {
        const std::string number = run_layer::format_number(m);
        const float y = y_of(m);
        list.AddLine(ImVec2(left, y), ImVec2(right, y), widgets::color(palette::line));
        list.AddText(ImVec2(left - px(6.0F) - ImGui::CalcTextSize(number.c_str()).x,
                            y - line * 0.5F),
                     quiet, number.c_str());
    }
    // The name of the axis ends the line of its numbers, which make way for it.
    const float name_at = right - ImGui::CalcTextSize(time_label.c_str()).x;
    list.AddText(ImVec2(name_at, bottom + px(3.0F)), quiet, time_label.c_str());
    for (const double m :
         axis_marks(across, std::clamp(static_cast<int>((right - left) / px(110.0F)), 2, 12)))
    {
        const std::string number = run_layer::format_number(m);
        const float x = x_of(m);
        list.AddLine(ImVec2(x, top), ImVec2(x, bottom), widgets::color(palette::line));
        const float width = ImGui::CalcTextSize(number.c_str()).x;
        const float from = std::max(x - width * 0.5F, left);
        if (from + width + px(12.0F) <= name_at)
        {
            list.AddText(ImVec2(from, bottom + px(3.0F)), quiet, number.c_str());
        }
    }
    list.AddRect(ImVec2(left, top), ImVec2(right, bottom), widgets::color(palette::line));

    const ImU32 ink = widgets::color(palette::focus);
    std::vector<ImVec2> points;
    for (const Piece& piece : line_pieces(values))
    {
        points.clear();
        for (std::size_t i = piece.first; i < piece.last; ++i)
        {
            points.emplace_back(x_of(times[i]), y_of(values[i]));
        }
        if (points.size() == 1)
        {
            list.AddCircleFilled(points[0], px(2.5F), ink);
            continue;
        }
        list.AddPolyline(points.data(), static_cast<int>(points.size()), ink,
                         ImDrawFlags_None, px(1.5F));
    }

    if (std::isfinite(values.back())) // where the run is now
    {
        list.AddCircleFilled(ImVec2(x_of(times.back()), y_of(values.back())), px(4.0F), ink);
    }

    // One sample in words: the nearest to the pointer, or the one the arrow
    // keys are on, which is the latest until one of them is pressed.
    const std::vector<std::uint64_t>& ticks = run.history->ticks();
    const ImVec2 mouse = ImGui::GetMousePos();
    std::optional<std::size_t> told;
    const auto pressed = [focused](ImGuiKey key) { return focused && ImGui::IsKeyPressed(key); };
    const bool back = pressed(ImGuiKey_LeftArrow);
    const bool on = pressed(ImGuiKey_RightArrow);
    const bool first = pressed(ImGuiKey_Home);
    const bool last = pressed(ImGuiKey_End);
    const bool moved = back || on || first || last;
    if (moved)
    {
        ImGui::SetNavCursorVisible(true); // a click gives the focus without showing it
    }
    const bool by_keys = moved || (focused && ImGui::GetIO().NavVisible);
    if (by_keys)
    {
        // Kept as a tick and not as a place, which thinning moves.
        const auto found = plot_tick_ ? std::lower_bound(ticks.begin(), ticks.end(), *plot_tick_)
                                      : ticks.end();
        const std::size_t newest = ticks.size() - 1;
        std::size_t i =
            found == ticks.end() ? newest : static_cast<std::size_t>(found - ticks.begin());
        if (back && i > 0)
        {
            --i;
        }
        if (on && i < newest)
        {
            ++i;
        }
        if (first)
        {
            i = 0;
        }
        if (last)
        {
            i = newest;
        }
        plot_tick_ = i == newest ? std::nullopt : std::optional<std::uint64_t>{ticks[i]};
        told = i;
    }
    else if (hovered && mouse.x >= left && mouse.x <= right)
    {
        const double t =
            across.low + (across.high - across.low) * ((mouse.x - left) / (right - left));
        told = nearest_sample(times, t);
    }
    if (told)
    {
        const float x = x_of(times[*told]);
        list.AddLine(ImVec2(x, top), ImVec2(x, bottom), edge);
        const std::string words = "Step " + std::to_string(ticks[*told]) + ", time " +
                                  run_layer::format_number(times[*told]) + ": " +
                                  value_text(*told);
        const widgets::Sized readable(widgets::text_size);
        if (by_keys)
        {
            // Beside the sample, and inside the window however far right it is.
            const float width =
                ImGui::CalcTextSize(words.c_str()).x + 2.0F * ImGui::GetStyle().WindowPadding.x;
            const float most = ImGui::GetIO().DisplaySize.x - width;
            ImGui::SetNextWindowPos(
                ImVec2(std::max(std::min(x + px(8.0F), most), 0.0F), top), ImGuiCond_Always);
        }
        ImGui::SetTooltip("%s", words.c_str());
    }
}
} // namespace viewer
