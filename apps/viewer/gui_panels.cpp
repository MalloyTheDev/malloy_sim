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

// The panels around the 3D view: objects, inspector, scenario, checks, readouts
// and plots (docs/11, sections 6 and 7). They lay out rows that the run layer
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

void Interface::objects(const RunView* run)
{
    if (run == nullptr)
    {
        widgets::heading("Objects");
        widgets::wrapped("No scenario loaded.", palette::secondary);
        return;
    }
    widgets::wrapped("Filter by index", palette::secondary);
    bool entered = false;
    const bool typed = widgets::text_field("##index", "All", index_filter_,
                                           ImGui::GetContentRegionAvail().x, &entered, true);
    reveal_selection_ = reveal_selection_ || typed;

    std::optional<std::size_t> index;
    if (!index_filter_.empty())
    {
        index = parse_index(index_filter_);
        if (!index)
        {
            widgets::wrapped("Type a whole number.", palette::warning);
            return;
        }
    }
    const ObjectRows rows{*run->scenario, index};
    if (rows.size() == 0)
    {
        widgets::wrapped("No object has index " + index_filter_ + ".", palette::warning);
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
        // Narrower tabs, so that four names fit side by side.
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                            ImVec2(px(5.0F), ImGui::GetStyle().FramePadding.y));
        const bool tabs =
            ImGui::BeginTabBar("right tabs", ImGuiTabBarFlags_NoCloseWithMiddleMouseButton);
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
                tab("Objects", [&] { objects(run); });
            }
            if (show_right_)
            {
                tab("Inspector", [&] { inspector(run); });
                tab("Scenario", [&] { scenario_tab(run, actions); });
                tab("Checks", [] {
                    widgets::wrapped("Scenario checks are not evaluated by the viewer. Template "
                                     "checks run in the scenario tests.",
                                     palette::text);
                });
            }
            ImGui::EndTabBar();
        }
        ImGui::PopStyleVar();
    }
    note_focus(Panel::Right);
    ImGui::EndChild();
}

void Interface::inspector(const RunView* run)
{
    if (run == nullptr)
    {
        widgets::wrapped("No scenario loaded.", palette::secondary);
        return;
    }
    if (!selection_)
    {
        widgets::wrapped("Select an object in the view or in the Objects list.", palette::text);
        return;
    }
    const Entity chosen = *selection_;
    widgets::heading(run_layer::name(run->scenario->type, chosen));
    if (run->selected == nullptr || run->selected->empty())
    {
        return; // chosen in this frame: its rows come with the next one
    }
    widgets::text("Values at tick " + std::to_string(run->values_tick), palette::secondary);
    if (widgets::button("Copy values"))
    {
        ImGui::SetClipboardText(
            (run_layer::name(run->scenario->type, chosen) + ", tick " +
             std::to_string(run->values_tick) + '\n' + run_layer::copy_text(*run->selected))
                .c_str());
    }
    if (chosen.kind == EntityKind::Spring)
    {
        // The two ends, each a way to that node.
        const auto& springs = run->scenario->spring_network3d.springs();
        if (chosen.index < springs.size())
        {
            widgets::text("Go to", palette::secondary);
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
    widgets::quantity_rows(*run->selected);
}

void Interface::scenario_tab(const RunView* run, Actions& actions)
{
    if (run == nullptr)
    {
        widgets::wrapped("No scenario loaded.", palette::secondary);
        return;
    }
    const run_layer::Scenario& s = *run->scenario;
    const std::string file = run_layer::file_name(run->path);
    widgets::heading(file);
    if (!run->description.empty())
    {
        widgets::wrapped(run->description, palette::text);
    }
    settings_form(*run, actions);
    widgets::heading("File");
    if (widgets::button("Copy run details"))
    {
        ImGui::SetClipboardText(run_layer::run_details(s, *run->file, file, run->tick).c_str());
    }
    widgets::same_line_if_fits(widgets::button_width("Reload file"));
    if (widgets::button("Reload file"))
    {
        actions.pause = true;
        request(run->path);
    }
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        const std::size_t n = run_layer::count(s, kind);
        if (n > 0)
        {
            widgets::text(std::string{run_layer::plural(s.type, kind)} + ": " +
                          std::to_string(n));
        }
    }
    widgets::text("Seed: " + run_layer::seed_text(s));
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
    widgets::heading("Settings");
    if (form_.empty())
    {
        form_ = run_layer::settings(*run.scenario);
    }
    const std::vector<Setting> used = run_layer::settings(*run.scenario);
    const std::vector<Setting> file = run_layer::settings(*run.file);
    const bool changed = settings_changed(run);
    const bool from_file =
        std::equal(form_.begin(), form_.end(), file.begin(), file.end(), same_texts);
    // As high as the longest of the three, so that typing moves no field.
    constexpr std::array<const char*, 3> standings{
        "These are the values of the file.",
        "This run has other values than the file.",
        "Not applied yet. Apply and restart begins again at tick 0."};
    const float top = ImGui::GetCursorPosY();
    float height = 0.0F;
    for (const char* standing : standings)
    {
        height = std::max(height, ImGui::CalcTextSize(standing, nullptr, false,
                                                      ImGui::GetContentRegionAvail().x)
                                      .y);
    }
    widgets::wrapped(standings[changed ? 2 : from_file ? 0 : 1],
                     changed ? palette::warning : palette::secondary);
    ImGui::SetCursorPosY(top + height + ImGui::GetStyle().ItemSpacing.y);
    if (widgets::button("Apply and restart", changed, widgets::ButtonKind::Primary))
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
    Setting& setting = form_[which];
    const std::string unit = run_layer::unit_label(setting.dimension);
    widgets::note_label(unit == "dimensionless" ? setting.label : setting.label + ", " + unit,
                        setting.note, static_cast<int>(which));
    bool edited = false;
    for (std::size_t i = 0; i < setting.values.size(); ++i)
    {
        run_layer::SettingValue& value = setting.values[i];
        if (value.axis[0] != '\0')
        {
            ImGui::AlignTextToFramePadding();
            widgets::text(value.axis, palette::secondary);
            ImGui::SameLine(px(setting.values.size() > 3 ? 48.0F : 20.0F));
        }
        if (i == 0 && focus_setting_ == which)
        {
            focus_setting_.reset();
            widgets::focus_next_item();
        }
        // Beside the field, where it moves nothing: what this value replaces, or
        // what the file says instead.
        const std::string& now = used.values[i].text;
        const std::string& loaded = file.values[i].text;
        const bool pending = value.text != now;
        const float note_width =
            ImGui::CalcTextSize("In this run: ").x + ImGui::GetStyle().ItemSpacing.x;
        const float width = ImGui::GetContentRegionAvail().x;
        const bool beside = width >= note_width + px(80.0F);
        const std::string id = "##" + setting.label + ' ' + value.axis;
        edited = widgets::text_field(id.c_str(), "", value.text,
                                     beside ? width - note_width : width) ||
                 edited;
        if (pending || now != loaded)
        {
            const char* const which_value = pending ? "In this run:" : "In the file:";
            const std::string old = short_text(setting.kind, pending ? now : loaded);
            const Rgb& ink = pending ? palette::warning : palette::secondary;
            if (beside)
            {
                widgets::beside_field(which_value, old, ink);
            }
            else // a narrow panel
            {
                widgets::wrapped(std::string{which_value} + ' ' + old, ink);
            }
        }
    }
    if (edited)
    {
        // What was said about the value before says nothing about this one.
        std::erase_if(form_errors_, [which](const auto& e) { return e.setting == which; });
    }
    // Below its fields, so that correcting one does not move it.
    for (const run_layer::SettingError& error : form_errors_)
    {
        if (error.setting == which)
        {
            widgets::wrapped("Error: " + error.message, palette::error);
        }
    }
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
        if (ImGui::BeginTabBar("bottom tabs"))
        {
            const auto tab = [this, run](const char* name, void (Interface::*contents)(
                                                               const RunView&)) {
                if (ImGui::BeginTabItem(name))
                {
                    if (layout_.bottom_open)
                    {
                        if (ImGui::BeginChild(name, ImVec2(0.0F, 0.0F),
                                              ImGuiChildFlags_NavFlattened))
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
            tab("Plots", &Interface::plots);
            // One control under two names, so it keeps the focus when it is used;
            // none in a window too low to open the panel in.
            if (layout_.bottom_can_open &&
                ImGui::TabItemButton(layout_.bottom_open ? "Collapse###fold" : "Expand###fold",
                                     ImGuiTabItemFlags_Trailing))
            {
                open_bottom_ = !layout_.bottom_open;
            }
            ImGui::EndTabBar();
        }
    }
    note_focus(Panel::Bottom);
    ImGui::EndChild();
}

void Interface::readouts(const RunView& run)
{
    if (run.readouts == nullptr)
    {
        return;
    }
    ImGui::AlignTextToFramePadding();
    widgets::text("Values at tick " + std::to_string(run.values_tick), palette::secondary);
    widgets::same_line_if_fits(widgets::button_width("Copy values"));
    if (widgets::button("Copy values"))
    {
        std::string copied = "Tick " + std::to_string(run.values_tick) + '\n' +
                             run_layer::copy_text(*run.readouts);
        if (run.walls != nullptr)
        {
            copied += run_layer::copy_text(*run.walls);
        }
        ImGui::SetClipboardText(copied.c_str());
    }
    widgets::quantity_grid("readout grid", *run.readouts);
    if (run.walls != nullptr && !run.walls->empty())
    {
        widgets::heading("Impulse from each wall since the start");
        widgets::quantity_grid("wall grid", *run.walls);
    }
}

void Interface::plots(const RunView& run)
{
    if (run.history == nullptr || run.history->channels().empty())
    {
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

    ImGui::AlignTextToFramePadding();
    widgets::text("Quantity", palette::secondary);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(std::min(px(380.0F), ImGui::GetContentRegionAvail().x));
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
    const std::vector<double>& values = shown->values;
    const std::string unit = run_layer::unit_label(shown->dimension);
    const auto value_text = [&](std::size_t i) {
        return std::isfinite(values[i])
                   ? run_layer::format_number(values[i]) + (unit == "dimensionless" ? "" : ' ' + unit)
                   : std::string{"no value"};
    };
    const std::string latest = "Latest: " + value_text(values.size() - 1) + " at tick " +
                               std::to_string(run.history->ticks().back());
    widgets::same_line_if_fits(ImGui::CalcTextSize(latest.c_str()).x);
    ImGui::AlignTextToFramePadding();
    widgets::text(latest, palette::secondary);

    // The plot takes what is left, and no less than it needs to be read.
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const ImVec2 size(std::max(room.x, px(160.0F)), std::max(room.y, px(84.0F)));
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("plot", size, ImGuiButtonFlags_EnableNav);
    const bool hovered = ImGui::IsItemHovered();
    const bool focused = widgets::focused_item_owns(
        {ImGuiKey_LeftArrow, ImGuiKey_RightArrow, ImGuiKey_Home, ImGuiKey_End});
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float line = ImGui::GetTextLineHeight();
    const AxisRange across = axis_range(times);
    const AxisRange up = axis_range(values);
    const std::string up_label = shown->label + " (" + unit + ")";
    const std::string time_label =
        "Time (" + run_layer::unit_label(run_layer::dimension::time) + ")";

    const ImU32 quiet = widgets::color(palette::secondary);
    const ImU32 edge = widgets::color(palette::edge);
    const float top = corner.y + line + px(4.0F);
    const float bottom = corner.y + size.y - line - px(4.0F);
    const std::vector<double> up_marks =
        axis_marks(up, std::clamp(static_cast<int>((bottom - top) / (line * 1.6F)), 2, 8));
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
    list.AddText(ImVec2(corner.x, corner.y), quiet, up_label.c_str());
    for (const double m : up_marks)
    {
        const std::string number = run_layer::format_number(m);
        const float y = y_of(m);
        list.AddLine(ImVec2(left, y), ImVec2(right, y), widgets::color(palette::pressed));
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
        list.AddLine(ImVec2(x, top), ImVec2(x, bottom), widgets::color(palette::pressed));
        const float width = ImGui::CalcTextSize(number.c_str()).x;
        const float at = std::max(x - width * 0.5F, left);
        if (at + width + px(12.0F) <= name_at)
        {
            list.AddText(ImVec2(at, bottom + px(3.0F)), quiet, number.c_str());
        }
    }
    list.AddRect(ImVec2(left, top), ImVec2(right, bottom), edge);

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
        const std::string words = "Tick " + std::to_string(ticks[*told]) + ", time " +
                                  run_layer::format_number(times[*told]) + ": " +
                                  value_text(*told);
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
