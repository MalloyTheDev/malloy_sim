#include "gui_widgets.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

// What Dear ImGui keeps internal and this needs: giving the keys of a focused
// item to that item, moving the focus across panels, and the rectangle of the
// item that has it. Written against the pinned version (ADR 0017).
#include <imgui_internal.h>

#include "palette.hpp"

namespace viewer::widgets
{
namespace
{
constexpr float text_size = 16.0F;
constexpr float row_height = 26.0F;

float current_scale = 1.0F;

int grow_string(ImGuiInputTextCallbackData* data)
{
    if (data->EventFlag == ImGuiInputTextFlags_CallbackResize)
    {
        auto& value = *static_cast<std::string*>(data->UserData);
        value.resize(static_cast<std::size_t>(data->BufTextLen));
        data->Buf = value.data();
    }
    return 0;
}

const char* begin_of(std::string_view s)
{
    return s.data();
}

const char* end_of(std::string_view s)
{
    return s.data() + s.size();
}

float width_of(std::string_view s)
{
    return ImGui::CalcTextSize(begin_of(s), end_of(s)).x;
}

std::string with_unit(const std::string& number, const std::string& unit)
{
    return unit == "dimensionless" ? number : number + ' ' + unit;
}

void quantity_row(const malloy::scenario::Quantity& q, int index)
{
    const std::string unit = malloy::scenario::unit_label(q.dimension);
    if (!q.has_value())
    {
        note_label(q.label, q.note, index);
        ImGui::Indent(px(12.0F));
        wrapped(q.text, palette::text);
        ImGui::Unindent(px(12.0F));
        return;
    }
    note_label(q.label, q.note, index);
    ImGui::Indent(px(12.0F));
    for (const malloy::scenario::Component& c : q.components)
    {
        const std::string number = malloy::scenario::format_number(c.value);
        std::string line = *c.axis != '\0' ? std::string{c.axis} + "  " : std::string{};
        line += with_unit(number, unit);
        wrapped(line, std::isfinite(c.value) ? palette::text : palette::warning);
    }
    ImGui::Unindent(px(12.0F));
}
} // namespace

void set_style(float scale)
{
    current_scale = std::isfinite(scale) && scale > 0.0F ? scale : 1.0F;
    ImGuiStyle style;
    style.FontSizeBase = text_size;
    style.DisabledAlpha = 1.0F; // a disabled control keeps its contrast
    style.WindowPadding = ImVec2(10.0F, 8.0F);
    style.FramePadding = ImVec2(10.0F, 8.0F); // with the text, 32 high
    style.ItemSpacing = ImVec2(8.0F, 6.0F);
    style.ItemInnerSpacing = ImVec2(8.0F, 4.0F);
    style.CellPadding = ImVec2(6.0F, 3.0F);
    style.ScrollbarSize = 16.0F;
    style.GrabMinSize = 24.0F;
    style.FrameBorderSize = 1.0F;
    style.ChildBorderSize = 1.0F;
    style.PopupBorderSize = 1.0F;
    style.WindowBorderSize = 0.0F;
    style.WindowRounding = 0.0F;
    style.ChildRounding = 0.0F;
    style.FrameRounding = 4.0F;
    style.TabRounding = 4.0F;
    style.TabBorderSize = 1.0F;
    style.TabBarOverlineSize = 3.0F;
    style.ScaleAllSizes(current_scale);
    style.FontScaleDpi = current_scale;

    const auto set = [&style](ImGuiCol slot, const Rgb& c) {
        style.Colors[slot] = color_vector(c);
    };
    const ImVec4 clear(0.0F, 0.0F, 0.0F, 0.0F);
    set(ImGuiCol_Text, palette::text);
    set(ImGuiCol_TextDisabled, palette::disabled);
    set(ImGuiCol_WindowBg, palette::panel);
    set(ImGuiCol_ChildBg, palette::panel);
    set(ImGuiCol_PopupBg, palette::panel);
    set(ImGuiCol_Border, palette::edge);
    style.Colors[ImGuiCol_BorderShadow] = clear;
    set(ImGuiCol_FrameBg, palette::control);
    set(ImGuiCol_FrameBgHovered, palette::hovered);
    set(ImGuiCol_FrameBgActive, palette::pressed);
    set(ImGuiCol_ScrollbarBg, palette::panel);
    set(ImGuiCol_ScrollbarGrab, palette::edge);
    set(ImGuiCol_ScrollbarGrabHovered, palette::secondary);
    set(ImGuiCol_ScrollbarGrabActive, palette::text);
    set(ImGuiCol_CheckMark, palette::text);
    set(ImGuiCol_Button, palette::control);
    set(ImGuiCol_ButtonHovered, palette::hovered);
    set(ImGuiCol_ButtonActive, palette::pressed);
    set(ImGuiCol_Header, palette::selected);
    set(ImGuiCol_HeaderHovered, palette::hovered);
    set(ImGuiCol_HeaderActive, palette::pressed);
    set(ImGuiCol_Separator, palette::edge);
    set(ImGuiCol_InputTextCursor, palette::text);
    set(ImGuiCol_TabHovered, palette::hovered);
    set(ImGuiCol_Tab, palette::control);
    set(ImGuiCol_TabSelected, palette::selected);
    set(ImGuiCol_TabSelectedOverline, palette::focus);
    set(ImGuiCol_TabDimmed, palette::control);
    set(ImGuiCol_TabDimmedSelected, palette::selected);
    set(ImGuiCol_TabDimmedSelectedOverline, palette::focus);
    set(ImGuiCol_TableBorderStrong, palette::edge);
    set(ImGuiCol_TableBorderLight, palette::control);
    set(ImGuiCol_TextSelectedBg, palette::primary);
    style.Colors[ImGuiCol_NavCursor] = clear; // draw_focus_mark() draws it
    style.Colors[ImGuiCol_ModalWindowDimBg] = ImVec4(0.0F, 0.0F, 0.0F, 0.55F);
    ImGui::GetStyle() = style;
}

float px(float logical)
{
    return logical * current_scale;
}

ImVec4 color_vector(const Rgb& c)
{
    return ImVec4(static_cast<float>(c.r) / 255.0F, static_cast<float>(c.g) / 255.0F,
                  static_cast<float>(c.b) / 255.0F, 1.0F);
}

ImU32 color(const Rgb& c, float alpha)
{
    ImVec4 v = color_vector(c);
    v.w = alpha;
    return ImGui::ColorConvertFloat4ToU32(v);
}

void text(std::string_view s)
{
    ImGui::TextUnformatted(begin_of(s), end_of(s));
}

void text(std::string_view s, const Rgb& c)
{
    ImGui::PushStyleColor(ImGuiCol_Text, color_vector(c));
    text(s);
    ImGui::PopStyleColor();
}

void wrapped(std::string_view s, const Rgb& c)
{
    ImGui::PushTextWrapPos(0.0F);
    text(s, c);
    ImGui::PopTextWrapPos();
}

void draw_bold(ImDrawList& list, const ImVec2& at, ImU32 c, std::string_view s)
{
    list.AddText(at, c, begin_of(s), end_of(s));
    list.AddText(ImVec2(at.x + px(0.7F), at.y), c, begin_of(s), end_of(s));
}

void heading(std::string_view s)
{
    const ImVec2 at = ImGui::GetCursorScreenPos();
    draw_bold(*ImGui::GetWindowDrawList(), at, color(palette::text), s);
    ImGui::Dummy(ImVec2(width_of(s) + px(1.0F), ImGui::GetTextLineHeight()));
}

bool button(const char* label, bool enabled, ButtonKind kind)
{
    const bool primary = kind == ButtonKind::Primary && enabled;
    if (primary)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, color_vector(palette::primary_text));
        ImGui::PushStyleColor(ImGuiCol_Button, color_vector(palette::primary));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color_vector(palette::primary_hovered));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, color_vector(palette::primary_pressed));
    }
    if (!enabled)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, color_vector(palette::disabled));
        ImGui::PushStyleColor(ImGuiCol_Button, color_vector(palette::panel));
    }
    ImGui::BeginDisabled(!enabled);
    const bool clicked = ImGui::Button(label);
    ImGui::EndDisabled();
    ImGui::PopStyleColor(primary ? 4 : (enabled ? 0 : 2));
    return clicked;
}

float button_width(const char* label)
{
    return ImGui::CalcTextSize(label, nullptr, true).x + 2.0F * ImGui::GetStyle().FramePadding.x;
}

bool checkbox(const char* label, bool& value)
{
    return ImGui::Checkbox(label, &value);
}

bool text_field(const char* id, const char* hint, std::string& value, float width,
                bool* submitted, bool digits_only)
{
    ImGui::SetNextItemWidth(width);
    ImGui::PushStyleColor(ImGuiCol_TextDisabled, color_vector(palette::secondary)); // the hint
    ImGuiInputTextFlags flags = ImGuiInputTextFlags_CallbackResize;
    flags |= digits_only ? ImGuiInputTextFlags_CharsDecimal : ImGuiInputTextFlags_None;
    const std::string before = value;
    const bool entered = ImGui::InputTextWithHint(
        id, hint, value.data(), value.capacity() + 1,
        flags | (submitted != nullptr ? ImGuiInputTextFlags_EnterReturnsTrue
                                      : ImGuiInputTextFlags_None),
        grow_string, &value);
    ImGui::PopStyleColor();
    if (submitted != nullptr)
    {
        *submitted = entered;
    }
    return value != before;
}

void beside_field(std::string_view label, std::string_view value, const Rgb& c)
{
    ImGui::SameLine();
    // From the top of the field, where a text beside it would start lower to
    // stand on the same line as the text in it.
    ImGui::GetCurrentWindow()->DC.CurrLineTextBaseOffset = 0.0F;
    ImGui::BeginGroup();
    text(label, palette::secondary);
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y);
    wrapped(value, c);
    ImGui::EndGroup();
}

bool same_line_if_fits(float width)
{
    const float next = ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x;
    const float limit = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    if (next + width > limit)
    {
        return false;
    }
    ImGui::SameLine();
    return true;
}

void focus_next_item()
{
    // The item that has the focus now may come later in the frame, in another
    // flattened panel. It would then take the toolkit back to its own panel and
    // drop the request, so it lets go of the focus first.
    ImGui::GetCurrentContext()->NavId = 0;
    ImGui::SetKeyboardFocusHere();
    ImGui::SetNavCursorVisible(true);
}

bool focused_item_owns(std::initializer_list<ImGuiKey> keys)
{
    if (!ImGui::IsItemFocused())
    {
        return false;
    }
    for (const ImGuiKey key : keys)
    {
        ImGui::SetKeyOwner(key, ImGui::GetItemID());
    }
    return true;
}

ListResult list_box(const char* id, const ImVec2& size, std::size_t rows,
                    std::optional<std::size_t> current,
                    const std::function<ListItem(std::size_t)>& row_at, ListState& state)
{
    ListResult result;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0F, 0.0F));
    const bool visible = ImGui::BeginChild(
        id, size, ImGuiChildFlags_Borders | ImGuiChildFlags_NavFlattened);
    ImGui::PopStyleVar();
    if (!visible || rows == 0)
    {
        ImGui::EndChild();
        return result;
    }
    const float row = px(row_height);
    const ImVec2 inside = ImGui::GetContentRegionAvail();
    const float shown_height = ImGui::GetWindowHeight();
    const float all = row * static_cast<float>(rows);

    // The item the keyboard sees is the visible part of the list, however long
    // the list is; the rows are drawn into it.
    const float scroll = ImGui::GetScrollY();
    ImGui::SetCursorPosY(scroll);
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    const float height = std::max(std::min(shown_height, all - scroll), 1.0F);
    ImGui::InvisibleButton("rows", ImVec2(std::max(inside.x, 1.0F), height),
                           ImGuiButtonFlags_EnableNav);
    const bool hovered = ImGui::IsItemHovered();
    const bool focused = focused_item_owns({ImGuiKey_UpArrow, ImGuiKey_DownArrow, ImGuiKey_Home,
                                            ImGuiKey_End, ImGuiKey_PageUp, ImGuiKey_PageDown,
                                            ImGuiKey_Enter, ImGuiKey_KeypadEnter});
    ImGui::SetCursorPosY(all);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));

    const auto row_under = [&](float y) {
        return static_cast<std::size_t>(std::clamp(
            std::floor((y - corner.y + scroll) / row), 0.0F, static_cast<float>(rows - 1)));
    };
    std::optional<std::size_t> under;
    if (hovered && ImGui::GetMousePos().y < corner.y + height)
    {
        under = row_under(ImGui::GetMousePos().y);
        if (row_at(*under).heading)
        {
            under.reset();
        }
        else if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        {
            result.chosen = under;
            result.activated = ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left);
        }
    }
    if (focused)
    {
        // The nearest row that is not a heading, from `start` in direction
        // `step`; the current one when there is none.
        const auto settle = [&](std::ptrdiff_t start, std::ptrdiff_t step) {
            const auto last = static_cast<std::ptrdiff_t>(rows) - 1;
            std::ptrdiff_t r = std::clamp(start, std::ptrdiff_t{0}, last);
            while (r >= 0 && r <= last && row_at(static_cast<std::size_t>(r)).heading)
            {
                r += step;
            }
            if (r >= 0 && r <= last)
            {
                result.chosen = static_cast<std::size_t>(r);
                state.reveal = true;
            }
        };
        const auto here = static_cast<std::ptrdiff_t>(current.value_or(0));
        const auto page =
            std::max(static_cast<std::ptrdiff_t>(shown_height / row) - 1, std::ptrdiff_t{1});
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow))
        {
            settle(current ? here + 1 : 0, 1);
        }
        else if (ImGui::IsKeyPressed(ImGuiKey_UpArrow))
        {
            settle(here - 1, -1);
        }
        else if (ImGui::IsKeyPressed(ImGuiKey_PageDown))
        {
            settle(here + page, here + page >= static_cast<std::ptrdiff_t>(rows) ? -1 : 1);
        }
        else if (ImGui::IsKeyPressed(ImGuiKey_PageUp))
        {
            settle(here - page, here - page <= 0 ? 1 : -1);
        }
        else if (ImGui::IsKeyPressed(ImGuiKey_Home))
        {
            settle(0, 1);
        }
        else if (ImGui::IsKeyPressed(ImGuiKey_End))
        {
            settle(static_cast<std::ptrdiff_t>(rows) - 1, -1);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
            ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false))
        {
            result.activated = true;
        }
    }

    const std::optional<std::size_t> marked = result.chosen ? result.chosen : current;
    if (state.reveal && marked)
    {
        const float top = row * static_cast<float>(*marked);
        if (top < scroll)
        {
            ImGui::SetScrollY(top);
        }
        else if (top + row > scroll + shown_height)
        {
            ImGui::SetScrollY(top + row - shown_height);
        }
        state.reveal = false;
    }

    ImDrawList& list = *ImGui::GetWindowDrawList();
    const auto first = static_cast<std::size_t>(std::max(scroll / row, 0.0F));
    const float baseline = (row - ImGui::GetTextLineHeight()) * 0.5F;
    for (std::size_t r = first; r < rows; ++r)
    {
        const float y = corner.y + row * static_cast<float>(r) - scroll;
        if (y >= corner.y + shown_height)
        {
            break;
        }
        const ListItem item = row_at(r);
        const ImVec2 from(corner.x, y);
        const ImVec2 to(corner.x + inside.x, y + row);
        const bool is_marked = marked && *marked == r;
        if (is_marked || (under && *under == r))
        {
            list.AddRectFilled(from, to,
                               color(is_marked ? palette::selected : palette::hovered));
        }
        float x = corner.x + px(8.0F);
        if (item.heading)
        {
            list.AddText(ImVec2(x, y + baseline), color(palette::secondary),
                         begin_of(item.text), end_of(item.text));
            continue;
        }
        if (is_marked)
        {
            list.AddText(ImVec2(x, y + baseline), color(palette::text), ">");
        }
        x += px(16.0F);
        if (is_marked)
        {
            draw_bold(list, ImVec2(x, y + baseline), color(palette::text), item.text);
        }
        else
        {
            list.AddText(ImVec2(x, y + baseline), color(palette::text), begin_of(item.text),
                         end_of(item.text));
        }
        x += width_of(item.text) + px(12.0F);
        list.AddText(ImVec2(x, y + baseline), color(palette::secondary), begin_of(item.detail),
                     end_of(item.detail));
    }
    ImGui::EndChild();
    return result;
}

void note_label(const std::string& label, const std::string& note, int index)
{
    if (note.empty())
    {
        wrapped(label, palette::secondary);
        return;
    }
    const float width = ImGui::GetContentRegionAvail().x;
    const std::string shown = label + " (?)";
    const ImVec2 size =
        ImGui::CalcTextSize(begin_of(shown), end_of(shown), false, std::max(width, 1.0F));
    const ImVec2 at = ImGui::GetCursorScreenPos();
    ImGui::PushID(index);
    ImGui::PushItemFlag(ImGuiItemFlags_NoTabStop, true);
    ImGui::InvisibleButton("note", ImVec2(std::max(size.x, 1.0F), std::max(size.y, 1.0F)),
                           ImGuiButtonFlags_EnableNav);
    ImGui::PopItemFlag();
    ImGui::PopID();
    const bool asked =
        ImGui::IsItemHovered() || (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible);
    ImGui::SetCursorScreenPos(at); // the words go over their own item
    wrapped(shown, palette::secondary);
    if (asked && ImGui::BeginTooltip())
    {
        ImGui::PushTextWrapPos(px(360.0F));
        text(note);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

void quantity_rows(std::span<const malloy::scenario::Quantity> rows)
{
    int index = 0;
    for (const malloy::scenario::Quantity& q : rows)
    {
        quantity_row(q, index++);
    }
}

void quantity_grid(const char* id, std::span<const malloy::scenario::Quantity> rows)
{
    if (rows.empty())
    {
        return;
    }
    const float width = ImGui::GetContentRegionAvail().x;
    const int fit = std::max(static_cast<int>(width / px(250.0F)), 1);
    const int columns = std::min({fit, static_cast<int>(rows.size()), 8});
    if (!ImGui::BeginTable(id, columns, ImGuiTableFlags_BordersInnerV))
    {
        return;
    }
    int index = 0;
    for (const malloy::scenario::Quantity& q : rows)
    {
        ImGui::TableNextColumn();
        quantity_row(q, index++);
    }
    ImGui::EndTable();
}

void draw_focus_mark()
{
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    if (!g.IO.NavVisible || g.NavId == 0 || g.NavWindow == nullptr)
    {
        return;
    }
    ImGuiWindow* window = g.NavWindow;
    ImRect rect = ImGui::WindowRectRelToAbs(window, window->NavRectRel[g.NavLayer]);
    rect.ClipWith(window->InnerRect);
    if (rect.IsInverted())
    {
        return;
    }
    // Just outside the item where there is room, and never cut off by the edge
    // of its panel.
    rect.Expand(px(2.0F));
    ImRect panel = window->OuterRectClipped;
    panel.Expand(-px(1.0F));
    rect.ClipWith(panel);
    ImDrawList* list = ImGui::GetForegroundDrawList();
    list->AddRect(rect.Min, rect.Max, color(palette::focus), px(4.0F), ImDrawFlags_None,
                  px(2.0F));
}
} // namespace viewer::widgets
