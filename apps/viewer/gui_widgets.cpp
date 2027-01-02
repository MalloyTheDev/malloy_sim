#include "gui_widgets.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <system_error>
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
constexpr float column_gap = 8.0F; // between the parts of a vector
constexpr float after_letter = 5.0F;
constexpr const char* note_mark = " (?)";
constexpr const char* longest_number = "-1.00000e-10";

float current_scale = 1.0F;

// A button that the keyboard is on and that cannot be used now; see button().
ImGuiID resting = 0;
ImGuiID reading = 0; // the name of a row of numbers that had the focus last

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

// A label without the part that only tells it from another.
std::string_view words_of(std::string_view label)
{
    return label.substr(0, label.find("##"));
}

float width_of(std::string_view s)
{
    return ImGui::CalcTextSize(begin_of(s), end_of(s)).x;
}

constexpr float icon_room = 24.0F; // the square of an icon and the space to the words

// A number that starts at `x`, where its minus sign has a place of its own, so
// that the digits stay where they are when the sign comes and goes.
void signed_number(const std::string& number, float x, float y, const Rgb& ink)
{
    const float sign = number.starts_with('-') ? 0.0F : width_of("-");
    place(x + sign, y);
    text(number, ink);
}

// What one part of a vector needs, by the longest number there can be, so that
// nothing moves while the numbers change.
float part_width(float size)
{
    return text_width("X", small_size) + px(after_letter) + text_width("-1.000e-10", size);
}

// How many parts go side by side: all three of a vector, two of a quaternion,
// and in a panel too narrow for that one under the other.
int part_columns(std::size_t parts, float width, float size)
{
    const int most = parts == 4 ? 2 : 3;
    const auto n = static_cast<float>(most);
    return n * part_width(size) + (n - 1.0F) * px(column_gap) <= width ? most : 1;
}

// The parts of a vector, each in a column of its own, after its letter. More
// digits than fit are in the words under the pointer.
void components(const malloy::scenario::Quantity& q, float left, float width, int columns,
                float size)
{
    const float gap = px(column_gap);
    const float cell = (width - gap * static_cast<float>(columns - 1)) /
                       static_cast<float>(columns);
    const float top = ImGui::GetCursorScreenPos().y;
    const float line = line_height(size) + px(2.0F);
    for (std::size_t i = 0; i < q.components.size(); ++i)
    {
        const malloy::scenario::Component& c = q.components[i];
        const auto column = static_cast<float>(i % static_cast<std::size_t>(columns));
        const auto row = static_cast<float>(i / static_cast<std::size_t>(columns));
        const float x = left + column * (cell + gap);
        const float y = top + row * line;
        ImGui::SetCursorScreenPos(ImVec2(x, y + px(size - small_size)));
        small(c.axis);
        const Sized sized(size);
        const std::string number = malloy::scenario::format_number(c.value, 4);
        signed_number(number, x + text_width("X", small_size) + px(after_letter), y,
                      std::isfinite(c.value) ? palette::text : palette::warning);
        tip(malloy::scenario::format_number(c.value).c_str());
    }
}

} // namespace

void set_style(float scale)
{
    current_scale = std::isfinite(scale) && scale > 0.0F ? scale : 1.0F;
    ImGuiStyle style;
    style.FontSizeBase = text_size * line_part;
    style.DisabledAlpha = 1.0F; // a disabled control keeps its contrast
    style.WindowPadding = ImVec2(14.0F, 14.0F);
    style.FramePadding = ImVec2(10.0F, 7.0F); // with the text, 32 high
    style.ItemSpacing = ImVec2(8.0F, 6.0F);
    style.ItemInnerSpacing = ImVec2(8.0F, 4.0F);
    style.CellPadding = ImVec2(6.0F, 3.0F);
    style.ScrollbarSize = 10.0F;
    style.ScrollbarRounding = 5.0F;
    style.PopupRounding = 8.0F;
    style.GrabMinSize = 24.0F;
    style.FrameBorderSize = 1.0F;
    style.ChildBorderSize = 1.0F;
    style.PopupBorderSize = 1.0F;
    style.WindowBorderSize = 0.0F;
    style.WindowRounding = 0.0F;
    style.ChildRounding = 0.0F;
    style.FrameRounding = 6.0F;
    style.TabRounding = 6.0F;
    style.TabBorderSize = 0.0F;
    style.TabBarBorderSize = 1.0F;
    style.HoverStationaryDelay = 0.1F;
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
    set(ImGuiCol_Border, palette::edge); // what can be used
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
    set(ImGuiCol_Separator, palette::line);
    set(ImGuiCol_InputTextCursor, palette::text);
    set(ImGuiCol_TabHovered, palette::hovered);
    set(ImGuiCol_Tab, palette::panel);
    set(ImGuiCol_TabSelected, palette::selected);
    set(ImGuiCol_TabSelectedOverline, palette::focus);
    set(ImGuiCol_TabDimmed, palette::panel);
    set(ImGuiCol_TabDimmedSelected, palette::selected);
    set(ImGuiCol_TabDimmedSelectedOverline, palette::focus);
    set(ImGuiCol_TableBorderStrong, palette::line);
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

float line_height(float size)
{
    return std::round(px(size * line_part));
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

void small_wrapped(std::string_view s, const Rgb& c)
{
    const Sized sized(small_size);
    wrapped(s, c);
}

std::string named(const std::string& name, const std::string& id)
{
    std::string label;
    for (const char c : name)
    {
        if (c == '#' && !label.empty() && label.back() == '#')
        {
            label += ' ';
        }
        label += c;
    }
    // One at the end would make three of them, which mean something else.
    return label + (!label.empty() && label.back() == '#' ? " ##" : "##") + id;
}

float text_width(std::string_view s, float size, Weight weight)
{
    const Sized sized(size, weight);
    return width_of(s);
}

void small(std::string_view s, const Rgb& c)
{
    const Sized sized(small_size);
    text(s, c);
}

void heading(std::string_view s)
{
    const Sized sized(group_size, Weight::SemiBold);
    text(s);
}

void title(std::string_view s)
{
    const Sized sized(title_size, Weight::SemiBold);
    wrapped(s, palette::text);
}

std::string elided(const std::string& s, float width, float size, Weight weight)
{
    const Sized sized(size, weight);
    if (width_of(s) <= width)
    {
        return s;
    }
    const float dots = width_of("...");
    const char* end = nullptr;
    ImGui::GetFont()->CalcTextSizeA(ImGui::GetFontSize(), std::max(width - dots, 0.0F), 0.0F,
                                    s.data(), s.data() + s.size(), &end);
    return s.substr(0, static_cast<std::size_t>(end - s.data())) + "...";
}

void group_gap()
{
    ImGui::Dummy(ImVec2(0.0F, px(16.0F) - 2.0F * ImGui::GetStyle().ItemSpacing.y));
}

void divider()
{
    ImGui::Separator();
}

void world_text(ImDrawList& list, const ImVec2& at, std::string_view s, const Rgb& c, float size,
                Weight weight)
{
    const Sized sized(size, weight);
    const ImVec2 where(std::round(at.x), std::round(at.y));
    const float edge = std::max(std::round(px(1.0F)), 1.0F);
    for (const ImVec2& by : {ImVec2(-edge, 0.0F), ImVec2(edge, 0.0F), ImVec2(0.0F, -edge),
                             ImVec2(0.0F, edge), ImVec2(-edge, -edge), ImVec2(edge, edge),
                             ImVec2(-edge, edge), ImVec2(edge, -edge)})
    {
        list.AddText(ImVec2(where.x + by.x, where.y + by.y), color(palette::outline_dark, 0.7F),
                     begin_of(s), end_of(s));
    }
    list.AddText(where, color(c), begin_of(s), end_of(s));
    ImGui::LogRenderedText(&where, begin_of(s), end_of(s)); // for whoever reads the screen
}

void words_at(float x, float middle, std::string_view s, float size, const Rgb& c, Weight weight)
{
    const Sized sized(size, weight);
    place(x, std::round(middle - ImGui::GetTextLineHeight() * 0.5F));
    text(s, c);
}

void tip(const char* words)
{
    tip(words, std::nullopt);
}

void show_tip(const char* words, const std::optional<ImVec2>& at)
{
    if (at)
    {
        ImGui::SetNextWindowPos(*at);
    }
    if (ImGui::BeginTooltip())
    {
        ImGui::PushTextWrapPos(std::min(px(420.0F), ImGui::GetIO().DisplaySize.x - px(40.0F)));
        ImGui::TextUnformatted(words);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

void tip(const char* words, const std::optional<ImVec2>& over)
{
    if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip))
    {
        return;
    }
    const float screen = ImGui::GetIO().DisplaySize.x;
    const float room = std::min(px(420.0F), screen - px(40.0F));
    if (over)
    {
        const float half = std::min(text_width(words, text_size), room) * 0.5F + px(12.0F);
        ImGui::SetNextWindowPos(
            ImVec2(std::clamp(over->x, half, std::max(screen - half, half)), over->y),
            ImGuiCond_Always, ImVec2(0.5F, 1.0F));
    }
    show_tip(words);
}

void place(float x, float y)
{
    ImGui::SetCursorScreenPos(ImVec2(x, y));
}

Flow::Flow(float height, float gap)
    : left_{ImGui::GetCursorScreenPos().x},
      right_{left_ + ImGui::GetContentRegionAvail().x},
      x_{left_},
      y_{ImGui::GetCursorScreenPos().y},
      height_{height},
      gap_{gap}
{
}

void Flow::next(float width, float height)
{
    const float before = x_ > left_ ? gap_ + extra_ : 0.0F;
    extra_ = 0.0F;
    // Half a pixel of rounding is no reason to begin a row.
    if (x_ > left_ && x_ + before + width > right_ + 0.5F)
    {
        new_row();
        x_ = left_;
    }
    else
    {
        x_ += before;
    }
    const float down = height > 0.0F ? (height_ - height) * 0.5F : 0.0F;
    ImGui::SetCursorScreenPos(ImVec2(x_, y_ + down));
    x_ += width;
}

void Flow::skip(float width)
{
    extra_ += width;
}

void Flow::words(std::string_view s, float size, const Rgb& c, float width)
{
    next(width > 0.0F ? width : text_width(s, size));
    const float line = y_ + (height_ - ImGui::GetTextLineHeight()) * 0.5F +
                       ImGui::GetFontBaked()->Ascent;
    const Sized sized(size);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    place(at.x, line - ImGui::GetFontBaked()->Ascent);
    text(s, c);
}

void Flow::paragraph(std::string_view s, float size, const Rgb& c)
{
    if (x_ > left_)
    {
        new_row();
    }
    place(x_, y_);
    const Sized sized(size);
    wrapped(s, c);
    y_ = ImGui::GetItemRectMax().y - height_; // the next row begins under it
    x_ = right_;
}

float Flow::room() const
{
    return right_ - x_ - (x_ > left_ ? gap_ + extra_ : 0.0F);
}

void Flow::new_row()
{
    x_ = left_;
    y_ += height_ + gap_;
}

bool button(const char* label, bool enabled, ButtonKind kind, Icon icon, float width)
{
    const Sized sized(text_size, Weight::Medium);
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
        ImGui::PushStyleColor(ImGuiCol_Border, color_vector(palette::line));
    }
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float wide = width > 0.0F ? width : button_width(label, icon);
    const float words = ImGui::CalcTextSize(label, nullptr, true).x;
    const float room = icon == Icon::None ? 0.0F : px(icon_room);
    if (icon != Icon::None)
    {
        // The words make way for the icon, and both stand in the middle.
        const float free = wide - words - 2.0F * style.FramePadding.x;
        ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign,
                            ImVec2(free > 0.0F ? 0.5F + 0.5F * room / free : 0.5F, 0.5F));
    }
    // The toolkit loses its way when the item with the focus is disabled, and the
    // Tab key goes nowhere. So that one button stays in the order of the keys and
    // does nothing when it is used.
    const ImGuiID id = ImGui::GetID(label);
    const bool kept = !enabled && ImGui::GetCurrentContext()->NavId == id;
    if (kept)
    {
        resting = id;
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color_vector(palette::panel));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, color_vector(palette::panel));
    }
    else if (resting == id)
    {
        resting = 0;
    }
    ImGui::BeginDisabled(!enabled && !kept);
    const bool clicked = ImGui::Button(label, ImVec2(wide, 0.0F)) && enabled;
    ImGui::EndDisabled();
    if (kept)
    {
        ImGui::PopStyleColor(2);
    }
    if (icon != Icon::None)
    {
        ImGui::PopStyleVar();
        const float mark = px(17.0F);
        draw_icon(*ImGui::GetWindowDrawList(), icon,
                  ImVec2(at.x + (wide - words - room) * 0.5F,
                         at.y + (ImGui::GetItemRectSize().y - mark) * 0.5F),
                  mark,
                  color(!enabled ? palette::disabled
                        : primary ? palette::primary_text
                                  : palette::text));
    }
    ImGui::PopStyleColor(primary ? 4 : (enabled ? 0 : 3));
    return clicked;
}

bool focus_rests()
{
    const ImGuiID with_focus = ImGui::GetCurrentContext()->NavId;
    return with_focus != 0 && (with_focus == resting || with_focus == reading);
}

float button_width(const char* label, Icon icon)
{
    const Sized sized(text_size, Weight::Medium);
    return ImGui::CalcTextSize(label, nullptr, true).x +
           2.0F * ImGui::GetStyle().FramePadding.x +
           (icon == Icon::None ? 0.0F : px(icon_room));
}

namespace
{
// An item that the keyboard reaches, of a size of its own, for a control that is drawn
// here. One that cannot be used keeps the focus it has, as button() does.
struct Pressed
{
    bool clicked{false};
    bool lit{false}; // under the pointer, or held
    ImVec2 from{};
    ImVec2 to{};
};
Pressed press_area(const char* label, const ImVec2& size, bool enabled)
{
    const ImGuiID id = ImGui::GetID(label);
    const bool kept = !enabled && ImGui::GetCurrentContext()->NavId == id;
    if (kept)
    {
        resting = id;
    }
    else if (resting == id)
    {
        resting = 0;
    }
    ImGui::BeginDisabled(!enabled && !kept);
    Pressed p;
    p.clicked = ImGui::InvisibleButton(label, size, ImGuiButtonFlags_EnableNav) && enabled;
    ImGui::EndDisabled();
    p.lit = enabled && (ImGui::IsItemHovered() || ImGui::IsItemActive());
    p.from = ImGui::GetItemRectMin();
    p.to = ImGui::GetItemRectMax();
    return p;
}
} // namespace

bool icon_button(const IconButton& b)
{
    const float side = px(b.size);
    const Pressed p = press_area(b.name, ImVec2(side, side), b.enabled);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const ImVec2 middle((p.from.x + p.to.x) * 0.5F, (p.from.y + p.to.y) * 0.5F);
    if (b.round)
    {
        const float r = side * 0.475F;
        list.AddCircleFilled(middle, r, color(p.lit ? palette::hovered : palette::control));
        list.AddCircle(middle, r, color(b.enabled ? palette::edge : palette::line), 0, px(1.25F));
    }
    else if (b.on || p.lit)
    {
        list.AddRectFilled(p.from, p.to, color(b.on ? palette::selected : palette::hovered),
                           px(6.0F));
        if (b.on)
        {
            list.AddRect(p.from, p.to, color(palette::focus), px(6.0F), ImDrawFlags_None,
                         px(1.25F));
        }
    }
    const float mark = px(b.size >= bar_button ? 20.0F : 17.0F) * (b.round ? 0.9F : 1.0F);
    draw_icon(list, b.icon, ImVec2(middle.x - mark * 0.5F, middle.y - mark * 0.5F), mark,
              color(b.enabled ? palette::text : palette::disabled));
    std::string words{words_of(b.name)};
    if (b.key != nullptr)
    {
        words += std::string{" ("} + b.key + ")";
    }
    if (b.more != nullptr)
    {
        words += std::string{". "} + b.more;
    }
    // Also where the keyboard is, since the button has no word of its own. It stands
    // beside the button, so that it covers neither that nor the pointer. For the pointer
    // it goes once what the button opens is there, which has the same words as its title.
    if ((ImGui::IsItemFocused() && ImGui::GetIO().NavVisible) ||
        (!b.on && ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip)))
    {
        const ImVec2 screen = ImGui::GetIO().DisplaySize;
        const float half = text_width(words, text_size) * 0.5F + px(20.0F);
        const bool below = middle.y < screen.y * 0.5F;
        ImGui::SetNextWindowPos(
            ImVec2(std::clamp(middle.x, half, std::max(screen.x - half, half)),
                   below ? p.to.y + px(10.0F) : p.from.y - px(10.0F)),
            ImGuiCond_Always, ImVec2(0.5F, below ? 0.0F : 1.0F));
        if (ImGui::BeginTooltip())
        {
            text(words);
            ImGui::EndTooltip();
        }
    }
    return p.clicked;
}

bool toggle(const char* label, bool& value, const char* note)
{
    const float width = ImGui::GetContentRegionAvail().x;
    const float high = px(28.0F);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const Pressed p = press_area(label, ImVec2(std::max(width, 1.0F), high), true);
    if (note != nullptr)
    {
        tip(note);
    }
    if (p.clicked)
    {
        value = !value;
    }
    // For the toolkit's log, as its own checkbox does.
    ImGui::LogRenderedText(&at, value ? "[x]" : "[ ]");
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const ImVec2 size(px(36.0F), px(20.0F));
    const ImVec2 from(p.to.x - size.x, at.y + (high - size.y) * 0.5F);
    const ImVec2 to(from.x + size.x, from.y + size.y);
    const float r = size.y * 0.5F;
    list.AddRectFilled(from, to,
                       color(value   ? p.lit ? palette::primary_hovered : palette::primary
                             : p.lit ? palette::hovered
                                     : palette::control),
                       r);
    list.AddRect(from, to, color(value ? palette::primary_text : palette::edge), r,
                 ImDrawFlags_None, px(1.25F));
    list.AddCircleFilled(ImVec2(value ? to.x - r : from.x + r, from.y + r), r - px(3.5F),
                         color(value ? palette::primary_text : palette::secondary));
    const std::string_view shown = words_of(label);
    const ImVec2 words(at.x, at.y + (high - line_height(text_size)) * 0.5F);
    list.AddText(words, color(palette::text), begin_of(shown), end_of(shown));
    ImGui::LogRenderedText(&words, begin_of(shown), end_of(shown));
    return p.clicked;
}

bool choice(const char* label, bool chosen, float width)
{
    ImGui::PushStyleColor(ImGuiCol_Button,
                          color_vector(chosen ? palette::selected : palette::control));
    ImGui::PushStyleColor(ImGuiCol_Border, color_vector(chosen ? palette::focus : palette::edge));
    const bool pressed = button(label, true, ButtonKind::Plain, Icon::None, width);
    ImGui::PopStyleColor(2);
    return pressed;
}

namespace
{
// Words that are a part of the item just made, and no item of their own.
void words_on_item(float x, float middle, std::string_view s, float size, const Rgb& c,
                   Weight weight = Weight::Regular)
{
    const Sized sized(size, weight);
    const ImVec2 at(x, std::round(middle - ImGui::GetTextLineHeight() * 0.5F));
    ImGui::GetWindowDrawList()->AddText(at, color(c), begin_of(s), end_of(s));
    ImGui::LogRenderedText(&at, begin_of(s), end_of(s));
}
} // namespace

float chip_width(const char* label)
{
    return std::round(text_width(label, text_size, Weight::Medium) + px(26.0F));
}

bool chip(const char* label, bool chosen)
{
    const float gap = px(4.0F);
    const ImVec2 size(chip_width(label) - gap, px(chip_height));
    // The Tab key stops at the chosen one, and the arrow keys go on to the others.
    ImGui::PushItemFlag(ImGuiItemFlags_NoTabStop, !chosen);
    const Pressed p = press_area(label, size, true);
    ImGui::PopItemFlag();
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float round = size.y * 0.5F;
    if (chosen || p.lit)
    {
        list.AddRectFilled(p.from, p.to, color(chosen ? palette::selected : palette::hovered),
                           round);
    }
    if (chosen)
    {
        list.AddRect(p.from, p.to, color(palette::focus), round, ImDrawFlags_None, px(1.25F));
    }
    words_on_item(p.from.x + (size.x - text_width(label, text_size, Weight::Medium)) * 0.5F,
             p.from.y + size.y * 0.5F, label, text_size,
             chosen ? palette::text : palette::secondary, Weight::Medium);
    return p.clicked;
}

bool tile(const Tile& t)
{
    const float wide = px(t.width);
    const float side = px(t.side);
    const float line = line_height(small_size);
    const ImVec2 size(wide, px(6.0F) + side + px(4.0F) + 2.0F * line);
    const Pressed p = press_area(t.name, size, true);
    tip(t.note, ImVec2((p.from.x + p.to.x) * 0.5F, p.from.y - px(6.0F)));
    ImDrawList& list = *ImGui::GetWindowDrawList();
    if (p.lit || t.held)
    {
        list.AddRectFilled(ImVec2(p.from.x + px(2.0F), p.from.y), ImVec2(p.to.x - px(2.0F), p.to.y),
                           color(palette::hovered), px(8.0F));
    }
    const ImVec2 from(p.from.x + (wide - side) * 0.5F, p.from.y + px(6.0F));
    const ImVec2 to(from.x + side, from.y + side);
    if (t.picture != 0)
    {
        list.AddImageRounded(static_cast<ImTextureID>(t.picture), from, to, ImVec2(0.0F, 0.0F),
                             ImVec2(1.0F, 1.0F), IM_COL32_WHITE, px(8.0F));
    }
    else
    {
        list.AddRectFilled(from, to, color(palette::control), px(8.0F));
    }
    list.AddRect(from, to, color(p.lit || t.held ? palette::focus : palette::line), px(8.0F),
                 ImDrawFlags_None, px(1.25F));

    // The name, broken between two words where it is too long for one line.
    const std::string name{words_of(t.name)};
    const float room = wide - px(6.0F);
    std::string first = name;
    std::string second;
    while (text_width(first, small_size) > room && first.find(' ') != std::string::npos)
    {
        const std::size_t space = first.rfind(' ');
        second = first.substr(space + 1) + (second.empty() ? "" : " ") + second;
        first.resize(space);
    }
    float y = to.y + px(4.0F) + line * 0.5F;
    for (const std::string& words : {elided(first, room, small_size), elided(second, room, small_size)})
    {
        if (!words.empty())
        {
            words_on_item(p.from.x + (wide - text_width(words, small_size)) * 0.5F, y, words,
                          small_size,
                          p.lit || t.held ? palette::text : palette::secondary);
        }
        y += line;
    }
    return p.clicked;
}

namespace
{
// A picture, or the place for one that is not there yet.
void picture_at(ImDrawList& list, std::uint64_t picture, const ImVec2& from, const ImVec2& to,
                float round)
{
    if (picture != 0)
    {
        list.AddImageRounded(static_cast<ImTextureID>(picture), from, to, ImVec2(0.0F, 0.0F),
                             ImVec2(1.0F, 1.0F), IM_COL32_WHITE, round);
        return;
    }
    list.AddRectFilled(from, to, color(palette::control), round);
}

// The word on what is not there yet.
void planned_mark(ImDrawList& list, const ImVec2& at)
{
    const float wide = text_width("planned", small_size, Weight::Medium) + px(18.0F);
    const float high = px(26.0F);
    list.AddRectFilled(at, ImVec2(at.x + wide, at.y + high), color(palette::panel), px(5.0F));
    words_on_item(at.x + px(9.0F), at.y + high * 0.5F, "planned", small_size, palette::warning,
                  Weight::Medium);
}
} // namespace

bool world_tile(const WorldTile& t)
{
    const ImVec2 size(t.size.x, t.size.y + px(world_tile_words));
    const Pressed p = press_area(t.name, size, !t.planned);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const ImVec2 to(p.to.x, p.from.y + t.size.y);
    const float round = px(8.0F);
    picture_at(list, t.picture, p.from, to, round);
    if (t.planned)
    {
        const float mark = std::min(px(56.0F), t.size.y * 0.5F);
        draw_icon(list, t.icon,
                  ImVec2((p.from.x + to.x - mark) * 0.5F, (p.from.y + to.y - mark) * 0.5F), mark,
                  color(palette::edge));
        planned_mark(list, ImVec2(p.from.x + px(9.0F), p.from.y + px(9.0F)));
    }
    list.AddRect(p.from, to, color(t.chosen || p.lit ? palette::focus : palette::line), round,
                 ImDrawFlags_None, px(t.chosen ? 2.5F : 1.25F));

    const float icon = px(18.0F);
    const float middle = to.y + px(18.0F);
    draw_icon(list, t.icon, ImVec2(p.from.x + px(4.0F), middle - icon * 0.5F), icon,
              color(t.planned ? palette::disabled : palette::text));
    const float x = p.from.x + px(32.0F);
    const float room = p.to.x - x;
    words_on_item(x, middle, elided(t.name, room, group_size, Weight::SemiBold), group_size,
                  t.planned ? palette::secondary : palette::text, Weight::SemiBold);
    words_on_item(x, middle + px(21.0F), elided(t.note, room, small_size), small_size,
                  palette::secondary);
    return p.clicked;
}

bool scene_row(const SceneRow& row)
{
    const float pad = px(4.0F);
    const ImVec2 picture(px(scene_picture_width), px(scene_picture_height));
    const ImVec2 size(std::max(ImGui::GetContentRegionAvail().x, picture.x + 2.0F * pad),
                      picture.y + 2.0F * pad);
    const Pressed p = press_area(row.name, size, true);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    if (p.lit)
    {
        list.AddRectFilled(p.from, p.to, color(palette::hovered), px(8.0F));
    }
    const ImVec2 from(p.from.x + pad, p.from.y + pad);
    const ImVec2 to(from.x + picture.x, from.y + picture.y);
    picture_at(list, row.picture, from, to, px(6.0F));
    list.AddRect(from, to, color(palette::line), px(6.0F), ImDrawFlags_None, px(1.25F));
    const float x = to.x + px(12.0F);
    const float room = p.to.x - x;
    const float middle = (from.y + to.y) * 0.5F;
    words_on_item(x, middle - px(10.0F), elided(row.name, room, text_size, Weight::SemiBold),
                  text_size, palette::text, Weight::SemiBold);
    words_on_item(x, middle + px(11.0F), elided(row.note, room, small_size), small_size,
                  palette::secondary);
    return p.clicked;
}

float add_button_width() { return std::round(px(54.0F) + text_width("Add", text_size, Weight::SemiBold)); }

bool add_button(bool on, bool enabled, const char* key)
{
    const ImVec2 size(add_button_width(), px(bar_button));
    const Pressed p = press_area("Add", size, enabled);
    const std::string words = std::string{"Add"} + (key != nullptr ? std::string{" ("} + key + ")" : "") +
                              ". Puts a new thing into this scene";
    if (!on)
    {
        tip(words.c_str());
    }
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(p.from, p.to,
                       color(!enabled ? palette::panel
                             : ImGui::IsItemActive() ? palette::primary_pressed
                             : p.lit ? palette::primary_hovered
                                     : palette::primary),
                       px(6.0F));
    if (on || !enabled)
    {
        list.AddRect(p.from, p.to, color(on ? palette::focus : palette::line), px(6.0F),
                     ImDrawFlags_None, px(1.5F));
    }
    const Rgb ink = enabled ? palette::primary_text : palette::disabled;
    const float mark = px(16.0F);
    const float middle = p.from.y + size.y * 0.5F;
    draw_icon(list, Icon::Add, ImVec2(p.from.x + px(14.0F), middle - mark * 0.5F), mark, color(ink));
    words_on_item(p.from.x + px(38.0F), middle, "Add", text_size, ink, Weight::SemiBold);
    return p.clicked;
}

bool menu_row(const char* label, Icon icon, const std::string& right, bool enabled)
{
    const float high = px(32.0F);
    const float width = std::max(ImGui::GetContentRegionAvail().x, 1.0F);
    const Pressed p = press_area(label, ImVec2(width, high), enabled);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    if (p.lit)
    {
        list.AddRectFilled(p.from, p.to, color(palette::hovered), px(6.0F));
    }
    const float mark = px(17.0F);
    draw_icon(list, icon, ImVec2(p.from.x + px(10.0F), p.from.y + (high - mark) * 0.5F), mark,
              color(enabled ? palette::secondary : palette::disabled));
    const ImVec2 words(p.from.x + px(38.0F),
                       p.from.y + (high - line_height(text_size)) * 0.5F);
    // What stands at the right has what the words leave, and at least a third of the row.
    const float room = std::max(p.to.x - px(10.0F) - words.x, 1.0F);
    const std::string_view full = words_of(label);
    const float gap = right.empty() ? 0.0F : px(12.0F);
    const std::string beside =
        elided(right, std::max(room - gap - text_width(std::string{full}, text_size), room / 3.0F),
               small_size);
    const std::string shown =
        elided(std::string{full},
               room - gap - (right.empty() ? 0.0F : text_width(beside, small_size)), text_size);
    list.AddText(words, color(enabled ? palette::text : palette::disabled), begin_of(shown),
                 end_of(shown));
    ImGui::LogRenderedText(&words, begin_of(full), end_of(full));
    if (!right.empty())
    {
        const Sized sized(small_size);
        const ImVec2 end(p.to.x - px(10.0F) - width_of(beside),
                         p.from.y + (high - line_height(small_size)) * 0.5F);
        list.AddText(end, color(palette::secondary), begin_of(beside), end_of(beside));
        ImGui::LogRenderedText(&end, begin_of(right), end_of(right));
    }
    return p.clicked;
}

bool change_row(const char* id, const std::string& words, const std::string& step)
{
    const float width = std::max(ImGui::GetContentRegionAvail().x, 1.0F);
    const float before = px(20.0F);
    const float line = line_height(small_size);
    const float after = text_width(step, tiny_size) + px(14.0F);
    float needed = 0.0F;
    float wrap = std::max(width - before - px(6.0F), px(40.0F));
    {
        const Sized sized(small_size);
        needed = ImGui::CalcTextSize(words.c_str(), nullptr, false, wrap).y;
    }
    const bool beside = text_width(words, small_size) + before + after <= width;
    const float high = beside ? px(28.0F) : needed + line + px(8.0F);
    const Pressed p = press_area(id, ImVec2(width, high), true);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    if (p.lit)
    {
        list.AddRectFilled(p.from, p.to, color(palette::hovered), px(6.0F));
    }
    const float first = p.from.y + (beside ? high * 0.5F : px(4.0F) + line * 0.5F);
    const float size = px(4.0F);
    const float x = p.from.x + px(8.0F); // the color that it has on the timeline
    list.AddQuadFilled(ImVec2(x - size, first), ImVec2(x, first - size), ImVec2(x + size, first),
                       ImVec2(x, first + size), color(palette::warning));
    const Sized sized(small_size);
    const ImVec2 at(p.from.x + before, first - line * 0.5F);
    list.AddText(ImGui::GetFont(), ImGui::GetFontSize(), at, color(palette::text), words.c_str(),
                 nullptr, beside ? 0.0F : wrap);
    ImGui::LogRenderedText(&at, words.c_str());
    words_on_item(beside ? p.to.x - after + px(8.0F) : at.x,
                  beside ? first : p.to.y - px(4.0F) - line * 0.5F, step, tiny_size,
                  palette::secondary);
    return p.clicked;
}

float notice(std::string_view word, std::string_view s, const Rgb& c, float width)
{
    const float pad = px(8.0F);
    const float first = word.empty() ? 0.0F
                                     : text_width(word, small_size, Weight::SemiBold) + px(7.0F);
    const Sized sized(small_size);
    const float room = std::max(width - first - 2.0F * pad, px(60.0F));
    const ImVec2 size = ImGui::CalcTextSize(begin_of(s), end_of(s), false, room);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const ImVec2 to(at.x + first + size.x + 2.0F * pad, at.y + size.y + 2.0F * px(5.0F));
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(at, to, color(palette::panel, palette::panel_cover), px(6.0F));
    list.AddRect(at, to, color(c), px(6.0F), ImDrawFlags_None, px(1.0F));
    if (!word.empty())
    {
        place(at.x + pad, at.y + px(5.0F));
        const Sized bold(small_size, Weight::SemiBold);
        text(word, c);
    }
    place(at.x + pad + first, at.y + px(5.0F));
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + room + 1.0F);
    text(s);
    ImGui::PopTextWrapPos();
    return to.y - at.y;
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

bool form_field(const char* id, std::string& value, float width, FieldState state)
{
    if (state != FieldState::Plain)
    {
        ImGui::PushStyleColor(ImGuiCol_Border,
                              color_vector(state == FieldState::Edited ? palette::warning
                                                                       : palette::error));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, px(2.0F));
    }
    const bool edited = text_field(id, "", value, width);
    if (state != FieldState::Plain)
    {
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
    }
    return edited;
}

CodeEdit code_field(const CodeField& f, std::string& value)
{
    const Sized sized(small_size, Weight::Code);
    const float line = ImGui::GetFontSize();
    const ImVec2 pad = ImGui::GetStyle().FramePadding;
    const auto lines =
        static_cast<std::size_t>(std::count(value.begin(), value.end(), '\n')) + 1;
    const float numbers =
        ImGui::CalcTextSize(std::to_string(std::max<std::size_t>(lines, 100)).c_str()).x +
        px(10.0F);
    const ImVec2 from = ImGui::GetCursorScreenPos();
    place(from.x + numbers, from.y);
    if (f.focus)
    {
        ImGui::SetKeyboardFocusHere();
    }
    // The toolkit's Esc takes back all that was typed since the keyboard came here.
    const bool leaves = ImGui::IsKeyPressed(ImGuiKey_Escape, false);
    const std::string before = leaves ? value : std::string{};
    CodeEdit edit;
    edit.edited = ImGui::InputTextMultiline(
        f.id, value.data(), value.capacity() + 1,
        ImVec2(std::max(f.size.x - numbers, px(60.0F)), f.size.y),
        ImGuiInputTextFlags_CallbackResize, grow_string, &value);
    edit.active = ImGui::IsItemActive();
    if (leaves && ImGui::IsItemDeactivated())
    {
        edit.edited = false;
        value = before;
    }
    // The toolkit makes a window of its own for the text, and none while it is out of sight.
    const ImVector<ImGuiWindow*>& children = ImGui::GetCurrentWindow()->DC.ChildWindows;
    const auto own = std::find_if(
        children.begin(), children.end(),
        [id = ImGui::GetID(f.id)](const ImGuiWindow* w) { return w->ChildId == id; });
    edit.seen = own != children.end();
    if (!edit.seen)
    {
        return edit;
    }
    ImGuiWindow& inner = **own;
    if (f.show > 0)
    {
        ImGui::SetScrollY(&inner, std::max((static_cast<float>(f.show) - 4.0F) * line, 0.0F));
    }
    const float top = from.y + pad.y - inner.Scroll.y;
    const auto first = static_cast<std::size_t>(std::max(inner.Scroll.y / line, 0.0F));
    const auto last =
        std::min(lines, first + static_cast<std::size_t>(f.size.y / line) + 2);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.PushClipRect(from, ImVec2(from.x + numbers, from.y + f.size.y), true);
    for (std::size_t i = first; i < last; ++i)
    {
        const std::string number = std::to_string(i + 1);
        const float wide = ImGui::CalcTextSize(number.c_str()).x;
        list.AddText(ImVec2(from.x + numbers - px(8.0F) - wide,
                            top + static_cast<float>(i) * line),
                     color(i + 1 == f.marked ? palette::error : palette::secondary),
                     number.c_str());
    }
    list.PopClipRect();
    if (f.marked > first && f.marked <= last)
    {
        const float y = top + static_cast<float>(f.marked - 1) * line;
        inner.DrawList->PushClipRect(inner.InnerRect.Min, inner.InnerRect.Max);
        inner.DrawList->AddRectFilled(ImVec2(inner.InnerRect.Min.x, y),
                                      ImVec2(inner.InnerRect.Max.x, y + line),
                                      color(palette::error, 0.18F));
        inner.DrawList->PopClipRect();
    }
    return edit;
}

std::optional<double> read_number(std::string_view text)
{
    const std::size_t first = text.find_first_not_of(" \t");
    if (first == std::string_view::npos)
    {
        return std::nullopt;
    }
    text = text.substr(first, text.find_last_not_of(" \t") - first + 1);
    if (text.size() > 1 && text[0] == '+' && text[1] != '-')
    {
        text.remove_prefix(1); // from_chars takes no plus sign
    }
    double value = 0.0;
    const char* const end = text.data() + text.size();
    const std::from_chars_result read = std::from_chars(text.data(), end, value);
    return read.ec == std::errc{} && read.ptr == end && std::isfinite(value)
               ? std::optional{value}
               : std::nullopt;
}

namespace
{
// The number field that a hand is on. There is one pointer and one keyboard.
struct Hand
{
    ImGuiID id{0};
    bool typing{false};
    bool begun{false}; // the text field has the keyboard
    int seen{0};       // the last frame it was there
    std::string text;
    std::string before;
    double start{0.0};
    double step{0.0};
    double moved{0.0}; // in steps
    bool dragging{false};
    double last{0.0};
};
Hand hand;

// A text that was being typed when another field was pressed that is drawn before it. Its
// own field hands it in, later in the same frame.
struct Left
{
    ImGuiID id{0};
    int frame{0};
    std::string text;
};
Left unfinished;

void hand_in(NumberEdit& edit, const std::string& text)
{
    edit.typed = text;
    edit.value = read_number(text);
}

// To the decimal place that a pixel is worth, so that a drag gives short numbers.
double tidy(double value, double step)
{
    const double place = std::pow(10.0, std::floor(std::log10(step)));
    const double whole = std::round(value / place);
    // Dividing by a whole number gives the nearest number to what is written.
    return place < 1.0 ? whole / std::round(1.0 / place) : whole * place;
}

NumberEdit type_number(const NumberField& f)
{
    NumberEdit edit;
    edit.held = true;
    if (!hand.begun)
    {
        ImGui::SetKeyboardFocusHere();
    }
    ImGui::SetNextItemWidth(f.width);
    ImGui::InputText(f.id, hand.text.data(), hand.text.capacity() + 1,
                     ImGuiInputTextFlags_CallbackResize | ImGuiInputTextFlags_AutoSelectAll,
                     grow_string, &hand.text);
    hand.begun = hand.begun || ImGui::IsItemActive();
    if (hand.begun && !ImGui::IsItemActive())
    {
        hand.typing = false;
        edit.done = true;
        if (!ImGui::IsKeyPressed(ImGuiKey_Escape, false) && hand.text != hand.before)
        {
            hand_in(edit, hand.text);
        }
    }
    return edit;
}
} // namespace

NumberEdit number_field(const NumberField& f)
{
    const ImGuiID id = ImGui::GetID(f.id);
    const int frame = ImGui::GetFrameCount();
    if (hand.id == id && frame > hand.seen + 1)
    {
        hand = Hand{}; // it was not there for a while
    }
    if (hand.id == id)
    {
        hand.seen = frame;
        if (hand.typing)
        {
            return type_number(f);
        }
    }

    NumberEdit edit;
    if (unfinished.id == id && unfinished.frame == frame)
    {
        hand_in(edit, unfinished.text);
        edit.done = true;
        unfinished = Left{};
    }
    const bool pressed = ImGui::InvisibleButton(
        f.id, ImVec2(std::max(f.width, 1.0F), ImGui::GetFrameHeight()), ImGuiButtonFlags_EnableNav);
    const bool held = ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left);
    if (ImGui::IsItemActivated())
    {
        if (hand.typing && hand.id != id && hand.text != hand.before)
        {
            unfinished = Left{hand.id, frame, hand.text};
        }
        hand = Hand{};
        hand.id = id;
        hand.seen = frame;
        hand.start = f.value;
        hand.step = f.step;
        edit.begun = true;
    }
    const bool mine = hand.id == id;
    if (mine && held)
    {
        if (!hand.dragging && ImGui::IsMouseDragPastThreshold(ImGuiMouseButton_Left, px(3.0F)))
        {
            hand.dragging = true;
            hand.last = hand.start;
        }
        if (hand.dragging)
        {
            const ImGuiIO& io = ImGui::GetIO();
            hand.moved += io.MouseDelta.x / px(1.0F) * (io.KeyShift ? 0.1 : 1.0);
            const double fine = io.KeyShift ? hand.step * 0.1 : hand.step;
            double wanted = tidy(hand.start + hand.moved * hand.step, fine);
            wanted = f.share ? std::clamp(wanted, 0.0, 1.0) : wanted;
            if (wanted != hand.last && std::isfinite(wanted))
            {
                hand.last = wanted;
                edit.value = wanted;
            }
        }
    }
    if (mine && ImGui::IsItemDeactivated() && hand.dragging)
    {
        hand.dragging = false;
        edit.done = true;
    }
    // A press ends on the field also when that has moved away under the pointer: handing in
    // another number can put a line above it.
    else if (mine && (pressed || (ImGui::IsItemDeactivated() &&
                                  ImGui::IsMouseReleased(ImGuiMouseButton_Left))))
    {
        hand.typing = true;
        hand.text = f.instead != nullptr   ? *f.instead
                                         : malloy::scenario::format_exact(f.value);
        hand.before = hand.text;
        // The text field has the same name, and would take a field that is held already for
        // one that it has begun.
        ImGui::ClearActiveID();
    }
    edit.held = held || (mine && hand.typing);
    const bool lit = ImGui::IsItemHovered() || ImGui::IsItemActive();
    if (lit)
    {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    }

    const ImVec2 from = ImGui::GetItemRectMin();
    const ImVec2 to = ImGui::GetItemRectMax();
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(from, to, color(lit ? palette::hovered : palette::control), px(6.0F));
    if (const double filled = f.part.value_or(f.share ? f.value : 0.0); filled > 0.0)
    {
        const float part = static_cast<float>(std::min(filled, 1.0));
        list.PushClipRect(from, ImVec2(from.x + (to.x - from.x) * part, to.y), true);
        list.AddRectFilled(from, to, color(f.share ? palette::primary : palette::filled), px(6.0F));
        list.PopClipRect();
    }
    if (!f.flat || f.state != FieldState::Plain)
    {
        list.AddRect(from, to,
                     color(f.state == FieldState::Refused  ? palette::error
                           : f.state == FieldState::Edited ? palette::warning
                                                           : palette::edge),
                     px(6.0F), ImDrawFlags_None, px(f.state == FieldState::Plain ? 1.0F : 2.0F));
    }
    const float pad = px(7.0F);
    const std::string_view letter{f.letter};
    if (!letter.empty())
    {
        const Sized sized(tiny_size);
        const ImVec2 at(from.x + pad, std::round((from.y + to.y - line_height(tiny_size)) * 0.5F));
        list.AddText(at, color(palette::secondary), begin_of(letter), end_of(letter));
    }
    const std::string_view unit{f.unit};
    const float tail = unit.empty() ? 0.0F : text_width(unit, tiny_size) + px(4.0F);
    if (!unit.empty())
    {
        const Sized sized(tiny_size);
        const ImVec2 at(to.x - pad - width_of(unit),
                        std::round((from.y + to.y - line_height(tiny_size)) * 0.5F));
        list.AddText(at, color(palette::secondary), begin_of(unit), end_of(unit));
    }
    const float free = to.x - from.x - 2.0F * pad - tail -
                       (letter.empty() ? 0.0F : text_width(letter, tiny_size) + px(4.0F));
    std::string shown = f.instead != nullptr
                            ? *f.instead
                            : malloy::scenario::format_number(f.value, f.digits);
    for (int digits = f.digits - 1; f.instead == nullptr && digits > 0 && text_width(shown) > free;
         --digits)
    {
        shown = malloy::scenario::format_number(f.value, digits); // never cut off
    }
    shown = elided(shown, free);
    const ImVec2 at(to.x - pad - tail - text_width(shown),
                    std::round((from.y + to.y - line_height(text_size)) * 0.5F));
    list.AddText(at, color(f.share ? palette::primary_text : palette::text), begin_of(shown),
                 end_of(shown));
    ImGui::LogRenderedText(&at, begin_of(shown), end_of(shown));
    return edit;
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

void focus_next_item(bool show)
{
    // The item that has the focus now may come later in the frame, in another
    // flattened panel. It would then take the toolkit back to its own panel and
    // drop the request, so it lets go of the focus first.
    ImGui::GetCurrentContext()->NavId = 0;
    ImGui::SetKeyboardFocusHere();
    if (show)
    {
        ImGui::SetNavCursorVisible(true);
    }
    else
    {
        ImGui::GetCurrentContext()->NavMoveFlags |= ImGuiNavMoveFlags_NoSetNavCursorVisible;
    }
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

void end_text_area()
{
    ImGuiWindow* const area = ImGui::GetCurrentWindow();
    ImGui::EndChild();
    // Enter would put the focus inside, where there is nothing to go on to.
    if (!focused_item_owns({ImGuiKey_UpArrow, ImGuiKey_DownArrow, ImGuiKey_PageUp,
                            ImGuiKey_PageDown, ImGuiKey_Home, ImGuiKey_End, ImGuiKey_Enter,
                            ImGuiKey_KeypadEnter, ImGuiKey_Space}))
    {
        return;
    }
    const float by = scroll_asked(area->Size.y, area->ScrollMax.y);
    if (by != 0.0F)
    {
        ImGui::SetScrollY(area, std::clamp(area->Scroll.y + by, 0.0F, area->ScrollMax.y));
    }
}

float scroll_asked(float page, float all)
{
    const auto pressed = [](ImGuiKey down, ImGuiKey up) {
        return (ImGui::IsKeyPressed(down) ? 1.0F : 0.0F) - (ImGui::IsKeyPressed(up) ? 1.0F : 0.0F);
    };
    return pressed(ImGuiKey_DownArrow, ImGuiKey_UpArrow) * px(48.0F) +
           pressed(ImGuiKey_PageDown, ImGuiKey_PageUp) * page * 0.9F +
           pressed(ImGuiKey_End, ImGuiKey_Home) * all;
}

namespace
{
constexpr float eye_width = 30.0F; // of a row, for a press
} // namespace

ListResult list_box(const char* id, const ImVec2& size, std::size_t rows,
                    std::optional<std::size_t> current,
                    const std::function<ListItem(std::size_t)>& row_at, ListState& state,
                    float height_of_row)
{
    ListResult result;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0F, 0.0F));
    const bool visible = ImGui::BeginChild(
        id, size, ImGuiChildFlags_NavFlattened);
    ImGui::PopStyleVar();
    if (!visible || rows == 0)
    {
        ImGui::EndChild();
        return result;
    }
    const float row = px(height_of_row);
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
    const auto row_under = [&](float y) {
        return static_cast<std::size_t>(std::clamp(
            std::floor((y - corner.y + scroll) / row), 0.0F, static_cast<float>(rows - 1)));
    };
    std::optional<std::size_t> under;
    if (hovered && ImGui::GetMousePos().y < corner.y + height)
    {
        under = row_under(ImGui::GetMousePos().y);
        const ListItem item = row_at(*under);
        const bool on_eye =
            item.eye && ImGui::GetMousePos().x >= corner.x + inside.x - px(eye_width);
        if (item.heading)
        {
            under.reset();
        }
        else if (on_eye)
        {
            tip(*item.eye ? "Hide it. It goes on as before" : "Show it again");
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            {
                result.eye = under;
            }
        }
        else
        {
            if (!item.warning.empty())
            {
                tip(item.warning.c_str());
            }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            {
                result.chosen = under;
                result.activated = ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left);
            }
        }
    }
    ImGui::SetCursorPosY(all); // which tells the list how long it is
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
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
    const bool high = height_of_row > row_height;
    const bool pictured = height_of_row >= picture_row;
    const float baseline = high ? (row - px(38.0F)) * 0.5F
                                : (row - ImGui::GetTextLineHeight()) * 0.5F;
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
            list.AddRectFilled(from, to, color(is_marked ? palette::selected : palette::hovered),
                               px(6.0F));
        }
        float x = corner.x + px(8.0F);
        const float quiet_y = y + baseline + px(0.5F);
        if (item.heading)
        {
            const Sized sized(small_size);
            list.AddText(ImVec2(x, quiet_y), color(palette::secondary), begin_of(item.text),
                         end_of(item.text));
            continue;
        }
        if (is_marked) // an edge, and bold: not the background alone
        {
            list.AddRect(from, to, color(palette::focus), px(6.0F), ImDrawFlags_None, px(1.25F));
        }
        x += high ? px(4.0F) : px(12.0F);
        if (pictured)
        {
            const ImVec2 at(from.x + px(6.0F), y + (row - px(scene_picture_height)) * 0.5F);
            picture_at(list, item.picture, at,
                       ImVec2(at.x + px(scene_picture_width), at.y + px(scene_picture_height)),
                       px(6.0F));
            x = at.x + px(scene_picture_width) + px(10.0F);
        }
        float end = to.x - px(10.0F);
        if (item.eye)
        {
            const float side = px(16.0F);
            const ImVec2 at(to.x - px(eye_width) + (px(eye_width) - side) * 0.5F,
                            y + (row - side) * 0.5F);
            draw_icon(list, *item.eye ? Icon::Shown : Icon::Hidden, at, side,
                      color(*item.eye ? palette::secondary : palette::warning));
            end = to.x - px(eye_width);
        }
        if (!item.warning.empty())
        {
            const float side = px(16.0F);
            end -= side + px(2.0F);
            draw_icon(list, Icon::TooFar, ImVec2(end, y + (row - side) * 0.5F), side,
                      color(palette::warning));
            end -= px(6.0F);
        }
        if (!item.right.empty())
        {
            const Sized sized(small_size);
            end -= width_of(item.right);
            list.AddText(ImVec2(end, quiet_y), color(palette::secondary), begin_of(item.right),
                         end_of(item.right));
            end -= px(8.0F);
        }
        {
            const Weight weight = is_marked ? Weight::SemiBold
                                  : high    ? Weight::Medium
                                            : Weight::Regular;
            const std::string name = elided(item.text, end - x, text_size, weight);
            const Sized sized(text_size, weight);
            const bool dim = item.eye && !*item.eye;
            list.AddText(ImVec2(x, y + baseline),
                         color(dim ? palette::secondary : palette::text), begin_of(name),
                         end_of(name));
            x += high ? 0.0F : width_of(name) + px(12.0F);
        }
        const std::string detail =
            elided(item.detail, (high ? to.x - px(10.0F) : end) - x, small_size);
        const Sized sized(small_size);
        list.AddText(ImVec2(x, high ? y + baseline + line_height(text_size) + px(2.0F) : quiet_y),
                     color(palette::secondary), begin_of(detail), end_of(detail));
    }
    ImGui::EndChild();
    return result;
}

std::string marked_label(const std::string& label, const std::string& note, float width)
{
    if (note.empty())
    {
        return label;
    }
    const Sized sized(small_size);
    const auto high = [width](const std::string& s) {
        return ImGui::CalcTextSize(begin_of(s), end_of(s), false, width).y;
    };
    std::string whole = label + note_mark;
    if (high(whole) > high(label))
    {
        // The last word goes to the next line with it.
        const std::size_t last = label.find_last_of(' ');
        whole = last == std::string::npos ? label + '\n' + std::string{note_mark}.substr(1)
                                          : label.substr(0, last) + '\n' + label.substr(last + 1) +
                                                note_mark;
    }
    return whole;
}

void note_label(const std::string& label, const std::string& note, int index, float width)
{
    row_label(label, note, index, width, !note.empty());
}

bool row_label(const std::string& label, const std::string& note, int index, float width,
               bool stop)
{
    const Sized sized(small_size);
    const float room = std::max(width > 0.0F ? width : ImGui::GetContentRegionAvail().x, 1.0F);
    const auto words = [room](const std::string& s) {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + room);
        text(s, palette::secondary);
        ImGui::PopTextWrapPos();
    };
    if (!stop)
    {
        words(label);
        return false;
    }
    const std::string shown = marked_label(label, note, room);
    const ImVec2 size = ImGui::CalcTextSize(begin_of(shown), end_of(shown), false, room);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    ImGui::PushID(index);
    ImGui::PushItemFlag(ImGuiItemFlags_NoTabStop, true);
    ImGui::InvisibleButton("note", ImVec2(std::max(size.x, 1.0F), std::max(size.y, 1.0F)),
                           ImGuiButtonFlags_EnableNav);
    ImGui::PopItemFlag();
    ImGui::PopID();
    const bool focused = ImGui::IsItemFocused();
    if (focused)
    {
        reading = ImGui::GetItemID();
    }
    const bool arrived =
        focused && ImGui::GetCurrentContext()->NavJustMovedToId == ImGui::GetItemID();
    const bool asked =
        !note.empty() &&
        (ImGui::IsItemHovered() || (focused && ImGui::GetIO().NavVisible));
    ImGui::SetCursorScreenPos(at); // the words go over their own item
    words(shown);
    if (asked && ImGui::BeginTooltip())
    {
        {
            const Sized readable(text_size);
            ImGui::PushTextWrapPos(px(360.0F));
            text(note);
            ImGui::PopTextWrapPos();
        }
        ImGui::EndTooltip();
    }
    return arrived;
}

namespace
{
// Scrolls so that the whole of a row is in sight, and not only the label that
// the keys have just reached.
void reveal_row(bool arrived, float top, float bottom)
{
    if (arrived)
    {
        const float x = ImGui::GetWindowPos().x;
        ImGui::ScrollToRect(ImGui::GetCurrentWindow(),
                            ImRect(ImVec2(x, top),
                                   ImVec2(x + 1.0F, bottom + ImGui::GetStyle().WindowPadding.y)),
                            ImGuiScrollFlags_KeepVisibleEdgeY);
    }
}

std::string unit_of(const malloy::scenario::Quantity& q, Units units)
{
    if (!q.unit.empty())
    {
        return q.unit;
    }
    const std::string unit = malloy::scenario::unit_label(q.dimension, units);
    return q.has_value() && unit != "dimensionless" ? unit : std::string{};
}

// The value of a row that is not a vector, and its color.
std::string value_of(const malloy::scenario::Quantity& q)
{
    return q.has_value() ? malloy::scenario::format_number(q.components[0].value) : q.text;
}
const Rgb& ink_of(const malloy::scenario::Quantity& q)
{
    return q.has_value() && !std::isfinite(q.components[0].value) ? palette::warning
                                                                  : palette::text;
}

// Leaves the cursor at the start of a line, `y` down, with an item there, as
// the toolkit wants of a region that has grown.
void finish_at(float x, float y)
{
    place(x, y - ImGui::GetStyle().ItemSpacing.y);
    ImGui::Dummy(ImVec2(0.0F, 0.0F));
}
} // namespace

void quantity_rows(std::span<const malloy::scenario::Quantity> rows, Units units)
{
    const float left = ImGui::GetCursorScreenPos().x;
    const float width = ImGui::GetContentRegionAvail().x;
    const float right = left + width;
    const float space = px(8.0F);
    float y = ImGui::GetCursorScreenPos().y;
    int index = 0;
    for (const malloy::scenario::Quantity& q : rows)
    {
        const std::string unit = unit_of(q, units);
        const float unit_width = text_width(unit, small_size);
        if (q.components.size() > 1)
        {
            const float top = y;
            place(left, y);
            const bool arrived =
                row_label(q.label, q.note, index++, width - unit_width - space, true);
            const float below = ImGui::GetItemRectMax().y + px(2.0F);
            place(right - unit_width, y);
            small(unit);
            place(left, below);
            components(q, left, width, part_columns(q.components.size(), width, text_size),
                       text_size);
            y = ImGui::GetItemRectMax().y + space;
            reveal_row(arrived, top, y);
            continue;
        }
        // Beside the label when the longest number there can be fits, so that it
        // never moves to another line while it changes.
        const std::string value = value_of(q);
        const float value_width = text_width(value);
        const float tail = unit.empty() ? 0.0F : unit_width + px(6.0F);
        const float reserved =
            (q.has_value() ? std::max(text_width(longest_number), value_width) : value_width) + tail;
        const float label_width =
            text_width(q.note.empty() ? q.label : q.label + note_mark, small_size);
        const bool beside = label_width + space + reserved <= width;
        const float top = y;
        place(left, y + (beside ? px(text_size - small_size) : 0.0F));
        const bool arrived =
            row_label(q.label, q.note, index++, beside ? label_width + 1.0F : width, true);
        const float at = beside ? y : ImGui::GetItemRectMax().y + px(2.0F);
        if (value_width + tail > width)
        {
            place(left, at);
            wrapped(value, ink_of(q));
            y = ImGui::GetItemRectMax().y + space;
            reveal_row(arrived, top, y);
            continue;
        }
        place(right - tail - value_width, at);
        text(value, ink_of(q));
        y = ImGui::GetItemRectMax().y + space;
        if (!unit.empty())
        {
            place(right - unit_width, at + px(text_size - small_size));
            small(unit);
        }
        reveal_row(arrived, top, y);
    }
    finish_at(left, y);
}

void readout_rows(std::span<const malloy::scenario::Quantity> rows,
                  std::span<const std::string> changes, Units units)
{
    const float gap = px(column_gap);
    const float wanted = 3.0F * part_width(small_size) + 2.0F * gap;
    const float change = changes.empty() ? 0.0F : text_width("+1.00e-10 %", small_size) + px(12.0F);
    const float left = ImGui::GetCursorScreenPos().x;
    // No wider than it takes to keep a number near its label.
    const float width = std::min(ImGui::GetContentRegionAvail().x,
                                 px(330.0F) + gap + wanted + change);
    const float right = left + width;
    // The label stands beside the numbers where it has room to be read.
    const bool beside = width - wanted - change - gap >= px(150.0F);
    const float values = beside ? wanted : std::max(width - change, px(1.0F));
    const float label = beside ? width - values - change - gap : width;
    const float numbers_end = right - change;
    const float line = ImGui::GetTextLineHeight() + px(4.0F);
    float y = ImGui::GetCursorScreenPos().y;
    int index = 0;
    if (!changes.empty())
    {
        const std::string name = "Change";
        place(right - text_width(name + note_mark, small_size), y);
        note_label(name,
                   "From the start of the run to now. A percentage of the first value, or the "
                   "size of the difference where the first value was 0 or the quantity has a "
                   "direction. Friction, walls and outside fields can change energy and "
                   "momentum, so a change is not always an error.",
                   index++);
        y = ImGui::GetItemRectMax().y + px(4.0F);
    }
    ImDrawList& list = *ImGui::GetWindowDrawList();
    for (std::size_t r = 0; r < rows.size(); ++r)
    {
        const malloy::scenario::Quantity& q = rows[r];
        const std::string unit = unit_of(q, units);
        const float top = y;
        list.AddLine(ImVec2(left, y), ImVec2(right, y), color(palette::line));
        y += px(4.0F);
        place(left, y + (beside ? px(1.0F) : 0.0F));
        // The unit under its label, or after it where the label has the line to
        // itself.
        const bool under = beside && !unit.empty();
        const bool arrived = row_label(unit.empty() || under ? q.label : q.label + ", " + unit,
                                       q.note, index++, label, true);
        float bottom = ImGui::GetItemRectMax().y;
        if (under)
        {
            place(left, bottom + px(2.0F));
            small(unit);
            bottom = ImGui::GetItemRectMax().y;
        }
        const float at = beside ? y : bottom + px(2.0F);
        if (q.components.size() > 1)
        {
            place(left, at);
            components(q, numbers_end - values, values,
                       part_columns(q.components.size(), values, small_size), small_size);
            bottom = std::max(bottom, ImGui::GetItemRectMax().y);
        }
        else
        {
            const std::string value = value_of(q);
            const float from = numbers_end - values;
            const float size = q.has_value() ? text_size : small_size;
            const Sized sized(size);
            signed_number(value, from + text_width("X", small_size) + px(after_letter), at, ink_of(q));
        }
        bottom = std::max(bottom, at + line);
        if (r < changes.size() && !changes[r].empty())
        {
            place(right - text_width(changes[r], small_size), at + px(1.0F));
            small(changes[r], palette::text);
        }
        y = bottom + px(2.0F);
        reveal_row(arrived, top, y);
    }
    finish_at(left, y);
}

void answer_rows(std::span<const malloy::scene::Answer> rows, Units units)
{
    namespace scenario = malloy::scenario;
    const float gap = px(18.0F);
    const std::string limit = "at most ";
    const bool limits = std::any_of(rows.begin(), rows.end(), [](const auto& a) { return a.at_most; });
    const float number = std::max(text_width(longest_number), text_width("Known answer ?", small_size));
    const float known = number + (limits ? text_width(limit, small_size) : 0.0F);
    float apart = text_width("-1.00e-10 %", small_size);
    for (const malloy::scene::Answer& a : rows)
    {
        apart = std::max(apart, text_width(malloy::scene::apart_text(a), small_size));
    }
    const float left = ImGui::GetCursorScreenPos().x;
    const float all = known + number + apart + 2.0F * gap;
    // As wide as readout_rows() is beside it.
    const float width = std::min(ImGui::GetContentRegionAvail().x,
                                 px(330.0F) + 3.0F * (part_width(small_size) + px(column_gap)) +
                                     text_width("+1.00e-10 %", small_size) + px(12.0F));
    const float right = left + width;
    // The label stands beside the numbers where it has room to be read.
    const bool beside = width - all - gap >= px(130.0F);
    const bool stacked = all > width; // not even the numbers fit on one line
    const float label = beside ? width - all - gap : width;
    const float known_end = right - apart - gap;
    const float measured_end = known_end - known - gap;
    int index = 0;
    float y = ImGui::GetCursorScreenPos().y;
    const auto head = [&](const char* name, const char* note, float end) {
        place(end - text_width(std::string{name} + (*note == 0 ? "" : note_mark), small_size), y);
        note_label(name, note, index++);
    };
    if (!stacked)
    {
        head("Measured", "", measured_end);
        head("Known answer",
             "What theory says this must be now, if nobody has touched the run since it was "
             "started or changed. The name of each tells why it is known.",
             known_end);
        head("Apart",
             "The measured one less the known one, in percent of it, or the difference itself "
             "where the known one is next to nothing. Every step is a little off, so a smaller "
             "step size brings them closer.\n\n\"Rounding\" is the last digits of a number. "
             "\"Within chance\" is no more than so few balls stray by themselves, and \"too early\" "
             "while that is still as much as there is. \"Below it\" "
             "is where energy went into heat, or where the steps are a little off.",
             right);
        y = ImGui::GetItemRectMax().y + px(4.0F);
    }
    ImDrawList& list = *ImGui::GetWindowDrawList();
    for (const malloy::scene::Answer& a : rows)
    {
        const std::string unit = a.dimension == scenario::dimension::none
                                     ? std::string{}
                                     : scenario::unit_label(a.dimension, units);
        const float top = y;
        list.AddLine(ImVec2(left, y), ImVec2(right, y), color(palette::line));
        y += px(4.0F);
        place(left, y + (beside ? px(1.0F) : 0.0F));
        const bool under = beside && !unit.empty();
        const bool arrived = row_label(unit.empty() || under ? a.label : a.label + ", " + unit,
                                       a.reason, index++, label, true);
        float bottom = ImGui::GetItemRectMax().y;
        if (under)
        {
            place(left, bottom + px(2.0F));
            small(unit);
            bottom = ImGui::GetItemRectMax().y;
        }
        if (stacked)
        {
            const auto line = [&](const char* name, const std::string& s, const Rgb& c) {
                bottom += px(2.0F);
                place(left + px(8.0F), bottom);
                small(name);
                place(std::max(right - text_width(s), left), bottom - px(1.0F));
                text(s, c);
                bottom = ImGui::GetItemRectMax().y;
            };
            line("Measured", scenario::format_number(a.measured), palette::text);
            line(a.at_most ? "Known, at most" : "Known", scenario::format_number(a.known),
                 palette::known);
            line("Apart", malloy::scene::apart_text(a), palette::text);
            y = bottom + px(2.0F);
            reveal_row(arrived, top, y);
            continue;
        }
        const float at = beside ? y : bottom + px(2.0F);
        const auto put = [&](const std::string& s, float end, const Rgb& c) {
            place(end - text_width(s), at);
            text(s, c);
            bottom = std::max(bottom, ImGui::GetItemRectMax().y);
        };
        put(scenario::format_number(a.measured), measured_end, palette::text);
        const std::string value = scenario::format_number(a.known);
        put(value, known_end, palette::known);
        if (a.at_most)
        {
            place(known_end - text_width(value) - text_width(limit, small_size), at + px(1.0F));
            small(limit);
        }
        const std::string words = malloy::scene::apart_text(a);
        place(right - text_width(words, small_size), at + px(1.0F));
        small(words, palette::text);
        y = bottom + px(2.0F);
        reveal_row(arrived, top, y);
    }
    finish_at(left, y);
}

void dashed_line(ImDrawList& list, std::span<const ImVec2> points, const Rgb& c)
{
    const float dash = px(6.0F);
    const float whole = px(10.0F); // with the gap after it
    const ImU32 ink = color(c);
    float gone = 0.0F;
    for (std::size_t i = 1; i < points.size(); ++i)
    {
        const ImVec2 from = points[i - 1];
        const ImVec2 way(points[i].x - from.x, points[i].y - from.y);
        const float length = std::hypot(way.x, way.y);
        for (float at = 0.0F; at < length;)
        {
            const float in = std::fmod(gone + at, whole);
            const float next = std::min(at + std::max((in < dash ? dash : whole) - in, px(0.1F)),
                                        length);
            if (in < dash)
            {
                list.AddLine(ImVec2(from.x + way.x * at / length, from.y + way.y * at / length),
                             ImVec2(from.x + way.x * next / length, from.y + way.y * next / length),
                             ink, px(1.5F));
            }
            at = next;
        }
        gone = std::fmod(gone + length, whole);
    }
}

namespace
{
struct MarkAt
{
    ImRect rect;
    int frame{-1};
};
MarkAt mark_at;
} // namespace

void focus_mark_at(const ImVec2& from, const ImVec2& to)
{
    mark_at = MarkAt{ImRect(from, to), ImGui::GetFrameCount()};
}

void draw_focus_mark()
{
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    if (!g.IO.NavVisible || g.NavId == 0 || g.NavWindow == nullptr)
    {
        return;
    }
    ImGuiWindow* window = g.NavWindow;
    ImRect rect = mark_at.frame == g.FrameCount
                      ? mark_at.rect
                      : ImGui::WindowRectRelToAbs(window, window->NavRectRel[g.NavLayer]);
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
