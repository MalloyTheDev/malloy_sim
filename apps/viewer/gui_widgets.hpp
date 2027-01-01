#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include <imgui.h>

#include <malloy/scenario/quantity.hpp>

#include "window.hpp"

// The few controls the panels are made of, in one look (docs/11, sections 9 and
// 10). Included by the gui*.cpp files only: the rest of the viewer never sees
// the toolkit.
namespace viewer::widgets
{
// Loads the look at `scale` window pixels per logical pixel. Call between
// frames; the sizes start from fresh ones, so they never build up.
void set_style(float scale);

// Logical pixels to window pixels, at the scale of the last set_style().
float px(float logical);

ImU32 color(const Rgb& c, float alpha = 1.0F);
ImVec4 color_vector(const Rgb& c);

// --- text, never through a format string ---
void text(std::string_view s);
void text(std::string_view s, const Rgb& c);
void wrapped(std::string_view s, const Rgb& c); // to the width that is left
// Bold in all but name: the built-in font has one weight, so it is drawn twice.
void draw_bold(ImDrawList& list, const ImVec2& at, ImU32 c, std::string_view s);
void heading(std::string_view s);

// --- controls: 32 logical pixels high, with a visible edge ---
enum class ButtonKind
{
    Plain,
    Primary, // the one thing this place is for
};
bool button(const char* label, bool enabled = true, ButtonKind kind = ButtonKind::Plain);
float button_width(const char* label);
bool checkbox(const char* label, bool& value);
// A one-line text field; `submitted` is set when Enter ended the edit.
bool text_field(const char* id, const char* hint, std::string& value, float width,
                bool* submitted = nullptr, bool digits_only = false);
// Two short lines to the right of the field just made, in its own height.
void beside_field(std::string_view label, std::string_view value, const Rgb& c);

// The next control goes on this line if it fits and on the next one if it does
// not, so a narrow bar wraps instead of being cut off. True when it fits.
bool same_line_if_fits(float width);

// --- keys ---
// Gives the keyboard focus to the item submitted next, and shows that it has it.
void focus_next_item();

// Keeps the given keys for the item last submitted while it has the keyboard
// focus, so the toolkit does not also move the focus or scroll with them. True
// while it has the focus.
bool focused_item_owns(std::initializer_list<ImGuiKey> keys);

// --- a list of many rows, one stop for the Tab key ---
struct ListItem
{
    std::string text;
    std::string detail; // after the text, quieter
    bool heading{false};
};
struct ListState
{
    bool reveal{false}; // scroll to the current row on the next frame
};
struct ListResult
{
    std::optional<std::size_t> chosen; // by a click or an arrow key
    bool activated{false};             // Enter, or a double click
};
// Only the visible rows are asked for and drawn, so a list may have 100,000.
ListResult list_box(const char* id, const ImVec2& size, std::size_t rows,
                    std::optional<std::size_t> current,
                    const std::function<ListItem(std::size_t)>& row_at, ListState& state);

// --- physical quantities ---
// A label, quieter than what it names. One with a note is an item of its own, so
// that the note can be read with the keyboard as well as the mouse; the arrow
// keys reach it and the Tab key passes it by. `index` tells it from the others
// in the same place.
void note_label(const std::string& label, const std::string& note, int index);

// One under the other, each vector with a line per component, to the width of
// the current column.
void quantity_rows(std::span<const malloy::scenario::Quantity> rows);
// The same, side by side in as many columns as fit.
void quantity_grid(const char* id, std::span<const malloy::scenario::Quantity> rows);

// The mark on whatever has the keyboard focus: two logical pixels at every
// scale, which the toolkit's own mark is not. Call once, after every window.
void draw_focus_mark();
} // namespace viewer::widgets
