#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include <imgui.h>

#include <malloy/scenario/quantity.hpp>
#include <malloy/scene/answers.hpp>

#include "fonts.hpp"
#include "icons.hpp"
#include "layout.hpp"
#include "palette.hpp"
#include "window.hpp"

// The few controls the panels are made of, in one look (docs/12). Included by
// the gui*.cpp files only: the rest of the viewer never sees the toolkit.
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
// The sizes of docs/12, section 3, in logical pixels. A size is that of the letters'
// own square, and a line of them is higher.
inline constexpr float title_size = 20.0F;
inline constexpr float group_size = 16.0F;
inline constexpr float text_size = 15.0F;
inline constexpr float small_size = 14.0F;
inline constexpr float tiny_size = 13.0F; // units, axis marks, the word under a picture
inline constexpr float line_part = 1.21F; // the height of a line of Inter, for its size
float line_height(float size);            // in window pixels
// Everything made while it lives has this size and weight.
class Sized
{
public:
    explicit Sized(float logical, Weight weight = Weight::Regular)
    {
        ImGui::PushFont(font(weight), logical * line_part);
    }
    ~Sized() { ImGui::PopFont(); }
    Sized(const Sized&) = delete;
    Sized& operator=(const Sized&) = delete;
};
float text_width(std::string_view s, float size = text_size, Weight weight = Weight::Regular);

void text(std::string_view s);
void text(std::string_view s, const Rgb& c);
void wrapped(std::string_view s, const Rgb& c); // to the width that is left
// Small and quiet: a label, a unit, a note.
void small(std::string_view s, const Rgb& c = palette::secondary);
void small_wrapped(std::string_view s, const Rgb& c = palette::secondary);
void heading(std::string_view s); // of a part of a panel
void title(std::string_view s);   // of a scenario, a dialog or an object; it wraps
// The text, or as much of it as fits before three dots.
std::string elided(const std::string& s, float width, float size = text_size,
                   Weight weight = Weight::Regular);
// A label with a name in it that somebody typed, and what tells it from another one. Two number
// signs in the name would hide what follows them.
std::string named(const std::string& name, const std::string& id);
// The space between two groups, and a quiet line across the panel.
void group_gap();
void divider();
// Words on the world itself, with a dark edge so that they can be read on anything.
void world_text(ImDrawList& list, const ImVec2& at, std::string_view s, const Rgb& c,
                float size = small_size, Weight weight = Weight::Medium);

// Words in the middle of the height of a region that begins at the cursor's row.
void words_at(float x, float middle, std::string_view s, float size, const Rgb& c,
              Weight weight = Weight::Regular);
// Words for the item just made, when the pointer rests on it.
void tip(const char* words);
void tip(const char* words, const std::optional<ImVec2>& over); // the middle of its lower edge

// The same for something that was made before, such as in a part that is drawn at another size.
// With `at` its corner stands there, and else it is beside the pointer.
void show_tip(const char* words, const std::optional<ImVec2>& at = std::nullopt);

// Puts the cursor at a place in the window.
void place(float x, float y);

// Places items of one height after each other and begins a new row when one does
// not fit, so a bar wraps instead of being cut off.
class Flow
{
public:
    Flow(float height, float gap); // from the cursor to the end of the region
    // Puts the cursor where an item of this width goes. `height` is its own, for
    // one that is lower than the row and stands in the middle of it.
    void next(float width, float height = 0.0F);
    void skip(float width); // extra space, unless a row begins
    void new_row();
    // Words of any size, all on the line that the words of the controls stand on.
    void words(std::string_view s, float size, const Rgb& c, float width = 0.0F);
    // Words on lines of their own, as many as they need.
    void paragraph(std::string_view s, float size, const Rgb& c);
    float room() const; // for one more item in this row, the space before it taken off
    float bottom() const { return y_ + height_; }

private:
    float left_;
    float right_;
    float x_;
    float y_;
    float height_;
    float gap_;
    float extra_{0.0F};
};

// --- controls: 32 logical pixels high, with a visible edge ---
inline constexpr float bar_button = 40.0F;  // an icon button in the bar
inline constexpr float icon_size = 36.0F;   // and everywhere else
enum class ButtonKind
{
    Plain,
    Primary, // the one thing this place is for
};
// `width` in window pixels, or 0 to fit the words.
bool button(const char* label, bool enabled = true, ButtonKind kind = ButtonKind::Plain,
            Icon icon = Icon::None, float width = 0.0F);
float button_width(const char* label, Icon icon = Icon::None);
// Whether the keyboard is on something that has no use for the space bar: a button
// that cannot be used now, or the name of a row of numbers.
bool focus_rests();
// A button that is only an icon. Its name is in the tooltip, `more` after it, and with
// it `key` where that works now.
struct IconButton
{
    const char* name;
    Icon icon;
    const char* key{nullptr};
    const char* more{nullptr};
    float size{icon_size};
    bool enabled{true};
    bool on{false};    // what it opens is open
    bool round{false}; // Play, which has a ring round it
};
bool icon_button(const IconButton& button);
// A name at the left and a switch at the right, as wide as the region.
bool toggle(const char* label, bool& value, const char* note = nullptr);
// One of a few that stand side by side. The chosen one is marked.
bool choice(const char* label, bool chosen, float width);
// One of the groups of a list, to show that one alone.
inline constexpr float chip_height = 30.0F;
float chip_width(const char* label); // with the space to the next one
bool chip(const char* label, bool chosen);
// A picture with its name under it, in up to two lines.
struct Tile
{
    const char* name{""};
    const char* note{""};
    std::uint64_t picture{0}; // as the window numbers it, or 0 while there is none
    float width{104.0F};
    float side{76.0F}; // of the picture
    bool held{false};
};
bool tile(const Tile& tile);
// One of the kinds of world on the start screen: a picture, and under it an icon, the name and
// what it is for. One that is only planned says so, and cannot be chosen.
struct WorldTile
{
    const char* name{""};
    const char* note{""};
    Icon icon{Icon::None};
    std::uint64_t picture{0};
    ImVec2 size{}; // of the picture, in window pixels
    bool chosen{false};
    bool planned{false};
};
inline constexpr float world_tile_words = 52.0F; // the height of what is under the picture
bool world_tile(const WorldTile& tile);
// A scene in a short list: its picture, and beside that its name and its kind.
struct SceneRow
{
    const char* name{""};
    const char* note{""};
    std::uint64_t picture{0};
};
inline constexpr float scene_picture_width = 88.0F;
inline constexpr float scene_picture_height = 52.0F;
bool scene_row(const SceneRow& row);
// The blue button at the end of the tools.
float add_button_width();
bool add_button(bool on, bool enabled, const char* key);
// A row of a menu: an icon, a name, and a key or a state at the right.
bool menu_row(const char* label, Icon icon, const std::string& right = {}, bool enabled = true);
// Something that was changed, and a way to the step where it was, which is under it where
// the two have no room beside each other.
bool change_row(const char* id, const std::string& words, const std::string& step);
// A short message with an edge of its color, over the world. Returns its height.
float notice(std::string_view word, std::string_view s, const Rgb& c, float width);
bool checkbox(const char* label, bool& value);
// A one-line text field; `submitted` is set when Enter ended the edit.
bool text_field(const char* id, const char* hint, std::string& value, float width,
                bool* submitted = nullptr, bool digits_only = false);
// The same, for a field of a form (docs/12, section 7): an edge that says where
// it stands, beside the words that do.
enum class FieldState
{
    Plain,
    Edited,
    Refused,
};
bool form_field(const char* id, std::string& value, float width, FieldState state);

// The text of a script, with the numbers of its lines beside it. Esc leaves it as it is.
struct CodeField
{
    const char* id{""};
    ImVec2 size;
    std::size_t marked{0}; // a line with an error, from 1, or 0
    std::size_t show{0};   // a line to scroll to
    bool focus{false};
};
struct CodeEdit
{
    bool edited{false};
    bool active{false}; // the keyboard is in it
    bool seen{false};   // some of it is in sight, and so what was to be shown is
};
CodeEdit code_field(const CodeField& field, std::string& text);

// A number of the running scene: dragging across it changes it while the mouse moves, with
// Shift ten times finer, and a click, or Enter with the keyboard on it, types one.
struct NumberField
{
    const char* id{""};
    const char* letter{""}; // "X", at the left inside it
    const char* unit{""};   // at the right inside it
    double value{0.0};
    double step{0.01}; // what a logical pixel of a drag is worth
    int digits{6};     // shown
    float width{0.0F};
    FieldState state{FieldState::Plain};
    const std::string* instead{nullptr}; // what stands there in place of the value
    bool share{false};                   // from 0 to 1, and shown as a part of the field
    std::optional<double> part{};        // how much of it is filled, where it has two ends
    bool flat{false};                    // without an edge, in a node, whose ground is another
};
struct NumberEdit
{
    std::optional<double> value; // what the person wants it to be
    std::string typed;           // the text of that, or of one that is no number
    bool begun{false};           // the hand has gone on it
    bool done{false};            // and has left it again
    bool held{false};            // the hand is on it
};
NumberEdit number_field(const NumberField& field);
// A number as a person types it: a decimal number with an optional sign and exponent.
std::optional<double> read_number(std::string_view text);

// The next control goes on this line if it fits and on the next one if it does
// not, so a narrow bar wraps instead of being cut off. True when it fits.
bool same_line_if_fits(float width);

// --- keys ---
// Gives the keyboard focus to the item submitted next, and shows that it has it.
void focus_next_item(bool show = true);

// Keeps the given keys for the item last submitted while it has the keyboard
// focus, so the toolkit does not also move the focus or scroll with them. True
// while it has the focus.
bool focused_item_owns(std::initializer_list<ImGuiKey> keys);

// How far the keys pressed now ask a text to scroll, in window pixels, when
// `page` is in sight and `all` is the most it can scroll.
float scroll_asked(float page, float all);

// Ends a child that holds only text. While it has more than it can show it is one
// stop for the Tab key, and then the keys scroll it.
void end_text_area();

// --- a list of many rows, one stop for the Tab key ---
struct ListItem
{
    std::string text;
    std::string detail; // after the text, or under it in a list of high rows, quieter
    bool heading{false};
    std::string right; // at the end of the row, quieter
    std::uint64_t picture{0}; // in a list of rows that have one
    std::optional<bool> eye;  // with an eye at its end, open while the thing is drawn
    std::string warning;      // a mark after the text, and this where the pointer rests
};
inline constexpr float row_height = 26.0F;
inline constexpr float high_row = 50.0F; // with the detail on a line of its own
inline constexpr float picture_row = 64.0F; // with a picture before them as well
struct ListState
{
    bool reveal{false}; // scroll to the current row on the next frame
};
struct ListResult
{
    std::optional<std::size_t> chosen; // by a click or an arrow key
    bool activated{false};             // Enter, or a double click
    std::optional<std::size_t> eye;    // whose eye was clicked, and the row was not
};
// Only the visible rows are asked for and drawn, so a list may have 100,000.
ListResult list_box(const char* id, const ImVec2& size, std::size_t rows,
                    std::optional<std::size_t> current,
                    const std::function<ListItem(std::size_t)>& row_at, ListState& state,
                    float height = row_height);

// --- physical quantities ---
// A label, quieter than what it names. One with a note is an item of its own, so
// that the note can be read with the keyboard as well as the mouse; the arrow
// keys reach it and the Tab key passes it by. `index` tells it from the others
// in the same place. It wraps at `width` window pixels, or at the end of the
// region when that is 0.
void note_label(const std::string& label, const std::string& note, int index,
                float width = 0.0F);
// Its text in so much room, with the mark that says there is a note kept whole.
std::string marked_label(const std::string& label, const std::string& note, float width);
// The same for the name of a row of numbers. With `stop` the arrow keys reach it
// without a note too, so that they can bring every row into sight. True when they
// have just reached it.
bool row_label(const std::string& label, const std::string& note, int index, float width,
               bool stop);

// One under the other, to the width of the region: the label left, the number
// at the right, and the three parts of a vector side by side with four digits.
using Units = malloy::scenario::Units;
void quantity_rows(std::span<const malloy::scenario::Quantity> rows, Units units);
// The same as a table with a column for how far each is from its start, or
// without that column when `changes` is empty.
void readout_rows(std::span<const malloy::scenario::Quantity> rows,
                  std::span<const std::string> changes, Units units);

// What a run has beside what theory says (scene/answers.hpp), and how far apart they are: a
// table of as many rows.
void answer_rows(std::span<const malloy::scene::Answer> rows, Units units);

// A line of a graph that is not drawn through: what theory says.
void dashed_line(ImDrawList& list, std::span<const ImVec2> points, const Rgb& c);

// The mark on whatever has the keyboard focus: two logical pixels at every
// scale, which the toolkit's own mark is not. Call once, after every window.
void draw_focus_mark();
// Where that is, for an item on a map that is drawn with a place and a size of its own.
void focus_mark_at(const ImVec2& from, const ImVec2& to);
} // namespace viewer::widgets
