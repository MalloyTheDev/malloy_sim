#include "gui.hpp"

#include <algorithm>
#include <cmath>

#include <imgui.h>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/settings.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// The Script tab (docs/12, section 1; docs/16): a script beside the world it adds things to,
// with its numbers in boxes over it, and under it what it said and the button that adds what
// it made. It runs beside the window (script_desk.hpp), and nothing in the world changes
// until the button is pressed.
namespace viewer
{
namespace run_layer = malloy::scenario;
using widgets::px;

namespace
{
constexpr double slow = 0.3; // seconds that it runs before the window says so

std::string count_of(std::size_t count)
{
    return count == 1 ? "1 thing" : grouped(count) + " things";
}

// The comment that a script begins with, as one line.
std::string first_comment(const std::string& text)
{
    std::string out;
    for (std::size_t at = 0; text.compare(at, 2, "--") == 0;)
    {
        const std::size_t end = std::min(text.find('\n', at), text.size());
        const std::size_t from = std::min(text.find_first_not_of("- ", at), end);
        out += (out.empty() ? "" : " ") + text.substr(from, end - from);
        at = std::min(end + 1, text.size());
    }
    return out;
}

// "domino_ring.lua" as "Domino ring".
std::string script_name(const std::string& path)
{
    std::string name = run_layer::file_name(path);
    name.resize(name.size() - std::min<std::size_t>(name.size(), 4));
    return run_layer::title(name);
}
} // namespace

// Runs it when it is due, for the scene as it is now.
void Interface::tend_script(const RunView& run)
{
    const malloy::scene::Timeline& scene = run.run->scene();
    const bool untouched = !desk_.unsaved() && desk_.path().empty();
    if (desk_.loads() == 0 || (untouched && script_runs_ != runs_))
    {
        const std::string fits = first_script(scene.start());
        if (desk_.text != fits)
        {
            desk_.load(fits, {});
        }
    }
    if (script_runs_ != runs_ || script_version_ != run.run->version())
    {
        script_runs_ = runs_;
        script_version_ = run.run->version();
        // What a script can read of a scene: its science, its units and its settings.
        std::string now{run_layer::type_name(run.run->type())};
        now += scene.start().units == malloy::scene::Units::SI ? " SI" : " none";
        for (const run_layer::Setting& setting : run_layer::settings(run.run->worlds().moment()))
        {
            for (const run_layer::SettingValue& value : setting.values)
            {
                now += ' ' + value.text;
            }
        }
        desk_.look_at(now);
    }
    desk_.collect();
    if (desk_.wants(ImGui::GetTime()))
    {
        desk_.start(scene.now(), ImGui::GetTime());
        script_errors_.clear();
    }
}

void Interface::script(const RunView& run, Actions& actions)
{
    tend_script(run);
    const Rect& r = layout_.lab;
    if (r.empty())
    {
        return;
    }
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    ground.pad = 8.0F;
    ground.scrolls = true;
    begin_region("Script", r, ground);
    script_header(run, actions);
    script_numbers();

    // The text takes what the rest leaves, and where that is too little all of it scrolls.
    const float line = widgets::line_height(widgets::small_size);
    const std::size_t said =
        desk_.result() ? desk_.result()->output.size() + 1 : std::size_t{1};
    const float below = static_cast<float>(std::clamp<std::size_t>(said, 2, 7)) * line + px(6.0F);
    const float foot =
        script_foot_ > 0.0F ? script_foot_ : ImGui::GetFrameHeight() + line + px(24.0F);
    const float high =
        std::max(ImGui::GetContentRegionAvail().y - below - foot, px(84.0F));
    widgets::CodeField field;
    field.id = "##script";
    field.size = ImVec2(ImGui::GetContentRegionAvail().x, high);
    const std::vector<malloy::script::Error>& errors =
        script_errors_.empty() && desk_.result() ? desk_.result()->errors : script_errors_;
    field.marked = errors.empty() ? 0 : errors.front().line;
    field.show = script_show_;
    field.focus = focus_requested(Part::Script) || script_back_;
    script_back_ = false;
    const widgets::CodeEdit edit = widgets::code_field(field, desk_.text);
    if (script_show_ > 0)
    {
        ImGui::SetScrollHereY(1.0F); // in a low window all of this scrolls
        script_show_ = edit.seen ? 0 : script_show_;
    }
    script_typing_ = edit.active;
    if (edit.edited)
    {
        desk_.edited(ImGui::GetTime());
        script_said_ = Said{};
        script_wanted_.reset();
    }
    script_said(run, below);
    const float from = ImGui::GetItemRectMax().y;
    script_foot(run, actions);
    // With the space over it and the one over what was said.
    script_foot_ = ImGui::GetItemRectMax().y - from + ImGui::GetStyle().ItemSpacing.y;
    note_focus(Part::Script);
    ImGui::EndChild();
}

void Interface::script_header(const RunView& run, Actions& actions)
{
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float all = ImGui::GetContentRegionAvail().x;
    const float buttons = widgets::button_width("Examples") + widgets::button_width("Open") +
                          widgets::button_width("Save script") + 2.0F * gap;
    const bool beside = all - buttons >= px(150.0F);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const std::string state = desk_.unsaved() ? "Not saved" : "";
    const float more = state.empty() ? 0.0F : widgets::text_width(state, widgets::small_size) +
                                                  px(10.0F);
    const std::string name = widgets::elided(
        desk_.path().empty() ? "New script" : run_layer::file_name(desk_.path()),
        (beside ? all - buttons - gap : all) - more, widgets::group_size, Weight::SemiBold);
    const float middle = at.y + ImGui::GetFrameHeight() * 0.5F;
    widgets::words_at(at.x + px(2.0F), middle, name, widgets::group_size, palette::text,
                      Weight::SemiBold);
    if (!desk_.path().empty())
    {
        widgets::tip(desk_.path().c_str());
    }
    if (!state.empty())
    {
        widgets::words_at(at.x + px(12.0F) +
                              widgets::text_width(name, widgets::group_size, Weight::SemiBold),
                          middle, state, widgets::small_size, palette::warning);
    }
    widgets::place(beside ? at.x + all - buttons : at.x,
                   beside ? at.y : at.y + ImGui::GetFrameHeight());
    if (widgets::button("Examples"))
    {
        examples_.clear();
        for (const std::string& path : script_files(scripts_))
        {
            const std::string text = read_script(path).text;
            examples_.push_back({path, first_comment(text),
                                 script_fits(text, run.run->scene().now())});
        }
        ImGui::OpenPopup("script choices");
    }
    ImGui::SetNextWindowPos(
        ImVec2(std::max(std::min(ImGui::GetItemRectMin().x,
                                 ImGui::GetIO().DisplaySize.x - px(448.0F)),
                        0.0F),
               ImGui::GetItemRectMax().y + px(4.0F)));
    widgets::tip("Begin with a script that is there already");
    script_choices(run);
    ImGui::SameLine();
    if (widgets::button("Open"))
    {
        actions.open_file = true;
        actions.pause = true;
    }
    widgets::tip("A script from a file (.lua)");
    ImGui::SameLine();
    if (widgets::button("Save script"))
    {
        save_script(actions);
    }
    widgets::tip("The text as a file (.lua). Ctrl+S does it while you type here");
}

void Interface::script_choices(const RunView& run)
{
    ImGui::SetNextWindowSizeConstraints(ImVec2(px(320.0F), 0.0F), ImVec2(px(440.0F), FLT_MAX));
    if (!ImGui::BeginPopup("script choices"))
    {
        return;
    }
    const auto row = [](const std::string& name, const std::string& words, bool fits = true) {
        const bool pressed = widgets::menu_row(name.c_str(), Icon::None, {}, fits);
        ImGui::PushTextWrapPos(px(420.0F));
        ImGui::Indent(px(38.0F)); // under the name
        widgets::small(fits ? words : "Not for this scene. " + words);
        ImGui::Unindent(px(38.0F));
        ImGui::Spacing();
        ImGui::PopTextWrapPos();
        if (pressed)
        {
            ImGui::CloseCurrentPopup();
        }
        return pressed;
    };
    if (row("A short one for this scene", "A few lines to change, with numbers in boxes."))
    {
        open_script(first_script(run.run->scene().start()), {});
    }
    for (const Example& example : examples_)
    {
        if (row(script_name(example.path), example.words, example.fits))
        {
            open_script_file(example.path);
        }
    }
    ImGui::EndPopup();
}

// The numbers that it offers with param(), two to a line where there is room.
void Interface::script_numbers()
{
    const std::vector<malloy::script::Parameter>& all = desk_.parameters();
    if (all.empty())
    {
        return;
    }
    const float width = ImGui::GetContentRegionAvail().x;
    const float gap = px(14.0F);
    const std::size_t columns = width >= px(430.0F) ? 2 : 1;
    const float column = std::min(
        (width - gap * static_cast<float>(columns - 1)) / static_cast<float>(columns), px(330.0F));
    const float field_width = std::min(px(112.0F), column * 0.5F);
    const float row = ImGui::GetFrameHeight() + px(4.0F);
    const std::size_t rows = (all.size() + columns - 1) / columns;
    const float high = row * static_cast<float>(std::min<std::size_t>(rows, 4));
    if (ImGui::BeginChild("script numbers", ImVec2(0.0F, high), ImGuiChildFlags_NavFlattened))
    {
        const ImVec2 at = ImGui::GetCursorScreenPos();
        std::optional<malloy::script::Chosen> chosen; // when the list has been gone through
        for (std::size_t i = 0; i < all.size(); ++i)
        {
            const malloy::script::Parameter& number = all[i];
            const float x = at.x + static_cast<float>(i % columns) * (column + gap);
            const float y = at.y + static_cast<float>(i / columns) * row;
            widgets::words_at(x + px(2.0F), y + ImGui::GetFrameHeight() * 0.5F,
                              widgets::elided(number.name, column - field_width - px(8.0F),
                                              widgets::small_size),
                              widgets::small_size, palette::secondary);
            std::string about = number.name;
            about += number.low && number.high
                         ? ", from " + run_layer::format_number(*number.low) + " to " +
                               run_layer::format_number(*number.high)
                     : number.low ? ", at least " + run_layer::format_number(*number.low)
                                  : std::string{};
            about += ". The script has " + run_layer::format_number(number.start) + '.';
            widgets::tip(about.c_str());
            widgets::place(x + column - field_width, y);
            widgets::NumberField field;
            const std::string id = "##number " + number.name;
            field.id = id.c_str();
            field.value = number.value;
            field.width = field_width;
            field.step = number.whole ? 0.1
                                      : std::max(std::abs(number.start), 1e-3) * 0.005;
            field.state = number.value == number.start ? widgets::FieldState::Plain
                                                       : widgets::FieldState::Edited;
            const widgets::NumberEdit edit = widgets::number_field(field);
            if (edit.value)
            {
                chosen = {number.name, number.whole ? std::round(*edit.value) : *edit.value};
            }
        }
        if (chosen && std::isfinite(chosen->value))
        {
            desk_.choose(chosen->name, chosen->value);
        }
    }
    ImGui::EndChild();
}

// What it came to: why it stopped, or how much it makes, and the lines it printed.
void Interface::script_said(const RunView& run, float height)
{
    if (!ImGui::BeginChild("script said", ImVec2(0.0F, height), ImGuiChildFlags_NavFlattened))
    {
        ImGui::EndChild();
        return;
    }
    const std::optional<malloy::script::Result>& result = desk_.result();
    const double running = desk_.running() ? ImGui::GetTime() - desk_.running_since() : 0.0;
    const std::vector<malloy::script::Error>& errors =
        script_errors_.empty() && result ? result->errors : script_errors_;
    if (running > slow)
    {
        widgets::small("It is running, for " + run_layer::format_number(std::floor(running)) +
                       " s so far. It is stopped after 5 s.");
    }
    else if (!errors.empty())
    {
        const malloy::script::Error& error = errors.front();
        const float room = ImGui::GetContentRegionAvail().x;
        const bool show = error.line > 0 && room > px(260.0F);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + room -
                               (show ? widgets::button_width("Show it") + px(10.0F) : 0.0F));
        const ImVec2 at = ImGui::GetCursorScreenPos();
        widgets::small(sentence(describe(error)), palette::error);
        ImGui::PopTextWrapPos();
        const float under = ImGui::GetItemRectMax().y;
        if (show)
        {
            widgets::place(at.x + room - widgets::button_width("Show it"), at.y);
            if (widgets::button("Show it"))
            {
                script_show_ = error.line;
            }
            widgets::place(at.x, std::max(under, ImGui::GetItemRectMax().y) + px(2.0F));
            ImGui::Dummy(ImVec2(1.0F, 0.0F));
        }
    }
    else if (result)
    {
        widgets::small(
            result->made.empty()
                ? "It makes nothing yet."
                : "It makes " + count_of(result->made.size()) +
                      (run.script_last ? "." : ", which come into the scene when you add them."));
    }
    if (result)
    {
        for (const std::string& line : result->output)
        {
            widgets::small(line, palette::text);
        }
    }
    widgets::end_text_area();
}

void Interface::script_foot(const RunView& run, Actions& actions)
{
    widgets::divider();
    const std::optional<malloy::script::Result>& result = desk_.result();
    const bool ready = desk_.current() && result->ok() && !result->made.empty();
    const bool can = ready || !desk_.current();
    const char* const act = run.script_last ? "Make it again" : "Add to the scene";
    if (widgets::button(act, can, widgets::ButtonKind::Primary, Icon::Add))
    {
        script_wanted_ = run.script_last;
        desk_.hurry();
    }
    widgets::tip(run.script_last
                     ? "Takes out what it added last and adds what it makes now, at the same step "
                       "(Ctrl+Enter)"
                     : "Adds all it makes, as one change that Undo takes out again (Ctrl+Enter)");
    if (run.script_last)
    {
        widgets::same_line_if_fits(widgets::button_width("Add more"));
        if (widgets::button("Add more", ready))
        {
            actions.add_script = Actions::AddScript{result->made, false};
        }
        widgets::tip("Leaves what it added last and adds these too");
    }
    if (desk_.chosen())
    {
        widgets::same_line_if_fits(widgets::button_width("Numbers of the script"));
        if (widgets::button("Numbers of the script"))
        {
            desk_.put_back();
        }
        widgets::tip("Puts the boxes back to what the script has itself");
    }
    // Not behind a question, or under a hand.
    const bool free = !any_popup() && !asks() && !next_script_ && !path_open_ && !help_open_ &&
                      press_ != Press::Handle;
    if (script_wanted_ && desk_.current() && free)
    {
        const bool again = *script_wanted_;
        script_wanted_.reset();
        if (ready && again && !run.script_last)
        {
            script_said_ = Said{"The scene was changed while it ran, so nothing was added.", true,
                                0.0};
        }
        else if (ready)
        {
            actions.add_script = Actions::AddScript{result->made, again};
        }
    }
    if (!script_said_.text.empty() && (script_said_.bad || ImGui::GetTime() < script_said_.until))
    {
        widgets::small(widgets::elided(script_said_.text, ImGui::GetContentRegionAvail().x,
                                       widgets::small_size),
                       script_said_.bad ? palette::error : palette::secondary);
        widgets::tip(script_said_.text.c_str());
    }
    else
    {
        ImGui::Dummy(ImVec2(1.0F, widgets::line_height(widgets::small_size)));
    }
}

void Interface::take_script(std::size_t added, std::vector<malloy::script::Error> errors)
{
    script_errors_ = std::move(errors);
    script_said_ = script_errors_.empty()
                       ? Said{"Added " + count_of(added) + ". Undo takes them out again.", false,
                              ImGui::GetTime() + 8.0}
                       : Said{};
}

// --- its file -----------------------------------------------------------------------

void Interface::load_script(std::string text, std::string path)
{
    desk_.load(std::move(text), std::move(path));
    script_said_ = Said{};
    script_errors_.clear();
    script_wanted_.reset();
    next_script_.reset();
}

void Interface::open_script(std::string text, std::string path)
{
    if (desk_.loads() > 0 && desk_.unsaved())
    {
        next_script_ = NextScript{std::move(text), std::move(path)};
        pause_wanted_ = true;
        return;
    }
    load_script(std::move(text), std::move(path));
}

void Interface::open_script_file(const std::string& path)
{
    if (runs_ == 0)
    {
        refuse(Problem{path, "A script adds things to a scene",
                       "Begin or open a scene first, and then open the script."});
        return;
    }
    ScriptFile file = read_script(path);
    tab_ = Tab::Script;
    start_open_ = false;
    if (!file.error.empty())
    {
        script_said_ = Said{"The script could not be opened. " + sentence(file.error), true, 0.0};
        return;
    }
    open_script(std::move(file.text), path);
}

// What is beside the program stays as it came, as its scenes do.
void Interface::save_script(Actions& actions)
{
    const std::string& path = desk_.path();
    if (!path.empty() && !came_with_the_program(path, scripts_))
    {
        actions.save_to = SaveTo{path, true, SaveKind::Script};
        return;
    }
    actions.save_as =
        SaveAs{path.empty() ? "script.lua" : run_layer::file_name(path), SaveKind::Script};
    actions.pause = true;
}
} // namespace viewer
