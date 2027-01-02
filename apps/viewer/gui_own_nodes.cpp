#include "gui.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

#include <imgui.h>
#include <imgui_internal.h>

#include <malloy/nodes/change.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/scenario/load.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "node_map.hpp"
#include "palette.hpp"

// Nodes that people make themselves (docs/17): one from chosen boxes or from a typed formula,
// what can change in it, what is inside it, and where it is kept. Every change is an edit of the
// graph, as in gui_nodes.cpp, and counts for each use of the node.
namespace viewer
{
namespace run_layer = malloy::scenario;
using nodes_layer::Body;
using nodes_layer::Definition;
using nodes_layer::Kind;
using nodes_layer::Node;
using nodes_layer::Port;

namespace
{
constexpr const char* no_limit = "no limit";

std::string times(std::size_t count)
{
    return count == 1 ? "once" : count == 2 ? "twice" : grouped(count) + " times";
}

std::string limit_text(double value)
{
    return std::isfinite(value) ? run_layer::format_exact(value) : std::string{};
}

// A wire or a typed number that waits for an input or output that was taken away.
bool hangs_on(const nodes_layer::Graph& graph, const std::string& id, int port)
{
    const auto uses = [&](int number) {
        const auto node = graph.nodes.find(number);
        return node != graph.nodes.end() && node->second.kind == Kind::Mine &&
               node->second.word == id;
    };
    return std::any_of(graph.nodes.begin(), graph.nodes.end(),
                       [&](const auto& each) {
                           return uses(each.first) && each.second.values.contains(port);
                       }) ||
           std::any_of(graph.links.begin(), graph.links.end(),
                       [&](const nodes_layer::Link& link) {
                           return (uses(link.from) && link.out == port) ||
                                  (uses(link.to) && link.in == port);
                       });
}

bool hangs_on(const nodes_layer::Document& document, const std::string& id, int port)
{
    return hangs_on(document.graph, id, port) ||
           std::any_of(document.definitions.begin(), document.definitions.end(),
                       [&](const auto& each) { return hangs_on(each.second.graph, id, port); });
}

// Whether a formula of the node has this word in it.
bool in_a_formula(const Definition& definition, const std::string& word)
{
    return std::any_of(definition.formulas.begin(), definition.formulas.end(),
                       [&](const auto& each) {
                           const auto words = nodes_layer::unknown_words(each.second, {});
                           return std::find(words.begin(), words.end(), word) != words.end();
                       });
}

// Boxes that are called what the node was called go by its new name. One that somebody gave a
// name of its own keeps that.
void boxes_follow(nodes_layer::Document& document, const std::string& id, const std::string& was,
                  const std::string& now)
{
    std::vector<std::string> places{""};
    for (const auto& [place, definition] : document.definitions)
    {
        places.push_back(place);
    }
    for (const std::string& place : places)
    {
        std::vector<int> boxes;
        const nodes_layer::Graph* const graph = nodes_layer::graph_at(document, place);
        for (const auto& [number, node] :
             graph == nullptr ? std::map<int, Node>{} : graph->nodes)
        {
            if (node.kind == Kind::Mine && node.word == id && node.name == was)
            {
                boxes.push_back(number);
            }
        }
        for (const int number : boxes)
        {
            nodes_layer::rename_node(document, place, number, now);
        }
    }
}

// Words of the last formula that the new one does not have go, unless somebody has given them a
// unit, a number or a wire: those wait for a press on their cross.
std::string drop_untouched(nodes_layer::Document& document, const std::string& id,
                           nodes_layer::Allowed& allowed)
{
    const Definition definition = document.definitions.at(id);
    const Port untouched;
    for (const Port& port : definition.ports)
    {
        if (port.out || port.gone || in_a_formula(definition, port.word) || !port.unit.empty() ||
            port.start != 1.0 || port.lowest != untouched.lowest ||
            port.highest != untouched.highest || port.label != port.word ||
            hangs_on(document, id, port.number))
        {
            continue;
        }
        if (std::string bad = nodes_layer::remove_port(document, id, port.number, allowed);
            !bad.empty())
        {
            return bad;
        }
    }
    return {};
}
} // namespace

// --- inside one -----------------------------------------------------------------------------

// What comes into the graph of a node, at its left, and what goes out, at its right. They stand
// for the dots that the node has from outside.
void Interface::edge_box(bool comes_in)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const Definition& definition = held->definitions.at(here());
    const ed::NodeId id{static_cast<std::uintptr_t>(comes_in ? in_box : out_box)};
    const float wide = px(edge_width);
    const float row = ImGui::GetFrameHeight() + px(row_gap);
    ed::PushStyleColor(ed::StyleColor_NodeBg, widgets::color_vector(palette::node_edge));
    ed::PushStyleColor(ed::StyleColor_NodeBorder, widgets::color_vector(palette::node_own));
    ed::BeginNode(id);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(wide, px(title_height)));
    map.hint(comes_in ? "What this node takes, as others see it"
                      : "What this node gives, as others see it");
    widgets::words_at(at.x + px(side), at.y + px(title_height) * 0.5F, comes_in ? "In" : "Out",
                      widgets::text_size, palette::text, Weight::SemiBold);
    float y = at.y + px(title_height) + px(2.0F);
    const auto line = [&](const std::string& label, int number, bool things, bool last) {
        const float middle = y + ImGui::GetFrameHeight() * 0.5F;
        const std::string name = last ? std::string{"more of "} + (comes_in ? "In" : "Out")
                                      : "end " + std::to_string(number);
        widgets::place(at.x + px(side), y);
        const bool pressed =
            ImGui::InvisibleButton(("##" + name).c_str(),
                                   ImVec2(wide - px(2.0F * side), ImGui::GetFrameHeight()),
                                   ImGuiButtonFlags_EnableNav);
        map.keyboard();
        const bool lit = ImGui::IsItemHovered() || ImGui::IsItemActive();
        map.hint(last        ? "Pull a wire from or to this dot for another one"
                 : comes_in  ? "Its name, unit and range"
                             : "Pull a wire here, or press to choose what goes out");
        if (pressed && !last && !comes_in)
        {
            map.ask("node sources", 0, number);
        }
        else if (pressed)
        {
            about_node(here(), 0);
        }
        const std::string shown =
            widgets::elided(label, wide - px(2.0F * side), widgets::small_size);
        const float from = comes_in ? at.x + wide - px(side) - widgets::text_width(shown, widgets::small_size)
                                    : at.x + px(side);
        widgets::words_at(from, middle, shown, widgets::small_size,
                          lit    ? palette::focus
                          : last ? palette::secondary
                                 : palette::text);
        map.end_dot({0, number, comes_in}, comes_in ? at.x + wide : at.x, middle,
                    last     ? palette::disabled
                    : things ? palette::wire_things
                             : palette::wire_number);
        y += row;
    };
    for (const Port& port : definition.ports)
    {
        if (port.out != comes_in && !port.gone)
        {
            line(port.label, port.number, port.things, false);
        }
    }
    line("Another one", new_port, false, true);
    widgets::place(at.x, y);
    ImGui::Dummy(ImVec2(wide, px(2.0F)));
    ed::EndNode();
    ed::PopStyleColor(2);
}

// They cannot be moved: left of all boxes and right of them.
void Interface::place_edges(const nodes_layer::Graph& graph)
{
    if (here().empty() || (graph.nodes.empty() && node_map_->edges_at == here()))
    {
        return; // with the last box gone they stay where they are
    }
    node_map_->edges_at = here();
    constexpr double apart = 70.0;
    double left = 0.0;
    double right = 0.0;
    double top = 0.0;
    bool first = true;
    for (const auto& [number, node] : graph.nodes)
    {
        left = first ? node.x : std::min(left, node.x);
        right = first ? node.x + box_width : std::max(right, node.x + box_width);
        top = first ? node.y : std::min(top, node.y);
        first = false;
    }
    const auto put = [&](int box, double x) {
        const ImVec2 wanted(std::round(static_cast<float>(x) * px(1.0F)),
                            std::round(static_cast<float>(top) * px(1.0F)));
        const ed::NodeId id{static_cast<std::uintptr_t>(box)};
        const ImVec2 now = ed::GetNodePosition(id);
        if (now.x != wanted.x || now.y != wanted.y)
        {
            ed::SetNodePosition(id, wanted);
        }
    };
    put(in_box, left - apart - static_cast<double>(edge_width));
    put(out_box, right + apart);
}

// --- making one -----------------------------------------------------------------------------

void Interface::make_node(const RunView& run, const std::vector<int>& group, Actions& actions)
{
    NodeMap& map = *node_map_;
    std::set<int> inside; // all of them but the end of the graph, which stays outside
    for (const int number : group)
    {
        const auto node = node_desk_.graph().nodes.find(number);
        if (node != node_desk_.graph().nodes.end() && node->second.kind != Kind::Put)
        {
            inside.insert(number);
        }
    }
    nodes_layer::Regrouped made;
    const bool done = change_nodes(actions, [&](nodes_layer::Document& document) {
        made = nodes_layer::make_from(document, here(), inside, "My node",
                                      run.run->scene().start());
        return made.error;
    });
    if (done)
    {
        map.choose = made.node;
        about_node(made.id, made.node);
    }
}

void Interface::make_formula(std::optional<std::pair<double, double>> at, Actions& actions)
{
    NodeMap& map = *node_map_;
    std::string id;
    int number = 0;
    const bool done = change_nodes(actions, [&](nodes_layer::Document& document) {
        Port result;
        result.number = 1;
        result.word = "result";
        result.label = "Result";
        result.out = true;
        std::string bad = nodes_layer::add_formula_node(document, "Formula", {result},
                                                        {{1, "a * b"}}, id);
        bad = bad.empty() ? nodes_layer::add_node(document, here(), Kind::Mine, id, &number) : bad;
        if (bad.empty() && at)
        {
            nodes_layer::move_node(document, here(), number, std::round(at->first),
                                   std::round(at->second));
        }
        return bad;
    });
    if (done)
    {
        map.choose = number;
        about_node(id, number);
    }
}

// --- what it is called and what can change in it --------------------------------------------

void Interface::about_node(const std::string& id, int node)
{
    NodeMap& map = *node_map_;
    map.about = {};
    map.about.id = id;
    map.about.node = node;
    map.wanted = "about a node";
    map.menu_at = ImVec2(layout_.lab.x + layout_.lab.w - px(about_width) - px(12.0F),
                         layout_.lab.y + px(header_height));
}

// A field for one thing that is known about the node. What is typed is used when the field is
// left, and Esc leaves it as it was.
void Interface::about_field(CardField field, int port, const char* hint, const std::string& shown,
                            float width, Actions& actions)
{
    static constexpr std::array<const char*, 8> names{"name",  "line",   "label",   "unit",
                                                      "start", "lowest", "highest", "formula"};
    NodeMap::About& about = node_map_->about;
    const std::string key =
        (port == 0 ? std::string{} : about.key_of(port)) + names[static_cast<std::size_t>(field)];
    std::string text = about.typing && about.typing->key == key ? about.typing->text : shown;
    widgets::text_field(("##about " + key).c_str(), hint, text, width);
    if (ImGui::IsItemActive())
    {
        if (about.typing && about.typing->key != key)
        {
            about.left = std::move(about.typing); // that one is drawn after this one
        }
        about.typing = NodeMap::About::Typed{key, text, shown, field, port};
        return;
    }
    std::optional<NodeMap::About::Typed>& from =
        about.left && about.left->key == key ? about.left : about.typing;
    if (!from || from->key != key)
    {
        return;
    }
    const std::string typed = std::move(from->text);
    from.reset();
    about.wrong.clear();
    if (typed != shown && !ImGui::IsKeyPressed(ImGuiKey_Escape, false))
    {
        about.wrong = use_typed(field, port, typed, actions);
    }
}

// It says what was wrong, or nothing.
std::string Interface::use_typed(CardField field, int number, const std::string& text,
                                 Actions& actions)
{
    NodeMap::About& about = node_map_->about;
    const auto held = node_desk_.held();
    const auto found = held->definitions.find(about.id);
    if (found == held->definitions.end())
    {
        return {};
    }
    const Definition& definition = found->second;
    const std::string& id = definition.id;
    const auto at = std::find_if(definition.ports.begin(), definition.ports.end(),
                                 [&](const Port& each) { return each.number == number; });
    if (field != CardField::Name && field != CardField::Line && at == definition.ports.end())
    {
        return {};
    }
    const auto change = [&](const std::function<std::string(nodes_layer::Document&,
                                                            nodes_layer::Allowed&)>& how) {
        nodes_layer::Allowed allowed = node_allowed_;
        change_nodes(actions,
                     [&](nodes_layer::Document& document) { return how(document, allowed); });
        std::string bad = node_desk_.refusal();
        node_desk_.forget_refusal(); // it stands on the card
        return bad;
    };
    switch (field)
    {
    case CardField::Name:
    case CardField::Line:
        return change([&](auto& document, auto& allowed) {
            const bool name = field == CardField::Name;
            std::string bad = nodes_layer::describe_node(
                document, id, name ? text : definition.name, name ? definition.about : text,
                definition.by, allowed);
            if (bad.empty() && name)
            {
                boxes_follow(document, id, definition.name, text);
            }
            return bad;
        });
    case CardField::Label:
        return change([&](auto& document, auto& allowed) {
            return nodes_layer::rename_port(document, id, number, text, allowed);
        });
    case CardField::Unit: {
        int now = number;
        std::string bad = change([&](auto& document, auto& allowed) {
            return nodes_layer::change_unit(document, own_nodes_.all(), id, number, text,
                                            at->start, allowed, &now);
        });
        about.goes_on(number, now);
        return bad;
    }
    case CardField::Formula:
        return change([&](auto& document, auto& allowed) {
            std::string bad = nodes_layer::set_formula(document, id, number, text, true);
            return bad.empty() ? drop_untouched(document, id, allowed) : bad;
        });
    case CardField::Start:
    case CardField::Lowest:
    case CardField::Highest:
        break;
    }
    constexpr double endless = std::numeric_limits<double>::infinity();
    const std::optional<double> read = text.empty() && field != CardField::Start
                                           ? std::optional{field == CardField::Lowest ? -endless
                                                                                      : endless}
                                           : widgets::read_number(text);
    if (!read)
    {
        return "This is not a number: " + text;
    }
    return change([&](auto& document, auto& allowed) {
        return nodes_layer::set_range(document, id, number,
                                      field == CardField::Start ? *read : at->start,
                                      field == CardField::Lowest ? *read : at->lowest,
                                      field == CardField::Highest ? *read : at->highest, allowed);
    });
}

// A key such as F1 closes the card with the hand still in a field. What was typed there counts.
void Interface::card_closed(Actions& actions)
{
    NodeMap::About& about = node_map_->about;
    for (std::optional<NodeMap::About::Typed>* each : {&about.left, &about.typing})
    {
        if (!*each)
        {
            continue;
        }
        const NodeMap::About::Typed typed = std::move(**each);
        each->reset();
        const std::string bad =
            typed.text == typed.shown
                ? std::string{}
                : use_typed(typed.field, typed.port, typed.text, actions);
        if (!bad.empty())
        {
            nodes_said_ = Said{bad, true, 0.0};
        }
    }
}

void Interface::about_popup(Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const auto found = held->definitions.find(map.about.id);
    if (found == held->definitions.end() || found->second.body == Body::Grey)
    {
        ImGui::CloseCurrentPopup();
        return;
    }
    const Definition& definition = found->second;
    const std::string id = definition.id;
    const float all = ImGui::GetContentRegionAvail().x;
    const float label = px(86.0F);
    const float left = ImGui::GetCursorScreenPos().x;
    const auto row = [&](const char* name) {
        const float y = ImGui::GetCursorScreenPos().y;
        widgets::words_at(left, y + ImGui::GetFrameHeight() * 0.5F, name, widgets::small_size,
                          palette::secondary);
        widgets::place(left + label, y);
    };
    widgets::heading(definition.body == Body::Graph      ? "A node made of nodes"
                     : definition.body == Body::Formulas ? "A node made of a formula"
                                                         : "A node made of a script");
    const std::size_t uses = nodes_layer::uses_of(*held, id);
    if (uses > 1)
    {
        widgets::small_wrapped("It is used " + times(uses) +
                               " here, and what you change counts for all of them.");
    }
    row("Name");
    about_field(CardField::Name, 0, "", definition.name, all - label, actions);
    row("In a line");
    about_field(CardField::Line, 0, "What it does", definition.about, all - label, actions);
    if (definition.body == Body::Formulas)
    {
        about_formulas(definition, actions);
    }
    about_inputs(definition, actions);
    if (definition.body == Body::Graph)
    {
        about_more(definition, actions);
    }
    if (!map.about.wrong.empty())
    {
        ImGui::Spacing();
        widgets::wrapped(map.about.wrong, palette::error);
    }
    widgets::divider();
    about_kept(definition, actions);
    widgets::same_line_if_fits(widgets::button_width("Save to a file"));
    if (widgets::button("Save to a file"))
    {
        save_node(id, actions);
        ImGui::CloseCurrentPopup();
    }
    widgets::tip("A file (.mnode) that somebody else can open");
    widgets::same_line_if_fits(widgets::button_width("Done"));
    if (widgets::button("Done", true, widgets::ButtonKind::Primary))
    {
        ImGui::CloseCurrentPopup();
    }
}

// Whether it is in My nodes too, and then whether the two are the same. Neither changes the
// other by itself.
void Interface::about_kept(const Definition& definition, Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const std::string id = definition.id;
    const auto keep = [&](const char* label) {
        if (widgets::button(label))
        {
            map.about.wrong = own_nodes_.keep(held->definitions, id);
            nodes_said_ = map.about.wrong.empty()
                              ? Said{definition.name + " is in My nodes, for every scene", false,
                                     ImGui::GetTime() + 8.0}
                              : nodes_said_;
        }
    };
    if (!own_nodes_.unreadable().empty())
    {
        widgets::small_wrapped("My nodes could not be read, and so they are left alone: " +
                                   own_nodes_.unreadable(),
                               palette::warning);
        return;
    }
    if (!own_nodes_.all().contains(id))
    {
        keep("Keep in My nodes");
        widgets::tip("It is then in the list of every scene on this computer.");
        return;
    }
    const nodes_layer::Shared kept = nodes_layer::copy_of(own_nodes_.all(), id);
    const auto compared =
        nodes_layer::compare(held->definitions, kept.definitions, node_allowed_);
    if (std::all_of(compared.begin(), compared.end(), [](const nodes_layer::Compared& each) {
            return each.found == nodes_layer::Found::Same;
        }))
    {
        if (widgets::button("Take out of My nodes"))
        {
            map.about.wrong = own_nodes_.take_out(id);
        }
        widgets::tip("It stays in this scene, and in every other one that uses it.");
        return;
    }
    widgets::small("The one in My nodes is another version.");
    keep("Put this one there");
    widgets::tip("It takes the place of the one in My nodes. Scenes that use that one keep it.");
    const bool fits = std::all_of(compared.begin(), compared.end(),
                                  [](const nodes_layer::Compared& each) {
                                      return each.can_replace;
                                  });
    widgets::same_line_if_fits(widgets::button_width("Use that one here"));
    if (widgets::button("Use that one here", fits))
    {
        change_nodes(actions, [&](nodes_layer::Document& document) {
            return nodes_layer::take_in(document.definitions, kept, nodes_layer::Choice::UseNew)
                .error;
        });
        map.about.wrong = node_desk_.refusal();
        node_desk_.forget_refusal();
    }
    widgets::tip(fits ? "It takes the place of this one, wherever this scene uses it."
                      : "It cannot take the place of this one: its numbers mean other things.");
}

void Interface::about_inputs(const Definition& definition, Actions& actions)
{
    NodeMap& map = *node_map_;
    const std::string id = definition.id;
    const auto change = [&](const std::function<std::string(nodes_layer::Document&,
                                                            nodes_layer::Allowed&)>& how) {
        nodes_layer::Allowed allowed = node_allowed_;
        change_nodes(actions,
                     [&](nodes_layer::Document& document) { return how(document, allowed); });
        std::string bad = node_desk_.refusal();
        node_desk_.forget_refusal();
        return bad;
    };
    const float edge = ImGui::GetCursorScreenPos().x;
    // What the formula calls it stands before what the box calls it.
    const float word = definition.body == Body::Formulas ? px(46.0F) : 0.0F;
    const float left = edge + word;
    const float all = ImGui::GetContentRegionAvail().x - word;
    const float gap = px(6.0F);
    const float out = px(28.0F); // the button that takes it out
    const float name = px(128.0F);
    const float unit = px(96.0F);
    const float cell = (all - name - unit - out - 5.0F * gap) / 3.0F;
    const auto x_of = [&](int column) {
        return left + (column == 0   ? 0.0F
                       : column == 1 ? name + gap
                                     : name + unit + 2.0F * gap +
                                           static_cast<float>(column - 2) * (cell + gap));
    };
    const auto titles = [&](std::initializer_list<const char*> words) {
        ImGui::Spacing();
        const float y = ImGui::GetCursorScreenPos().y;
        int column = 0;
        for (const char* const each : words)
        {
            widgets::words_at(x_of(column++), y + px(8.0F), each, widgets::small_size,
                              palette::secondary);
        }
        widgets::place(edge, y + px(19.0F));
    };
    bool first = true;
    std::vector<Port> gone; // only what something still hangs on, for the rest can be undone
    for (const Port& port : definition.ports)
    {
        // One that is called what another one is called now cannot come back beside it.
        const bool taken = std::any_of(
            definition.ports.begin(), definition.ports.end(), [&](const Port& each) {
                return !each.gone && each.out == port.out &&
                       (each.label == port.label || (!port.word.empty() && each.word == port.word));
            });
        if (port.gone && !taken && hangs_on(node_desk_.document(), id, port.number))
        {
            gone.push_back(port);
        }
        if (port.out || port.gone)
        {
            continue;
        }
        if (first)
        {
            titles({"What can change", "Unit", "Starts at", "Lowest", "Highest"});
            first = false;
        }
        const std::string key = map.about.key_of(port.number);
        const float y = ImGui::GetCursorScreenPos().y;
        if (word > 0.0F)
        {
            widgets::words_at(edge, y + ImGui::GetFrameHeight() * 0.5F,
                              widgets::elided(port.word, word - gap, widgets::small_size),
                              widgets::small_size, palette::text, Weight::Medium);
            widgets::place(left, y);
        }
        about_field(CardField::Label, port.number, "", port.label, name, actions);
        if (port.things)
        {
            widgets::words_at(x_of(1), y + ImGui::GetFrameHeight() * 0.5F, "things",
                              widgets::small_size, palette::secondary);
        }
        else
        {
            widgets::place(x_of(1), y);
            about_field(CardField::Unit, port.number, "none", port.unit, unit, actions);
            widgets::tip("Such as m, kg, m/s or kg/m^3. Another unit makes it another input: what "
                         "was typed there in the old one is not read in the new one.");
            widgets::place(x_of(2), y);
            about_field(CardField::Start, port.number, "", run_layer::format_exact(port.start),
                        cell, actions);
            widgets::place(x_of(3), y);
            about_field(CardField::Lowest, port.number, no_limit, limit_text(port.lowest), cell,
                        actions);
            if (port.above)
            {
                widgets::tip("It has to be more than this. The number itself does not count.");
            }
            widgets::place(x_of(4), y);
            about_field(CardField::Highest, port.number, no_limit, limit_text(port.highest), cell,
                        actions);
        }
        if (definition.body == Body::Graph ||
            (definition.body == Body::Formulas && !in_a_formula(definition, port.word)))
        {
            widgets::place(left + all - out, y + (ImGui::GetFrameHeight() - out) * 0.5F);
            ImGui::PushID(key.c_str()); // the same while the unit is changed by this very press
            if (widgets::icon_button({"Take it away", Icon::Close, nullptr, port.label.c_str(), 28.0F}))
            {
                map.about.wrong = change([&](auto& document, auto& allowed) {
                    return nodes_layer::remove_port(document, id, port.number, allowed);
                });
            }
            ImGui::PopID();
        }
        widgets::place(edge, y + ImGui::GetFrameHeight() + px(row_gap));
    }
    first = true;
    for (const Port& port : definition.ports)
    {
        if (!port.out || port.gone || definition.body == Body::Formulas)
        {
            continue; // the formulas name their own
        }
        if (first)
        {
            titles({"What it gives"});
            first = false;
        }
        about_field(CardField::Label, port.number, "", port.label, name, actions);
    }
    if (gone.empty())
    {
        return;
    }
    titles({"Taken away, with what hung on it"});
    for (const Port& port : gone)
    {
        const std::string words =
            widgets::named("Bring back " + port.label, std::to_string(port.number));
        if (widgets::button(words.c_str()))
        {
            map.about.wrong = change([&](auto& document, auto& allowed) {
                return nodes_layer::bring_back(document, id, port.number, allowed);
            });
            map.about.began_as.clear(); // its number is its own again
        }
    }
}

// The numbers inside that nobody can change from outside yet, each with what it is now.
void Interface::about_more(const Definition& definition, Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const std::string id = definition.id;
    struct Inner
    {
        int node{0};
        int input{0};
        std::string name;
        std::string value;
    };
    std::vector<Inner> inner;
    for (const auto& [number, node] : definition.graph.nodes)
    {
        const std::vector<Port>* ports = nullptr;
        if (node.kind == Kind::Mine)
        {
            const auto used = held->definitions.find(node.word);
            ports = used == held->definitions.end() ? nullptr : &used->second.ports;
        }
        else if (node.kind != Kind::Grey)
        {
            ports = &nodes_layer::info(node.kind).ports;
        }
        for (const Port& port : ports == nullptr ? std::vector<Port>{} : *ports)
        {
            const bool wired =
                std::any_of(definition.graph.links.begin(), definition.graph.links.end(),
                            [&, at = number](const nodes_layer::Link& link) {
                                return link.to == at && link.in == port.number;
                            });
            if (port.out || port.things || port.gone || wired)
            {
                continue;
            }
            const double value = node.values.contains(port.number)
                                     ? node.values.at(port.number)
                                     : nodes_layer::start_of(node, port);
            inner.push_back({number, port.number,
                             node.kind == Kind::Number ? node.name : node.name + ": " + port.label,
                             run_layer::format_number(value)});
        }
    }
    if (inner.empty())
    {
        return;
    }
    ImGui::Spacing();
    if (!map.about.more)
    {
        if (widgets::button("Let more of it change", true, widgets::ButtonKind::Plain, Icon::Add))
        {
            map.about.more = true;
        }
        widgets::tip("The numbers inside that stay as they are until now");
        return;
    }
    widgets::small("Press what can change from outside too");
    for (const Inner& each : inner)
    {
        const std::string row = widgets::named(
            each.name, "inner " + std::to_string(each.node) + ' ' + std::to_string(each.input));
        if (!widgets::menu_row(row.c_str(), Icon::Add, each.value))
        {
            continue;
        }
        change_nodes(actions, [&](nodes_layer::Document& document) {
            nodes_layer::Link wire{0, new_port, each.node, each.input};
            std::string bad = add_end(document, id, wire);
            return bad.empty() ? nodes_layer::make_link(document, id, wire) : bad;
        });
        map.about.wrong = node_desk_.refusal();
        node_desk_.forget_refusal();
        break;
    }
}

// Each result has its line. Words that are no input yet become one.
void Interface::about_formulas(const Definition& definition, Actions& actions)
{
    NodeMap& map = *node_map_;
    for (const Port& port : definition.ports)
    {
        const auto formula = definition.formulas.find(port.number);
        if (!port.out || port.gone || formula == definition.formulas.end())
        {
            continue;
        }
        const float left = ImGui::GetCursorScreenPos().x;
        const float all = ImGui::GetContentRegionAvail().x;
        const float y = ImGui::GetCursorScreenPos().y + px(6.0F);
        const float label = px(86.0F);
        const float unit = px(84.0F);
        widgets::place(left, y);
        about_field(CardField::Label, port.number, "", port.label, label - px(6.0F), actions);
        widgets::place(left + label, y);
        about_field(CardField::Formula, port.number, "a * b", formula->second,
                    all - label - unit - px(6.0F), actions);
        widgets::tip("Such as sqrt(G * M / r). A word that is new becomes something that can "
                     "change, with a unit of its own.");
        widgets::place(left + all - unit, y);
        about_field(CardField::Unit, port.number, "no unit", port.unit, unit, actions);
        widgets::tip("The unit of the result, such as m/s. The formula has to give this one.");
        widgets::place(left, y + ImGui::GetFrameHeight() + px(4.0F));
        if (const std::string* const value = node_desk_.shown(map.about.node, port.number))
        {
            widgets::words_at(left + label + px(2.0F), y + ImGui::GetFrameHeight() + px(11.0F),
                              "gives " + *value, widgets::small_size, palette::known,
                              Weight::Medium);
            widgets::place(left, y + ImGui::GetFrameHeight() + px(22.0F));
        }
        else if (std::string why = node_desk_.trouble(map.about.node, port.number); !why.empty())
        {
            const std::string known = "The formula for " + port.label + ": "; // it is this line
            const std::size_t at = why.find(known);
            why = at == std::string::npos ? why : why.substr(at + known.size());
            widgets::wrapped(why, palette::error);
        }
    }
}

// --- where it is kept -----------------------------------------------------------------------

void Interface::own_node_menu(const Node& node, const nodes_layer::Document& document,
                              Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto found = document.definitions.find(node.word);
    if (found == document.definitions.end() || found->second.body == Body::Grey)
    {
        return;
    }
    const Definition& definition = found->second;
    widgets::divider();
    if (definition.body == Body::Graph && widgets::menu_row("Look inside", Icon::Nodes))
    {
        map.enter = node.number;
        ImGui::CloseCurrentPopup();
    }
    if (widgets::menu_row("Its name and what can change", Icon::Mine))
    {
        about_node(definition.id, node.number);
        ImGui::CloseCurrentPopup();
    }
    if (nodes_layer::uses_of(document, definition.id) > 1)
    {
        if (widgets::menu_row("Make this one different", Icon::Copies))
        {
            std::string id;
            const bool done = change_nodes(actions, [&](nodes_layer::Document& now) {
                nodes_layer::Allowed allowed = node_allowed_;
                return nodes_layer::make_own_copy(now, here(), node.number, allowed, id);
            });
            if (done)
            {
                about_node(id, node.number);
            }
            ImGui::CloseCurrentPopup();
        }
        widgets::tip("It becomes a node of its own, and what you change in it does not count for "
                     "the others any more.");
    }
    if (definition.body == Body::Graph)
    {
        if (widgets::menu_row("Put what is inside in its place", Icon::None))
        {
            change_nodes(actions, [&](nodes_layer::Document& now) {
                return nodes_layer::open_up(now, here(), node.number).error;
            });
            ImGui::CloseCurrentPopup();
        }
        widgets::tip("The boxes come back, and the scene stays as it is.");
    }
}

void Interface::save_node(const std::string& id, Actions& actions)
{
    const nodes_layer::Document& document = node_desk_.document();
    std::string error;
    node_text_ = nodes_layer::write_shared(document.definitions, id, error);
    if (!error.empty())
    {
        nodes_said_ = Said{"The node could not be saved. " + error, true, 0.0};
        return;
    }
    actions.save_as = SaveAs{node_file_name(document.definitions.at(id).name), SaveKind::Node};
    actions.pause = true;
}

void Interface::open_node_file(const std::string& path)
{
    if (runs_ == 0)
    {
        refuse(Problem{path, "A node belongs to the nodes of a scene",
                       "Begin or open a scene first, and then open the node."});
        return;
    }
    tab_ = Tab::Nodes;
    start_open_ = false;
    NodeFile file = read_node(path);
    if (!file.error.empty())
    {
        nodes_said_ = Said{"The node could not be opened. " + file.error, true, 0.0};
        return;
    }
    node_from_file_ = std::move(file.shared);
}

// What the graph has under the same origin and with other contents, in words.
bool Interface::differs_here(const nodes_layer::Definitions& coming)
{
    NodeMap& map = *node_map_;
    std::vector<std::string> differences;
    bool fits = true;
    std::string name;
    for (const nodes_layer::Compared& each :
         nodes_layer::compare(node_desk_.document().definitions, coming, node_allowed_))
    {
        if (each.found != nodes_layer::Found::Different)
        {
            continue;
        }
        fits = fits && each.can_replace;
        name = name.empty() ? each.name : name;
        differences.push_back(each.name);
        for (const std::string& difference : each.differences)
        {
            differences.push_back("  " + difference);
        }
    }
    if (differences.empty())
    {
        return false; // and a question that is open stays as it is
    }
    map.differences = std::move(differences);
    map.coming_fits = fits;
    map.coming_name = name;
    return true;
}

// The question waits with it, for this graph alone.
void Interface::ask_about(nodes_layer::Shared coming, bool wired)
{
    NodeMap& map = *node_map_;
    map.coming_wired = wired;
    map.coming = std::move(coming);
    map.wanted = "a node that is here already";
    map.menu_at = ImVec2(layout_.lab.x + px(40.0F), layout_.lab.y + px(header_height));
}

void Interface::forget_coming_node()
{
    node_from_file_.reset();
    if (node_map_)
    {
        node_map_->coming.reset(); // and so its question closes
        node_map_->about = {};
    }
}

// A node from a file comes into the graph that is open, or into a new one.
void Interface::take_node(const RunView& run, Actions& actions)
{
    if (!node_from_file_)
    {
        return;
    }
    const nodes_layer::Shared shared = std::move(*node_from_file_);
    node_from_file_.reset();
    if (!node_desk_.unreadable().empty())
    {
        refuse(Problem{{}, "The node cannot go into this graph",
                       "This graph cannot be read. Open another one of this scene first."});
        return;
    }
    if (node_desk_.recipe() != malloy::scene::no_id)
    {
        if (differs_here(shared.definitions))
        {
            ask_about(shared, false);
        }
        else
        {
            bring_in(shared, nodes_layer::Choice::Ask, actions);
        }
        return;
    }
    if (!first_nodes(run.run->scene().start(), false))
    {
        refuse(Problem{{}, "The node cannot be used here",
                       "There are no nodes for this kind of scene yet."});
        return;
    }
    nodes_layer::Document document;
    document.definitions = shared.definitions;
    int made = 0;
    int end = 0;
    std::string bad = nodes_layer::add_node(document, "", Kind::Mine, shared.id, &made);
    bad = bad.empty() ? nodes_layer::add_node(document, "", Kind::Put, "", &end) : bad;
    bad = bad.empty() ? nodes_layer::move_node(document, "", end, box_width + 70.0, 0.0) : bad;
    const std::vector<Port>& ports = shared.definitions.at(shared.id).ports;
    const auto things = std::find_if(ports.begin(), ports.end(), [](const Port& port) {
        return port.out && port.things && !port.gone;
    });
    if (bad.empty() && things != ports.end()) // one that gives numbers builds nothing by itself
    {
        bad = nodes_layer::make_link(document, "",
                                     {made, things->number, end,
                                      nodes_layer::info(Kind::Put).ports.front().number});
    }
    if (!bad.empty())
    {
        refuse(Problem{{}, "The node cannot be used here", bad});
        return;
    }
    actions.edit_nodes = NodeDesk::first(shared.definitions.at(shared.id).name, document);
}

void Interface::coming_popup(Actions& actions)
{
    NodeMap& map = *node_map_;
    if (!map.coming)
    {
        ImGui::CloseCurrentPopup();
        return;
    }
    const nodes_layer::Shared shared = *map.coming;
    widgets::heading("Another " + map.coming_name + " is here already");
    widgets::small_wrapped("They began as the same node and differ in this:");
    for (const std::string& difference : map.differences)
    {
        widgets::small_wrapped(difference);
    }
    ImGui::Spacing();
    std::optional<nodes_layer::Choice> choice;
    if (widgets::button("Keep both", true, widgets::ButtonKind::Primary))
    {
        choice = nodes_layer::Choice::KeepBoth;
    }
    widgets::same_line_if_fits(widgets::button_width("Use the new one"));
    if (widgets::button("Use the new one", map.coming_fits))
    {
        choice = nodes_layer::Choice::UseNew;
    }
    widgets::tip(map.coming_fits
                     ? "It takes the place of the one that is here, in every box that uses it."
                     : "It cannot take the place of the one here: its numbers mean other things.");
    widgets::same_line_if_fits(widgets::button_width("Cancel"));
    const bool leave = widgets::button("Cancel");
    if (choice)
    {
        bring_in(shared, *choice, actions, map.coming_wired);
    }
    if (choice || leave)
    {
        map.coming.reset();
        ImGui::CloseCurrentPopup();
    }
}

void Interface::bring_in(const nodes_layer::Shared& shared, nodes_layer::Choice choice,
                         Actions& actions, bool wired)
{
    NodeMap& map = *node_map_;
    const auto [x, y] = wired ? add_place() : free_place();
    int number = 0;
    const bool done = change_nodes(actions, [&](nodes_layer::Document& document) {
        const nodes_layer::Taken taken =
            nodes_layer::take_in(document.definitions, shared, choice);
        std::string bad = taken.error;
        bad = bad.empty() ? nodes_layer::add_node(document, here(), Kind::Mine, taken.id, &number)
                          : bad;
        if (bad.empty())
        {
            nodes_layer::move_node(document, here(), number, std::round(x), std::round(y));
        }
        if (bad.empty() && wired)
        {
            if (const std::optional<NodeMap::Pulled> from = map.pulled(document))
            {
                map.lay(document, *from, document.definitions.at(taken.id).ports, number);
            }
        }
        return bad;
    });
    if (done)
    {
        map.choose = number;
    }
}
} // namespace viewer
