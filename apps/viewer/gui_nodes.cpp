#include "gui.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

#include <imgui.h>
#include <imgui_internal.h>

#include <malloy/nodes/share.hpp>
#include <malloy/scenario/load.hpp>

#include "gui_parts.hpp"
#include "gui_widgets.hpp"
#include "node_map.hpp"
#include "palette.hpp"

// The Nodes tab (docs/12, section 1; docs/17): the world over the nodes that build things in it,
// as boxes with wires between them. A box is a node, and what it is given stands in it in
// fields like those of a thing. Every edit goes to the recipe of the run, which has the one
// undo (node_desk.hpp), and nothing in the world changes until it is built.
namespace viewer
{
namespace ed = ax::NodeEditor;
namespace nodes_layer = malloy::nodes;
namespace run_layer = malloy::scenario;
using nodes_layer::Graph;
using nodes_layer::Kind;
using nodes_layer::Node;
using nodes_layer::Port;
using widgets::px;

namespace
{
std::string how_many(std::size_t count)
{
    return count == 1 ? "1 thing" : grouped(count) + " things";
}

const Rgb& title_color(Kind kind)
{
    switch (kind)
    {
    case Kind::Number:
    case Kind::Math:
    case Kind::Random:
        return palette::node_number;
    case Kind::World:
    case Kind::Ball:
    case Kind::Box:
    case Kind::Ground:
    case Kind::Particle:
    case Kind::Charge:
    case Kind::Bead:
        return palette::node_maker;
    case Kind::Put:
    case Kind::Grey:
        return palette::node_end;
    case Kind::Mine:
        return palette::node_own;
    default:
        return palette::node_doer;
    }
}

const Rgb& wire_color(bool carries_things)
{
    return carries_things ? palette::wire_things : palette::wire_number;
}

// Whether a graph can do without this input being in sight: a place, a speed or an angle that
// nobody gave. They are behind one row, so that a planet is not ten rows high.
bool can_fold(const Node& node, const Port& port)
{
    if (port.things || port.out || node.kind == Kind::Move || node.kind == Kind::Speed ||
        node.kind == Kind::Mine || node.kind == Kind::Number || node.kind == Kind::Math ||
        nodes_layer::start_of(node, port) != 0.0)
    {
        return false;
    }
    const PortWords words = words_of(node, port);
    return words.unit == "m" || words.unit == "m/s" || words.unit == "rad/s" ||
           port.label.ends_with("(degrees)");
}

bool taken(const Wires& wires, int node, int input)
{
    return std::any_of(wires.begin(), wires.end(), [&](const nodes_layer::Link& link) {
        return link.to == node && link.in == input;
    });
}

// What is drawn of a node, with `wires` that begin or end at it. Of one that nobody here knows
// those are all there is.
std::vector<Port> ports_of(const nodes_layer::Document& document, const Wires& wires,
                           const Node& node)
{
    std::vector<Port> ports;
    if (node.kind == Kind::Mine)
    {
        if (const auto found = document.definitions.find(node.word);
            found != document.definitions.end())
        {
            for (const Port& port : found->second.ports)
            {
                if (!port.gone)
                {
                    ports.push_back(port);
                }
            }
        }
    }
    else if (node.kind != Kind::Grey)
    {
        ports = nodes_layer::info(node.kind).ports;
    }
    const auto need = [&](int number, bool out) {
        if (nodes_layer::find_port(ports, number, out) == nullptr)
        {
            Port port;
            port.number = number;
            port.out = out;
            port.things = true;
            port.gone = true;
            port.label = node.kind == Kind::Grey ? "" : "Not there any more";
            ports.push_back(port);
        }
    };
    for (const nodes_layer::Link& link : wires)
    {
        if (link.to == node.number)
        {
            need(link.in, false);
        }
        if (link.from == node.number)
        {
            need(link.out, true);
        }
    }
    return ports;
}

// What a pixel of a drag is worth.
double step_of(const Port& port, double value)
{
    if (port.whole)
    {
        return std::max(0.1, std::abs(value) * 0.01);
    }
    const double range = port.highest - port.lowest;
    if (std::isfinite(range) && range <= most_filled)
    {
        return range * 0.005;
    }
    return value != 0.0 ? std::abs(value) * 0.01 : 0.01;
}
} // namespace

// --- the whole panel ------------------------------------------------------------------

bool Interface::change_nodes(Actions& actions,
                             const std::function<std::string(nodes_layer::Document&)>& make,
                             const std::string& field)
{
    std::optional<NodeDesk::Edit> edit = node_desk_.edit(make, field);
    if (!edit)
    {
        return false;
    }
    nodes_said_ = Said{};
    actions.edit_nodes = std::move(*edit);
    return true;
}

void Interface::take_nodes(Id recipe, const std::vector<malloy::scene::Problem>& problems)
{
    if (!problems.empty())
    {
        nodes_said_ = Said{malloy::scene::describe(problems.front()), true, 0.0};
    }
    else if (recipe != malloy::scene::no_id)
    {
        node_desk_.open(recipe);
        nodes_said_ = Said{};
    }
}

void Interface::take_built(const nodes_layer::BuiltInto& built)
{
    node_desk_.forget_refusal(); // of a number that is not in it
    if (!built.ok())
    {
        nodes_said_ = Said{"Nothing was built. " +
                               (built.rebuilt.ok() ? malloy::scene::describe(built.problems.front())
                                                   : built.rebuilt.error),
                           true, 0.0};
        return;
    }
    const nodes_layer::Rebuilt& now = built.rebuilt;
    std::string words;
    for (const auto& [count, what] : {std::pair{now.added, "new"}, std::pair{now.changed, "changed"},
                                      std::pair{now.removed, "taken out"}})
    {
        if (count > 0)
        {
            words += (words.empty() ? "" : ", ") + grouped(count) + ' ' + what;
        }
    }
    words = words.empty() ? "Built, and nothing in the scene was different" : "Built: " + words;
    if (now.kept > 0)
    {
        words += ". What you changed by hand stays";
    }
    if (now.unsure > 0)
    {
        words += ". " + how_many(now.unsure) + " could not be compared and stay as they are";
    }
    nodes_said_ = Said{words, false, ImGui::GetTime() + 8.0};
}

void Interface::nodes(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.lab;
    if (r.empty())
    {
        return;
    }
    if (!node_map_)
    {
        node_map_ = std::make_shared<NodeMap>();
    }
    const int refused = node_desk_.refusals();
    nodes_refused_ = nodes_refused_ && !ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
                     (ImGui::IsMouseDown(ImGuiMouseButton_Left) ||
                      ImGui::IsMouseReleased(ImGuiMouseButton_Left));
    node_desk_.look_at(run.run->scene(), runs_, run.run->version());
    if (node_map_->where != here())
    {
        node_map_->where = here();
        node_map_->recipe = malloy::scene::no_id; // and so it is shown as a map of its own
    }
    if (!ImGui::IsAnyItemActive())
    {
        node_desk_.try_it(run.run->scene()); // not at each move of a hand
    }
    const auto held = node_desk_.held(); // an edit below puts another graph in its place
    Ground ground;
    ground.solid = true;
    ground.round = 0.0F;
    begin_region("Nodes", r, ground);
    if (node_desk_.recipe() == malloy::scene::no_id)
    {
        nodes_empty(run, actions);
    }
    else
    {
        nodes_header(run, actions);
        if (!node_desk_.unreadable().empty())
        {
            widgets::place(r.x + px(16.0F), r.y + px(header_height + 8.0F));
            ImGui::PushTextWrapPos(r.w - px(16.0F));
            widgets::wrapped("This graph cannot be shown. " + node_desk_.unreadable() +
                                 " It is kept in the scene as it is.",
                             palette::warning);
            ImGui::PopTextWrapPos();
        }
        else
        {
            nodes_map(actions);
        }
        if (std::exchange(node_map_->leave, false))
        {
            node_desk_.leave();
        }
    }
    take_node(run, actions);
    node_popups(run, actions);
    // What was typed last and refused is not in what would be built. The press of a button hands
    // it in, and only letting go of the button builds.
    if (node_desk_.refusals() != refused)
    {
        nodes_refused_ = ImGui::IsMouseDown(ImGuiMouseButton_Left);
        actions.build_nodes.reset();
    }
    if (nodes_refused_)
    {
        actions.build_nodes.reset();
    }
    note_focus(Part::Nodes);
    ImGui::EndChild();
    nodes_divide();
    nodes_focused_ = node_desk_.recipe() != malloy::scene::no_id &&
                     (focused_part_ == Part::Nodes || focused_part_ == Part::Divide);
}

// The edge between the world and the nodes, which the mouse and the arrow keys move.
void Interface::nodes_divide()
{
    const Rect& r = layout_.divide;
    if (r.empty())
    {
        return;
    }
    Ground ground;
    ground.cover = 0.0F;
    begin_region("Divide", r, ground);
    focus_requested(Part::Divide);
    ImGui::InvisibleButton("The edge over the nodes", ImVec2(r.w, r.h), ImGuiButtonFlags_EnableNav);
    const bool held = ImGui::IsItemActive();
    const bool lit = held || ImGui::IsItemHovered() || ImGui::IsItemFocused();
    if (held || ImGui::IsItemHovered())
    {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
    }
    const float floor = layout_.bar.y;
    if (held && ImGui::IsMouseDown(ImGuiMouseButton_Left) && floor > 0.0F)
    {
        split_ = std::clamp(ImGui::GetIO().MousePos.y / floor, 0.0F, 1.0F);
    }
    if (widgets::focused_item_owns({ImGuiKey_UpArrow, ImGuiKey_DownArrow}))
    {
        const float by = (ImGui::IsKeyPressed(ImGuiKey_DownArrow) ? 0.04F : 0.0F) -
                         (ImGui::IsKeyPressed(ImGuiKey_UpArrow) ? 0.04F : 0.0F);
        // From where it stands, which can be less than was asked for.
        split_ = by == 0.0F ? split_ : std::clamp(layout_.lab.y / floor + by, 0.0F, 1.0F);
    }
    ImDrawList& list = *ImGui::GetWindowDrawList();
    const float y = layout_.lab.y;
    list.AddLine(ImVec2(r.x, y), ImVec2(r.x + r.w, y), widgets::color(palette::edge), px(1.0F));
    const float middle = r.x + r.w * 0.5F;
    list.AddRectFilled(ImVec2(middle - px(22.0F), y - px(2.5F)),
                       ImVec2(middle + px(22.0F), y + px(2.5F)),
                       widgets::color(lit ? palette::focus : palette::edge), px(2.5F));
    note_focus(Part::Divide);
    ImGui::EndChild();
}

namespace
{
bool has_floor(const RunView& run)
{
    return run.run->worlds().count(malloy::scenario::EntityKind::Plane) > 0;
}
} // namespace

// For a scene that has no nodes: what they are, and one or two ways to begin.
void Interface::nodes_empty(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.lab;
    const float width = std::min(r.w - px(32.0F), px(460.0F));
    widgets::place(r.x + px(24.0F), r.y + px(22.0F));
    ImGui::BeginGroup();
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
    widgets::title("Nodes build things for you");
    const std::optional<FirstNodes> first = first_nodes(run.run->scene().start(), has_floor(run));
    if (!first)
    {
        widgets::small_wrapped("There are no nodes for this kind of scene yet. Add has its things.");
        ImGui::PopTextWrapPos();
        ImGui::EndGroup();
        return;
    }
    widgets::small_wrapped("Each box does one thing, and wires take what it gives to the next. "
                           "Nothing in the scene changes until you build.");
    ImGui::Spacing();
    focus_requested(Part::Nodes);
    if (widgets::button("Begin with an example", true, widgets::ButtonKind::Primary))
    {
        actions.edit_nodes = NodeDesk::first(first->name, first->document);
    }
    widgets::tip(first->about.c_str());
    widgets::same_line_if_fits(widgets::button_width("Begin with nothing"));
    if (widgets::button("Begin with nothing"))
    {
        nodes_layer::Document empty;
        nodes_layer::add_node(empty, "", Kind::Put, "");
        actions.edit_nodes = NodeDesk::first("Nodes", empty);
    }
    ImGui::PopTextWrapPos();
    ImGui::EndGroup();
}

// --- the line over the map ----------------------------------------------------------------

void Interface::nodes_header(const RunView& run, Actions& actions)
{
    const Rect& r = layout_.lab;
    NodeMap& map = *node_map_;
    const float high = ImGui::GetFrameHeight();
    const float y = r.y + (px(header_height) - high) * 0.5F + px(1.0F);
    float x = r.x + px(12.0F);
    const bool readable = node_desk_.unreadable().empty();
    const bool again = node_desk_.built_before();
    // As wide whichever it says, so that nothing moves when it is pressed.
    const float wide =
        std::max(widgets::button_width("Build"), widgets::button_width("Build it again"));
    const float at = r.x + r.w - px(12.0F) - wide;

    // What has no room goes into the menu of the graph, and in the narrowest panel the two
    // that stay are their icons alone.
    const bool inside = !here().empty();
    const std::string graph_name = node_desk_.name().empty() ? "Nodes" : node_desk_.name();
    const std::string name =
        inside ? node_desk_.document().definitions.at(here()).name : graph_name;
    const std::string shown =
        widgets::named(widgets::elided(name, std::min(px(200.0F), r.w * 0.3F), widgets::text_size,
                                       Weight::Medium),
                       "graphs");
    const float gap = px(8.0F);
    const Icon mark = inside ? Icon::Mine : Icon::Nodes;
    const float name_wide = widgets::button_width(shown.c_str(), mark);
    if (inside)
    {
        widgets::place(x, y);
        const std::string back = "To " + graph_name;
        if (widgets::icon_button({"Back", Icon::Back, nullptr, back.c_str(), 32.0F}))
        {
            map.leave = true; // once this frame has been drawn
        }
        x += high + px(4.0F);
    }
    const float node_wide = widgets::button_width("Node", Icon::Add);
    const float tidy_wide = widgets::button_width("Tidy");
    const float free_to = at - gap;
    const float with_words = x + name_wide + px(12.0F) + node_wide;
    const bool words = with_words <= free_to;
    map.has_tidy = with_words + gap + tidy_wide <= free_to;
    map.has_show = with_words + 2.0F * gap + tidy_wide + widgets::button_width("Show all") +
                       px(180.0F) <=
                   free_to; // and there is room to say something
    focus_requested(Part::Nodes);
    widgets::place(x, y);
    const std::string about =
        name + (inside ? ". Its name and what can change."
                       : ". Other graphs of this scene, and a name for this one.");
    if (words ? widgets::button(shown.c_str(), true, widgets::ButtonKind::Plain, mark)
              : widgets::icon_button(
                    {inside ? "This node" : "Graphs", mark, nullptr, about.c_str(), 32.0F}))
    {
        if (inside)
        {
            about_node(here(), 0);
        }
        else
        {
            map.graph_name = node_desk_.name();
            ImGui::OpenPopup("graphs of nodes");
        }
    }
    if (words)
    {
        widgets::tip(about.c_str());
    }
    x += words ? name_wide + px(12.0F) : high + px(4.0F);
    widgets::place(x, y);
    if (readable)
    {
        const char* const adds = "Adds a node. Or pull a wire to an empty place.";
        if (words ? widgets::button("Node", true, widgets::ButtonKind::Plain, Icon::Add)
                  : widgets::icon_button({"Node", Icon::Add, nullptr, adds, 32.0F}))
        {
            map.wanted = "add a node";
            map.menu_at = ImVec2(x, y + high + px(4.0F));
            map.add_at.reset();
            map.add_from.reset();
            map.find.clear();
        }
        if (words)
        {
            widgets::tip(adds);
        }
        x += (words ? node_wide : high) + gap;
        widgets::place(x, y);
        if (map.has_tidy)
        {
            if (widgets::button("Tidy"))
            {
                tidy_nodes(actions);
            }
            widgets::tip(what_tidy_does);
            x += tidy_wide + gap;
            widgets::place(x, y);
        }
        if (map.has_show)
        {
            if (widgets::button("Show all"))
            {
                map.fit = 1;
                map.least = all_zoom;
            }
            widgets::tip(single_keys_ ? "Brings all of them into sight (F)"
                                      : "Brings all of them into sight");
            x += widgets::button_width("Show all") + gap;
        }
        const bool some = std::any_of(map.chosen.begin(), map.chosen.end(), [this](int number) {
            const auto at_it = node_desk_.graph().nodes.find(number);
            return at_it != node_desk_.graph().nodes.end() && at_it->second.kind != Kind::Put &&
                   at_it->second.kind != Kind::Grey;
        });
        const float make_wide = widgets::button_width("Make my node", Icon::Mine);
        if (some && x + make_wide <= free_to) // and else the menu of a box has it
        {
            widgets::place(x, y);
            if (widgets::button("Make my node", true, widgets::ButtonKind::Plain, Icon::Mine))
            {
                make_node(run, map.chosen, actions);
            }
            widgets::tip("Puts the chosen boxes into one that you can name and use again");
            x += make_wide + gap;
        }
    }

    const char* const build = again ? "Build it again" : "Build";
    // Only what says something else than the scene has asks to be pressed.
    const bool ready = readable && node_desk_.wrong().empty();
    const bool waits = !again || !node_desk_.waiting().empty();
    const float free = at - x - px(12.0F);
    nodes_said(at - px(12.0F), y + high * 0.5F, free);
    widgets::place(at, y);
    if (widgets::button(build, ready, waits ? widgets::ButtonKind::Primary
                                            : widgets::ButtonKind::Plain,
                        Icon::None, wide) ||
        (nodes_build_ && ready))
    {
        actions.build_nodes = node_desk_.recipe();
    }
    widgets::tip(ready ? "Brings the scene to what the nodes give now (Ctrl+Enter). "
                         "What you changed by hand stays."
                       : "Something has to be put right first");
}

void Interface::tidy_nodes(Actions& actions)
{
    NodeMap& map = *node_map_;
    change_nodes(actions, [&](nodes_layer::Document& document) {
        return tidy_up(document, here(), [&](int node) {
            const auto size = map.sizes.find(node);
            return size == map.sizes.end() ? std::pair{static_cast<double>(box_width), 120.0}
                                           : std::pair{static_cast<double>(size->second.x),
                                                       static_cast<double>(size->second.y)};
        });
    });
    map.fit = 2;
}

// What there is to say about the graph, in one line that ends at `right`.
void Interface::nodes_said(float right, float middle, float width)
{
    std::string words;
    std::string more;
    bool bad = false;
    bool quiet = false; // it asks for nothing
    const std::vector<std::string>& waiting = node_desk_.waiting();
    if (!node_desk_.refusal().empty())
    {
        words = node_desk_.refusal();
        bad = true;
    }
    else if (!node_desk_.wrong().empty())
    {
        words = node_desk_.wrong();
        bad = true;
    }
    else if (!nodes_said_.text.empty() &&
             (nodes_said_.bad || ImGui::GetTime() < nodes_said_.until))
    {
        words = nodes_said_.text;
        bad = nodes_said_.bad;
        quiet = !bad;
    }
    else if (!node_desk_.built_before())
    {
        words = "Gives " + how_many(node_desk_.gives()) + ", not built yet";
    }
    else if (!waiting.empty())
    {
        words = (waiting.size() == 1 ? waiting.front()
                                     : grouped(waiting.size()) + " changes") +
                ", not used yet";
        for (std::size_t i = 0; i < waiting.size() && waiting.size() > 1; ++i)
        {
            if (i == 12)
            {
                more += "\nand " + grouped(waiting.size() - i) + " more";
                break;
            }
            more += (more.empty() ? "" : "\n") + waiting[i];
        }
    }
    else
    {
        words = "Gives " + how_many(node_desk_.gives());
        quiet = true;
    }
    const float wide = widgets::text_width(words, widgets::small_size);
    node_map_->notice.clear();
    if (wide > width) // it then stands in the map, whole
    {
        node_map_->notice = quiet ? std::string{} : words;
        node_map_->notice_bad = bad;
        return;
    }
    widgets::words_at(right - wide, middle, words, widgets::small_size,
                      bad ? palette::error : quiet ? palette::secondary : palette::warning);
    widgets::tip(!more.empty() ? more.c_str() : words.c_str());
}

// --- the map --------------------------------------------------------------------------------

void Interface::nodes_map(Actions& actions)
{
    const Rect& r = layout_.lab;
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held(); // an edit below puts another one in its place
    const Graph& graph = *nodes_layer::graph_at(*held, here());
    widgets::place(r.x, r.y + px(header_height));
    const ImVec2 size(r.w, r.h - px(header_height));
    if (size.y < px(40.0F))
    {
        return;
    }
    ed::SetCurrentEditor(map.editor);
    if (map.recipe != node_desk_.recipe() || map.run != runs_)
    {
        map.recipe = node_desk_.recipe();
        map.run = runs_;
        ed::ClearSelection();
        ed::ClearState();
        map.edges_at.clear();
        map.placed.reset();
        map.unfolded.clear();
        map.unit_of = 0;
        map.sizes.clear();
        map.fit = 2; // once the boxes have been drawn and have a size
    }
    if (map.scale != px(1.0F))
    {
        map.fit = map.scale == 0.0F ? map.fit : 2;
        map.scale = px(1.0F);
        map.placed.reset();
        map.edges_at.clear();
    }

    ed::Style& style = ed::GetStyle();
    style.NodePadding = ImVec4(0.0F, 0.0F, 0.0F, 0.0F);
    style.NodeRounding = px(8.0F);
    style.NodeBorderWidth = px(1.0F);
    style.HoveredNodeBorderWidth = px(1.5F);
    style.SelectedNodeBorderWidth = px(2.5F);
    style.LinkStrength = px(70.0F);
    style.PinRounding = px(dot_room);
    style.Colors[ed::StyleColor_Bg] = ImVec4(0.0F, 0.0F, 0.0F, 0.0F);
    style.Colors[ed::StyleColor_Grid] = ImVec4(0.0F, 0.0F, 0.0F, 0.0F);
    style.Colors[ed::StyleColor_NodeBg] = widgets::color_vector(palette::node);
    style.Colors[ed::StyleColor_NodeBorder] = widgets::color_vector(palette::line);
    style.Colors[ed::StyleColor_HovNodeBorder] = widgets::color_vector(palette::edge);
    style.Colors[ed::StyleColor_SelNodeBorder] = widgets::color_vector(palette::focus);
    style.Colors[ed::StyleColor_HovLinkBorder] = widgets::color_vector(palette::text);
    style.Colors[ed::StyleColor_SelLinkBorder] = widgets::color_vector(palette::focus);
    style.Colors[ed::StyleColor_PinRect] = ImVec4(1.0F, 1.0F, 1.0F, 0.18F);
    style.Colors[ed::StyleColor_PinRectBorder] = ImVec4(0.0F, 0.0F, 0.0F, 0.0F);
    ImVec4 chosen = widgets::color_vector(palette::focus);
    style.Colors[ed::StyleColor_NodeSelRectBorder] = chosen;
    style.Colors[ed::StyleColor_LinkSelRectBorder] = chosen;
    chosen.w = 0.12F;
    style.Colors[ed::StyleColor_NodeSelRect] = chosen;
    style.Colors[ed::StyleColor_LinkSelRect] = chosen;

    for (auto drawn = map.sizes.begin(); drawn != map.sizes.end();)
    {
        // One that was taken out is not selected any more.
        const int number = drawn->first;
        const bool gone = !graph.nodes.contains(number);
        if (gone)
        {
            ed::ForgetNode(ed::NodeId{static_cast<std::uintptr_t>(number)});
            map.placed.reset();
        }
        drawn = gone ? map.sizes.erase(drawn) : std::next(drawn);
    }
    ed::EnableShortcuts(false); // node_keys() has them
    const ImVec2 window = ImGui::GetIO().DisplaySize;
    const bool resized = map.size.x > 0.0F && (map.size.x != window.x || map.size.y != window.y);
    map.size = window;
    ImGuiWindow* const region = ImGui::GetCurrentWindow();
    const ImVec2 content = region->DC.CursorMaxPos;
    ed::Begin("map of nodes", window);
    map.hinted.clear();
    map.node_on = 0;

    // Points on the ground, farther apart where they would be too many.
    const float zoom = ed::GetCurrentZoom();
    float apart = px(24.0F);
    while (apart * zoom < px(14.0F))
    {
        apart *= 2.0F;
    }
    const ImVec2 from = ed::ScreenToCanvas(ImVec2(r.x, r.y + px(header_height)));
    const ImVec2 to = ed::ScreenToCanvas(ImVec2(r.x + r.w, r.y + r.h));
    if (resized && map.fit == 0)
    {
        map.show_from(map.in_sight.Min, zoom); // the toolkit has kept the middle
    }
    else
    {
        map.in_sight = ImRect(from, to);
    }
    ImDrawList& ground = *ImGui::GetWindowDrawList();
    for (float y = std::ceil(from.y / apart) * apart; y < to.y; y += apart)
    {
        for (float x = std::ceil(from.x / apart) * apart; x < to.x; x += apart)
        {
            const float half = px(0.8F) / zoom;
            ground.AddRectFilled(ImVec2(x - half, y - half), ImVec2(x + half, y + half),
                                 widgets::color(palette::line));
        }
    }

    if (map.placed != node_desk_.version())
    {
        map.placed = node_desk_.version();
        for (const auto& [number, node] : graph.nodes)
        {
            const ImVec2 wanted(std::round(static_cast<float>(node.x) * px(1.0F)),
                                std::round(static_cast<float>(node.y) * px(1.0F)));
            const ed::NodeId id{static_cast<std::uintptr_t>(number)};
            const ImVec2 now = ed::GetNodePosition(id);
            if (now.x != wanted.x || now.y != wanted.y)
            {
                ed::SetNodePosition(id, wanted);
            }
        }
        place_edges(graph);
    }
    for (const auto& [number, node] : graph.nodes)
    {
        map.drawn = number;
        node_box(node, actions);
    }
    map.drawn = 0;
    if (!here().empty())
    {
        edge_box(true);
        edge_box(false);
    }
    for (const nodes_layer::Link& link : graph.links)
    {
        const auto source = graph.nodes.find(link.from);
        const Port* const port =
            link.from == 0 ? nodes_layer::find_port(held->definitions.at(here()).ports, link.out, false)
            : source == graph.nodes.end()
                ? nullptr
                : nodes_layer::port_of(held->definitions, source->second, link.out, true);
        ed::Link(map.id_of(link), map.id_of(NodeMap::Pin{link.from, link.out, true}),
                 map.id_of(NodeMap::Pin{link.to, link.in, false}),
                 widgets::color_vector(port == nullptr ? palette::disabled
                                                       : wire_color(port->things)),
                 px(2.5F));
    }
    node_wires(actions);

    if (map.choose && graph.nodes.contains(*map.choose) && map.sizes.contains(*map.choose))
    {
        const ed::NodeId id{static_cast<std::uintptr_t>(*map.choose)};
        ed::SelectNode(id);
        const ImVec2 place = ed::GetNodePosition(id);
        const ImVec2 wide = ed::GetNodeSize(id);
        map.show = ImRect(place, ImVec2(place.x + wide.x, place.y + wide.y));
        map.choose.reset();
    }
    // What was moved is kept in whole steps of the map, when the hand lets go.
    if (ed::BeginEdits())
    {
        std::vector<std::pair<int, ImVec2>> moved;
        for (ed::Edit edit; ed::QueryEdit(&edit);)
        {
            for (int i = 0; edit.Type == ed::EditType::Move && i < edit.NodeCount; ++i)
            {
                const int number = static_cast<int>(edit.NodesAfter[i].Id.Get());
                if (number > nodes_layer::max_number)
                {
                    map.placed.reset(); // the two ends stand beside all others
                    continue;
                }
                moved.emplace_back(number, edit.NodesAfter[i].Position);
            }
        }
        ed::EndEdits();
        if (!moved.empty())
        {
            map.placed.reset(); // one that may not be moved goes back to where it stood
            change_nodes(actions, [&](nodes_layer::Document& document) {
                for (const auto& [node, at] : moved)
                {
                    if (std::string bad = nodes_layer::move_node(
                            document, here(), node, std::round(static_cast<double>(at.x / px(1.0F))),
                            std::round(static_cast<double>(at.y / px(1.0F))));
                        !bad.empty())
                    {
                        return bad;
                    }
                }
                return std::string{};
            });
        }
    }

    if (ed::NodeId node; ed::ShowNodeContextMenu(&node))
    {
        map.menu_at = ed::CanvasToScreen(ImGui::GetMousePos());
        map.menu_node = static_cast<int>(node.Get());
        if (map.menu_node > nodes_layer::max_number)
        {
            about_node(here(), 0);
        }
        else
        {
            map.wanted = "node menu";
        }
    }
    else if (ed::ShowBackgroundContextMenu())
    {
        map.wanted = "add a node";
        map.add_at = ImGui::GetMousePos();
        map.add_from.reset();
        map.find.clear();
        map.menu_at = ed::CanvasToScreen(*map.add_at);
    }
    if (const ed::NodeId into = ed::GetDoubleClickedNode(); into.Get() != 0)
    {
        map.enter = static_cast<int>(into.Get());
    }
    map.chosen = chosen_nodes();
    node_keys(actions);
    if (map.show)
    {
        const float edge = px(12.0F);
        const float right = std::max(map.show->Max.x + edge - to.x, 0.0F);
        const float down = std::max(map.show->Max.y + edge - to.y, 0.0F);
        const float left = std::max(from.x + edge - map.show->Min.x, 0.0F);
        const float up = std::max(from.y + edge - map.show->Min.y, 0.0F);
        map.show.reset();
        if (right + down + left + up > 0.0F)
        {
            const ImVec2 by(right > 0.0F ? right : -left, down > 0.0F ? down : -up);
            map.show_from(ImVec2(from.x + by.x, from.y + by.y), zoom, 0.15F);
        }
    }
    if (map.fit > 0 && --map.fit == 0)
    {
        // No larger than it is meant to be read, however few there are.
        ImVec2 low(FLT_MAX, FLT_MAX);
        ImVec2 top(-FLT_MAX, -FLT_MAX);
        std::vector<int> all;
        for (const auto& [number, node] : graph.nodes)
        {
            all.push_back(number);
        }
        if (!here().empty())
        {
            all.push_back(in_box);
            all.push_back(out_box);
        }
        for (const int number : all)
        {
            const ed::NodeId id{static_cast<std::uintptr_t>(number)};
            const ImVec2 at = ed::GetNodePosition(id);
            const ImVec2 wide = ed::GetNodeSize(id);
            low = ImVec2(std::min(low.x, at.x), std::min(low.y, at.y));
            top = ImVec2(std::max(top.x, at.x + wide.x), std::max(top.y, at.y + wide.y));
        }
        if (!all.empty())
        {
            const float edge = px(18.0F);
            const ImVec2 span(top.x - low.x + 2.0F * edge, top.y - low.y + 2.0F * edge);
            const float scale = std::clamp(std::min(size.x / span.x, size.y / span.y), map.least, 1.0F);
            map.least = least_zoom;
            const float across = size.x / scale;
            // In the middle where there is room to spare, and else from the first box on.
            const ImVec2 begin(low.x - std::max((across - (top.x - low.x)) * 0.5F, edge),
                               low.y - edge);
            map.show_from(begin, scale);
        }
    }
    ImGui::PushStyleColor(ImGuiCol_Border, 0U); // it would draw an edge round the map
    ed::End();
    ImGui::PopStyleColor();
    ed::SetCurrentEditor(nullptr);
    if (map.enter != 0)
    {
        node_desk_.enter(std::exchange(map.enter, 0)); // or nothing: most are no graph inside
    }
    region->DC.CursorMaxPos = content; // or the panel could be scrolled to the rest of it
    region->DC.IdealMaxPos = content;
    if (!map.notice.empty())
    {
        const float pad = px(12.0F);
        widgets::place(r.x + pad, r.y + r.h - pad - map.notice_high);
        map.notice_high = widgets::notice(map.notice_bad ? "Error:" : "", map.notice,
                                          map.notice_bad ? palette::error : palette::warning,
                                          std::min(px(460.0F), r.w - 2.0F * pad));
    }
    if (!map.hinted.empty() && !any_popup())
    {
        widgets::show_tip(map.hinted.c_str(), map.hint_at);
    }
}

// F, Ctrl+D and Delete, for which the toolkit would want the pointer over the map. They are about
// what is chosen, or about the box that the keyboard is in.
void Interface::node_keys(Actions& actions)
{
    NodeMap& map = *node_map_;
    if (!nodes_focused_ || any_popup() || asks() || help_open_ || path_open_ ||
        ImGui::IsAnyItemActive())
    {
        return;
    }
    const bool plain = ImGui::GetIO().KeyMods == 0;
    if (single_keys_ && plain && ImGui::IsKeyPressed(ImGuiKey_F, false))
    {
        map.fit = 2;
        map.least = all_zoom;
    }
    const bool copies = ImGui::GetIO().KeyMods == ImGuiMod_Ctrl &&
                        ImGui::IsKeyPressed(ImGuiKey_D, false);
    const bool takes = plain && ImGui::IsKeyPressed(ImGuiKey_Delete, false);
    if (!copies && !takes)
    {
        return;
    }
    std::vector<int> chosen;
    std::vector<nodes_layer::Link> wires;
    if (map.node_on != 0)
    {
        chosen.push_back(map.node_on);
    }
    else
    {
        chosen = map.chosen;
        const auto most = static_cast<std::size_t>(ed::GetSelectedObjectCount());
        std::vector<ed::LinkId> links(most);
        links.resize(static_cast<std::size_t>(
            ed::GetSelectedLinks(links.data(), static_cast<int>(most))));
        for (const ed::LinkId id : links)
        {
            if (const nodes_layer::Link* const link = map.link(id))
            {
                wires.push_back(*link);
            }
        }
    }
    if (takes)
    {
        take_out(chosen, wires, actions);
        return;
    }
    if (chosen.empty())
    {
        return;
    }
    int last = 0;
    const bool copied = change_nodes(actions, [&](nodes_layer::Document& document) {
        for (const int number : chosen)
        {
            int made = 0;
            if (std::string bad = nodes_layer::copy_node(document, here(), number, &made);
                !bad.empty())
            {
                return bad;
            }
            const Node& beside = nodes_layer::graph_at(document, here())->nodes.at(number);
            nodes_layer::move_node(document, here(), made, beside.x + 30.0, beside.y + 40.0);
            last = made;
        }
        return std::string{};
    });
    map.choose = copied ? std::optional{last} : map.choose;
}

std::vector<int> Interface::chosen_nodes() const
{
    const auto most = static_cast<std::size_t>(ed::GetSelectedObjectCount());
    std::vector<ed::NodeId> nodes(most);
    nodes.resize(
        static_cast<std::size_t>(ed::GetSelectedNodes(nodes.data(), static_cast<int>(most))));
    std::vector<int> chosen;
    for (const ed::NodeId node : nodes)
    {
        const int number = static_cast<int>(node.Get());
        if (number <= nodes_layer::max_number && node_desk_.graph().nodes.contains(number))
        {
            chosen.push_back(number);
        }
    }
    return chosen;
}

void Interface::take_out(const std::vector<int>& nodes, const std::vector<nodes_layer::Link>& wires,
                         Actions& actions)
{
    if (nodes.empty() && wires.empty())
    {
        return;
    }
    change_nodes(actions, [&](nodes_layer::Document& document) {
        for (const nodes_layer::Link& link : wires)
        {
            nodes_layer::remove_link(document, here(), link); // gone already with its node
        }
        for (const int node : nodes)
        {
            nodes_layer::remove_node(document, here(), node);
        }
        return std::string{};
    });
    if (std::find(nodes.begin(), nodes.end(), node_map_->node_on) != nodes.end())
    {
        focus_request_ = Part::Nodes; // the keyboard was in a box that is gone
    }
}

void Interface::node_box(const Node& node, Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held(); // an edit in this box puts another one in its place
    const nodes_layer::Document& document = *held;
    const Wires wires = map.wires_of(held, node.number); // a copy, for the same reason
    const ed::NodeId id{static_cast<std::uintptr_t>(node.number)};
    const bool wrong = node_desk_.wrong_at() == node.number;
    if (wrong)
    {
        ed::PushStyleColor(ed::StyleColor_NodeBorder, widgets::color_vector(palette::error));
        ed::PushStyleVar(ed::StyleVar_NodeBorderWidth, px(2.5F));
    }
    ed::BeginNode(id);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float wide = px(box_width);
    const std::string called = "node " + std::to_string(node.number);
    const float row = ImGui::GetFrameHeight() + px(row_gap);

    // Its title, and the button of its menu.
    const float title = px(title_height);
    const float button = px(24.0F);
    ImGui::Dummy(ImVec2(wide, title));
    map.hint(node.kind == Kind::Grey
                 ? "From a later version. It is kept as it is and builds nothing."
             : node.kind == Kind::Mine && document.definitions.contains(node.word)
                 ? document.definitions.at(node.word).about
                 : std::string{nodes_layer::info(node.kind).about});
    widgets::words_at(at.x + px(side), at.y + title * 0.5F,
                      widgets::elided(title_of(document, node), wide - px(2.0F * side) - button,
                                      widgets::text_size, Weight::SemiBold),
                      widgets::text_size, palette::primary_text, Weight::SemiBold);
    widgets::place(at.x + wide - button - px(4.0F), at.y + (title - button) * 0.5F);
    if (ImGui::InvisibleButton(("##menu of " + called).c_str(), ImVec2(button, button),
                               ImGuiButtonFlags_EnableNav))
    {
        map.ask("node menu", node.number);
    }
    map.keyboard();
    map.hint("Name, copy or take out " + title_of(document, node));
    const ImVec2 mark = ImGui::GetItemRectMin();
    if (ImGui::IsItemHovered() || ImGui::IsItemActive())
    {
        ImGui::GetWindowDrawList()->AddRectFilled(mark, ImGui::GetItemRectMax(),
                                                  IM_COL32(255, 255, 255, 40), px(5.0F));
    }
    draw_icon(*ImGui::GetWindowDrawList(), Icon::More,
              ImVec2(mark.x + px(4.0F), mark.y + px(4.0F)), px(16.0F),
              widgets::color(palette::primary_text));

    float y = at.y + title + px(6.0F);
    const std::vector<Port> ports = ports_of(document, wires, node);
    const auto dot_at = [&](const Port& port, float middle) {
        map.end_dot({node.number, port.number, port.out}, port.out ? at.x + wide : at.x, middle,
                    port.gone ? palette::disabled : wire_color(port.things));
    };

    // What it gives stands first, at the right.
    for (const Port& port : ports)
    {
        if (!port.out)
        {
            continue;
        }
        const float middle = y + ImGui::GetFrameHeight() * 0.5F;
        const std::string* const value = node_desk_.shown(node.number, port.number);
        const float label = widgets::text_width(port.label, widgets::small_size);
        const float right = at.x + wide - px(side + 2.0F);
        if (value != nullptr)
        {
            const std::string shown = widgets::elided(
                *value, wide - px(2.0F * side + 12.0F) - label, widgets::small_size, Weight::Medium);
            widgets::words_at(right - label - px(10.0F) -
                                  widgets::text_width(shown, widgets::small_size, Weight::Medium),
                              middle, shown, widgets::small_size, palette::known, Weight::Medium);
        }
        widgets::words_at(right - label, middle, port.label, widgets::small_size,
                          port.gone ? palette::warning : palette::text);
        dot_at(port, middle);
        y += row - px(2.0F);
    }

    // What its menu says.
    if (const std::vector<nodes_layer::ChoiceInfo>& choices = nodes_layer::choices(node.kind);
        !choices.empty())
    {
        std::string now = node.word;
        for (const nodes_layer::ChoiceInfo& choice : choices)
        {
            now = choice.word == node.word ? std::string{choice.label} : now;
        }
        widgets::place(at.x + px(side), y);
        const float width = wide - px(2.0F * side);
        if (ImGui::InvisibleButton(("##choice of " + called).c_str(), ImVec2(width, ImGui::GetFrameHeight()),
                                   ImGuiButtonFlags_EnableNav))
        {
            map.ask("node choices", node.number);
        }
        map.keyboard();
        const bool lit = ImGui::IsItemHovered() || ImGui::IsItemActive();
        const ImVec2 low = ImGui::GetItemRectMin();
        const ImVec2 top = ImGui::GetItemRectMax();
        ImDrawList& list = *ImGui::GetWindowDrawList();
        list.AddRectFilled(low, top, widgets::color(lit ? palette::hovered : palette::control),
                           px(6.0F));
        list.AddRect(low, top, widgets::color(palette::edge), px(6.0F));
        widgets::words_at(low.x + px(8.0F), (low.y + top.y) * 0.5F,
                          widgets::elided(now, width - px(30.0F), widgets::small_size),
                          widgets::small_size, palette::text);
        draw_icon(list, Icon::Down, ImVec2(top.x - px(20.0F), (low.y + top.y) * 0.5F - px(6.0F)),
                  px(12.0F), widgets::color(palette::secondary));
        y += row;
    }
    if (node.kind == Kind::Number)
    {
        // Its unit is typed, as a formula has it.
        const float middle = y + ImGui::GetFrameHeight() * 0.5F;
        widgets::words_at(at.x + px(side + 7.0F), middle, "Unit", widgets::tiny_size,
                          palette::secondary);
        widgets::place(at.x + wide * 0.5F, y);
        std::string text = map.unit_of == node.number ? map.unit_typed : node.word;
        widgets::text_field(("##unit of " + called).c_str(), "none", text, wide * 0.5F - px(side));
        map.keyboard();
        if (ImGui::IsItemActive())
        {
            map.unit_of = node.number;
            map.unit_typed = text;
        }
        else if (map.unit_of == node.number)
        {
            map.unit_of = 0;
            if (map.unit_typed != node.word && !ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            {
                const std::string unit = map.unit_typed;
                change_nodes(actions, [&](nodes_layer::Document& now) {
                    return nodes_layer::set_word(now, here(), node.number, unit);
                });
            }
        }
        map.hint("Such as m, kg, m/s or kg/m^3");
        y += row;
    }

    // What it takes. What nobody gave can be folded away.
    const auto waits = [&](const Port& port) {
        return can_fold(node, port) && !node.values.contains(port.number) &&
               !taken(wires, node.number, port.number);
    };
    const auto folded = static_cast<std::size_t>(
        std::count_if(ports.begin(), ports.end(), waits));
    const bool open = map.unfolded.contains(node.number);
    for (const Port& port : ports)
    {
        if (port.out || (folded > 1 && !open && waits(port)))
        {
            continue;
        }
        node_input(node, port, y, actions);
        dot_at(port, y + ImGui::GetFrameHeight() * 0.5F);
        y += row;
    }
    if (folded > 1)
    {
        widgets::place(at.x + px(side), y);
        const std::string words =
            open ? "Fewer" : std::to_string(folded) + " more, such as " + [&] {
                const auto first = std::find_if(ports.begin(), ports.end(), waits);
                return words_of(node, *first).label;
            }();
        const float line = px(24.0F);
        if (ImGui::InvisibleButton(("##more of " + called).c_str(), ImVec2(wide - px(2.0F * side), line),
                                   ImGuiButtonFlags_EnableNav))
        {
            open ? static_cast<void>(map.unfolded.erase(node.number))
                 : static_cast<void>(map.unfolded.insert(node.number));
        }
        map.keyboard();
        const bool lit = ImGui::IsItemHovered() || ImGui::IsItemActive();
        draw_icon(*ImGui::GetWindowDrawList(), open ? Icon::Down : Icon::Right,
                  ImVec2(at.x + px(side + 4.0F), y + px(6.0F)), px(12.0F),
                  widgets::color(lit ? palette::text : palette::secondary));
        widgets::words_at(at.x + px(side + 22.0F), y + line * 0.5F,
                          widgets::elided(words, wide - px(2.0F * side + 24.0F), widgets::tiny_size),
                          widgets::tiny_size, lit ? palette::text : palette::secondary);
        y += line;
    }
    widgets::place(at.x, y);
    ImGui::Dummy(ImVec2(wide, px(6.0F)));
    ed::EndNode();
    if (wrong)
    {
        ed::PopStyleVar();
        ed::PopStyleColor();
    }
    map.sizes[node.number] = ImVec2(wide / px(1.0F), (y + px(6.0F) - at.y) / px(1.0F));

    if (ImDrawList* const behind = ed::GetNodeBackgroundDrawList(id))
    {
        const float inside = px(wrong ? 1.25F : 0.5F);
        behind->AddRectFilled(ImVec2(at.x + inside, at.y + inside),
                              ImVec2(at.x + wide - inside, at.y + title),
                              widgets::color(title_color(node.kind)), px(8.0F),
                              ImDrawFlags_RoundCornersTop);
    }
}

// One line of a box: a number to drag or to type, or what comes in by a wire.
void Interface::node_input(const Node& node, const Port& port, float y, Actions& actions)
{
    NodeMap& map = *node_map_;
    const float left = ed::GetNodePosition(ed::NodeId{static_cast<std::uintptr_t>(node.number)}).x;
    const float wide = px(box_width) - px(2.0F * side);
    const float high = ImGui::GetFrameHeight();
    const std::string called =
        "node " + std::to_string(node.number) + " input " + std::to_string(port.number);
    PortWords words = words_of(node, port, node_desk_.units());
    widgets::place(left + px(side), y);
    if (port.gone)
    {
        widgets::words_at(left + px(side + 2.0F), y + high * 0.5F, port.label, widgets::small_size,
                          palette::warning);
        return;
    }
    if (map.focus_on == std::pair{node.number, port.number} && !any_popup())
    {
        map.focus_on = {};
        widgets::focus_next_item(ImGui::GetIO().NavVisible);
    }
    if (port.things || taken(map.wires_of(node_desk_.held(), node.number), node.number, port.number))
    {
        // Pressing it offers what it could take, for who would rather not pull a wire.
        const std::string id = "##wire to " + called;
        if (ImGui::InvisibleButton(id.c_str(), ImVec2(wide, high), ImGuiButtonFlags_EnableNav))
        {
            map.ask("node sources", node.number, port.number);
        }
        map.keyboard();
        const bool lit = ImGui::IsItemHovered() || ImGui::IsItemActive();
        map.hint("Pull a wire here, or press to choose what comes in");
        widgets::words_at(left + px(side + 2.0F), y + high * 0.5F,
                          widgets::elided(words.label, wide, widgets::small_size),
                          widgets::small_size, lit ? palette::focus : palette::text);
        return;
    }
    const double value =
        node.values.contains(port.number) ? node.values.at(port.number)
                                          : nodes_layer::start_of(node, port);
    const std::string shown = run_layer::format_number(value);
    float number = widgets::text_width(shown) +
                   widgets::text_width(words.unit, widgets::tiny_size) + px(24.0F);
    std::string whole = words.label;
    if (wide - number < std::min(px(44.0F), widgets::text_width(words.label, widgets::tiny_size)))
    {
        number -= widgets::text_width(words.unit, widgets::tiny_size); // the name comes first
        whole += " in " + words.unit;
        words.unit.clear();
    }
    const std::string label =
        widgets::elided(words.label, std::max(wide - number, px(20.0F)), widgets::tiny_size);
    const std::string id = "##" + called;
    widgets::NumberField field;
    field.id = id.c_str();
    field.letter = label.c_str();
    field.unit = words.unit.c_str();
    field.value = value;
    field.step = step_of(port, value);
    field.width = wide;
    field.flat = true;
    if (const double range = port.highest - port.lowest;
        std::isfinite(range) && range > 0.0 && range <= most_filled)
    {
        field.part = (value - port.lowest) / range;
    }
    const widgets::NumberEdit edit = widgets::number_field(field);
    map.keyboard();
    if (!edit.held)
    {
        const std::string range = nodes_layer::range_text(port);
        map.hint(whole + (range.empty() ? "" : ", " + range) +
                 ". Drag to change it, or press to type.");
    }
    actions.end_field = actions.end_field || edit.begun || edit.done;
    if (edit.value)
    {
        double wanted = *edit.value;
        if (edit.typed.empty()) // it was dragged there, and a hand can go too far
        {
            wanted = port.whole ? std::round(wanted) : wanted;
            wanted = std::clamp(wanted, port.lowest, port.highest);
            wanted = port.above && wanted <= port.lowest ? value : wanted;
        }
        change_nodes(
            actions,
            [&](nodes_layer::Document& now) {
                return nodes_layer::set_value(now, here(), node.number, port.number, wanted);
            },
            called);
    }
    else if (!edit.typed.empty())
    {
        node_desk_.refuse("This is not a number: " + edit.typed);
    }
}

// The wire goes to the last dot of one of the two ends, which makes another input or output: one
// that is like what is at the other end of the wire, with the number that stands there.
std::string Interface::add_end(nodes_layer::Document& document, const std::string& where,
                               nodes_layer::Link& wire) const
{
    const Graph* const graph = nodes_layer::graph_at(document, where);
    const bool comes_in = wire.out == new_port;
    const int other = comes_in ? wire.to : wire.from;
    if (graph == nullptr || !graph->nodes.contains(other))
    {
        return "Something has to be between what comes in and what goes out.";
    }
    const Node& node = graph->nodes.at(other);
    const Port* const like = nodes_layer::port_of(document.definitions, node,
                                                  comes_in ? wire.in : wire.out, !comes_in);
    if (like == nullptr || like->gone)
    {
        return "There is nothing to wire there.";
    }
    Port port = *like;
    port.word.clear();
    port.out = !comes_in;
    if (node.kind == Kind::Number)
    {
        port.label = node.name; // its own is only "Value"
    }
    const std::vector<Port>& others = document.definitions.at(where).ports;
    if (std::any_of(others.begin(), others.end(), [&](const Port& each) {
            return each.out == port.out && !each.gone && each.label == port.label;
        }))
    {
        port.label = node.name + ": " + port.label;
    }
    if (comes_in && !port.things)
    {
        port.start = node.values.contains(like->number) ? node.values.at(like->number)
                                                        : nodes_layer::start_of(node, *like);
        port.unit = node.kind == Kind::Number ? node.word : port.unit;
    }
    if (!comes_in && !port.things)
    {
        const std::string worked_out = node_desk_.unit_of(other, like->number);
        port.unit = node.kind == Kind::Number ? node.word
                    : worked_out.empty()      ? port.unit
                                              : worked_out;
    }
    nodes_layer::Allowed allowed = node_allowed_;
    return nodes_layer::add_port(document, where, port, allowed,
                                 comes_in ? &wire.out : &wire.in);
}

// Pulling a wire: to lay one, and to take one off.
void Interface::node_wires(Actions& actions)
{
    NodeMap& map = *node_map_;
    if (ed::BeginCreate(widgets::color_vector(palette::focus), px(2.5F)))
    {
        ed::PinId first;
        ed::PinId second;
        if (ed::QueryNewLink(&first, &second) && first && second && first != second)
        {
            const NodeMap::Pin* const a = map.pin(first);
            const NodeMap::Pin* const b = map.pin(second);
            std::optional<nodes_layer::Link> link =
                a != nullptr && b != nullptr ? NodeMap::between(*a, *b) : std::nullopt;
            // From one input to another the wire that was there goes along.
            std::optional<nodes_layer::Link> off;
            if (a != nullptr && b != nullptr && !a->out && !b->out)
            {
                off = map.only_wire(node_desk_.held(), *a);
                link = off ? std::optional{nodes_layer::Link{off->from, off->out, b->node, b->port}}
                           : std::nullopt;
            }
            const auto lay = [&](nodes_layer::Document& document) {
                if (off)
                {
                    nodes_layer::remove_link(document, here(), *off);
                }
                nodes_layer::Link wire = *link;
                const bool more = wire.out == new_port || wire.in == new_port;
                if (std::string bad = more ? add_end(document, here(), wire) : std::string{}; !bad.empty())
                {
                    return bad;
                }
                return nodes_layer::make_link(document, here(), wire);
            };
            std::string bad = "A wire goes from what one gives to what another takes.";
            if (link)
            {
                nodes_layer::Document tried = node_desk_.document();
                bad = lay(tried);
            }
            if (!bad.empty())
            {
                ed::RejectNewItem(widgets::color_vector(palette::error), px(2.5F));
                map.hinted = bad;
            }
            else if (ed::AcceptNewItem(widgets::color_vector(palette::known), px(3.0F)))
            {
                change_nodes(actions, lay);
            }
        }
        ed::PinId pulled;
        const bool nowhere = ed::QueryNewNode(&pulled);
        const NodeMap::Pin* const pin = nowhere ? map.pin(pulled) : nullptr;
        const std::optional<nodes_layer::Link> off =
            pin == nullptr || pin->out ? std::nullopt : map.only_wire(node_desk_.held(), *pin);
        if (off)
        {
            map.hinted = "Let go here to take this wire out";
            if (ed::AcceptNewItem())
            {
                take_out({}, {*off}, actions);
            }
        }
        else if (nowhere && ed::AcceptNewItem())
        {
            map.wanted = "add a node";
            map.add_at = ImGui::GetMousePos();
            map.add_from = pin == nullptr || pin->port == new_port ? std::nullopt : std::optional{*pin};
            map.find.clear();
            map.menu_at = ed::CanvasToScreen(*map.add_at);
        }
        ed::EndCreate();
    }
}

// --- what opens over the map --------------------------------------------------------------

void Interface::node_popups(const RunView& run, Actions& actions)
{
    NodeMap& map = *node_map_;
    if (map.wanted != nullptr)
    {
        ImGui::OpenPopup(map.wanted);
        const auto node = node_desk_.graph().nodes.find(map.menu_node);
        map.renamed = node == node_desk_.graph().nodes.end() ? "" : node->second.name;
    }
    const bool opened = map.wanted != nullptr;
    map.wanted = nullptr;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(8.0F), px(8.0F)));
    const ImVec2 screen = ImGui::GetIO().DisplaySize;
    const auto begin = [&](const char* name, float width, bool there, float most = 430.0F) {
        if (there)
        {
            ImGui::SetNextWindowPos(ImVec2(std::min(map.menu_at.x, screen.x - px(width) - px(8.0F)),
                                           map.menu_at.y),
                                    ImGuiCond_Appearing);
        }
        ImGui::SetNextWindowSizeConstraints(ImVec2(px(width), 0.0F),
                                            ImVec2(px(width), px(most)));
        return ImGui::BeginPopup(name);
    };
    if (begin("graphs of nodes", 300.0F, false))
    {
        node_graphs(run, actions);
        ImGui::EndPopup();
    }
    if (begin("add a node", 330.0F, true))
    {
        add_nodes(run, actions);
        ImGui::EndPopup();
    }
    if (begin("node menu", 300.0F, true))
    {
        node_menu(run, actions);
        ImGui::EndPopup();
    }
    // As high as the window, for a node can have many numbers.
    if (begin("about a node", about_width, true, std::max(screen.y / px(1.0F) - 24.0F, 200.0F)))
    {
        about_popup(actions);
        ImGui::EndPopup();
    }
    else
    {
        card_closed(actions);
    }
    if (begin("a node that is here already", 420.0F, true))
    {
        coming_popup(actions);
        ImGui::EndPopup();
    }
    if (begin("node sources", 300.0F, true))
    {
        node_sources(actions);
        ImGui::EndPopup();
    }
    if (begin("node choices", 220.0F, true))
    {
        const auto node = node_desk_.graph().nodes.find(map.menu_node);
        if (node == node_desk_.graph().nodes.end())
        {
            ImGui::CloseCurrentPopup();
        }
        else
        {
            for (const nodes_layer::ChoiceInfo& choice : nodes_layer::choices(node->second.kind))
            {
                const bool now = choice.word == node->second.word;
                if (now && opened)
                {
                    widgets::focus_next_item(false);
                    ImGui::SetScrollHereY(0.5F);
                }
                if (widgets::menu_row(std::string{choice.label}.c_str(), Icon::None,
                                      now ? "now" : ""))
                {
                    const std::string word{choice.word};
                    change_nodes(actions, [&](nodes_layer::Document& document) {
                        return nodes_layer::set_word(document, here(), map.menu_node, word);
                    });
                    ImGui::CloseCurrentPopup();
                    break; // the list may be another one now
                }
            }
        }
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar();
}

// The graphs of the scene: each builds things of its own.
void Interface::node_graphs(const RunView& run, Actions& actions)
{
    NodeMap& map = *node_map_;
    bool entered = false;
    widgets::small("The name of this graph");
    widgets::text_field("##graph name", "Nodes", map.graph_name,
                        ImGui::GetContentRegionAvail().x, &entered);
    if (entered || (ImGui::IsItemDeactivated() && !ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
    {
        if (std::optional<NodeDesk::Edit> edit = node_desk_.rename(map.graph_name))
        {
            actions.edit_nodes = std::move(*edit);
        }
    }
    ImGui::Spacing();
    std::size_t count = 0;
    for (const malloy::scene::Recipe& recipe : run.run->scene().recipes())
    {
        if (recipe.kind != "nodes")
        {
            continue;
        }
        ++count;
        const std::string row =
            widgets::named(malloy::scene::label(recipe), "graph " + std::to_string(recipe.id));
        const bool here = recipe.id == node_desk_.recipe();
        if (widgets::menu_row(row.c_str(), Icon::Nodes, here ? "here" : ""))
        {
            node_desk_.open(recipe.id);
            nodes_said_ = Said{};
            ImGui::CloseCurrentPopup();
        }
    }
    widgets::divider();
    if (!map.has_tidy && node_desk_.unreadable().empty() && widgets::menu_row("Tidy", Icon::None))
    {
        tidy_nodes(actions);
        ImGui::CloseCurrentPopup();
    }
    if (!map.has_show && node_desk_.unreadable().empty() &&
        widgets::menu_row("Show all", Icon::None, single_keys_ ? "F" : ""))
    {
        map.fit = 1;
        map.least = all_zoom;
        ImGui::CloseCurrentPopup();
    }
    const std::optional<FirstNodes> first = first_nodes(run.run->scene().start(), has_floor(run));
    if (widgets::menu_row("Another graph, empty", Icon::Add))
    {
        nodes_layer::Document empty;
        nodes_layer::add_node(empty, "", Kind::Put, "");
        actions.edit_nodes = NodeDesk::first("Nodes " + std::to_string(count + 1), empty);
        ImGui::CloseCurrentPopup();
    }
    if (first && widgets::menu_row("Another graph, the example", Icon::Add))
    {
        actions.edit_nodes = NodeDesk::first(first->name, first->document);
        ImGui::CloseCurrentPopup();
    }
    if (widgets::menu_row("Take this graph out", Icon::Close))
    {
        actions.remove_nodes = node_desk_.recipe();
        ImGui::CloseCurrentPopup();
    }
    widgets::tip("What it built stays in the scene. Undo brings the graph back.");
}

// A place for one more box: one that is free and in sight, or else under all of them, and then
// that is brought into sight.
std::pair<double, double> Interface::free_place() const
{
    const NodeMap& map = *node_map_;
    const Graph& graph = node_desk_.graph();
    double x = 0.0;
    double y = 0.0;
    const ImRect& view = map.in_sight;
    const auto free_at = [&](double left, double top) {
        constexpr double apart = 16.0;
        constexpr double high = 170.0; // of most of them
        return std::none_of(
            graph.nodes.begin(), graph.nodes.end(), [&](const auto& each) {
                const auto drawn = map.sizes.find(each.first);
                const double deep =
                    drawn == map.sizes.end() ? high : static_cast<double>(drawn->second.y);
                return each.second.x < left + box_width + apart &&
                       left < each.second.x + box_width + apart &&
                       each.second.y < top + high + apart && top < each.second.y + deep + apart;
            });
    };
    const auto in_map = [](float pixels) { return static_cast<double>(pixels / px(1.0F)); };
    bool found = false;
    for (double top = in_map(view.Min.y) + 16.0;
         !found && top + 120.0 < in_map(view.Max.y); top += 32.0)
    {
        for (double left = in_map(view.Min.x) + 24.0;
             !found && left + box_width < in_map(view.Max.x); left += 32.0)
        {
            if (free_at(left, top))
            {
                x = left;
                y = top;
                found = true;
            }
        }
    }
    if (!found) // under all of them, and then that is brought into sight
    {
        x = in_map(view.Min.x) + 24.0;
        for (y = in_map(view.Min.y); !free_at(x, y); y += 32.0)
        {
        }
    }
    return {x, y};
}

// The dot that a wire was pulled from to an empty place, or nothing.
std::optional<Interface::NodeMap::Pulled>
Interface::NodeMap::pulled(const nodes_layer::Document& document) const
{
    const Graph* const graph = nodes_layer::graph_at(document, where);
    if (!add_from || graph == nullptr)
    {
        return std::nullopt;
    }
    const auto node = graph->nodes.find(add_from->node);
    const Port* const port =
        node != graph->nodes.end()
            ? nodes_layer::port_of(document.definitions, node->second, add_from->port, add_from->out)
        : add_from->node == 0 && !where.empty()
            ? nodes_layer::find_port(document.definitions.at(where).ports, add_from->port,
                                     !add_from->out)
            : nullptr;
    if (port == nullptr)
    {
        return std::nullopt;
    }
    Pulled from{add_from->out, port->things, port->unit, port->start};
    if (node != graph->nodes.end() && !port->things)
    {
        from.unit = node->second.kind == Kind::Number ? node->second.word : from.unit;
        from.value = node->second.values.contains(port->number)
                         ? node->second.values.at(port->number)
                         : nodes_layer::start_of(node->second, *port);
    }
    return from;
}

// Where that wire would end: at one of its own unit before any other.
const Port* Interface::NodeMap::end_for(const Pulled& from, const std::vector<Port>& ports)
{
    const Port* found = nullptr;
    for (const Port& port : ports)
    {
        if (port.gone || port.out == from.gives || port.things != from.things)
        {
            continue;
        }
        if (port.things || (port.unit == from.unit && !port.whole))
        {
            return &port;
        }
        found = found == nullptr ? &port : found;
    }
    return found;
}

void Interface::NodeMap::lay(nodes_layer::Document& document, const Pulled& from,
                             const std::vector<Port>& ports, int node) const
{
    const Port* const end = end_for(from, ports);
    if (const auto link = end == nullptr
                              ? std::nullopt
                              : between(*add_from, Pin{node, end->number, end->out}))
    {
        nodes_layer::make_link(document, where, *link);
    }
}

// Where the wire was let go of or the right button pressed, or else a free place in sight.
std::pair<double, double> Interface::add_place() const
{
    const std::optional<ImVec2>& at = node_map_->add_at;
    return at ? std::pair{static_cast<double>(at->x / px(1.0F)),
                          static_cast<double>(at->y / px(1.0F))}
              : free_place();
}

void Interface::add_nodes(const RunView& run, Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const nodes_layer::Document& document = *held;
    if (ImGui::IsWindowAppearing())
    {
        ImGui::SetKeyboardFocusHere();
    }
    bool entered = false;
    widgets::text_field("##find a node", "Find a node", map.find,
                        ImGui::GetContentRegionAvail().x, &entered);

    // With a wire in the hand only those that it fits.
    const std::optional<NodeMap::Pulled> pulled = map.pulled(document);
    if (ImGui::IsWindowAppearing())
    {
        own_nodes_.read(); // another window may have put one there
    }
    const nodes_layer::Definitions& kept = own_nodes_.all();
    if (!own_nodes_.unreadable().empty())
    {
        widgets::small_wrapped("My nodes could not be read, and so they are left alone: " +
                                   own_nodes_.unreadable(),
                               palette::warning);
    }
    const auto lower = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
            return static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
        });
        return s;
    };
    const std::string wanted = lower(map.find);
    std::optional<nodes_layer::Offer> chosen;
    const char* group = nullptr;
    bool any = false;
    ImGui::BeginChild("nodes to add", ImVec2(0.0F, px(300.0F)), ImGuiChildFlags_NavFlattened);
    // What people made stands first: what this graph has, and then My nodes.
    std::vector<nodes_layer::Offer> all =
        nodes_layer::offers(document.definitions, kept, run.run->type());
    std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) {
        const auto place = [](const nodes_layer::Offer& o) {
            return o.kind != Kind::Mine ? 2 : o.in_graph ? 0 : 1;
        };
        return place(a) < place(b);
    });
    for (const nodes_layer::Offer& offer : all)
    {
        if (offer.kind == Kind::Put && !here().empty())
        {
            continue; // what is inside a node goes out of it instead
        }
        const std::vector<Port>& ports = offer.kind == Kind::Mine
                                             ? (offer.in_graph ? document.definitions : kept)
                                                   .at(offer.id)
                                                   .ports
                                             : nodes_layer::info(offer.kind).ports;
        if ((pulled && NodeMap::end_for(*pulled, ports) == nullptr) ||
            (!wanted.empty() && lower(offer.name + ' ' + offer.about).find(wanted) ==
                                    std::string::npos))
        {
            continue;
        }
        const Rgb& ink = title_color(offer.kind);
        const char* const in = offer.kind == Kind::Mine && !offer.in_graph ? "My nodes"
                               : offer.kind == Kind::Mine        ? "Made in this scene"
                               : &ink == &palette::node_number   ? "Numbers"
                               : &ink == &palette::node_maker    ? "Things"
                                                                 : "What is done with things";
        if (group != in)
        {
            group = in;
            ImGui::Spacing();
            widgets::small(in);
        }
        if (entered && !any)
        {
            chosen = offer; // the first that is left
        }
        any = true;
        const float y = ImGui::GetCursorScreenPos().y;
        if (widgets::menu_row(widgets::named(offer.name, "add " + offer.id).c_str(),
                              Icon::None))
        {
            chosen = offer;
        }
        widgets::tip(offer.about.c_str());
        const float x = ImGui::GetItemRectMin().x;
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(x + px(12.0F), y + px(10.0F)),
                                                  ImVec2(x + px(25.0F), y + px(22.0F)),
                                                  widgets::color(ink), px(3.0F));
    }
    if (!pulled)
    {
        const auto fits = [&](const char* words) {
            return wanted.empty() || lower(words).find(wanted) != std::string::npos;
        };
        const bool formula = fits("A formula that you type");
        const bool file = fits("A node from a file");
        if (formula || file)
        {
            ImGui::Spacing();
            widgets::small("One of your own");
        }
        if (formula && (widgets::menu_row("A formula that you type", Icon::None) ||
                        (entered && !any)))
        {
            make_formula(add_place(), actions);
            ImGui::CloseCurrentPopup();
        }
        else if (file && (widgets::menu_row("A node from a file", Icon::Open) || (entered && !any)))
        {
            actions.open_file = true;
            ImGui::CloseCurrentPopup();
        }
        any = any || formula || file;
    }
    if (!any)
    {
        widgets::small_wrapped(wanted.empty() ? "No node takes this wire."
                                              : "No node is called that.");
    }
    ImGui::EndChild();
    if (!chosen)
    {
        return;
    }
    if (chosen->kind == Kind::Mine && !chosen->in_graph)
    {
        nodes_layer::Shared copy = nodes_layer::copy_of(kept, chosen->id);
        if (differs_here(copy.definitions))
        {
            ask_about(std::move(copy), true);
            ImGui::CloseCurrentPopup();
            return;
        }
    }
    const auto [x, y] = add_place();
    const bool done = change_nodes(actions, [&](nodes_layer::Document& now) {
        int number = 0;
        const auto& choices = nodes_layer::choices(chosen->kind);
        const std::string word = chosen->kind == Kind::Mine ? chosen->id
                                 : choices.empty()          ? std::string{}
                                                            : std::string{choices.front().word};
        if (chosen->kind == Kind::Mine && !chosen->in_graph) // its copy, with all that it uses
        {
            const nodes_layer::Taken taken =
                nodes_layer::take_in(now.definitions, nodes_layer::copy_of(kept, chosen->id),
                                     nodes_layer::Choice::Ask);
            if (!taken.error.empty())
            {
                return taken.error;
            }
        }
        if (std::string bad = nodes_layer::add_node(now, here(), chosen->kind, word, &number);
            !bad.empty())
        {
            return bad;
        }
        nodes_layer::move_node(now, here(), number, std::round(x), std::round(y));
        if (chosen->kind == Kind::Number && pulled && !pulled->gives)
        {
            nodes_layer::set_word(now, here(), number, pulled->unit); // so nothing is another yet
            nodes_layer::set_value(now, here(), number, 1, pulled->value);
        }
        if (pulled)
        {
            map.lay(now, *pulled,
                    chosen->kind == Kind::Mine ? now.definitions.at(chosen->id).ports
                                               : nodes_layer::info(chosen->kind).ports,
                    number);
        }
        map.choose = number;
        return std::string{};
    });
    if (done || !node_desk_.refusal().empty())
    {
        ImGui::CloseCurrentPopup();
    }
}

void Interface::node_menu(const RunView& run, Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const nodes_layer::Document& document = *held;
    const Graph& graph = *nodes_layer::graph_at(document, here());
    const auto found = graph.nodes.find(map.menu_node);
    if (found == graph.nodes.end())
    {
        ImGui::CloseCurrentPopup();
        return;
    }
    const Node node = found->second; // it may be another one below
    bool entered = false;
    widgets::small("Name");
    widgets::text_field("##node name", "", map.renamed, ImGui::GetContentRegionAvail().x,
                        &entered);
    if (entered || (ImGui::IsItemDeactivated() && !ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
    {
        if (map.renamed != node.name)
        {
            change_nodes(actions, [&](nodes_layer::Document& now) {
                return nodes_layer::rename_node(now, here(), node.number, map.renamed);
            });
        }
        if (entered)
        {
            ImGui::CloseCurrentPopup();
        }
    }
    ImGui::Spacing();
    const std::vector<int> group =
        std::find(map.chosen.begin(), map.chosen.end(), node.number) == map.chosen.end()
            ? std::vector{node.number}
            : map.chosen;
    // One that is a node of one's own already would only be put into another one.
    if (node.kind != Kind::Put && node.kind != Kind::Grey &&
        (group.size() > 1 || node.kind != Kind::Mine) &&
        widgets::menu_row(group.size() == 1 ? "Make a node of it" : "Make one node of these",
                          Icon::Mine))
    {
        make_node(run, group, actions);
        ImGui::CloseCurrentPopup();
    }
    if (widgets::menu_row("Another one like it", Icon::Copies, "Ctrl+D"))
    {
        change_nodes(actions, [&](nodes_layer::Document& now) {
            int made = 0;
            std::string bad = nodes_layer::copy_node(now, here(), node.number, &made);
            if (bad.empty())
            {
                nodes_layer::move_node(now, here(), made, node.x + 30.0, node.y + 40.0);
                map.choose = made;
            }
            return bad;
        });
        ImGui::CloseCurrentPopup();
    }
    if (widgets::menu_row("Take it out", Icon::Close, "Delete"))
    {
        take_out({node.number}, {}, actions);
        focus_request_ = Part::Nodes; // its box would have the keyboard again
        ImGui::CloseCurrentPopup();
    }
    if (node.kind == Kind::Mine)
    {
        own_node_menu(node, document, actions);
    }
    // Every input by its name, so that the keyboard alone can lay a wire to any of them.
    const Wires wires = map.wires_of(held, node.number);
    const std::vector<Port> ports = ports_of(document, wires, node);
    bool first = true;
    for (const Port& port : ports)
    {
        if (port.out || port.gone)
        {
            continue;
        }
        if (first)
        {
            widgets::divider();
            widgets::small("What comes in by a wire");
            first = false;
        }
        std::string from;
        for (const nodes_layer::Link& link : wires)
        {
            if (link.to == node.number && link.in == port.number)
            {
                const auto source = graph.nodes.find(link.from);
                from = !from.empty() ? "several"
                       : source == graph.nodes.end()
                           ? "In"
                           : title_of(document, source->second);
            }
        }
        const std::string row =
            widgets::named(words_of(node, port).label, "wire " + std::to_string(port.number));
        if (widgets::menu_row(row.c_str(), Icon::None, from))
        {
            map.wanted = "node sources";
            map.menu_input = port.number;
            ImGui::CloseCurrentPopup();
        }
    }
}

// What could come into an input, with what does.
void Interface::node_sources(Actions& actions)
{
    NodeMap& map = *node_map_;
    const auto held = node_desk_.held();
    const nodes_layer::Document& document = *held;
    const Graph& graph = *nodes_layer::graph_at(document, here());
    const auto found = graph.nodes.find(map.menu_node);
    const bool inside = !here().empty();
    const Port* const input =
        map.menu_node == 0 && inside // what goes out at the end
            ? nodes_layer::find_port(document.definitions.at(here()).ports, map.menu_input, true)
        : found == graph.nodes.end()
            ? nullptr
            : nodes_layer::port_of(document.definitions, found->second, map.menu_input, false);
    if (input == nullptr)
    {
        ImGui::CloseCurrentPopup();
        return;
    }
    widgets::small(map.menu_node == 0 ? "What goes out as " + input->label
                                      : words_of(found->second, *input).label + " of " +
                                            title_of(document, found->second));
    ImGui::Spacing();
    const std::set<int> after =
        map.menu_node == 0 ? std::set<int>{} : node_desk_.after(map.menu_node);
    const Wires come = map.wires_of(held, map.menu_node);
    std::optional<nodes_layer::Link> pressed;
    bool there = false;
    bool any = false;
    const auto offer = [&](int number, const Port& port, const std::string& name) {
        if (port.gone || port.things != input->things)
        {
            return;
        }
        const nodes_layer::Link link{number, port.number, map.menu_node, map.menu_input};
        const bool now = std::find(come.begin(), come.end(), link) != come.end();
        any = true;
        const std::string row =
            widgets::named(name, "source " + std::to_string(number) + ' ' +
                                     std::to_string(port.number));
        if (widgets::menu_row(row.c_str(), Icon::None, now ? "comes in" : port.label))
        {
            pressed = link;
            there = now;
        }
        if (now)
        {
            widgets::tip("Press to take this wire out");
        }
    };
    if (inside && map.menu_node != 0)
    {
        for (const Port& port : document.definitions.at(here()).ports)
        {
            if (!port.out)
            {
                offer(0, port, "In");
            }
        }
    }
    for (const auto& [number, node] : graph.nodes)
    {
        if (after.contains(number))
        {
            continue; // it would close a ring
        }
        for (const Port& port : ports_of(document, {}, node))
        {
            if (port.out)
            {
                offer(number, port, title_of(document, node));
            }
        }
    }
    if (!any)
    {
        widgets::small_wrapped("Nothing here gives that yet. Add a node first.");
    }
    if (pressed)
    {
        change_nodes(actions, [&](nodes_layer::Document& now) {
            return there ? nodes_layer::remove_link(now, here(), *pressed)
                         : nodes_layer::make_link(now, here(), *pressed);
        });
        if (!input->things)
        {
            map.focus_on = {map.menu_node, map.menu_input}; // its field is another one now
        }
        ImGui::CloseCurrentPopup();
    }
}
} // namespace viewer
