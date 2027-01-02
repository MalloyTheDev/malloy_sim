#pragma once

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>

#include <imgui_node_editor.h>

#include "gui.hpp"
#include "gui_widgets.hpp"
#include "palette.hpp"

// What the Nodes tab keeps between frames of the toolkit's map: the numbers that it knows pins
// and wires by, where the map stands, and what is open over it. For gui_nodes.cpp and
// gui_own_nodes.cpp alone.
namespace viewer
{
namespace ed = ax::NodeEditor;
namespace nodes_layer = malloy::nodes;
using widgets::px;

inline constexpr float box_width = 212.0F; // logical pixels, as all of these
inline constexpr float title_height = 29.0F;
inline constexpr float row_gap = 4.0F;
inline constexpr float side = 11.0F;    // from the edge of a box to what stands in it
inline constexpr float dot = 5.0F;      // the end of a wire
inline constexpr float dot_room = 12.0F; // round its middle takes a press
inline constexpr float header_height = 46.0F;
inline constexpr float least_zoom = 0.7F; // that is still good to read
inline constexpr float all_zoom = 0.25F;
inline constexpr const char* what_tidy_does = "Puts the boxes in columns, each after what it takes from";
inline constexpr float about_width = 560.0F; // the card about a node of one's own
constexpr float edge_width = 132.0F; // of the boxes at the two ends of a node's own graph
inline constexpr int in_box = nodes_layer::max_number + 1; // what the toolkit knows those by
inline constexpr int out_box = nodes_layer::max_number + 2;
inline constexpr int new_port = -1; // the last dot of each, which makes another input or output
inline constexpr double most_filled = 1000.0; // the longest range that is shown as a filled part

using Wires = std::vector<nodes_layer::Link>;

struct Interface::NodeMap
{
    struct Pin
    {
        int node{0};
        int port{0};
        bool out{false};
        bool operator==(const Pin&) const = default;
        auto key() const { return std::tuple{node, port, out}; }
    };

    NodeMap()
    {
        ed::Config config;
        config.SettingsName = nullptr; // where nodes stand is in the scene
        config.SettingsContent = ed::SettingsContentFlags::None;
        config.CanvasSizeMode = ed::CanvasSizeMode::CenterOnly;
        for (const float zoom : {0.25F, 0.35F, 0.5F, 0.65F, 0.8F, 1.0F, 1.25F, 1.5F})
        {
            config.CustomZoomLevels.push_back(zoom);
        }
        editor = ed::CreateEditor(&config);
    }
    ~NodeMap() { ed::DestroyEditor(editor); }
    NodeMap(const NodeMap&) = delete;
    NodeMap& operator=(const NodeMap&) = delete;

    // The numbers that the toolkit knows pins and wires by. They stay the same while the map is
    // there.
    ed::PinId id_of(const Pin& pin)
    {
        const auto [at, fresh] = pin_ids.try_emplace(pin.key(), pins.size() + 1);
        if (fresh)
        {
            pins.push_back(pin);
        }
        return ed::PinId{at->second};
    }
    ed::LinkId id_of(const nodes_layer::Link& link)
    {
        const auto [at, fresh] = link_ids.try_emplace(
            std::tuple{link.from, link.out, link.to, link.in}, links.size() + 1);
        if (fresh)
        {
            links.push_back(link);
        }
        return ed::LinkId{at->second};
    }
    const Pin* pin(ed::PinId id) const
    {
        return id.Get() == 0 || id.Get() > pins.size() ? nullptr : &pins[id.Get() - 1];
    }
    const nodes_layer::Link* link(ed::LinkId id) const
    {
        return id.Get() == 0 || id.Get() > links.size() ? nullptr : &links[id.Get() - 1];
    }
    // From one end to the other, whichever was pulled.
    static std::optional<nodes_layer::Link> between(const Pin& a, const Pin& b)
    {
        if (a.out == b.out)
        {
            return std::nullopt;
        }
        const Pin& from = a.out ? a : b;
        const Pin& to = a.out ? b : a;
        return nodes_layer::Link{from.node, from.port, to.node, to.port};
    }
    // The wires of each node, looked up once for a graph, which can have thousands.
    const Wires& wires_of(const std::shared_ptr<const nodes_layer::Document>& document, int node)
    {
        if (wired != document || wired_where != where)
        {
            wired = document;
            wired_where = where;
            wires.clear();
            for (const nodes_layer::Link& link : nodes_layer::graph_at(*document, where)->links)
            {
                wires[link.from].push_back(link);
                wires[link.to].push_back(link);
            }
        }
        return wires[node];
    }
    // What comes into this input, if that is one wire alone.
    std::optional<nodes_layer::Link>
    only_wire(const std::shared_ptr<const nodes_layer::Document>& document, const Pin& input)
    {
        std::optional<nodes_layer::Link> only;
        for (const nodes_layer::Link& link : wires_of(document, input.node))
        {
            if (link.to == input.node && link.in == input.port)
            {
                if (only)
                {
                    return std::nullopt;
                }
                only = link;
            }
        }
        return only;
    }
    // The end of a wire, at the edge of a box.
    void end_dot(const Pin& end, float x, float middle, const Rgb& color)
    {
        ed::BeginPin(id_of(end), end.out ? ed::PinKind::Output : ed::PinKind::Input);
        ed::PinRect(ImVec2(x - px(dot_room), middle - px(dot_room)),
                    ImVec2(x + px(dot_room), middle + px(dot_room)));
        ed::PinPivotRect(ImVec2(x, middle), ImVec2(x, middle));
        widgets::place(end.out ? x - px(dot) : x, middle - px(dot));
        ImGui::Dummy(ImVec2(px(dot), 2.0F * px(dot)));
        ed::EndPin();
        ImDrawList& list = *ImGui::GetWindowDrawList();
        list.AddCircleFilled(ImVec2(x, middle), px(dot + 1.5F), widgets::color(palette::panel));
        list.AddCircleFilled(ImVec2(x, middle), px(dot), widgets::color(color));
    }
    // Puts this place of the map at the upper left of the panel.
    void show_from(const ImVec2& corner, float zoom, float seconds = 0.0F) const
    {
        ed::SetViewState(
            ed::ViewState{corner, ImVec2(corner.x + size.x / zoom, corner.y + size.y / zoom)},
            seconds);
    }
    void ask(const char* popup, int node, int input = 0)
    {
        wanted = popup;
        menu_node = node;
        menu_input = input;
        menu_at = ed::CanvasToScreen(ImVec2(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y));
    }
    // For what was made last: what to say of it while the pointer or the keyboard is on it.
    void hint(const std::string& words)
    {
        if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip))
        {
            return;
        }
        hinted = words;
        hint_at.reset();
        if (ImGui::GetIO().NavVisible && ImGui::IsItemFocused())
        {
            hint_at = ed::CanvasToScreen(
                ImVec2(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y + px(6.0F)));
        }
    }
    // And the mark of the keyboard, which the map follows when it goes out of sight.
    void keyboard()
    {
        if (!ImGui::IsItemFocused() || !ImGui::GetIO().NavVisible)
        {
            return;
        }
        const ImVec2 low = ImGui::GetItemRectMin();
        const ImVec2 top = ImGui::GetItemRectMax();
        widgets::focus_mark_at(ed::CanvasToScreen(low), ed::CanvasToScreen(top));
        node_on = drawn;
        if (ImGui::GetItemID() != on)
        {
            on = ImGui::GetItemID();
            show = ImRect(low, top);
        }
    }

    ed::EditorContext* editor{nullptr};
    std::map<std::tuple<int, int, bool>, std::size_t> pin_ids;
    std::vector<Pin> pins;
    std::map<std::tuple<int, int, int, int>, std::size_t> link_ids;
    std::vector<nodes_layer::Link> links;

    std::string where; // the graph that is shown, as the desk has it
    std::shared_ptr<const nodes_layer::Document> wired;
    std::string wired_where;
    std::map<int, Wires> wires;

    int run{-1};
    Id recipe{malloy::scene::no_id}; // which can be the same number in another scene
    std::optional<std::uint64_t> placed; // the version of the graph that the boxes stand as in
    float scale{0.0F};
    int fit{0}; // frames until it is brought into sight, or 0
    float least{least_zoom}; // and how small it may become for that
    // The toolkit's map is as large as the window, and the panel shows its upper left part. So
    // nothing on it moves when the panel gets another height. `in_sight` is that part, in the
    // places of the map.
    ImVec2 size{0.0F, 0.0F};
    ImRect in_sight;
    std::set<int> unfolded;
    int unit_of = 0;        // the number whose unit has the keyboard
    std::string unit_typed; // and what stands there now
    std::optional<int> choose;       // the node to select, once it has been drawn
    std::map<int, ImVec2> sizes;     // logical pixels, as they were drawn
    std::string hinted;              // for what the pointer rests on
    std::optional<ImVec2> hint_at;
    ImGuiID on{0};                   // what the keyboard was on last
    int drawn{0};                    // the node whose box is being drawn
    std::vector<int> chosen;         // those that are selected, in the frame before
    int enter{0};                    // one that was double-clicked
    int node_on{0};                  // the one that the keyboard is in, or 0
    std::pair<int, int> focus_on;    // the node and its input that get the keyboard, or 0
    std::optional<ImRect> show;      // and has to be brought into sight

    const char* wanted{nullptr}; // a popup to open
    int menu_node{0};
    int menu_input{0};
    ImVec2 menu_at;
    std::string renamed; // the name in the menu of a node
    // The node of one's own whose numbers and name are open, and the field that is typed in.
    struct About
    {
        std::string id;
        int node{0}; // the use of it that was pressed, or 0 from inside
        struct Typed
        {
            std::string key;
            std::string text;
            std::string shown; // what stood there
            Interface::CardField field{};
            int port{0};
        };
        std::optional<Typed> typing;
        std::optional<Typed> left; // for a field that is drawn before this one has the hand now
        std::string wrong;         // with what was typed last
        // Another unit gives an input another number. Its fields go on as those of the first
        // one, so that the keyboard stays in them.
        std::map<int, int> began_as;
        std::string key_of(int port) const
        {
            const auto at = began_as.find(port);
            return std::to_string(at == began_as.end() ? port : at->second) + ' ';
        }
        void goes_on(int port, int as)
        {
            const auto at = began_as.find(port);
            const int first = at == began_as.end() ? port : at->second;
            if (as != port)
            {
                began_as[as] = first;
            }
        }
        bool more{false};  // the list of what else could change is open
    };
    About about;
    // A node from a file or from My nodes that differs from the one that the graph has: it
    // waits for an answer.
    std::optional<nodes_layer::Shared> coming;
    bool coming_wired{false}; // it was chosen for the wire and the place of add_from and add_at
    std::vector<std::string> differences;
    std::string edges_at; // the node that In and Out have been placed in
    std::string coming_name;
    bool leave{false}; // the arrow was pressed
    bool coming_fits{true}; // it can take the place of the one that is here
    // Where a new node goes, and the wire that it was asked for with.
    std::optional<ImVec2> add_at; // on the map
    std::optional<Pin> add_from;
    struct Pulled
    {
        bool gives{false}; // from something that is given, or from something that is taken
        bool things{false};
        std::string unit;
        double value{0.0}; // what stands there now
    };
    std::optional<Pulled> pulled(const nodes_layer::Document& document) const;
    static const nodes_layer::Port* end_for(const Pulled& from,
                                            const std::vector<nodes_layer::Port>& ports);
    void lay(nodes_layer::Document& document, const Pulled& from,
             const std::vector<nodes_layer::Port>& ports, int node) const;
    std::string find;
    std::string graph_name;
    bool has_tidy{true}; // the line over the map has room for it, or else the menu has it
    bool has_show{true};
    std::string notice; // what had no room over the map
    bool notice_bad{false};
    float notice_high{0.0F};
};
} // namespace viewer
