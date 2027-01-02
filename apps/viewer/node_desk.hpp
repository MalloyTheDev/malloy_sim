#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <malloy/nodes/build.hpp>
#include <malloy/nodes/change.hpp>
#include <malloy/nodes/model.hpp>
#include <malloy/scene/timeline.hpp>

// The graph of nodes that is being worked on in the Nodes tab (ADR 0027, docs/17). The run
// keeps every graph as the text of a recipe, and has the one undo. This reads the text, makes
// the edits in it, and says what came of them: what is not built yet, what is wrong, and what
// the numbers on the wires are. It computes nothing of its own, and has no toolkit.
namespace viewer
{
class NodeDesk
{
public:
    using Id = malloy::scene::Id;

    // --- which graph ---

    // Once a frame: what the run has now. The graph that is open stays so while it is there,
    // and otherwise it is the newest one. `run_number` is another one for another scene.
    void look_at(const malloy::scene::Timeline& run, int run_number, std::uint64_t run_version);
    void open(Id recipe);
    Id recipe() const { return recipe_; } // no_id while the scene has no nodes
    const std::string& name() const { return name_; }
    bool units() const { return units_; } // whether the scene has any

    // --- what is in it ---

    const malloy::nodes::Document& document() const { return *document_; }
    // The same, for who goes through it while it may be changed: an edit puts another one in
    // its place, and this one stays as long as it is held.
    std::shared_ptr<const malloy::nodes::Document> held() const { return document_; }
    // The graph that is shown: the outermost one, or what is inside a node that somebody made.
    const malloy::nodes::Graph& graph() const;
    // Which one that is, as nodes/change.hpp has it: "" or the id of a definition.
    const std::string& where() const;
    // Into the node of this number, if it is made of nodes, and out again. An edit in there
    // counts for every use of that definition.
    bool enter(int node);
    void leave();
    struct Step
    {
        std::string definition;
        int node{0}; // that it was entered by
    };
    const std::vector<Step>& way_in() const { return way_in_; }
    // Why its text cannot be shown, or nothing.
    const std::string& unreadable() const { return unreadable_; }
    // Another number whenever the nodes may be others, or may stand at other places.
    std::uint64_t version() const { return version_; }

    // --- changing it ---

    // What to hand to the run: the whole recipe, and what the hand is on, so that the edits of
    // one drag are undone together (Playback::edit_recipe()).
    struct Edit
    {
        malloy::scene::Recipe recipe;
        std::string field;
    };
    // Makes a change as nodes/change.hpp has them: `make` says what was wrong, or nothing. One
    // that was refused has changed nothing, and refusal() says why until the next one.
    std::optional<Edit> edit(const std::function<std::string(malloy::nodes::Document&)>& make,
                             const std::string& field = {});
    std::optional<Edit> rename(const std::string& name);
    // A new graph with this in it. The run gives it its number (Session).
    static Edit first(const std::string& name, const malloy::nodes::Document& document);
    const std::string& refusal() const { return refusal_; }
    void refuse(std::string why)
    {
        refusal_ = std::move(why);
        ++refusals_;
    }
    void forget_refusal() { refusal_.clear(); }
    int refusals() const { return refusals_; } // how many there were, for who asks for a new one

    // --- what came of it ---

    // Each thing that differs from what was last built, in words: "Radius 3 to 4 m". Where
    // nodes stand on the map is none of that.
    const std::vector<std::string>& waiting() const { return waiting_; }
    bool built_before() const { return built_before_; }

    // Tries the graph as it is now, without the run: what would be built, what is wrong, and
    // what comes out of the nodes that give numbers. Only when something has changed.
    void try_it(const malloy::scene::Timeline& run);
    bool tried() const { return !untried_; }
    std::size_t gives() const { return gives_; }          // how many things
    const std::string& wrong() const { return wrong_; }   // in people's words, or nothing
    int wrong_at() const;                                 // the node in this graph, or 0
    const std::string* shown(int node, int out) const;    // "42164 km", or null
    // The unit that was worked out with that number, as text, or nothing.
    std::string unit_of(int node, int out) const;
    // Why it has none, in people's words, or nothing.
    std::string trouble(int node, int out) const;
    // This node and all that wait for what it gives. A wire from one of them to it would close
    // a ring.
    std::set<int> after(int node) const;

private:
    void read(const malloy::scene::Recipe& recipe);
    void compare(const std::string& built);
    void keep_way_in();

    Id recipe_{malloy::scene::no_id};
    int run_number_{-1};
    std::uint64_t run_version_{0};
    std::string name_;
    bool units_{true};
    std::string text_;
    std::string built_;
    std::shared_ptr<const malloy::nodes::Document> document_{
        std::make_shared<const malloy::nodes::Document>()};
    std::string unreadable_;
    std::string refusal_;
    int refusals_{0};
    std::uint64_t version_{0};
    std::vector<Step> way_in_;

    std::vector<std::string> waiting_;
    bool built_before_{false};

    bool untried_{true};
    std::size_t gives_{0};
    std::string wrong_;
    std::vector<int> wrong_at_; // the nodes on the way to it, from the outermost graph on
    struct Given
    {
        std::string text;
        std::string unit;
        std::string error; // or why there is neither
    };
    std::map<std::pair<int, int>, Given> shown_;
};

// Each thing that differs between two graphs and has a say in what they build, in words.
std::vector<std::string> what_differs(const malloy::nodes::Document& before,
                                      const malloy::nodes::Document& now, bool units = true);

// A graph to begin with in a scene of this kind, or nothing where nodes have no things for its
// science yet.
struct FirstNodes
{
    std::string name;
    std::string about;
    malloy::nodes::Document document;
};
// `floor` says whether things have something to stand on already.
std::optional<FirstNodes> first_nodes(const malloy::scene::Scene& scene, bool floor);

// Puts the nodes of a graph in columns, each to the right of what it takes from. One that only
// a later version knows stays where it is. `size` says
// how wide and high one is drawn, in the units of the map.
std::string tidy_up(malloy::nodes::Document& document, const std::string& where,
                    const std::function<std::pair<double, double>(int node)>& size);

// What stands beside an input or an output: its name, and the unit apart from it.
struct PortWords
{
    std::string label;
    std::string unit;
};
// Without units in the scene only an angle has one.
PortWords words_of(const malloy::nodes::Node& node, const malloy::nodes::Port& port,
                   bool units = true);

// What a node is called: its name, or what its kind is.
std::string title_of(const malloy::nodes::Document& document, const malloy::nodes::Node& node);
} // namespace viewer
