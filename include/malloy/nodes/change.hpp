#pragma once

#include <functional>
#include <string>
#include <vector>

#include <malloy/nodes/build.hpp>
#include <malloy/nodes/model.hpp>

// Every change a person can make to nodes and definitions. `where` is "" for the outermost
// graph, or the id of a definition made of nodes. Each returns what was wrong, or nothing, and
// a change that was refused has changed nothing. There is no undo here: the document is written
// (text.hpp) and given to the run as its recipe, and the run has the one undo (ADR 0022).
namespace malloy::nodes
{
// 32 hexadecimal digits from the computer's own source of chance. Tests hand in theirs.
std::string random_id();
using NewId = std::function<std::string()>;

// --- Nodes ---
// A node inside a definition gets its number by chance, as an input does (add_port()).
std::string add_node(Document& document, const std::string& where, Kind kind,
                     const std::string& word, int* number = nullptr,
                     const NewId& new_id = random_id);
std::string set_value(Document& document, const std::string& where, int node, int input,
                      Real value);
std::string make_link(Document& document, const std::string& where, const Link& link);
// An input goes back to what its kind starts with.
std::string clear_value(Document& document, const std::string& where, int node, int input);
std::string set_word(Document& document, const std::string& where, int node,
                     const std::string& word);
std::string rename_node(Document& document, const std::string& where, int node,
                        const std::string& name);
std::string move_node(Document& document, const std::string& where, int node, Real x, Real y);
std::string remove_link(Document& document, const std::string& where, const Link& link);
// Another one beside it, with its values and its wires in. What it makes is new.
std::string copy_node(Document& document, const std::string& where, int node,
                      int* number = nullptr, const NewId& new_id = random_id);
std::string remove_node(Document& document, const std::string& where, int node);

// --- A group from nodes, and back ---
struct Regrouped
{
    std::string error;
    int node{0};    // the one new node, after make_from
    std::string id; // its definition
    std::vector<std::string> notes;
};
// Puts the chosen nodes into a new definition, with one node in their place. What is built is
// the same to the last bit, and every thing keeps its item. "Put in scene" stays outside.
// `scene` says what units and sciences there are, for the numbers that come in.
Regrouped make_from(Document& document, const std::string& where, const std::set<int>& chosen,
                    const std::string& name, const scene::Scene& scene,
                    const Scripts& scripts = {}, const NewId& new_id = random_id);
// Puts what is inside one node in its place. The definition and its other uses stay. Nodes get
// back the numbers they had before make_from, where those are free, and things their items.
Regrouped open_up(Document& document, const std::string& where, int node,
                  const NewId& new_id = random_id);

// --- Making and changing a definition ---
// The words in a formula that are no function and no input yet, each once.
std::vector<std::string> unknown_words(const std::string& text, const std::vector<Port>& ports);
// One output for each formula. Words that no given port has become inputs without a unit.
std::string add_formula_node(Document& document, const std::string& name, std::vector<Port> ports,
                             const std::map<int, std::string>& formulas, std::string& id,
                             const NewId& new_id = random_id);
// A script the person wrote here is allowed from the start. Its inputs are its param()s and its
// output what it makes: script::ports_of() (script/for_nodes.hpp) reads them from the text.
std::string add_script_node(Document& document, const std::string& name,
                            const std::vector<Port>& ports, const std::string& text,
                            Allowed& allowed, std::string& id, const NewId& new_id = random_id);

// All uses in the scene change with the definition. Permission for a script goes along
// only when the script had it before.
std::string rename_port(Document& document, const std::string& id, int port,
                        const std::string& label, Allowed& allowed);
std::string set_range(Document& document, const std::string& id, int port, Real start,
                      Real lowest, Real highest, Allowed& allowed);
std::string remove_port(Document& document, const std::string& id, int port, Allowed& allowed);
std::string bring_back(Document& document, const std::string& id, int port, Allowed& allowed);
// The port's own number is not used: it gets one by chance, so that two people who each
// add an input to their copy of one node never give it the same number.
std::string add_port(Document& document, const std::string& id, Port port, Allowed& allowed,
                     int* number = nullptr, const NewId& new_id = random_id);
// A number keeps its unit for ever once anything can hang on it. So this takes the old
// input away and adds one with the same label and a new number, and what people had
// typed or wired is left over and listed. Nothing read as meters is ever read as seconds.
// Only when no node uses the definition and `library` has no copy does it change in place.
std::string change_unit(Document& document, const Definitions& library, const std::string& id,
                        int port, const std::string& unit, Real start, Allowed& allowed,
                        int* number = nullptr, const NewId& new_id = random_id);
std::string set_formula(Document& document, const std::string& id, int output,
                        const std::string& text, bool add_unknown,
                        const NewId& new_id = random_id);
// With the inputs it asks for now. One that is there already, by its name in the script, keeps
// its number, its label, its unit and what hangs on it, and one it does not ask for any more is gone.
std::string set_script(Document& document, const std::string& id, const std::string& text,
                       const std::vector<Port>& ports, Allowed& allowed,
                       const NewId& new_id = random_id);
std::string describe_node(Document& document, const std::string& id, const std::string& name,
                          const std::string& about, const std::string& by, Allowed& allowed);
// Definitions that no node uses any more, taken out. It returns how many.
std::size_t drop_unused(Document& document);
// A second definition with its own id, for "change only this one", and the node uses it.
std::string make_own_copy(Document& document, const std::string& where, int node,
                          Allowed& allowed, std::string& id, const NewId& new_id = random_id);

// Wires and typed values that belong to an input or output that is gone. Each is a
// sentence. They are kept in the scene and not used.
std::vector<std::string> leftovers(const Document& document);
std::size_t uses_of(const Document& document, const std::string& id);
} // namespace malloy::nodes
