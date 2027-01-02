#pragma once

#include <string>
#include <vector>

#include <malloy/nodes/change.hpp>
#include <malloy/nodes/text.hpp>

// "My nodes", the list in Add, and nodes that come from someone else. All three are the
// same thing: copying definitions from one place to another, never without being asked.
namespace malloy::nodes
{
enum class Found : unsigned char
{
    New,       // not here yet
    Same,      // the same text, so there is nothing to do
    Different, // the same id with other contents
};
struct Compared
{
    std::string id;
    std::string name;
    Found found{Found::New};
    std::vector<std::string> differences;
    bool can_replace{true};   // false when one number means two different things
    bool script_waits{false}; // it has a script that is not allowed here yet
};
std::vector<Compared> compare(const Definitions& here, const Definitions& coming,
                              const Allowed& allowed);

enum class Choice : unsigned char
{
    Ask,      // refuse when something differs, and say what
    KeepBoth, // what differs, and all that uses it, comes in under new ids
    UseNew,   // what comes in takes the place of what is here
};
struct Taken
{
    std::string error;
    std::string id; // what the shared node is called here: another id after KeepBoth
};
Taken take_in(Definitions& here, const Shared& coming, Choice choice,
              const NewId& new_id = random_id);

// One node with all it uses, copied out of a graph or out of "My nodes".
Shared copy_of(const Definitions& from, const std::string& id);

// What Add shows for a scene of this science: the kinds that are built in and fit it, then the
// nodes that people made.
struct Offer
{
    std::string name;
    std::string about;
    Kind kind{Kind::Mine};
    std::string id;
    bool in_graph{false};
    bool in_library{false};
    bool differ{false}; // the two copies are not the same. Nothing happens by itself
};
std::vector<Offer> offers(const Definitions& here, const Definitions& library,
                          scenario::ScenarioType science);
} // namespace malloy::nodes
