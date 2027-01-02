#include <malloy/nodes/share.hpp>

#include <algorithm>

namespace malloy::nodes
{
namespace
{
std::string port_name(const Port& port) { return (port.out ? "Output " : "Input ") + port.label; }

std::vector<std::string> differences(const Definition& mine, const Definition& theirs,
                                     bool& can_replace)
{
    std::vector<std::string> out;
    if (mine.body == Body::Grey || theirs.body == Body::Grey)
    {
        return {
            "One of the two is from a newer version, so this program cannot tell them apart."};
    }
    const auto text = [&](const char* what, const std::string& a, const std::string& b)
    {
        if (a != b)
        {
            out.push_back(std::string{what} + " is \"" + b + "\", and \"" + a + "\" here.");
        }
    };
    text("The name", mine.name, theirs.name);
    text("The line about it", mine.about, theirs.about);
    text("The maker", mine.by, theirs.by);
    for (const Port& port : theirs.ports)
    {
        const auto same = std::ranges::find(mine.ports, port.number, &Port::number);
        if (same == mine.ports.end())
        {
            out.push_back(port_name(port) +
                          (port.gone ? " was added and taken away again." : " is new."));
            continue;
        }
        if (same->out != port.out || same->things != port.things || same->unit != port.unit)
        {
            can_replace = false;
            out.push_back(port_name(port) + " has the number of " + port_name(*same) +
                          " here, and is another thing.");
            continue;
        }
        if (same->gone != port.gone)
        {
            out.push_back(port_name(port) + (port.gone ? " is gone." : " is back."));
        }
        text((port_name(port) + ": the name").c_str(), same->label, port.label);
        text((port_name(port) + ": the word in the text").c_str(), same->word, port.word);
        if (same->start != port.start)
        {
            out.push_back(port_name(port) + " starts at " + number_text(port.start) +
                          ", and at " + number_text(same->start) + " here.");
        }
        if (same->lowest != port.lowest || same->highest != port.highest ||
            same->above != port.above || same->whole != port.whole)
        {
            const auto range = [](const Port& p)
            { return range_text(p).empty() ? std::string{"any number"} : range_text(p); };
            out.push_back(port_name(port) + " takes " + range(port) + ", and " + range(*same) +
                          " here.");
        }
    }
    for (const Port& port : mine.ports)
    {
        if (std::ranges::find(theirs.ports, port.number, &Port::number) == theirs.ports.end() &&
            !port.gone)
        {
            out.push_back(port_name(port) + " is only in the one here.");
        }
    }
    Definition a;
    Definition b;
    a.body = mine.body;
    a.graph = mine.graph;
    a.formulas = mine.formulas;
    a.script = mine.script;
    b.body = theirs.body;
    b.graph = theirs.graph;
    b.formulas = theirs.formulas;
    b.script = theirs.script;
    if (write(a) != write(b))
    {
        out.push_back(mine.body != theirs.body || theirs.body == Body::Graph
                          ? "What is inside is different."
                      : theirs.body == Body::Script ? "The script is different."
                                                    : "The formulas are different.");
    }
    if (out.empty())
    {
        out.emplace_back("The inputs and outputs are in another order.");
    }
    return out;
}
} // namespace

std::vector<Compared> compare(const Definitions& here, const Definitions& coming,
                              const Allowed& allowed)
{
    std::vector<Compared> out;
    for (const auto& [id, definition] : coming)
    {
        Compared each;
        each.id = id;
        each.name = definition.name;
        each.script_waits =
            definition.body == Body::Script && !allowed.contains(fingerprint(definition));
        if (const auto mine = here.find(id); mine != here.end())
        {
            each.found = fingerprint(mine->second) == fingerprint(definition) ? Found::Same
                                                                              : Found::Different;
            if (each.found == Found::Different)
            {
                each.differences = differences(mine->second, definition, each.can_replace);
            }
        }
        out.push_back(each);
    }
    return out;
}

Taken take_in(Definitions& here, const Shared& coming, Choice choice, const NewId& new_id)
{
    std::set<std::string> differ;
    std::string what;
    bool can_replace = true;
    for (const Compared& each : compare(here, coming.definitions, {}))
    {
        if (each.found == Found::Different)
        {
            differ.insert(each.id);
            what = what.empty() ? each.name : what;
            can_replace = can_replace && each.can_replace;
        }
    }
    if (!differ.empty() && choice == Choice::Ask)
    {
        return {"Another " + what + " is here already. Keep both, or use the new one.", {}};
    }
    if (!can_replace && choice == Choice::UseNew)
    {
        return {"The new " + what +
                    " uses one number for something else than the one here, so values would be "
                    "read wrongly. Keep both.",
                {}};
    }
    std::map<std::string, std::string> new_ids;
    if (choice == Choice::KeepBoth)
    {
        // A node that uses a changed one has to point to its new id, and then it is not
        // the same node as the one here any more either.
        for (const auto& [id, definition] : coming.definitions)
        {
            const std::set<std::string> inside = all_inside(coming.definitions, id);
            if (std::ranges::any_of(inside, [&](const std::string& each)
                                    { return differ.contains(each); }))
            {
                new_ids[id] = new_id();
            }
        }
    }
    Definitions all = here;
    for (const auto& [id, definition] : coming.definitions)
    {
        Definition copy = definition;
        if (const auto other = new_ids.find(id); other != new_ids.end())
        {
            copy.id = other->second;
            if (copy.body == Body::Grey) // its first line begins with the id
            {
                copy.raw[0].replace(0, id.size(), copy.id);
            }
        }
        for (auto& [number, node] : copy.graph.nodes)
        {
            const auto other = node.kind == Kind::Mine ? new_ids.find(node.word) : new_ids.end();
            node.word = other == new_ids.end() ? node.word : other->second;
        }
        all[copy.id] = copy;
    }
    // Two people can each have put one's node inside the other's.
    const std::string error = all.size() > max_definitions
                                  ? "There are too many nodes of your own here."
                                  : check_inside(all, {});
    if (!error.empty())
    {
        return {error, {}};
    }
    here = std::move(all);
    const auto other = new_ids.find(coming.id);
    return {{}, other == new_ids.end() ? coming.id : other->second};
}

Shared copy_of(const Definitions& from, const std::string& id)
{
    Shared out{id, {}};
    for (const std::string& each : all_inside(from, id))
    {
        out.definitions[each] = from.at(each);
    }
    return out;
}

namespace
{
// Whether a node differs between two places, itself or anywhere inside it: it holds the
// nodes it uses by id, so its own text says nothing of a change in one of them.
bool differs_inside(const Definitions& here, const Definitions& library, const std::string& id)
{
    std::set<std::string> ids = all_inside(here, id);
    ids.merge(all_inside(library, id));
    ids.insert(id);
    return std::ranges::any_of(ids,
                               [&](const std::string& one)
                               {
                                   return !here.contains(one) || !library.contains(one) ||
                                          fingerprint(here.at(one)) !=
                                              fingerprint(library.at(one));
                               });
}
} // namespace

std::vector<Offer> offers(const Definitions& here, const Definitions& library,
                          scenario::ScenarioType science)
{
    std::vector<Offer> out;
    for (const KindInfo& kind : kinds())
    {
        if (kind.kind != Kind::Mine && fits(kind.kind, science))
        {
            out.push_back({std::string{kind.title},
                           std::string{kind.about},
                           kind.kind,
                           {},
                           false,
                           false,
                           false});
        }
    }
    const std::size_t built_in = out.size();
    Definitions all = library;
    for (const auto& [id, definition] : here)
    {
        all[id] = definition; // where both have it, Add gives the graph's
    }
    for (const auto& [id, definition] : all)
    {
        if (definition.body != Body::Grey)
        {
            const bool both = here.contains(id) && library.contains(id);
            out.push_back({definition.name, definition.about, Kind::Mine, id, here.contains(id),
                           library.contains(id), both && differs_inside(here, library, id)});
        }
    }
    std::ranges::stable_sort(out.begin() + static_cast<std::ptrdiff_t>(built_in), out.end(), {},
                             &Offer::name);
    return out;
}
} // namespace malloy::nodes
