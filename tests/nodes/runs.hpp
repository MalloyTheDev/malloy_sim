#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <malloy/nodes/rebuild.hpp>

#include "../scene/scenes.hpp"
#include "examples.hpp"

// Nodes that build into a run, for the tests of building again.
namespace node_tests
{
namespace scene = malloy::scene;
using scene::Id;
using scene::Timeline;

inline Timeline begun(Scene start)
{
    Timeline::Begun made = Timeline::begin(std::move(start));
    if (!made.run)
    {
        std::cerr << describe(made.problems.front()) << '\n';
        std::exit(1);
    }
    return std::move(*made.run);
}

inline Id put_recipe(Timeline& run, const Document& document)
{
    const Id id = run.new_id();
    return run.set_recipe({id, "nodes", "Nodes", write(document), {}}).empty() ? id
                                                                               : scene::no_id;
}
inline bool edit(Timeline& run, Id id, const Document& document)
{
    scene::Recipe recipe = *run.recipe(id);
    recipe.text = write(document);
    return run.set_recipe(std::move(recipe)).empty();
}

// The thing of the run that the nodes call this, or nothing.
inline const scene::Thing* find_item(const std::vector<scene::Thing>& things, const Timeline& run,
                                     const std::string& item)
{
    const auto at = std::ranges::find_if(things, [&](const scene::Thing& thing)
                                         { return run.origin(thing.id).item == item; });
    return at == things.end() ? nullptr : &*at;
}
inline Real value(const Timeline& run, const std::string& item, const char* field,
                  std::size_t place = 0)
{
    const auto things = run.worlds().things();
    const scene::Thing* const thing = find_item(things, run, item);
    return thing == nullptr ? NAN : malloy::scenario::values_of(thing->object, field)[place];
}
inline Id id_of(const Timeline& run, const std::string& item)
{
    const auto things = run.worlds().things();
    const scene::Thing* const thing = find_item(things, run, item);
    return thing == nullptr ? scene::no_id : thing->id;
}

inline std::string counts(const Rebuilt& r)
{
    return r.error + "+" + std::to_string(r.added) + " -" + std::to_string(r.removed) + " ~" +
           std::to_string(r.changed) + " =" + std::to_string(r.kept);
}

// Whether the run holds what the nodes give, item by item, and nothing else of them.
inline std::string differs(const Timeline& run, Id recipe, const Document& document)
{
    const Built wanted = build(document, run.now());
    const auto things = run.worlds().things();
    std::size_t here = 0;
    std::map<std::string, Id> ids;
    for (const scene::Thing& thing : things)
    {
        here += run.origin(thing.id).recipe == recipe ? 1 : 0;
        ids[run.origin(thing.id).item] = thing.id;
    }
    if (here != wanted.items.size())
    {
        return std::to_string(here) + " things and not " + std::to_string(wanted.items.size());
    }
    for (const Item& item : wanted.items)
    {
        const scene::Thing* const thing = find_item(things, run, item.item);
        malloy::scenario::Object object = item.object;
        if (object.kind == ObjectKind::Spring)
        {
            malloy::scenario::values_of(object, "a")[0] = static_cast<Real>(ids[item.a]);
            malloy::scenario::values_of(object, "b")[0] = static_cast<Real>(ids[item.b]);
        }
        if (thing == nullptr || run.label(thing->id) != item.name ||
            !scene_tests::alike(thing->object, object))
        {
            return item.item + " is not as the nodes say";
        }
    }
    return {};
}

// Beads that each have a node of their own, and springs that join those that are wired in, in
// the order of their wires. So a bead can go, come in, or change places. Spring `springs#2`
// begins at bead 2.
struct Chain
{
    Document document;
    int springs{0};
    int put{0};

    explicit Chain(int beads, const std::string& word = {})
    {
        for (int i = 1; i <= beads; ++i)
        {
            make(document, Kind::Bead, {{2, i}, {3, i * i}});
        }
        springs = make(document, Kind::Springs, {}, {}, word);
        put = make(document, Kind::Put, {}, {{springs, 5, 1}});
    }
    void order(const std::vector<int>& beads)
    {
        std::erase_if(document.graph.links, [&](const Link& link) { return link.to == springs; });
        for (const int bead : beads)
        {
            document.graph.links.push_back({bead, 8, springs, 1});
        }
        tidy(document.graph);
    }
    std::string spring(int bead) const
    {
        return std::to_string(springs) + '#' + std::to_string(bead);
    }
};
} // namespace node_tests
