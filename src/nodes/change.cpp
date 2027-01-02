#include <malloy/nodes/change.hpp>

#include <algorithm>
#include <random>

#include <malloy/nodes/text.hpp>

namespace malloy::nodes
{
namespace
{
std::string unique_name(const Graph& graph, const std::string& base)
{
    const auto taken = [&](const std::string& name)
    {
        return std::ranges::any_of(graph.nodes,
                                   [&](const auto& each) { return each.second.name == name; });
    };
    std::string name = base;
    for (int i = 2; taken(name); ++i)
    {
        name = base + ' ' + std::to_string(i);
    }
    return name;
}

bool is_dead(const Definitions& definitions, const Node& node, int port, bool out)
{
    const auto found = definitions.find(node.word);
    if (node.kind != Kind::Mine || found == definitions.end() || found->second.body == Body::Grey)
    {
        return false;
    }
    const Port* at = find_port(found->second.ports, port, out);
    return at == nullptr || at->gone;
}

// The same for either end of a wire, the edge of the graph with it.
bool is_dead_end(const Document& document, const std::string& where, const Link& link, bool from)
{
    const int node = from ? link.from : link.to;
    const int port = from ? link.out : link.in;
    if (node != 0)
    {
        return is_dead(document.definitions, graph_at(document, where)->nodes.at(node), port,
                       from);
    }
    const Port* edge = find_port(document.definitions.at(where).ports, port, !from);
    return edge == nullptr || edge->gone;
}

// The lasting name of a node inside a node that somebody made, as the graph outside calls it
// (model.hpp, Node).
std::string name_outside(const Node& use, const std::string& way)
{
    std::size_t end = way.size();
    while (end != std::string::npos)
    {
        if (const auto known = use.inner.find(way.substr(0, end)); known != use.inner.end())
        {
            return known->second + way.substr(end);
        }
        end = way.rfind('/', end - 1);
    }
    return (use.as.empty() ? std::to_string(use.number) : use.as) + '/' + way;
}

// What nodes are called from outside grows with every group around them, and a text holds
// only so much of it.
std::string names_error(const Graph& graph)
{
    for (const auto& [number, node] : graph.nodes)
    {
        bool good = node.as.size() <= max_way && node.inner.size() <= max_graph_nodes;
        for (const auto& [way, name] : node.inner)
        {
            good = good && way.size() <= max_way && name.size() <= max_way;
        }
        if (!good)
        {
            return "There are too many nodes inside " + node.name + " to keep the names of.";
        }
    }
    return {};
}

// Changes a copy and keeps it only when it is sound.
std::string change(Document& document, const std::string& id, Allowed* allowed,
                   const std::function<std::string(Definition&)>& how)
{
    const auto found = document.definitions.find(id);
    if (found == document.definitions.end() || found->second.body == Body::Grey)
    {
        return "There is no such node here that can be changed.";
    }
    Definition changed = found->second;
    std::string error = how(changed);
    if (error.empty())
    {
        error = definition_error(changed);
    }
    if (error.empty())
    {
        if (allowed != nullptr && changed.body == Body::Script &&
            allowed->contains(fingerprint(found->second)))
        {
            allowed->insert(fingerprint(changed));
        }
        found->second = std::move(changed);
    }
    return error;
}

std::string with_port(Document& document, const std::string& id, int port, Allowed& allowed,
                      const std::function<std::string(Port&)>& how)
{
    return change(document, id, &allowed,
                  [&](Definition& definition) -> std::string
                  {
                      const auto at = std::ranges::find(definition.ports, port, &Port::number);
                      return at == definition.ports.end() ? "There is no such input or output."
                                                          : how(*at);
                  });
}

int chance_number(const std::vector<Port>& ports, const NewId& new_id)
{
    int number = 0;
    while (number < 1000 || std::ranges::find(ports, number, &Port::number) != ports.end())
    {
        number = static_cast<int>(std::stoul(new_id().substr(0, 7), nullptr, 16));
    }
    return number;
}

// The number for one more node. In the outermost graph it is the next one. Inside a definition
// it comes by chance, so that two people who each add a node to their copy of one definition
// never give it the same number, and one is not taken for the other afterwards.
int next_number(const Graph& graph, const std::string& where, const NewId& new_id)
{
    int number = where.empty() ? graph.last + 1 : 0;
    while (!where.empty() && (number < 1000 || graph.nodes.contains(number)))
    {
        number = static_cast<int>(std::stoul(new_id().substr(0, 7), nullptr, 16));
    }
    return number;
}
int take_number(Graph& graph, const std::string& where, const NewId& new_id)
{
    const int number = next_number(graph, where, new_id);
    graph.last = std::max(graph.last, number);
    return number;
}
} // namespace

std::string random_id()
{
    std::random_device chance;
    std::string id;
    for (int i = 0; i < 32; ++i)
    {
        id += "0123456789abcdef"[chance() & 0xFU];
    }
    return id;
}

std::string add_node(Document& document, const std::string& where, Kind kind,
                     const std::string& word, int* number, const NewId& new_id)
{
    Graph* graph = graph_at(document, where);
    if (graph == nullptr || kind == Kind::Grey)
    {
        return "Nothing can be added there.";
    }
    if (kind == Kind::Put && !where.empty())
    {
        return "Put in scene cannot be inside a node. Wire the things to an output instead.";
    }
    if (graph->nodes.size() >= max_graph_nodes || graph->last >= max_number)
    {
        return "This graph is full.";
    }
    if (std::string bad = word_error(kind, word); !bad.empty())
    {
        return bad;
    }
    const auto definition = document.definitions.find(word);
    if (kind == Kind::Mine && definition == document.definitions.end())
    {
        return "There is no such node here.";
    }
    Node node;
    node.number = next_number(*graph, where, new_id);
    node.kind = kind;
    node.word = word;
    node.name = unique_name(*graph, kind == Kind::Mine ? definition->second.name
                                                       : std::string{info(kind).title});
    if (node.name.size() > 64)
    {
        node.name = "My node " + std::to_string(node.number);
    }
    graph->nodes[node.number] = node;
    const std::string error =
        kind == Kind::Mine ? check_inside(document.definitions, {}) : std::string{};
    if (!error.empty())
    {
        graph->nodes.erase(node.number);
        return error;
    }
    graph->last = std::max(graph->last, node.number);
    if (number != nullptr)
    {
        *number = node.number;
    }
    return {};
}

std::string set_value(Document& document, const std::string& where, int node, int input,
                      Real value)
{
    Graph* graph = graph_at(document, where);
    const Port* port = graph == nullptr || !graph->nodes.contains(node)
                           ? nullptr
                           : port_of(document.definitions, graph->nodes[node], input, false);
    if (port == nullptr || port->gone || port->things)
    {
        return "This node has no such number to set.";
    }
    if (!usable(value) || !inside(*port, value))
    {
        const std::string range = range_text(*port);
        return port->label + " must be " + (range.empty() ? "a number that can be used" : range) +
               ".";
    }
    graph->nodes[node].values[input] = value;
    return {};
}

std::string clear_value(Document& document, const std::string& where, int node, int input)
{
    Graph* const graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) ||
        graph->nodes[node].values.erase(input) == 0)
    {
        return "Nothing was typed there.";
    }
    return {};
}

std::string set_word(Document& document, const std::string& where, int node,
                     const std::string& word)
{
    Graph* const graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) || graph->nodes[node].kind >= Kind::Mine)
    {
        return "This node has no menu.";
    }
    const std::string bad = word_error(graph->nodes[node].kind, word);
    if (bad.empty())
    {
        graph->nodes[node].word = word;
    }
    return bad;
}

std::string rename_node(Document& document, const std::string& where, int node,
                        const std::string& name)
{
    Graph* const graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) || graph->nodes[node].kind == Kind::Grey)
    {
        return "There is no such node that can be renamed.";
    }
    const std::string bad = text_error(name, 64);
    if (name.empty() || !bad.empty())
    {
        return name.empty() ? "A node needs a name." : "The name " + bad + ".";
    }
    graph->nodes[node].name = name;
    return {};
}

std::string move_node(Document& document, const std::string& where, int node, Real x, Real y)
{
    Graph* const graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) ||
        graph->nodes[node].kind == Kind::Grey || !usable(x) || !usable(y))
    {
        return "This node cannot be moved there.";
    }
    graph->nodes[node].x = x;
    graph->nodes[node].y = y;
    return {};
}

std::string remove_link(Document& document, const std::string& where, const Link& link)
{
    Graph* const graph = graph_at(document, where);
    return graph == nullptr || std::erase(graph->links, link) == 0 ? "There is no such wire."
                                                                   : std::string{};
}

std::string copy_node(Document& document, const std::string& where, int node, int* number,
                      const NewId& new_id)
{
    Graph* const graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) || graph->nodes[node].kind == Kind::Grey)
    {
        return "There is no such node that can be copied.";
    }
    const Node from = graph->nodes[node];
    int made = 0;
    std::string error = add_node(document, where, from.kind, from.word, &made, new_id);
    if (!error.empty())
    {
        return error;
    }
    graph->nodes[made].values = from.values;
    graph->nodes[made].x = from.x;
    graph->nodes[made].y = from.y;
    const std::vector<Link> wires = graph->links;
    for (const Link& link : wires)
    {
        if (link.to == node && graph->links.size() < max_graph_links)
        {
            graph->links.push_back({link.from, link.out, made, link.in});
        }
    }
    tidy(*graph);
    if (number != nullptr)
    {
        *number = made;
    }
    return {};
}

std::string make_link(Document& document, const std::string& where, const Link& link)
{
    Graph* graph = graph_at(document, where);
    const auto end_of = [&](int node, int port, bool out) -> const Port*
    {
        if (node == 0)
        {
            return where.empty() ? nullptr
                                 : find_port(document.definitions.at(where).ports, port, !out);
        }
        return graph->nodes.contains(node)
                   ? port_of(document.definitions, graph->nodes[node], port, out)
                   : nullptr;
    };
    const Port* from = graph == nullptr ? nullptr : end_of(link.from, link.out, true);
    const Port* to = graph == nullptr ? nullptr : end_of(link.to, link.in, false);
    if (from == nullptr || to == nullptr || from->gone || to->gone)
    {
        return "There is nothing to wire there.";
    }
    if (from->things != to->things)
    {
        return to->label + (to->things ? " takes things, and this is a number."
                                       : " takes a number, and these are things.");
    }
    if (graph->links.size() >= max_graph_links ||
        std::ranges::find(graph->links, link) != graph->links.end())
    {
        return "This wire is here already, or the graph is full.";
    }
    Graph changed = *graph;
    if (!to->things) // a number comes from one place
    {
        std::erase_if(changed.links,
                      [&](const Link& each) { return each.to == link.to && each.in == link.in; });
    }
    changed.links.push_back(link);
    tidy(changed);
    if (!changed.nodes.empty() && order_of(changed).empty())
    {
        return "This wire would close a ring: each node would wait for the other.";
    }
    *graph = std::move(changed);
    return {};
}

std::string remove_node(Document& document, const std::string& where, int node)
{
    Graph* graph = graph_at(document, where);
    if (graph == nullptr || graph->nodes.erase(node) == 0)
    {
        return "There is no such node.";
    }
    std::erase_if(graph->links,
                  [&](const Link& link) { return link.from == node || link.to == node; });
    return {};
}

Regrouped make_from(Document& document, const std::string& where, const std::set<int>& chosen,
                    const std::string& name, const scene::Scene& scene, const Scripts& scripts,
                    const NewId& new_id)
{
    Regrouped result;
    const auto refuse = [&](std::string why)
    {
        result.error = std::move(why);
        return result;
    };
    const Graph* before = graph_at(document, where);
    if (before == nullptr)
    {
        return refuse("There are no nodes there.");
    }
    Definition made;
    made.id = new_id();
    made.name = name;
    Graph outer = *before;
    Real x = 0;
    Real y = 0;
    for (const int number : chosen)
    {
        const auto node = outer.nodes.find(number);
        if (node == outer.nodes.end())
        {
            return refuse("There is no node " + std::to_string(number) + ".");
        }
        if (node->second.kind == Kind::Put)
        {
            result.notes.push_back(node->second.name + " stays outside.");
            continue;
        }
        x += node->second.x;
        y += node->second.y;
        made.graph.last = number;
        made.graph.nodes.insert(outer.nodes.extract(node));
    }
    if (made.graph.nodes.empty() || outer.last >= max_number)
    {
        return refuse("Choose the nodes to put inside first.");
    }
    Node use;
    use.number = take_number(outer, where, new_id);
    use.kind = Kind::Mine;
    use.name = unique_name(outer, name);
    use.x = x / static_cast<Real>(made.graph.nodes.size());
    use.y = y / static_cast<Real>(made.graph.nodes.size());
    use.word = made.id;
    for (auto& [number, node] : made.graph.nodes)
    {
        const std::string way = std::to_string(number);
        use.inner[way] = node.as.empty() ? way : node.as;
        for (const auto& [deeper, outside] : node.inner)
        {
            use.inner[way + '/' + deeper] = outside;
        }
        node.as.clear();
        node.inner.clear();
    }

    // One port for each thing that a wire across the edge comes from.
    std::map<std::pair<int, int>, int> ports[2];
    std::string wrong;
    const auto port_for = [&](const Link& link, bool out)
    {
        const auto [at, fresh] = ports[out ? 1 : 0].emplace(
            std::pair{link.from, link.out}, static_cast<int>(made.ports.size()) + 1);
        if (!fresh)
        {
            return at->second;
        }
        const Node* source = link.from == 0 ? nullptr : &before->nodes.at(link.from);
        const Node* target = link.to == 0 ? nullptr : &before->nodes.at(link.to);
        const Port* gives = source == nullptr
                                ? find_port(document.definitions.at(where).ports, link.out, false)
                                : port_of(document.definitions, *source, link.out, true);
        const Port* takes = target == nullptr
                                ? find_port(document.definitions.at(where).ports, link.in, true)
                                : port_of(document.definitions, *target, link.in, false);
        const Port* known = gives != nullptr ? gives : takes;
        if (known == nullptr)
        {
            wrong = "This program does not know what goes along the wire from " +
                    (source == nullptr ? "the edge" : source->name) + ".";
            return at->second;
        }
        Port port;
        if (source == nullptr && !out)
        {
            port = *gives; // an input handed on, with its unit and its range
        }
        port.number = at->second;
        port.out = out;
        port.word.clear();
        port.things = known->things;
        port.label = source == nullptr ? gives->label : source->name;
        for (int i = 2; std::ranges::any_of(made.ports, [&](const Port& p)
                                            { return p.out == out && p.label == port.label; });
             ++i)
        {
            port.label =
                (source == nullptr ? gives->label : source->name) + ' ' + std::to_string(i);
        }
        if (!port.things && source != nullptr)
        {
            const Shown shown = value_of(document, where, link.from, link.out, scene, scripts);
            const bool sure = !any_unit(source->kind) && gives != nullptr;
            port.unit = shown.error.empty()            ? formula::to_text(shown.value.unit)
                        : source->kind == Kind::Number ? source->word
                        : sure                         ? gives->unit
                        : takes != nullptr             ? takes->unit
                                                       : "";
            port.start = shown.error.empty() ? shown.value.number : 0;
        }
        made.ports.push_back(port);
        return at->second;
    };
    const std::vector<Link> wires = std::move(outer.links);
    outer.links.clear();
    const auto add = [](std::vector<Link>& links, const Link& link)
    {
        if (std::ranges::find(links, link) == links.end())
        {
            links.push_back(link);
        }
    };
    for (const Link& link : wires)
    {
        const bool from = made.graph.nodes.contains(link.from);
        const bool to = made.graph.nodes.contains(link.to);
        if (from == to)
        {
            (from ? made.graph : outer).links.push_back(link);
            continue;
        }
        if (is_dead_end(document, where, link, true) || is_dead_end(document, where, link, false))
        {
            return refuse("An old wire that is not used any more crosses the edge, at " +
                          before->nodes.at(from ? link.from : link.to).name +
                          ". Take it away first.");
        }
        const int port = port_for(link, from);
        add(outer.links, from ? Link{use.number, port, link.to, link.in}
                              : Link{link.from, link.out, use.number, port});
        add(made.graph.links,
            from ? Link{link.from, link.out, 0, port} : Link{0, port, link.to, link.in});
    }
    std::ranges::stable_partition(made.ports, [](const Port& port)
                                  { return !port.out; }); // inputs show first
    tidy(outer);
    tidy(made.graph);
    outer.nodes[use.number] = use;
    if (wrong.empty())
    {
        wrong = definition_error(made);
    }
    if (wrong.empty())
    {
        wrong = names_error(outer);
    }
    if (wrong.empty() && order_of(outer).empty())
    {
        // Something outside is on the way from one chosen node to another.
        const auto reached = [&](bool forward)
        {
            std::set<int> seen;
            std::vector<int> open;
            for (const auto& [number, node] : made.graph.nodes)
            {
                open.push_back(number);
            }
            while (!open.empty())
            {
                const int at = open.back();
                open.pop_back();
                for (const Link& link : before->links)
                {
                    const int next = forward ? link.to : link.from;
                    if ((forward ? link.from : link.to) == at && next != 0 &&
                        seen.insert(next).second)
                    {
                        open.push_back(next);
                    }
                }
            }
            return seen;
        };
        const std::set<int> after = reached(true);
        for (const int number : reached(false))
        {
            if (after.contains(number) && !made.graph.nodes.contains(number) && wrong.empty())
            {
                wrong = before->nodes.at(number).name +
                        " is between the chosen nodes. Choose it "
                        "too, or leave out those before or after it.";
            }
        }
    }
    Document after = document;
    if (wrong.empty())
    {
        *graph_at(after, where) = std::move(outer);
        after.definitions[made.id] = made;
        wrong = after.definitions.size() > max_definitions
                    ? "There are too many nodes of your own here."
                    : check_inside(after.definitions, {});
    }
    if (!wrong.empty())
    {
        return refuse(wrong);
    }
    document = std::move(after);
    result.node = use.number;
    result.id = made.id;
    return result;
}

Regrouped open_up(Document& document, const std::string& where, int node, const NewId& new_id)
{
    Regrouped result;
    const Graph* before = graph_at(document, where);
    const auto use =
        before == nullptr ? std::map<int, Node>::const_iterator{} : before->nodes.find(node);
    if (before == nullptr || use == before->nodes.end() || use->second.kind != Kind::Mine ||
        graph_at(document, use->second.word) == nullptr)
    {
        result.error = "This node is not made of nodes, so it cannot be opened up.";
        return result;
    }
    const Definition& inside = document.definitions.at(use->second.word);
    Graph outer = *before;
    outer.nodes.erase(node);
    if (outer.nodes.size() + inside.graph.nodes.size() + inside.ports.size() > max_graph_nodes)
    {
        result.error = "The graph would have too many nodes.";
        return result;
    }

    std::map<int, int> number_of;
    for (const auto& [number, inner] : inside.graph.nodes)
    {
        const bool free = number <= before->last && !before->nodes.contains(number);
        number_of[number] = free ? number : take_number(outer, where, new_id);
        Node copy = inner;
        copy.number = number_of[number];
        const std::string way = std::to_string(number);
        const std::string name = name_outside(use->second, inner.as.empty() ? way : inner.as);
        copy.as = name == std::to_string(copy.number) ? std::string{} : name;
        copy.inner.clear();
        if (copy.kind == Kind::Mine)
        {
            for (const auto& [deeper, inside_name] : inner.inner)
            {
                copy.inner[deeper] = name_outside(use->second, inside_name);
            }
            // And what the node that is opened said of nodes further in, by the names that
            // they have inside it. Each is looked for under every way that could lead there.
            const auto take = [&](const std::string& way_in, const std::string& name_in)
            {
                for (const auto& [known, outside_name] : use->second.inner)
                {
                    if (known.starts_with(name_in + '/'))
                    {
                        const std::string deeper = way_in + known.substr(name_in.size() + 1);
                        if (name_outside(inner, deeper) == known)
                        {
                            copy.inner[deeper] = outside_name;
                        }
                    }
                }
            };
            take({}, inner.as.empty() ? way : inner.as);
            for (const auto& [deeper, inside_name] : inner.inner)
            {
                take(deeper + '/', inside_name);
            }
        }
        // with its name, since the things it makes are called after it
        outer.nodes[copy.number] = copy;
    }

    // What comes into the node through one of its inputs: wires, or a number of its own.
    std::map<int, int> made_number;
    const auto sources = [&](int input, bool as_node)
    {
        std::vector<std::pair<int, int>> from;
        for (const Link& link : before->links)
        {
            if (link.to == node && link.in == input && !is_dead_end(document, where, link, true))
            {
                from.emplace_back(link.from, link.out);
            }
        }
        const Port& port = *find_port(inside.ports, input, false);
        if (from.empty() && as_node && !port.things)
        {
            if (!made_number.contains(input))
            {
                Node number;
                number.number = made_number[input] = take_number(outer, where, new_id);
                number.name = unique_name(outer, port.label);
                number.word = port.unit;
                const auto typed = use->second.values.find(input);
                number.values[1] = typed == use->second.values.end() ? port.start : typed->second;
                outer.nodes[number.number] = number;
            }
            from.emplace_back(made_number[input], 2);
        }
        return from;
    };
    const auto gone = [&](int port, bool out)
    { return is_dead(document.definitions, use->second, port, out); };
    outer.links.clear();
    const auto add = [&](const std::pair<int, int>& from, int to, int in)
    {
        const Link link{from.first, from.second, to, in};
        if (std::ranges::find(outer.links, link) == outer.links.end())
        {
            outer.links.push_back(link);
        }
    };
    for (const Link& link : before->links)
    {
        if (link.to == node || link.from == node)
        {
            if (gone(link.to == node ? link.in : link.out, link.from == node))
            {
                result.notes.emplace_back("An old wire that was not used is gone.");
            }
            else if (link.from == node)
            {
                for (const Link& inner : inside.graph.links)
                {
                    if (inner.to == 0 && inner.in == link.out &&
                        (inner.from != 0 || !gone(inner.out, false)))
                    {
                        for (const auto& from :
                             inner.from != 0
                                 ? std::vector{std::pair{number_of[inner.from], inner.out}}
                                 : sources(inner.out, true))
                        {
                            add(from, link.to, link.in);
                        }
                    }
                }
            }
            continue;
        }
        add({link.from, link.out}, link.to, link.in);
    }
    for (const Link& inner : inside.graph.links)
    {
        if (inner.to == 0 || (inner.from == 0 && gone(inner.out, false)))
        {
            continue;
        }
        const int to = number_of[inner.to];
        if (inner.from != 0)
        {
            add({number_of[inner.from], inner.out}, to, inner.in);
            continue;
        }
        // A typed number goes into the input itself, unless it would lose its unit there.
        Node& target = outer.nodes[to];
        const auto from = sources(inner.out, any_unit(target.kind) || target.kind == Kind::Grey);
        for (const auto& each : from)
        {
            add(each, to, inner.in);
        }
        const Port& port = *find_port(inside.ports, inner.out, false);
        if (from.empty() && !port.things)
        {
            const auto typed = use->second.values.find(inner.out);
            outer.nodes[to].values[inner.in] =
                typed == use->second.values.end() ? port.start : typed->second;
        }
    }
    if (outer.links.size() > max_graph_links || outer.last > max_number)
    {
        result.error = "The graph would have too many wires.";
        return result;
    }
    if (std::string bad = names_error(outer); !bad.empty())
    {
        result.error = std::move(bad);
        return result;
    }
    tidy(outer);
    *graph_at(document, where) = std::move(outer);
    return result;
}

std::vector<std::string> unknown_words(const std::string& text, const std::vector<Port>& ports)
{
    const auto letter = [](char c)
    { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; };
    const auto digit = [](char c) { return (c >= '0' && c <= '9') || c == '.'; };
    std::vector<std::string> words;
    for (std::size_t i = 0; i < text.size();)
    {
        const std::size_t from = i;
        if (digit(text[i])) // with its exponent, so that the e in 2e5 is no word
        {
            while (i < text.size() &&
                   (digit(text[i]) ||
                    ((text[i] == 'e' || text[i] == 'E') && i + 1 < text.size() &&
                     (digit(text[i + 1]) || text[i + 1] == '-' || text[i + 1] == '+'))))
            {
                i += digit(text[i]) ? 1 : 2;
            }
            continue;
        }
        while (i < text.size() &&
               (letter(text[i]) || (i > from && text[i] >= '0' && text[i] <= '9')))
        {
            ++i;
        }
        const std::string word = text.substr(from, i - from);
        if (formula::name_error(word).empty() && std::ranges::find(words, word) == words.end() &&
            !std::ranges::any_of(ports, [&](const Port& p)
                                 { return p.word == word && !p.out && !p.gone; }))
        {
            words.push_back(word);
        }
        i += word.empty() ? 1 : 0;
    }
    return words;
}

namespace
{
void add_words(Definition& definition, const std::string& text, const NewId* new_id)
{
    for (const std::string& word : unknown_words(text, definition.ports))
    {
        Port port;
        port.word = word;
        port.label = word;
        port.start = 1;
        int last = 0;
        for (const Port& each : definition.ports)
        {
            last = std::max(last, each.number);
        }
        port.number = new_id == nullptr ? last + 1 : chance_number(definition.ports, *new_id);
        definition.ports.push_back(port);
    }
}

std::string add_definition(Document& document, const Definition& definition)
{
    std::string error = definition_error(definition);
    if (error.empty() && document.definitions.size() >= max_definitions)
    {
        error = "There are too many nodes of your own here.";
    }
    if (error.empty())
    {
        document.definitions[definition.id] = definition;
    }
    return error;
}
} // namespace

std::string add_formula_node(Document& document, const std::string& name, std::vector<Port> ports,
                             const std::map<int, std::string>& formulas, std::string& id,
                             const NewId& new_id)
{
    Definition made;
    made.id = new_id();
    made.name = name;
    made.body = Body::Formulas;
    made.ports = std::move(ports);
    made.formulas = formulas;
    for (const auto& [output, text] : formulas)
    {
        add_words(made, text, nullptr);
    }
    id = made.id;
    return add_definition(document, made);
}

std::string add_script_node(Document& document, const std::string& name,
                            const std::vector<Port>& ports, const std::string& text,
                            Allowed& allowed, std::string& id, const NewId& new_id)
{
    Definition made;
    made.id = new_id();
    made.name = name;
    made.body = Body::Script;
    made.ports = ports;
    made.script = plain_lines(text);
    id = made.id;
    const std::string error = add_definition(document, made);
    if (error.empty())
    {
        allowed.insert(fingerprint(made));
    }
    return error;
}

std::string rename_port(Document& document, const std::string& id, int port,
                        const std::string& label, Allowed& allowed)
{
    return with_port(document, id, port, allowed,
                     [&](Port& at)
                     {
                         at.label = label;
                         return std::string{};
                     });
}

std::string set_range(Document& document, const std::string& id, int port, Real start,
                      Real lowest, Real highest, Allowed& allowed)
{
    return with_port(document, id, port, allowed,
                     [&](Port& at)
                     {
                         at.start = start;
                         at.above = at.above && lowest == at.lowest; // as long as it is that one
                         at.lowest = lowest;
                         at.highest = highest;
                         return std::string{};
                     });
}

std::string remove_port(Document& document, const std::string& id, int port, Allowed& allowed)
{
    return with_port(document, id, port, allowed,
                     [&](Port& at)
                     {
                         at.gone = true;
                         return std::string{};
                     });
}

std::string bring_back(Document& document, const std::string& id, int port, Allowed& allowed)
{
    return with_port(document, id, port, allowed,
                     [&](Port& at)
                     {
                         at.gone = false;
                         return std::string{};
                     });
}

std::string add_port(Document& document, const std::string& id, Port port, Allowed& allowed,
                     int* number, const NewId& new_id)
{
    return change(document, id, &allowed,
                  [&](Definition& definition)
                  {
                      port.number = chance_number(definition.ports, new_id);
                      port.gone = false;
                      definition.ports.push_back(port);
                      if (number != nullptr)
                      {
                          *number = port.number;
                      }
                      return std::string{};
                  });
}

std::string change_unit(Document& document, const Definitions& library, const std::string& id,
                        int port, const std::string& unit, Real start, Allowed& allowed,
                        int* number, const NewId& new_id)
{
    const auto read = formula::parse_unit(unit);
    if (const auto* problem = std::get_if<formula::Problem>(&read))
    {
        return problem->text;
    }
    const bool in_place = uses_of(document, id) == 0 && !library.contains(id);
    return change(document, id, &allowed,
                  [&](Definition& definition) -> std::string
                  {
                      const auto at = std::ranges::find(definition.ports, port, &Port::number);
                      if (at == definition.ports.end() || at->things || at->gone)
                      {
                          return "Only a number has a unit.";
                      }
                      Port changed = *at;
                      changed.unit = formula::to_text(std::get<formula::Unit>(read));
                      changed.start = start;
                      changed.lowest = Port{}.lowest; // the range was in the old unit
                      changed.highest = Port{}.highest;
                      changed.above = false;
                      if (in_place || changed.unit == at->unit)
                      {
                          *at = changed;
                      }
                      else
                      {
                          changed.number = chance_number(definition.ports, new_id);
                          at->gone = true;
                          definition.ports.insert(at + 1, changed);
                          // Inside, all goes on with the new one, and what does not fit says so.
                          for (Link& link : definition.graph.links)
                          {
                              int& end = changed.out ? link.in : link.out;
                              end = (changed.out ? link.to : link.from) == 0 && end == port
                                        ? changed.number
                                        : end;
                          }
                          tidy(definition.graph);
                          if (const auto text = definition.formulas.extract(port); !text.empty())
                          {
                              definition.formulas[changed.number] = text.mapped();
                          }
                      }
                      if (number != nullptr)
                      {
                          *number = changed.number;
                      }
                      return {};
                  });
}

std::string set_formula(Document& document, const std::string& id, int output,
                        const std::string& text, bool add_unknown, const NewId& new_id)
{
    return change(document, id, nullptr,
                  [&](Definition& definition) -> std::string
                  {
                      const Port* port = find_port(definition.ports, output, true);
                      if (definition.body != Body::Formulas || port == nullptr || port->gone)
                      {
                          return "There is no formula there.";
                      }
                      definition.formulas[output] = text;
                      if (add_unknown)
                      {
                          add_words(definition, text, &new_id);
                      }
                      return {};
                  });
}

std::string set_script(Document& document, const std::string& id, const std::string& text,
                       const std::vector<Port>& ports, Allowed& allowed, const NewId& new_id)
{
    return change(
        document, id, &allowed,
        [&](Definition& definition) -> std::string
        {
            if (definition.body != Body::Script)
            {
                return "This node has no script.";
            }
            definition.script = plain_lines(text);
            std::set<int> active; // the one of a name that was in use goes before one long gone
            for (Port& port : definition.ports)
            {
                if (!port.things && !port.gone)
                {
                    active.insert(port.number);
                }
                port.gone = !port.things;
            }
            for (const Port& asked : ports)
            {
                if (asked.things)
                {
                    continue;
                }
                auto same = definition.ports.end();
                for (auto port = definition.ports.begin(); port != definition.ports.end(); ++port)
                {
                    if (!port->things && port->word == asked.word &&
                        (same == definition.ports.end() || active.contains(port->number)))
                    {
                        same = port;
                    }
                }
                if (same == definition.ports.end())
                {
                    Port added = asked;
                    added.number = chance_number(definition.ports, new_id);
                    added.gone = false;
                    definition.ports.push_back(added);
                    continue;
                }
                same->gone = false;
                same->start = asked.start;
                same->lowest = asked.lowest;
                same->highest = asked.highest;
                same->whole = asked.whole;
                same->above = asked.above;
            }
            return {};
        });
}

std::string describe_node(Document& document, const std::string& id, const std::string& name,
                          const std::string& about, const std::string& by, Allowed& allowed)
{
    return change(document, id, &allowed,
                  [&](Definition& definition) -> std::string
                  {
                      definition.name = name;
                      definition.about = about;
                      definition.by = by;
                      return {};
                  });
}

std::size_t drop_unused(Document& document)
{
    std::set<std::string> used;
    for (const auto& [number, node] : document.graph.nodes)
    {
        if (node.kind == Kind::Mine)
        {
            used.merge(all_inside(document.definitions, node.word));
        }
    }
    return std::erase_if(document.definitions,
                         [&](const auto& each) { return !used.contains(each.first); });
}

std::string make_own_copy(Document& document, const std::string& where, int node,
                          Allowed& allowed, std::string& id, const NewId& new_id)
{
    Graph* graph = graph_at(document, where);
    if (graph == nullptr || !graph->nodes.contains(node) ||
        graph->nodes[node].kind != Kind::Mine ||
        !document.definitions.contains(graph->nodes[node].word) ||
        document.definitions[graph->nodes[node].word].body == Body::Grey)
    {
        return "There is no node there to copy.";
    }
    Definition copy = document.definitions[graph->nodes[node].word];
    const bool runs = allowed.contains(fingerprint(copy));
    copy.id = new_id();
    const std::string error = add_definition(document, copy);
    if (error.empty())
    {
        if (runs)
        {
            allowed.insert(fingerprint(copy));
        }
        id = copy.id;
        graph_at(document, where)->nodes[node].word = copy.id;
    }
    return error;
}

std::vector<std::string> leftovers(const Document& document)
{
    std::vector<std::string> out;
    const auto look =
        [&](const Graph& graph, const std::string& way, const std::vector<Port>* edge)
    {
        const auto label = [&](const Node& node, int number, bool side)
        {
            const Port* port = port_of(document.definitions, node, number, side);
            return port == nullptr
                       ? std::string{side ? "an output" : "an input"} + " that is not there"
                       : port->label + ", which is gone";
        };
        for (const auto& [number, node] : graph.nodes)
        {
            for (const auto& [input, value] : node.values)
            {
                if (is_dead(document.definitions, node, input, false))
                {
                    const Port* port = port_of(document.definitions, node, input, false);
                    out.push_back(
                        way + node.name + ": " + number_text(value) +
                        (port == nullptr || port->unit.empty() ? "" : " " + port->unit) +
                        " is kept for " + label(node, input, false) + ".");
                }
            }
        }
        for (const Link& link : graph.links)
        {
            for (const bool side : {true, false})
            {
                const int number = side ? link.from : link.to;
                const int port = side ? link.out : link.in;
                if (number != 0 &&
                    is_dead(document.definitions, graph.nodes.at(number), port, side))
                {
                    out.push_back(way + graph.nodes.at(number).name + ": a wire is kept for " +
                                  label(graph.nodes.at(number), port, side) + ".");
                }
                const Port* at =
                    number == 0 && edge != nullptr ? find_port(*edge, port, !side) : nullptr;
                if (at != nullptr && at->gone)
                {
                    out.push_back(way + "a wire is kept for " + at->label + ", which is gone.");
                }
            }
        }
    };
    look(document.graph, "", nullptr);
    for (const auto& [id, definition] : document.definitions)
    {
        look(definition.graph, "Inside " + definition.name + ", ", &definition.ports);
    }
    return out;
}

std::size_t uses_of(const Document& document, const std::string& id)
{
    std::size_t uses = 0;
    const auto count = [&](const Graph& graph)
    {
        uses += static_cast<std::size_t>(std::ranges::count_if(
            graph.nodes, [&](const auto& each)
            { return each.second.kind == Kind::Mine && each.second.word == id; }));
    };
    count(document.graph);
    for (const auto& [other, definition] : document.definitions)
    {
        count(definition.graph);
    }
    return uses;
}
} // namespace malloy::nodes
