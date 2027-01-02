#include <malloy/nodes/text.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <optional>

#include <malloy/formula/formula.hpp>
#include <malloy/scene/scene.hpp>

#include <malloy/nodes/detail/sha256.hpp>

namespace malloy::nodes
{
namespace
{

// --- Writing ---

std::string quoted(std::string_view text)
{
    std::string out = "\"";
    for (const char c : text)
    {
        out += c == '"' || c == '\\' ? std::string{'\\', c} : std::string{c};
    }
    return out + '"';
}

std::string write_port(const Port& port)
{
    std::string out = "  ";
    out += port.gone ? "gone " : "";
    out += port.out ? "out " : "in ";
    out += std::to_string(port.number) + (port.things ? " things " : " number ") +
           quoted(port.word) + ' ' + quoted(port.label);
    if (!port.things)
    {
        out += port.whole ? " whole" : "";
        out += " unit " + quoted(port.unit) + " start " + number_text(port.start);
        if (std::isfinite(port.lowest))
        {
            out += (port.above ? " above " : " from ") + number_text(port.lowest);
        }
        if (std::isfinite(port.highest))
        {
            out += " to " + number_text(port.highest);
        }
    }
    return out + '\n';
}

std::string write_graph(const Graph& graph)
{
    std::string out = "  last " + std::to_string(graph.last) + '\n';
    for (const auto& [number, node] : graph.nodes)
    {
        out += "  node " + std::to_string(number) + ' ';
        if (node.kind == Kind::Grey)
        {
            out += node.raw + '\n';
            continue;
        }
        out += std::string{info(node.kind).word} + " 1 " + quoted(node.name) + ' ' +
               number_text(node.x) + ' ' + number_text(node.y);
        if (!node.word.empty())
        {
            out += " is " + quoted(node.word);
        }
        for (const auto& [input, value] : node.values)
        {
            out += " set " + std::to_string(input) + ' ' + number_text(value);
        }
        out += node.as.empty() ? "\n" : " as " + node.as + '\n';
        for (const auto& [way, name] : node.inner)
        {
            out += "  inner " + way + ' ' + name + '\n';
        }
    }
    for (const Link& link : graph.links)
    {
        out += "  link " + std::to_string(link.from) + ':' + std::to_string(link.out) + ' ' +
               std::to_string(link.to) + ':' + std::to_string(link.in) + '\n';
    }
    return out;
}

// --- Reading ---

struct Wrong
{
    std::size_t line;
    std::string text;
};

class Reader
{
public:
    explicit Reader(std::string_view text) : text_{text} {}

    bool end() const { return text_.empty(); }

    // The next line without its end. A file that went through a mail program or git on
    // Windows has \r\n, which changes nothing here.
    std::string_view line()
    {
        need(!text_.empty(), "the file ends too early");
        ++number_;
        const std::size_t at = std::min(text_.find('\n'), text_.size());
        line_ = text_.substr(0, at);
        text_.remove_prefix(std::min(at + 1, text_.size()));
        if (!line_.empty() && line_.back() == '\r')
        {
            line_.remove_suffix(1);
        }
        need(line_.size() <= max_line, "the line is too long");
        const std::string bad = text_error(line_, max_line);
        need(bad.empty(), "the line " + bad);
        rest_ = line_;
        return line_;
    }

    [[noreturn]] void fail(std::string text) const { throw Wrong{number_, std::move(text)}; }
    void need(bool good, std::string text) const
    {
        if (!good)
        {
            fail(std::move(text));
        }
    }

    // The pieces of the line, with one space between two of them.
    bool more() const { return !rest_.empty(); }
    bool starts(std::string_view text)
    {
        if (!rest_.starts_with(text))
        {
            return false;
        }
        rest_.remove_prefix(text.size());
        return true;
    }
    std::string_view rest() const { return rest_; }
    std::string_view word()
    {
        const std::size_t at = std::min(rest_.find(' '), rest_.size());
        const std::string_view out = rest_.substr(0, at);
        need(!out.empty(), "something is missing here");
        step(at);
        return out;
    }
    std::string quote(std::size_t longest)
    {
        need(starts("\""), "a text between \" and \" belongs here");
        std::string out;
        for (std::size_t i = 0; i < rest_.size(); ++i)
        {
            if (rest_[i] == '"')
            {
                step(i + 1);
                need(out.size() <= longest,
                     "a text is longer than " + std::to_string(longest) + " letters");
                return out;
            }
            if (rest_[i] == '\\')
            {
                ++i;
                need(i < rest_.size() && (rest_[i] == '"' || rest_[i] == '\\'),
                     "\\ goes before \" or \\ only");
            }
            out += rest_[i];
        }
        fail("a text is never closed");
    }
    template <typename Number>
    Number number(std::string_view text, Number lowest, Number highest)
    {
        Number value{};
        const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
        need(error == std::errc{} && end == text.data() + text.size() && value >= lowest &&
                 value <= highest,
             "\"" + std::string{text.substr(0, 40)} + "\" is not a number that fits here");
        return value;
    }
    Real real() { return number(word(), -1e300, 1e300); }
    int whole(int lowest = 0) { return number(word(), lowest, max_number); }

private:
    void step(std::size_t size)
    {
        rest_.remove_prefix(size);
        need(rest_.empty() || (rest_[0] == ' ' && rest_.size() > 1),
             "one space belongs between two things");
        rest_.remove_prefix(rest_.empty() ? 0 : 1);
    }

    std::string_view text_;
    std::string_view line_;
    std::string_view rest_;
    std::size_t number_{0};
};

bool is_id(std::string_view id)
{
    return id.size() == 32 &&
           std::ranges::all_of(id, [](char c)
                               { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
}

// The name of a param() of the script.
std::string script_word_error(const std::string& word)
{
    const std::string bad = text_error(word, 64);
    return word.empty()  ? "it has no name in the script."
           : bad.empty() ? bad
                         : "its name in the script " + bad + ".";
}

std::string unit_error(const std::string& unit)
{
    const auto read = formula::parse_unit(unit);
    return !std::holds_alternative<formula::Unit>(read) ? std::get<formula::Problem>(read).text
           : formula::to_text(std::get<formula::Unit>(read)) != unit
               ? "The unit " + unit + " is written " +
                     formula::to_text(std::get<formula::Unit>(read)) + " here."
               : std::string{};
}

Port read_port(Reader& in, bool gone)
{
    Port port;
    port.gone = gone;
    const std::string_view way = in.word();
    in.need(way == "in" || way == "out", "in or out belongs here");
    port.out = way == "out";
    port.number = in.whole(1);
    const std::string_view what = in.word();
    in.need(what == "number" || what == "things", "number or things belongs here");
    port.things = what == "things";
    port.word = in.quote(64);
    port.label = in.quote(64);
    if (!port.things)
    {
        std::string_view first = in.word();
        port.whole = first == "whole";
        first = port.whole ? in.word() : first;
        in.need(first == "unit", "the unit is missing");
        port.unit = in.quote(100);
        in.need(in.word() == "start", "the start value is missing");
        port.start = in.real();
        std::string_view next = in.more() ? in.word() : "";
        if (next == "from" || next == "above")
        {
            port.above = next == "above";
            port.lowest = in.real();
            next = in.more() ? in.word() : "";
        }
        if (next == "to")
        {
            port.highest = in.real();
            next = "";
        }
        in.need(next.empty(), "this line says more than an input or output has");
    }
    in.need(!in.more(), "this line says more than an input or output has");
    return port;
}

// The way to a node: numbers with / between them.
std::string read_way(Reader& in)
{
    const std::string_view text = in.word();
    bool digit = false; // the last one was
    for (const char c : text)
    {
        in.need((c >= '0' && c <= '9') || (c == '/' && digit),
                "the way to a node is numbers with / between them");
        digit = c != '/';
    }
    in.need(digit && text.size() <= max_way, "the way to a node is numbers with / between them");
    return std::string{text};
}

Node read_node(Reader& in, const std::vector<Port>*& ports)
{
    Node node;
    node.number = in.whole(1);
    node.raw = in.rest();
    const std::string_view word = in.word();
    const std::string_view version = in.word();
    const auto kind = std::ranges::find(kinds(), word, &KindInfo::word);
    if (kind == kinds().end() || version != "1")
    {
        node.kind = Kind::Grey;
        node.name = word;
        return node;
    }
    node.raw.clear();
    node.kind = kind->kind;
    ports = node.kind == Kind::Mine ? nullptr : &kind->ports;
    node.name = in.quote(64);
    node.x = in.real();
    node.y = in.real();
    std::string_view next = in.more() ? in.word() : "";
    if (next == "is")
    {
        node.word = in.quote(100);
        in.need(!node.word.empty(), "an empty word is left out");
        next = in.more() ? in.word() : "";
    }
    int last = 0;
    while (next == "set")
    {
        const int input = in.whole(last + 1);
        last = input;
        const Port* port = ports == nullptr ? nullptr : find_port(*ports, input, false);
        in.need(ports == nullptr || (port != nullptr && !port->things),
                "this node has no such input to set");
        node.values[input] = in.real();
        next = in.more() ? in.word() : "";
    }
    if (next == "as")
    {
        node.as = read_way(in);
        next = in.more() ? in.word() : "";
    }
    in.need(next.empty(), "this line says more than a node has");
    const std::string bad = word_error(node.kind, node.word);
    in.need(bad.empty(), bad);
    return node;
}

// One line of a graph, or false when the line is something else.
bool read_graph_line(Reader& in, Graph& graph, const std::vector<Port>* edge)
{
    const auto end_of = [&](int& node, int& port)
    {
        const std::string_view text = in.word();
        const std::size_t at = text.find(':');
        in.need(at != std::string_view::npos, "a wire end is written node:number");
        node = in.number(text.substr(0, at), 0, max_number);
        port = in.number(text.substr(at + 1), 1, max_number);
    };
    if (in.starts("  last "))
    {
        in.need(graph.last == 0 && graph.nodes.empty() && graph.links.empty(),
                "last comes first and once");
        graph.last = in.whole();
    }
    else if (in.starts("  node "))
    {
        in.need(graph.links.empty(), "nodes come before wires");
        in.need(graph.nodes.size() < max_graph_nodes,
                "a graph has at most " + std::to_string(max_graph_nodes) + " nodes");
        const std::vector<Port>* ports = nullptr;
        Node node = read_node(in, ports);
        in.need(node.number <= graph.last &&
                    (graph.nodes.empty() || node.number > graph.nodes.rbegin()->first),
                "node numbers go up, to at most the number after last");
        in.need(edge == nullptr || node.kind != Kind::Put,
                "Put in scene cannot be inside a node");
        graph.nodes.emplace(node.number, std::move(node));
        return true;
    }
    else if (in.starts("  inner "))
    {
        in.need(graph.links.empty() && !graph.nodes.empty() &&
                    graph.nodes.rbegin()->second.kind == Kind::Mine,
                "this belongs under a node that somebody made");
        auto& inner = graph.nodes.rbegin()->second.inner;
        const std::string way = read_way(in);
        in.need(inner.size() < max_graph_nodes && (inner.empty() || way > inner.rbegin()->first),
                "these go up, and there are not that many");
        inner.emplace(way, read_way(in));
    }
    else if (in.starts("  link "))
    {
        in.need(graph.links.size() < max_graph_links,
                "a graph has at most " + std::to_string(max_graph_links) + " wires");
        Link link;
        end_of(link.from, link.out);
        end_of(link.to, link.in);
        // The ports of the built in kinds and of the edge never change, so a wire to one
        // that is not there is damage. On a node someone made it is a leftover.
        for (const bool out : {true, false})
        {
            const int number = out ? link.from : link.to;
            const auto node = graph.nodes.find(number);
            in.need(number == 0 ? edge != nullptr : node != graph.nodes.end(),
                    "a wire goes to a node that is not there");
            const Port* port = number == 0
                                   ? find_port(*edge, out ? link.out : link.in, !out)
                                   : port_of({}, node->second, out ? link.out : link.in, out);
            in.need(port != nullptr || (number != 0 && node->second.kind >= Kind::Mine),
                    "a wire goes to an input or output that is not there");
        }
        in.need(std::ranges::find(graph.links, link) == graph.links.end(),
                "the same wire is here twice");
        graph.links.push_back(link);
    }
    else
    {
        return false;
    }
    in.need(!in.more(), "this line says too much");
    return true;
}

Definition read_definition(Reader& in)
{
    Definition made;
    in.need(in.starts("definition "), "a definition belongs here");
    made.raw.emplace_back(in.rest());
    made.id = in.word();
    in.need(is_id(made.id), "an id has 32 digits, 0 to 9 and a to f");
    const std::string_view body = in.word();
    const bool known =
        in.rest() == "1" && (body == "nodes" || body == "formulas" || body == "script");
    if (!known)
    {
        made.body = Body::Grey;
        made.name = "A node from a newer version";
        for (std::string_view line = in.line(); line != "end"; line = in.line())
        {
            if (line.starts_with("  name \"") && made.raw.size() == 1)
            {
                in.starts("  name ");
                made.name = in.quote(64);
            }
            made.raw.emplace_back(line);
        }
        return made;
    }
    made.raw.clear();
    made.body = body == "nodes"      ? Body::Graph
                : body == "formulas" ? Body::Formulas
                                     : Body::Script;
    const auto text = [&](std::string_view key, std::string& into, std::size_t longest)
    {
        in.line();
        in.need(in.starts(key), "\"" + std::string{key.substr(2)} + "\" belongs here");
        into = in.quote(longest);
        in.need(!in.more(), "this line says too much");
    };
    text("  name ", made.name, 64);
    text("  about ", made.about, 200);
    text("  by ", made.by, 64);
    bool script_started = false;
    for (std::string_view line = in.line(); line != "end"; line = in.line())
    {
        const bool gone = in.starts("  gone ");
        if (gone || line.starts_with("  in ") || line.starts_with("  out "))
        {
            in.need(made.formulas.empty() && !script_started && made.graph.last == 0,
                    "inputs and outputs come first");
            in.need(gone || in.starts("  "), "");
            made.ports.push_back(read_port(in, gone));
        }
        else if (made.body == Body::Formulas && in.starts("  formula "))
        {
            const int output =
                in.whole(made.formulas.empty() ? 1 : made.formulas.rbegin()->first + 1);
            made.formulas[output] = in.quote(formula::max_text);
            in.need(!in.more(), "this line says too much");
        }
        else if (made.body == Body::Script && (in.starts("  |")))
        {
            made.script += (script_started ? "\n" : "") + std::string{in.rest()};
            script_started = true;
            in.need(made.script.size() <= max_script, "the script is too long");
        }
        else
        {
            in.need(made.body == Body::Graph && read_graph_line(in, made.graph, &made.ports),
                    "this line does not belong here");
        }
    }
    tidy(made.graph);
    const std::string bad = definition_error(made);
    in.need(bad.empty(), bad);
    return made;
}

template <typename Read>
std::string reading(std::string_view text, const Limits& limits, Definitions& definitions,
                    Read read)
{
    if (text.size() > scene::max_recipe_text)
    {
        return "This is more than " + std::to_string(scene::max_recipe_text >> 20U) +
               " MB of text.";
    }
    Reader in{text};
    try
    {
        read(in);
        in.need(in.end(), "there is more after the end");
    }
    catch (const Wrong& wrong)
    {
        return "Line " + std::to_string(wrong.line) + ": " + wrong.text +
               (wrong.text.ends_with('.') ? "" : ".");
    }
    return check_inside(definitions, limits);
}

void read_definitions(Reader& in, Definitions& into)
{
    while (in.rest().starts_with("definition "))
    {
        Definition made = read_definition(in);
        in.need(into.size() < max_definitions,
                "there are more than " + std::to_string(max_definitions) + " definitions");
        in.need(into.emplace(made.id, made).second,
                "the definition " + made.name + " is here twice");
        in.line();
    }
}
} // namespace

std::string word_error(Kind kind, const std::string& word)
{
    if (kind == Kind::Number)
    {
        return unit_error(word);
    }
    if (kind == Kind::Mine)
    {
        return is_id(word) ? "" : "the id of a definition is missing";
    }
    const std::vector<ChoiceInfo>& menu = choices(kind);
    return word.empty() || std::ranges::find(menu, std::string_view{word}, &ChoiceInfo::word) !=
                               menu.end()
               ? std::string{}
               : std::string{info(kind).title} + " does not know \"" + word + "\"";
}

std::string definition_error(const Definition& definition)
{
    if (definition.body == Body::Grey)
    {
        return {};
    }
    for (const std::string* text : {&definition.name, &definition.by})
    {
        if (const std::string bad = text_error(*text, 64); !bad.empty())
        {
            return "A name " + bad + ".";
        }
    }
    if (const std::string bad = text_error(definition.about, 200);
        definition.name.empty() || !bad.empty())
    {
        return definition.name.empty() ? "The node needs a name."
                                       : "The line about it " + bad + ".";
    }
    if (definition.ports.size() > max_ports)
    {
        return definition.name + " has more than " + std::to_string(max_ports) +
               " inputs and outputs, with those that are gone.";
    }
    const bool typed = definition.body != Body::Graph; // it has words that text uses
    std::set<int> numbers;
    std::set<std::string> words;
    for (const Port& port : definition.ports)
    {
        if (port.number < 1 || port.number > max_number || !numbers.insert(port.number).second)
        {
            return "Two inputs or outputs have the number " + std::to_string(port.number) + ".";
        }
        const std::string bad = text_error(port.label, 64);
        if (!bad.empty() || port.label.empty())
        {
            return "An input or output " + (bad.empty() ? "has no name" : bad) + ".";
        }
        const std::string word =
            definition.body == Body::Formulas ? formula::name_error(port.word)
            : port.things || definition.body == Body::Graph
                ? (port.word.empty() ? "" : "only what typed text uses has a word.")
                : script_word_error(port.word);
        if (!word.empty())
        {
            return port.label + ": " + word;
        }
        if (typed && !port.gone && !port.things && !words.insert(port.word).second)
        {
            return "Two inputs or outputs are called " + port.word + ".";
        }
        if (!port.things)
        {
            const std::string wrong = unit_error(port.unit);
            if (!wrong.empty() || !usable(port.start) || !(port.lowest <= port.highest) ||
                (std::isfinite(port.lowest) && !usable(port.lowest)) ||
                (std::isfinite(port.highest) && !usable(port.highest)) ||
                (!port.out && !inside(port, port.start)))
            {
                return port.label + ": " +
                       (wrong.empty() ? "the start value must be " + range_text(port) + "."
                                      : wrong);
            }
        }
        if (port.things && definition.body == Body::Formulas)
        {
            return port.label + ": a formula works with numbers and not with things.";
        }
        if (definition.body == Body::Script && port.things != port.out)
        {
            return port.label + ": a script takes numbers and makes things.";
        }
    }
    if (!std::ranges::any_of(definition.ports, [](const Port& p) { return p.out && !p.gone; }))
    {
        return definition.name + " has no output, so it could never do anything.";
    }
    if (definition.body == Body::Script &&
        std::ranges::count_if(definition.ports, [](const Port& p) { return p.out && !p.gone; }) >
            1)
    {
        return definition.name + " has a script, which has one output.";
    }
    for (const auto& [output, text] : definition.formulas)
    {
        if (find_port(definition.ports, output, true) == nullptr ||
            text_error(text, formula::max_text) != "")
        {
            return "A formula belongs to no output, or cannot be read.";
        }
    }
    std::size_t at = 0;
    while (at <= definition.script.size())
    {
        const std::size_t end =
            std::min(definition.script.find('\n', at), definition.script.size());
        if (const std::string bad = text_error(
                std::string_view{definition.script}.substr(at, end - at), max_line - 3);
            !bad.empty())
        {
            return "A line of the script " + bad + ".";
        }
        at = end + 1;
    }
    if (definition.script.size() > max_script)
    {
        return "The script is longer than " + std::to_string(max_script) + " letters.";
    }
    return !definition.graph.nodes.empty() && order_of(definition.graph).empty()
               ? "The wires inside " + definition.name + " go round in a ring."
               : std::string{};
}

std::string write(const Definition& definition)
{
    if (definition.body == Body::Grey)
    {
        std::string out = "definition ";
        for (const std::string& line : definition.raw)
        {
            out += line + '\n';
        }
        return out + "end\n";
    }
    std::string out = "definition " + definition.id;
    out += definition.body == Body::Graph      ? " nodes 1\n"
           : definition.body == Body::Formulas ? " formulas 1\n"
                                               : " script 1\n";
    out += "  name " + quoted(definition.name) + "\n  about " + quoted(definition.about) +
           "\n  by " + quoted(definition.by) + '\n';
    for (const Port& port : definition.ports)
    {
        out += write_port(port);
    }
    if (definition.body == Body::Graph)
    {
        out += write_graph(definition.graph);
    }
    for (const auto& [output, text] : definition.formulas)
    {
        out += "  formula " + std::to_string(output) + ' ' + quoted(text) + '\n';
    }
    if (definition.body == Body::Script)
    {
        out += "  |";
        for (const char c : definition.script)
        {
            out += c == '\n' ? std::string{"\n  |"} : std::string{c};
        }
        out += '\n';
    }
    return out + "end\n";
}

std::string write(const Document& document)
{
    std::string out = "malloy_nodes 1\n";
    for (const auto& [id, definition] : document.definitions)
    {
        out += write(definition);
    }
    out += "graph\n" + write_graph(document.graph);
    return out + "end"; // and no line after it, which would be an empty one of the recipe
}

std::string fingerprint(const Definition& definition) { return sha256(write(definition)); }

std::string write_shared(const Definitions& definitions, const std::string& id,
                         std::string& error)
{
    const std::set<std::string> inside = all_inside(definitions, id);
    std::string out = "malloy_node 1 " + id + '\n';
    for (const std::string& each : inside)
    {
        const Definition& definition = definitions.at(each);
        bool whole = definition.body != Body::Grey;
        for (const auto& [number, node] : definition.graph.nodes)
        {
            whole = whole && node.kind != Kind::Grey &&
                    (node.kind != Kind::Mine || inside.contains(node.word));
        }
        if (!whole)
        {
            error = definition.name + " holds something this program does not know or does not "
                                      "have, so it cannot tell what else has to go with it.";
            return {};
        }
        out += write(definition);
    }
    error = inside.empty() ? "There is no such node here." : "";
    return inside.empty() ? std::string{} : out + "end\n";
}

std::string plain_lines(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (std::size_t i = 0; i < text.size(); ++i)
    {
        if (text[i] != '\r' || i + 1 == text.size() || text[i + 1] != '\n')
        {
            out += text[i];
        }
    }
    return out;
}

std::string read_document(std::string_view text, Document& into, const Limits& limits)
{
    if (text.empty())
    {
        into = {};
        return {};
    }
    Document made;
    std::string error = reading(
        text, limits, made.definitions,
        [&](Reader& in)
        {
            in.need(
                in.line() == "malloy_nodes 1",
                "these are not nodes that this program can read. They may be from a newer one");
            in.line();
            read_definitions(in, made.definitions);
            in.need(in.rest() == "graph", "the graph belongs here");
            for (std::string_view line = in.line(); line != "end"; line = in.line())
            {
                in.need(read_graph_line(in, made.graph, nullptr),
                        "this line does not belong here");
            }
            tidy(made.graph);
            in.need(made.graph.nodes.empty() || !order_of(made.graph).empty(),
                    "the wires go round in a ring");
        });
    if (error.empty())
    {
        into = std::move(made);
    }
    return error;
}

std::string read_shared(std::string_view text, Shared& into, const Limits& limits)
{
    Shared made;
    std::string error = reading(
        text, limits, made.definitions,
        [&](Reader& in)
        {
            in.line();
            in.need(in.starts("malloy_node 1 "),
                    "this is not a node this program can read. It may be from a newer one");
            made.id = in.word();
            in.line();
            read_definitions(in, made.definitions);
            in.need(in.rest() == "end", "a definition or the end belongs here");
            in.need(all_inside(made.definitions, made.id).size() == made.definitions.size() &&
                        !made.definitions.empty(),
                    "the file must hold one node and what it uses, and nothing else");
            for (const auto& [id, definition] : made.definitions)
            {
                for (const auto& [number, node] : definition.graph.nodes)
                {
                    in.need(node.kind != Kind::Mine || made.definitions.contains(node.word),
                            "a node that " + definition.name + " uses is not in the file");
                }
            }
        });
    if (error.empty())
    {
        into = std::move(made);
    }
    return error;
}
} // namespace malloy::nodes
