#include <algorithm>
#include <bit>
#include <random>

#include "../test_check.hpp"
#include "examples.hpp"

// Damaged texts, and edits of every sort in rows. Nothing may crash or hang, a refused edit
// changes nothing, and nodes come back from their own text letter for letter.
using namespace node_tests;

namespace
{
std::mt19937_64 chance{20270102};
std::size_t below(std::size_t n) { return n == 0 ? 0 : chance() % n; }
template <typename List>
const auto& any(const List& list)
{
    return *std::next(list.begin(), static_cast<std::ptrdiff_t>(below(list.size())));
}

// In the place of Lua: "boxes" makes as many as `n` says, and anything else is a mistake.
ScriptAnswer stand_in(const ScriptCall& call)
{
    ScriptAnswer answer;
    answer.instructions = 1000;
    answer.asked = {"n"};
    if (call.text != "boxes" || call.numbers.empty())
    {
        answer.error = "line 1: no such thing";
        return answer;
    }
    for (Real i = 0; i < call.numbers[0].second && i < 100; ++i)
    {
        malloy::scenario::Object box{ObjectKind::Box3, {}};
        for (const auto& field : malloy::scenario::fields(ObjectKind::Box3))
        {
            box.values.insert(box.values.end(), field.count, field.start);
        }
        malloy::scenario::values_of(box, "px")[0] = i;
        const int k = static_cast<int>(i);
        answer.things.push_back({std::move(box), k % 2 == 0 ? "" : "b " + std::to_string(k)});
    }
    return answer;
}
Scripts with(Allowed allowed) { return {stand_in, std::move(allowed)}; }

Limits small()
{
    Limits limits;
    limits.nodes = 2000;
    limits.things = 300;
    limits.script_instructions = 20'000;
    return limits;
}

// One of everything: a group in a group, formulas, a script, a grey node and a leftover.
Document rich(Allowed& allowed)
{
    const TestIds ids{.count = std::make_shared<int>(0), .seed = "random"};
    std::string ring;
    Document document = domino_node(ids, ring);
    must(make_from(document, "", {10}, "Course", rigid(), {}, ids).error);
    std::string id;
    must(add_formula_node(
        document, "Speed",
        {{1, "v", "Speed", true, false, "m/s"}, {2, "r", "Far", false, false, "m", 3, 0}},
        {{1, "r / t"}}, id, ids));
    must(add_script_node(document, "Row",
                         {{1, "n", "n", false, false, "", 3}, {2, {}, "Row", true, true, {}}},
                         "boxes", allowed, id, ids));
    const int row = node(document, "", Kind::Mine, id);
    wire(document, "", row, 2, 9, 1);
    wire(document, "", 5, 2, row, 1);
    must(set_value(document, "", node(document, "", Kind::Mine, ring), 1, 0.7));
    Node grey;
    grey.number = ++document.graph.last;
    grey.kind = Kind::Grey;
    grey.name = "Fog";
    grey.raw = "Fog 2 \"Mist\" and more";
    document.graph.nodes[grey.number] = grey;
    must(remove_port(document, ring, 2, allowed));
    return document;
}

std::string damaged(std::string text, const std::string& other)
{
    static const std::vector<std::string> words{"0",
                                                "1",
                                                "-1",
                                                "7",
                                                "99999999999",
                                                "1e300",
                                                "nan",
                                                "\"",
                                                "\\",
                                                " ",
                                                "\n",
                                                "end\n",
                                                "gone ",
                                                "set 1 0",
                                                "|",
                                                "  ",
                                                "last 5\n",
                                                "\r",
                                                "\t",
                                                "\xC2\x80",
                                                "above 0",
                                                ":",
                                                "things",
                                                "number",
                                                "link 0:1 7:3\n",
                                                "node 3 Mine 1 \"q\" 0 0 is \"",
                                                " as 7/8",
                                                "  inner 1 2/3\n",
                                                " whole"};
    for (std::size_t n = 1 + below(4); n > 0; --n)
    {
        const std::size_t at = below(text.size());
        const std::size_t line = at == 0 ? 0 : text.rfind('\n', at - 1) + 1; // npos + 1 is 0
        const std::size_t next = std::min(text.find('\n', at), text.size() - 1) + 1;
        switch (below(11))
        {
        case 0:
            text[at] = static_cast<char>(below(256));
            break;
        case 1:
            text.erase(at, 1 + below(20));
            break;
        case 2:
            text.insert(at, any(words));
            break;
        case 3: // a line twice
            text.insert(line, text.substr(line, next - line));
            break;
        case 4:
            text.erase(line, next - line);
            break;
        case 5:
            text = text.substr(0, at) + other.substr(below(other.size()));
            break;
        default: // another digit, which keeps most of it sound
            if (const std::size_t digit = text.find_first_of("0123456789", at);
                digit != std::string::npos)
            {
                text[digit] = static_cast<char>('0' + below(10));
            }
        }
        text = text.empty() ? "x" : text;
    }
    return text;
}

int test_damaged_texts()
{
    Allowed allowed;
    const Document start = rich(allowed);
    std::vector<std::string> starts{write(start), write(plain_dominoes())};
    std::string error;
    for (const auto& [id, definition] : start.definitions)
    {
        starts.push_back(write_shared(start.definitions, id, error));
        must(error);
    }
    int read = 0;
    int built = 0;
    for (int i = 0; i < 20'000; ++i)
    {
        const std::string text = damaged(any(starts), any(starts));
        Document document;
        if (read_document(text, document).empty())
        {
            ++read;
            const std::string once = write(document);
            Document again;
            NODES_CHECK(read_document(once, again).empty() && write(again) == once, text);
            Allowed all; // so that damaged ones with a script are built as well
            for (const auto& [id, definition] : document.definitions)
            {
                all.insert(fingerprint(definition));
            }
            const Built got = build(document, rigid(), with(all), small());
            NODES_CHECK(got.ok() || got.items.empty(), text);
            built += got.ok() ? 1 : 0;
            (void)leftovers(document);
            (void)offers(document.definitions, start.definitions, ScenarioType::Rigid3D);
        }
        else
        {
            NODES_CHECK(document.graph.nodes.empty() && document.definitions.empty(), text);
        }
        Shared shared;
        if (!read_shared(text, shared).empty())
        {
            continue;
        }
        ++read;
        const std::string once = write_shared(shared.definitions, shared.id, error);
        Shared again;
        NODES_CHECK(!error.empty() || (read_shared(once, again).empty() &&
                                       write_shared(again.definitions, again.id, error) == once),
                    text);
        (void)compare(start.definitions, shared.definitions, {});
        for (const Choice choice : {Choice::Ask, Choice::KeepBoth, Choice::UseNew})
        {
            Definitions into = start.definitions;
            const Taken taken = take_in(into, shared, choice, TestIds{});
            NODES_CHECK(taken.error.empty()
                            ? into.contains(taken.id) && check_inside(into, {}).empty()
                            : into.size() == start.definitions.size(),
                        text);
        }
    }
    NODES_CHECK(read > 1800 && built > 350, std::to_string(read) + ' ' + std::to_string(built));
    return 0;
}

// What was built, with the item of each, to the bit.
std::string bytes(const Built& built)
{
    std::string out;
    for (const Item& item : built.items)
    {
        out += item.item + ' ' + item.name;
        for (const Real v : item.object.values)
        {
            out += ' ' + std::to_string(std::bit_cast<std::uint64_t>(v));
        }
        out += '\n';
    }
    return out;
}

// Whether two builds of which one came from grouping or opening agree. What a node checks at
// its own edge goes with it when it is opened up, and a limit can be met on one side alone.
bool agree(const Built& old, const Built& now, bool opening)
{
    if (old.ok() == now.ok())
    {
        return bytes(old) == bytes(now);
    }
    const std::string said = old.error + now.error;
    bool may = said.find("more than") != std::string::npos ||
               said.find("over and over") != std::string::npos ||
               said.find("took too long") != std::string::npos;
    for (const char* const words : {" must be ", " needs ", "Nothing inside it", "does not fit"})
    {
        may = may || (opening && old.error.find(words) != std::string::npos);
    }
    return may;
}

int test_edits()
{
    Allowed first;
    const Document start = rich(first);
    int changed = 0;
    int regrouped = 0;
    for (int sequence = 0; sequence < 700; ++sequence)
    {
        Document document = start;
        Allowed allowed = first;
        const TestIds ids{.count = std::make_shared<int>(static_cast<int>(below(1U << 30U))),
                          .seed = "s"};
        for (int step = 0; step < 12; ++step)
        {
            const Document before = document;
            const std::string where = below(3) == 0 ? any(document.definitions).first : "";
            const Graph* const graph = graph_at(document, where);
            const bool nodes = graph != nullptr && !graph->nodes.empty();
            const std::string id = any(document.definitions).first;
            const auto& ports = document.definitions.at(id).ports;
            const int port = ports.empty() ? 1 : any(ports).number;
            const int a = nodes ? any(graph->nodes).first : 1;
            const int b = nodes ? any(graph->nodes).first : 1;
            const int few = static_cast<int>(below(9));
            const int other = static_cast<int>(below(9));
            std::string error;
            bool same_things = false;
            bool opening = false;
            switch (below(25))
            {
            case 0:
                error = add_node(document, where, static_cast<Kind>(below(21)),
                                 below(2) == 0 ? id : "");
                break;
            case 1:
                error = set_value(document, where, a, few, static_cast<Real>(below(50)) / 7 - 1);
                break;
            case 2:
            case 3:
                error = make_link(document, where,
                                  {below(4) == 0 ? 0 : a, few, below(4) == 0 ? 0 : b, other});
                break;
            case 4:
                error = remove_node(document, where, a);
                break;
            case 5:
            case 6:
            case 7:
            {
                std::set<int> chosen{a, b};
                for (std::size_t n = below(5); nodes && n > 0; --n)
                {
                    chosen.insert(any(graph->nodes).first);
                }
                error = make_from(document, where, chosen, "Group", rigid(), with(allowed), ids)
                            .error;
                same_things = true;
                break;
            }
            case 8:
            case 9:
            case 10:
                error = open_up(document, where, a).error;
                same_things = opening = true;
                break;
            case 11:
                error = rename_port(document, id, port, "L" + std::to_string(step), allowed);
                break;
            case 12:
                error = remove_port(document, id, port, allowed);
                break;
            case 13:
                error = bring_back(document, id, port, allowed);
                break;
            case 14:
            {
                Port more;
                more.label = "More";
                more.word = document.definitions.at(id).body == Body::Graph
                                ? ""
                                : "more" + std::to_string(step);
                more.out = below(4) == 0;
                error = add_port(document, id, more, allowed, nullptr, ids);
                break;
            }
            case 15:
                error = change_unit(document, {}, id, port, below(2) == 0 ? "s" : "m", 1, allowed,
                                    nullptr, ids);
                break;
            case 16:
                error = set_range(document, id, port, 2, 0, static_cast<Real>(below(5)), allowed);
                break;
            case 17:
                error = set_formula(document, id, port, below(2) == 0 ? "r * w + 2" : "r /",
                                    below(2) == 0, ids);
                break;
            case 18:
                error = copy_node(document, where, a);
                break;
            case 19:
                error = clear_value(document, where, a, few);
                break;
            case 20:
                error = nodes && !graph->links.empty()
                            ? remove_link(document, where, Link{any(graph->links)})
                            : "nothing";
                break;
            case 21:
                error = set_word(document, where, a, below(2) == 0 ? "multiply" : "x");
                break;
            case 22:
                error = set_script(document, id, below(2) == 0 ? "boxes" : "else",
                                   {{1, below(2) == 0 ? "n" : "m", "n", false, false, "", 2}},
                                   allowed, ids);
                break;
            case 23:
                same_things = true;
                drop_unused(document);
                break;
            default:
            {
                std::string copy;
                error = make_own_copy(document, where, a, allowed, copy, ids);
                break;
            }
            }
            const std::string text = write(document);
            if (!error.empty())
            {
                NODES_CHECK(text == write(before), error + '\n' + text);
                continue;
            }
            ++changed;
            Document again;
            const std::string wrong = read_document(text, again);
            NODES_CHECK(wrong.empty() && write(again) == text, wrong + '\n' + text);
            const Built built = build(document, rigid(), with(allowed), small());
            NODES_CHECK(built.items.size() <= small().things, text);
            if (same_things)
            {
                const Built old = build(before, rigid(), with(allowed), small());
                regrouped += old.ok() && built.ok() ? 1 : 0;
                NODES_CHECK(agree(old, built, opening),
                            old.error + " | " + built.error + '\n' +
                                (old.ok() && built.ok() ? old.items.front().item + " " +
                                                              built.items.front().item + '\n'
                                                        : "") +
                                write(before) + text);
            }
            if (document.definitions.empty())
            {
                break;
            }
        }
    }
    NODES_CHECK(changed > 2500 && regrouped > 600,
                std::to_string(changed) + ' ' + std::to_string(regrouped));
    return 0;
}

// The same program gives the same bits, and what a script made is called after its name.
int test_scripts()
{
    Allowed allowed;
    const Document document = rich(allowed);
    const Built one = build(document, rigid(), with(allowed));
    NODES_CHECK(one.ok() && one.items.size() == 16, one.error);
    MALLOY_CHECK_TRUE(bytes(one) == bytes(build(document, rigid(), with(allowed))));
    MALLOY_CHECK_TRUE(one.items[12].item == "12#1" && one.items[12].name == "Row 1");
    MALLOY_CHECK_TRUE(one.items[13].item == "12=b 1" && one.items[13].name == "b 1");
    // Whatever runs the scripts, a spring that it hands over has to hold two of its things.
    for (const Real end : {0.0, -1.0, 2.0, std::nan("")})
    {
        const auto loose = [&](const ScriptCall&)
        {
            ScriptAnswer answer;
            answer.asked = {"n"};
            malloy::scenario::Object spring{ObjectKind::Spring, {1, 1, 1, 1, 1}};
            malloy::scenario::values_of(spring, "b")[0] = end;
            answer.things.push_back({spring, ""});
            return answer;
        };
        MALLOY_CHECK_EQ(build(document, rigid(), {loose, allowed}).error,
                        std::string{"Row: The script made a spring that holds nothing."});
    }
    // What the scripts of a build took is added up, the time as well.
    Document pair = document;
    const int second = make(pair, Kind::Mine, {}, {}, pair.graph.nodes.at(12).word);
    make(pair, Kind::Put, {}, {{second, 2, 1}});
    Limits half;
    half.script_seconds = 1;
    const auto slow = [](const ScriptCall& call)
    {
        ScriptAnswer answer = stand_in(call);
        answer.seconds = 0.6;
        if (answer.seconds >= call.seconds)
        {
            answer.error = "stopped";
        }
        return answer;
    };
    MALLOY_CHECK_TRUE(
        build(pair, rigid(), {slow, allowed}, half).error.find("together took too long") !=
        std::string::npos);
    half.script_seconds = 1.3;
    NODES_CHECK(build(pair, rigid(), {slow, allowed}, half).ok(),
                build(pair, rigid(), {slow, allowed}, half).error);
    MALLOY_CHECK_EQ(build(document, rigid(), {stand_in, {}}).error,
                    std::string{"Row: Its script has not been allowed on this computer yet."});
    MALLOY_CHECK_EQ(build(document, rigid()).error,
                    std::string{"Row: This program has nothing that runs scripts."});
    return 0;
}
} // namespace

int random_tests()
{
    return test_scripts() != 0 || test_damaged_texts() != 0 || test_edits() != 0 ? 1 : 0;
}
