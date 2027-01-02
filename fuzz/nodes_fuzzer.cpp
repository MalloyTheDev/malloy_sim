// libFuzzer entry point for malloy_nodes (ADR 0027): the text of a recipe in a scene file and
// of a node that somebody passed on. Both come from people nobody knows. Build and run it with
// the recipe in fuzz/parse_scenario_fuzzer.cpp; it is `malloy_nodes_fuzzer` there. Its seeds
// are the texts in fuzz/nodes, and it is steered by their words:
//
//   cmake -E make_directory out/fuzz/nodes_corpus
//   out/fuzz/malloy_nodes_fuzzer out/fuzz/nodes_corpus fuzz/nodes -dict=fuzz/nodes.dict
//         -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
//
// What is promised of each input, and checked on every one, is:
//
//   - a text that is refused leaves nothing behind, and says why in a line;
//   - one that is taken is written in one way, which reads back as the same;
//   - building makes no more than the limit, and nothing at all when it fails;
//   - every number that it makes is finite, and every thing has a name of its own.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <set>
#include <string>
#include <string_view>

#include <malloy/nodes/build.hpp>
#include <malloy/nodes/share.hpp>
#include <malloy/nodes/text.hpp>
#include <malloy/scene/scene.hpp>

namespace
{
using namespace malloy::nodes;
using malloy::scenario::ScenarioType;

[[noreturn]] void fail(const char* why)
{
    std::fprintf(stderr, "nodes_fuzzer: %s\n", why);
    __builtin_trap();
}

void check_reason(const std::string& error)
{
    if (error.size() > 2000 || error.find('\n') != std::string::npos)
    {
        fail("a reason is not one short line");
    }
}

void build_all(const Document& document)
{
    Limits limits;
    limits.nodes = 2000;
    limits.things = 300;
    for (const ScenarioType type :
         {ScenarioType::NBody3D, ScenarioType::Rigid3D, ScenarioType::Springs3D})
    {
        const Built built = build(document, malloy::scene::blank_scene(type), {}, limits);
        check_reason(built.error);
        if (built.items.size() > limits.things || (!built.ok() && !built.items.empty()))
        {
            fail("more was made than there may be");
        }
        std::set<std::string_view> names;
        for (const Item& item : built.items)
        {
            if (!names.insert(item.item).second ||
                !malloy::scene::origin_error({1, item.item}, 1).empty())
            {
                fail("a thing has no name of its own");
            }
            for (const Real value : item.object.values)
            {
                if (!std::isfinite(value))
                {
                    fail("a number is not finite");
                }
            }
        }
    }
}
} // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size)
{
    if (size > 20'000)
    {
        return -1;
    }
    const std::string_view text(reinterpret_cast<const char*>(data), size);
    Document document;
    const std::string error = read_document(text, document);
    check_reason(error);
    if (error.empty())
    {
        const std::string once = write(document);
        Document again;
        if (!read_document(once, again).empty() || write(again) != once)
        {
            fail("nodes do not come back from their own text");
        }
        (void)leftovers(document);
        build_all(document);
    }
    else if (!document.graph.nodes.empty() || !document.definitions.empty())
    {
        fail("a text that was refused left something");
    }

    Shared shared;
    if (read_shared(text, shared).empty())
    {
        std::string why;
        const std::string once = write_shared(shared.definitions, shared.id, why);
        Shared again;
        if (why.empty() && (!read_shared(once, again).empty() ||
                            write_shared(again.definitions, again.id, why) != once))
        {
            fail("a node that was passed on does not come back from its own text");
        }
        (void)compare({}, shared.definitions, {});
    }
    return 0;
}
