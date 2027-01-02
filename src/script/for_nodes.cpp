#include <malloy/script/for_nodes.hpp>

#include <algorithm>
#include <limits>
#include <utility>

namespace malloy::script
{
nodes::RunScript for_nodes(const std::atomic<bool>* stop)
{
    return [stop](const nodes::ScriptCall& call)
    {
        Limits limits;
        limits.stop = stop;
        limits.instructions = call.instructions;
        limits.seconds = call.seconds;
        std::vector<Chosen> chosen;
        for (const auto& [name, value] : call.numbers)
        {
            chosen.push_back({name, value});
        }
        Result result = run_script(call.text, call.scene, chosen, limits);
        nodes::ScriptAnswer answer;
        answer.instructions = result.instructions;
        answer.seconds = result.seconds;
        for (const Parameter& parameter : result.parameters)
        {
            answer.asked.push_back(parameter.name);
        }
        for (const Error& error : result.errors)
        {
            answer.error = describe(error);
        }
        // A script moves a number into its own range without a word, and whoever typed it in
        // a node would see another one there.
        for (const auto& [name, value] : call.numbers)
        {
            const auto asked = std::ranges::find(result.parameters, name, &Parameter::name);
            if (answer.error.empty() && asked != result.parameters.end() && asked->value != value)
            {
                answer.error = "it does not take " + nodes::number_text(value) + " for " + name +
                               ". It would use " + nodes::number_text(asked->value) + ".";
                result.made.clear();
            }
        }
        for (Made& made : result.made)
        {
            answer.things.push_back({std::move(made.object), std::move(made.name)});
        }
        return answer;
    };
}

NodePorts ports_of(std::string_view source, const scene::Scene& scene, const Limits& limits)
{
    NodePorts out;
    const Result result = run_script(source, scene, {}, limits);
    if (!result.ok())
    {
        out.error = describe(result.errors.front());
        return out;
    }
    constexpr double no_end = std::numeric_limits<double>::infinity();
    int number = 1;
    for (const Parameter& parameter : result.parameters)
    {
        nodes::Port port;
        port.number = number++;
        port.word = parameter.name;
        port.label = parameter.name;
        port.start = parameter.start;
        port.lowest = parameter.low.value_or(-no_end);
        port.highest = parameter.high.value_or(no_end);
        port.whole = parameter.whole;
        out.ports.push_back(std::move(port));
    }
    nodes::Port things;
    things.number = number;
    things.label = "What it makes";
    things.out = true;
    things.things = true;
    out.ports.push_back(std::move(things));
    return out;
}
} // namespace malloy::script
