#pragma once

#include <atomic>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/nodes/build.hpp>
#include <malloy/nodes/model.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/script/script.hpp>

// Scripts inside nodes (ADR 0025, ADR 0027). malloy_nodes has no Lua, so whoever builds nodes
// that hold a script hands it this.
namespace malloy::script
{
// Runs the script of a node by the rules and the limits of run_script(). `stop` ends it from
// another thread, as Limits::stop does, and has to outlive what is returned.
nodes::RunScript for_nodes(const std::atomic<bool>* stop = nullptr);

// The inputs and the output that a node made of this script has: one for each of its param()s,
// with its range, and what it makes. The script runs once for it, with what it starts with. SO
// IT IS FOR A TEXT THAT THE PERSON WROTE OR HAS ALLOWED: nobody else asks here.
struct NodePorts
{
    std::vector<nodes::Port> ports;
    std::string error; // why there are none
};
NodePorts ports_of(std::string_view source, const scene::Scene& scene, const Limits& limits = {});
} // namespace malloy::script
