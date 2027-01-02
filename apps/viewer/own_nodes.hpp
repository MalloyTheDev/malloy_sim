#pragma once

#include <string>

#include <malloy/nodes/build.hpp>
#include <malloy/nodes/model.hpp>
#include <malloy/nodes/text.hpp>

// "My nodes": the nodes that somebody made and wants in every scene, in a file of their own on
// this computer, and nodes in files that go from one person to another (ADR 0027, docs/17). It
// has no toolkit. A scene never needs this: it holds a copy of each node that it uses.
namespace viewer
{
class OwnNodes
{
public:
    // `folder` is where they are kept, and is made when the first one is. Without one they last
    // as long as the window.
    explicit OwnNodes(std::string folder = {});

    const malloy::nodes::Definitions& all() const { return all_; }
    // Why the file that is there could not be read, or nothing. It is then left as it is.
    const std::string& unreadable() const { return unreadable_; }

    // Each says what was wrong, or nothing. Another window may have written the file since, so it
    // is read again first.
    // Keeps this one with all it uses inside, in place of what has the same id.
    std::string keep(const malloy::nodes::Definitions& from, const std::string& id);
    std::string take_out(const std::string& id);
    void read();

private:
    std::string write(const malloy::nodes::Definitions& changed);

    std::string folder_;
    std::string unreadable_;
    malloy::nodes::Definitions all_;
};

// A node in a file (".mnode"), or why there is none.
struct NodeFile
{
    malloy::nodes::Shared shared;
    std::string error;
};
NodeFile read_node(const std::string& path);
bool is_node_path(const std::string& path);
// "Domino ring" as "domino_ring.mnode".
std::string node_file_name(const std::string& name);
} // namespace viewer
