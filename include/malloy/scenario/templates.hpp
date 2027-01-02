#pragma once

#include <cstddef>
#include <iosfwd>
#include <string>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/scenario/scenario.hpp>

// Finding and describing scenario files (issue #81), for a front end that
// offers them in a list. A template says what it shows in its opening comment
// (CLAUDE.md, Template library), which the parser skips, so the comment is
// read here, beside the parser, and the file format is unchanged.
namespace malloy::scenario
{
// The first paragraph of a file's opening comment, as one line of text: the
// run of `#` lines the file starts with, up to the first `#` line that is
// empty, joined with single spaces, without a leading "MalloySim scenario:".
// A text that starts with an ASCII letter starts with a capital. Empty when the
// first line that is not blank is not a comment.
//
// It reads at most the first 64 KiB, so a hostile file costs little. Control
// characters, the ones UTF-8 spells in two bytes included, become spaces, so an
// escape sequence arrives as plain text. Other UTF-8 is kept as it is.
std::string describe(std::istream& input);

// What a list shows for one scenario file. When `error` is not empty the file
// did not parse, and only the path, the file name and the description are
// meaningful.
struct TemplateInfo
{
    std::string path;      // as the parser opens it, UTF-8
    std::string file_name; // the last component of the path
    std::string description;
    std::string error;
    ScenarioType type{ScenarioType::NBody};
    math::Real dt{0.0};
    int steps{0};
    math::Real duration{0.0}; // the simulated time of all the steps
    std::size_t entities{0};
    std::string seed; // seed_text() of the scenario
};

// Parses the file, with the parser's own caps, and keeps the summary.
TemplateInfo read_template(const std::string& path);

// Every `*.scn` file directly inside `directory`, by domain in Domain's order
// and by file name within a domain; files that do not parse come last. Empty
// when the directory cannot be read.
std::vector<TemplateInfo> list_templates(const std::string& directory);

// Whether the file name, its title() or the description contains `search`,
// ignoring ASCII case. Empty text matches everything.
bool matches(const TemplateInfo& info, const std::string& search);

// The last component of a path written with either separator.
std::string file_name(const std::string& path);

// A file name as a person reads it: "box_stack.scn" is "Box stack" and
// "particle_collision3d.scn" is "Particle collision 3D". A ".scn" or ".mscene" at
// the end is dropped, each run of underscores and spaces becomes one space, a name that
// starts with an ASCII letter starts with a capital, and a "2d" or "3d" that
// ends the name becomes a word of its own, unless a digit stands before it.
// Everything else, UTF-8 included, is kept as it is, in every locale. A name
// with nothing left is given back unchanged.
std::string title(const std::string& name);
} // namespace malloy::scenario
