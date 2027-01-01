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
// Empty when the first line that is not blank is not a comment.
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
    std::size_t entities{0};
    std::string seed; // seed_text() of the scenario
};

// Parses the file, with the parser's own caps, and keeps the summary.
TemplateInfo read_template(const std::string& path);

// Every `*.scn` file directly inside `directory`, by domain in Domain's order
// and by file name within a domain; files that do not parse come last. Empty
// when the directory cannot be read.
std::vector<TemplateInfo> list_templates(const std::string& directory);

// Whether the file name or the description contains `search`, ignoring ASCII
// case. Empty text matches everything.
bool matches(const TemplateInfo& info, const std::string& search);

// The last component of a path written with either separator.
std::string file_name(const std::string& path);
} // namespace malloy::scenario
