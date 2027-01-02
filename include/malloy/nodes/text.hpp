#pragma once

#include <string>
#include <string_view>

#include <malloy/nodes/model.hpp>

// The written form of nodes: the text of a recipe in a scene (ADR 0022), and a file with one
// node that somebody passes on. There is one way to write each thing, so writing, reading and writing
// again gives the same bytes, and a fingerprint means the same on every computer. Reading
// builds nothing and runs nothing.
//
// A node is one line and a definition ends with "end", whatever they hold. That is the
// promise that lets this program keep those it does not know, letter for letter. Every
// message is a sentence, and nothing here throws.
namespace malloy::nodes
{
std::string write(const Definition& definition);
std::string write(const Document& document);

// SHA-256 of the written form of one definition. It holds the ids of the definitions used
// inside, and not their text: each has a fingerprint of its own.
std::string fingerprint(const Definition& definition);

// One file with a definition and all it uses inside. Empty with a reason in `error` when
// something inside is missing or cannot be read by this program.
std::string write_shared(const Definitions& definitions, const std::string& id,
                         std::string& error);

// A text with the line ends of Windows, in those of this format. A script goes through it, so it
// is the same script wherever it was saved. Reading takes both.
std::string plain_lines(std::string_view text);

// What is wrong, with the line, or nothing, in which case `into` holds it. Otherwise
// `into` is as it was. An empty text is a document with nothing in it.
std::string read_document(std::string_view text, Document& into, const Limits& limits = {});
struct Shared
{
    std::string id; // the one that was shared. The others are inside it
    Definitions definitions;
};
std::string read_shared(std::string_view text, Shared& into, const Limits& limits = {});

// What is wrong with the word of a node: a unit, an operation or an id.
std::string word_error(Kind kind, const std::string& word);
// What is wrong with a definition that was made or changed here, or nothing.
std::string definition_error(const Definition& definition);
} // namespace malloy::nodes
