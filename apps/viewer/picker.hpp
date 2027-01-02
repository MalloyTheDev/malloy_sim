#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/templates.hpp>

#include "scenes.hpp"

// Choosing a scenario (docs/11, section 4), without a window: what the list
// holds, which entry is chosen, and the steps between "load this file" and a
// scenario that may replace the current run. The current run is never touched
// from here; take() hands over a scenario that has already loaded.
namespace viewer
{
// Why a file was not loaded, in words for the person.
struct Problem
{
    std::string path;
    std::string title;   // "box.scn could not be loaded"
    std::string message; // the parser's own message, or the reason for a refusal
};

class Picker
{
public:
    // The folders the scenarios and the scenes are in. Nothing is read until refresh().
    explicit Picker(std::string scenarios, std::string scenes = {})
        : directory_{std::move(scenarios)}, scenes_{std::move(scenes)}
    {
    }

    const std::string& directory() const { return directory_; }
    void refresh(); // reads the folder again and keeps the choice if it is still there
    bool found_any() const { return !templates_.empty(); }

    // What is listed. A choice that is no longer shown gives way to the first
    // entry that is, so there is one whenever there is anything to choose.
    const std::string& search() const { return search_; }
    void set_search(std::string search);
    // One kind alone, or all that run here. Files with an error are among all of them.
    struct Kind
    {
        std::optional<malloy::scenario::Domain> domain;
        bool flat{false}; // the 2D ones, which run in the terminal app

        bool operator==(const Kind&) const = default;
    };
    const Kind& kind() const { return kind_; }
    void set_kind(const Kind& kind);

    // The rows of the list, in order: a heading above each group of entries.
    struct Row
    {
        std::string text;   // the scenario's title, or the heading
        std::string detail; // "2D" or "Error", for one the viewer cannot run
        std::optional<std::size_t> entry; // into templates(); none for a heading
    };
    const std::vector<Row>& rows() const { return rows_; }
    const std::vector<malloy::scenario::TemplateInfo>& templates() const { return templates_; }

    std::optional<std::size_t> chosen_row() const;
    void choose_row(std::size_t row); // ignored for a heading
    const malloy::scenario::TemplateInfo* chosen() const;
    // Why the chosen entry cannot be loaded, or "nothing is chosen"; empty when
    // it can.
    std::string refusal() const;

    // Loads a file. What follows is one of: problem() says why it failed;
    // waiting() asks before the current run is discarded; or take() has it.
    // `discards_progress` says that the current run has gone past tick 0 and
    // could still go on.
    void request(const std::string& path, bool discards_progress);

    // The same for a new scene, which is in no file. Its path is empty.
    void offer(Loaded scene, bool discards_progress);

    // Whether a file is one of the scenes beside the program, or the same one elsewhere,
    // as it came. Nobody writes over those by pressing Save.
    bool ships(const std::string& path) const;
    const std::optional<Problem>& problem() const { return problem_; }
    void dismiss_problem() { problem_.reset(); }
    void refuse(Problem problem) { problem_ = std::move(problem); } // a path never tried
    const Loaded* waiting() const { return waiting_ ? &*waiting_ : nullptr; }
    void confirm();
    void decline() { waiting_.reset(); }
    std::optional<Loaded> take();

private:
    void build_rows();

    std::string directory_;
    std::string scenes_;
    std::vector<malloy::scenario::TemplateInfo> templates_;
    std::string search_;
    Kind kind_;
    std::vector<Row> rows_;
    std::string chosen_; // the path, so a refresh keeps the choice
    std::optional<Problem> problem_;
    std::optional<Loaded> waiting_;
    std::optional<Loaded> ready_;
};
} // namespace viewer
