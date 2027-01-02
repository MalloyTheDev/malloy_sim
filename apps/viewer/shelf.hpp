#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <malloy/scene/ready.hpp>

#include "playback.hpp"
#include "stills.hpp"

// The things that can be added to the scene that is open (docs/11, section 7.5), each with a
// picture of it. No toolkit.
namespace viewer
{
struct ShelfItem
{
    malloy::scene::Ready thing;
    std::uint64_t picture{0}; // by which the interface shows it, or 0 while there is none
};

// A scene with that thing in it, to take its picture of. Nothing for one that is not known.
struct Sample
{
    malloy::scene::Timeline run;
    StillLook look;
};
std::optional<Sample> sample_of(malloy::scenario::ScenarioType type,
                                malloy::scenario::Units units, const std::string& id);

// What a body made from it looks like. A mass says nothing about that.
std::optional<Surface> surface_of(const std::string& id);
// The paint of a car, as WorldChoices::turns counts them.
std::size_t paint_of(const std::string& id);

class Shelf
{
public:
    // What there is for this run.
    void stock(const Playback& run);
    const std::vector<ShelfItem>& items() const { return items_; }
    // Makes the next picture that is missing, one in a frame, `side` window pixels wide. All
    // are made again when they are to have another size or another look.
    void draw_next(int side, Detail detail);

private:
    std::optional<malloy::scenario::ScenarioType> type_;
    malloy::scenario::Units units_{malloy::scenario::Units::None};
    std::vector<ShelfItem> items_;
    // Of every science that has been open, or 0 for one that could not be made.
    std::map<std::string, std::uint64_t> pictures_;
    std::vector<std::uint64_t> old_; // which the frame that is being made may still show
    int side_{0};
    bool simple_{false};
    Stills stills_;
};
} // namespace viewer
