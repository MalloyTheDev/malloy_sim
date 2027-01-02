#pragma once

#include <optional>
#include <span>
#include <string_view>

#include <malloy/scene/scene.hpp>

// What a new scene can begin with, in meters, kilograms and seconds. Each is an ordinary
// scene, so whoever chooses one could have built it. Nothing here knows a window.
namespace malloy::scene
{
// The kinds of world that somebody chooses between. Each is one science so far (ADR 0022).
enum class World
{
    Space,
    Workshop,
    Empty,
    Road,
    Water,
};

struct Beginning
{
    std::string_view id;   // to ask for it by, and never changed: "inner_planets"
    World world{World::Empty};
    std::string_view name; // for a person: "The Sun and four planets"
    std::string_view scene; // what the new scene is called, or empty for one to be filled
    std::string_view note; // a sentence or two: what it is, and what about it is not real
};

// All of them, by world, and the usual choice of each world first.
std::span<const Beginning> beginnings();

// A new scene that begins so, or nothing when there is no such beginning.
std::optional<Scene> begin_with(std::string_view id);
} // namespace malloy::scene
