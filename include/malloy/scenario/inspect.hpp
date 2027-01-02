#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>

// Looking at one object of a running 3D world (issue #81, docs/11 section 7).
// An object is named by its kind and its index in the scenario file, never by a
// pointer: a step swaps the world's buffers (docs/04), and a failed step swaps
// them back, so a front end keeps an Entity and asks again after every step.
namespace malloy::scenario
{
enum class EntityKind
{
    Body, // a body, particle, charge or spring node: whatever the world moves
    Spring, // what joins two of those: a spring, or a pipe, which can also end in the air
    Plane, // what stands still and carries the bodies: a ground plane, or a stretch of road
};

struct Entity
{
    EntityKind kind{EntityKind::Body};
    std::size_t index{0};

    bool operator==(const Entity&) const = default;
};

// How many objects of a kind a scenario has. Of a type that fits a scene only; 0 for a kind
// its type does not have, and for a 2D scenario.
std::size_t count(const Scenario& scenario, EntityKind kind);

// What a type calls the things it moves: "Body", "Particle", "Charge", "Node".
const char* body_noun(ScenarioType type);

// The heading over all of them: "Bodies", "Charges", "Springs", "Ground planes", "Road".
const char* plural(ScenarioType type, EntityKind kind);

// "Body 3", "Particle 0", "Spring 1", "Plane 0", "Stretch 2", counted from 0 as in the file.
std::string name(ScenarioType type, const Entity& entity);

// The few words that tell one object from the next in a list: a rigid body's
// collision shape, the sign of a charge, the two ends of a spring. Empty when
// there is nothing to add to the name, or no such object.
std::string summary(const Scenario& scenario, const Entity& entity);

// The object's rows at the world's current tick, in the order and wording of
// docs/11 section 7.2. Empty when the world has no such object.
std::vector<Quantity> inspect(const nbody::NBody3DWorld& world, const Entity& entity);
std::vector<Quantity> inspect(const particles::ParticleWorld3D& world, const Entity& entity);
std::vector<Quantity> inspect(const rigid::Rigid3DWorld& world, const Entity& entity);
std::vector<Quantity> inspect(const springs::SpringWorld3D& world, const Entity& entity);
std::vector<Quantity> inspect(const charges::Charge3DWorld& world, const Entity& entity);
std::vector<Quantity> inspect(const cars::CarWorld& world, const Entity& entity);
// Of a vessel or a pipe over the next step, which it solves for that: as dear as a step.
std::vector<Quantity> inspect(const pipes::PipeWorld& world, const Entity& entity);

// The one number of each vessel, and after them of each pipe, that says most about it: how deep the
// water is in a tank, the pressure at a junction, and the flow in a pipe. A row without a value
// where there is none to show, as of a lake. It solves the next step once.
std::vector<Quantity> main_numbers(const pipes::PipeWorld& world);
} // namespace malloy::scenario
