#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <malloy/cars/cars.hpp>
#include <malloy/charges/charges.hpp>
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <malloy/pipes/pipes.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/rounding.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/springs/springs.hpp>

namespace malloy::scene
{
// The state of a run: the world of the scene's science, and which object sits where
// in it. A plain struct of concrete worlds with a hand-written step: no base class,
// no registry and nothing that registers itself (ADR 0006, ADR 0022). One of the seven
// is there for now, since a scene holds one science.
//
// It also adds up what rounding can have taken from the moves of each object, and marks
// those that are too far out to be calculated well (ADR 0029). Water in pipes has none of
// this: nothing in it has a place that moves. That changes nothing in
// the worlds, and comes out the same each time a run is gone over again.
//
// A copy is a whole state and steps on by itself, to the same bits. So a screen or a
// lab that must not see half a step can be handed a copy, which carries its tick.
class Worlds
{
public:
    // The worlds of a scene at tick 0, or nothing when the scene has problems().
    static std::optional<Worlds> make(const Scene& scene);

    // One step of the scene. One that fails leaves everything as it was.
    sim_core::StepResult step();

    std::uint64_t tick_count() const;
    Real elapsed_time() const;
    Real dt() const;

    scenario::ScenarioType type() const { return started_.type; }

    // The world of the science, for what reads one (view3d::build_frame(),
    // scenario::readout()), and null for every other science.
    const nbody::NBody3DWorld* nbody() const { return get(nbody_); }
    const particles::ParticleWorld3D* particles() const { return get(particles_); }
    const rigid::Rigid3DWorld* rigid() const { return get(rigid_); }
    const springs::SpringWorld3D* springs() const { return get(springs_); }
    const charges::Charge3DWorld* charges() const { return get(charges_); }
    const cars::CarWorld* cars() const { return get(cars_); }
    const pipes::PipeWorld* pipes() const { return get(pipes_); }

    // --- Who sits where ---

    // The Ids of the objects, in the order of the world's own list.
    const std::vector<Id>& ids(scenario::EntityKind kind) const;
    std::size_t count(scenario::EntityKind kind) const { return ids(kind).size(); }

    // Where an object sits at this moment. A later change can move it, so hold the
    // Id and ask again.
    std::optional<scenario::Entity> seat(Id id) const;
    bool has(Id id) const { return seat(id).has_value(); }
    // What a body was made as, or nothing for what is no body or is not there.
    std::optional<scenario::ObjectKind> body_kind(Id id) const;
    // The Id of the science, which has no seat.
    Id science() const { return science_; }
    // The object that sits there, or no_id.
    Id at(const scenario::Entity& entity) const;

    // --- Reading ---

    // An object as it is now, without its name, or nothing when it is not there.
    std::optional<scenario::Object> object(Id id) const;

    // The science at this moment as a scenario, as scenario::moment() gives it, but with
    // no number of steps, which a world is not told. Timeline::now() has it.
    scenario::Scenario moment() const;

    // All of them, in the order of the world's lists: bodies, planes, springs. A world does
    // not know where they came from, which Timeline::origin() says.
    std::vector<Thing> things(const Names& names = {}) const;

    // The label of an object or the science (scene.hpp), or "Object 12" when it is not
    // there. A world knows no names, so whoever has them hands them in:
    // Timeline::names().
    std::string label(Id id, const Names& names = {}) const;

    // The rows of scenario::inspect() and scenario::quantities() for what is here.
    std::vector<scenario::Quantity> inspect(Id id, const Names& names = {}) const;
    std::vector<scenario::Quantity> readouts(const Names& names = {}) const;

    // An object that is too far out to be calculated well, what to say about it after its
    // name ("has lost up to 0.98 m to rounding. ..."), and the tick it was first seen at.
    // The run goes on with the same numbers as without it. It stays until the object's
    // position is set or the run goes back to before it.
    struct TooFarOut
    {
        Id id{no_id};
        std::uint64_t tick{0};
        std::string text;
    };
    // All of them, those seen first in front. Most often there is none.
    std::vector<TooFarOut> too_far_out() const;

    // What has to go for an object to go: the springs or pipes that hold it, then the object.
    std::vector<Change> removal(Id id) const;

    // What puts the floor of a tank, or a junction, at another height. The open ends of its
    // holes and taps go with it, since their height is not measured from it. Of a lake, or a
    // town's mains, it is the surface. The mouths in it stay as deep as they were, and a tap on
    // it stays where it is and gets more pressure. Hand it in as one group.
    std::vector<Change> lifting(Id id, Real elevation) const;

    // Why the next step would fail, as far as anybody can say: the object, and the words that
    // come after its name ("gets more water than can leave it"). Nothing when it would not, or
    // nobody can.
    struct Stuck
    {
        Id id{no_id};
        std::string text;
    };
    std::optional<Stuck> stuck() const;

    // Where everything is and how it moves, in 64 bits, and not what was lost to rounding,
    // which is no part of the state: two states that differ in one
    // bit of one position have different ones, but for a chance of about 1 in 2^64.
    std::uint64_t print() const;

    // About how many bytes a copy of this takes.
    std::size_t bytes() const;

    // --- Changing ---

    // Makes a change between two steps, or says why not and leaves every bit as it
    // was. It is refused for what a file would be refused for: by the parser, by the
    // limits on the number of objects and on the work of a step, or by the world.
    //
    // This is the only function that alters a run, and it writes nothing down. A
    // Timeline does, and hands its changes here.
    std::vector<Problem> apply(const Change& change);

private:
    Worlds() = default;

    template <class World>
    static const World* get(const std::optional<World>& world)
    {
        return world ? &*world : nullptr;
    }

    // Calls `f` with the one world that is there.
    template <class F>
    auto with(F&& f) const;
    template <class F>
    auto with(F&& f);

    std::vector<Problem> make_change(const Add& change);
    std::vector<Problem> make_change(const Remove& change);
    std::vector<Problem> make_change(const Set& change);
    std::vector<Problem> make_change(const SetName& change);
    std::vector<Problem> make_change(const SetSetting& change);
    std::vector<Problem> make_change(const Push& change);
    std::vector<Problem> make_change(const Pour& change);
    std::vector<Problem> make_change(const Build& change) const;

    std::vector<Problem> named(std::vector<scenario::Problem> problems, Id added = no_id) const;
    std::vector<Problem> refused(const scenario::Scenario& next, sim_core::StepStatus status,
                                 Id added = no_id) const;
    std::optional<Problem> take_ends(Id spring, scenario::Object& object) const;
    void give_back(scenario::Object& object, std::size_t index) const;
    struct Ends // the places of what a spring or a pipe joins, or pipes::kOutside
    {
        std::size_t first{0};
        std::size_t second{0};
    };
    Ends ends_of(std::size_t join) const;
    std::vector<Id>& list(scenario::EntityKind kind);

    Id science_{no_id};
    scenario::Units units_{scenario::Units::None};
    scenario::Scenario started_; // the science at the start, without its objects

    std::optional<nbody::NBody3DWorld> nbody_;
    std::optional<particles::ParticleWorld3D> particles_;
    std::optional<rigid::Rigid3DWorld> rigid_;
    std::optional<springs::SpringWorld3D> springs_;
    std::optional<charges::Charge3DWorld> charges_;
    std::optional<cars::CarWorld> cars_;
    std::optional<pipes::PipeWorld> pipes_;

    std::vector<Id> bodies_; // in the order of the world's lists
    std::vector<Id> joins_; // springs or pipes
    std::vector<Id> planes_; // or the stretches of a road

    // Where a picture has each vessel of a network, which its world does not know.
    std::vector<math::Vec2> places_;

    scenario::Rounding rounding_; // for each of bodies_, and empty for a network

    // What each body was made as. A world holds no kind, and one whose moments of inertia
    // were typed can come to have those of a ball or a box.
    std::vector<scenario::ObjectKind> kinds_;

    // The first two objects that passed through each other in one step (issue #90), with
    // the labels they had without a name.
    struct Missed
    {
        Id id{no_id};
        std::string label;
    };
    std::optional<std::pair<Missed, Missed>> first_missed_;
};
} // namespace malloy::scene
