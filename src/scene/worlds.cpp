#include <malloy/scene/worlds.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <span>
#include <type_traits>
#include <utility>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/problems.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/settings.hpp>

namespace malloy::scene
{
namespace
{
using scenario::Entity;
using scenario::EntityKind;
using scenario::Object;
using scenario::ObjectKind;
using scenario::Scenario;
using scenario::ScenarioType;
using sim_core::StepStatus;

// Whether a world is the one of water in pipes, in which nothing has a place that moves.
template <class World>
constexpr bool is_network =
    std::is_same_v<std::remove_cv_t<std::remove_reference_t<World>>, pipes::PipeWorld>;

std::vector<Problem> refusal(Id id, std::string who, std::string reason, std::string field = {})
{
    return {Problem{id, std::move(who), std::move(field), std::move(reason)}};
}

// --- The lists of a scenario, by the world they make ---

auto& bodies_of(Scenario& s, const nbody::NBody3DWorld&) { return s.bodies3d; }
auto& bodies_of(Scenario& s, const particles::ParticleWorld3D&) { return s.particle_list3d; }
auto& bodies_of(Scenario& s, const rigid::Rigid3DWorld&) { return s.rigid_bodies3d; }
auto& bodies_of(Scenario& s, const springs::SpringWorld3D&) { return s.spring_bodies3d; }
auto& bodies_of(Scenario& s, const charges::Charge3DWorld&) { return s.charge_list3d; }
auto& bodies_of(Scenario& s, const cars::CarWorld&) { return s.car_list; }
auto& bodies_of(Scenario& s, const pipes::PipeWorld&) { return s.vessels; }

// What a world calls the things it moves.
template <class World>
const auto& bodies_in(const World& world)
{
    if constexpr (requires { world.particles(); })
    {
        return world.particles();
    }
    else if constexpr (requires { world.cars(); })
    {
        return world.cars();
    }
    else if constexpr (requires { world.vessels(); })
    {
        return world.vessels();
    }
    else
    {
        return world.bodies();
    }
}

StepStatus set_settings(nbody::NBody3DWorld& world, const Scenario& s)
{
    return world.set_nbody_settings(s.nbody_settings);
}
StepStatus set_settings(particles::ParticleWorld3D& world, const Scenario& s)
{
    particles::ParticleSettings3D settings = s.particle3d_settings;
    settings.seed = world.particle_settings().seed; // a moment holds the stream's state
    return world.set_particle_settings(settings);
}
StepStatus set_settings(rigid::Rigid3DWorld& world, const Scenario& s)
{
    return world.set_settings(s.rigid3d_settings);
}
StepStatus set_settings(springs::SpringWorld3D& world, const Scenario&)
{
    return world.validate(); // it has none
}
StepStatus set_settings(charges::Charge3DWorld& world, const Scenario& s)
{
    return world.set_charge_settings(s.charge3d_settings);
}
StepStatus set_settings(cars::CarWorld& world, const Scenario& s)
{
    return world.set_road_settings(s.road_settings);
}

StepStatus set_settings(pipes::PipeWorld& world, const Scenario& s)
{
    return world.set_pipe_settings(s.pipe_settings);
}

// --- The list of what a world calls its bodies ---

template <class World, class Body>
StepStatus add_body(World& world, const Body& body)
{
    return world.add(body);
}
StepStatus add_body(pipes::PipeWorld& world, const pipes::Vessel& vessel)
{
    return world.add_vessel(vessel);
}
template <class World>
StepStatus remove_body(World& world, std::size_t index)
{
    return world.remove(index);
}
StepStatus remove_body(pipes::PipeWorld& world, std::size_t index)
{
    return world.remove_vessel(index);
}
template <class World, class Body>
StepStatus replace_body(World& world, std::size_t index, const Body& body)
{
    return world.replace(index, body);
}
StepStatus replace_body(pipes::PipeWorld& world, std::size_t index, const pipes::Vessel& vessel)
{
    return world.replace_vessel(index, vessel);
}

// --- The list of springs or pipes ---

StepStatus set_network(springs::SpringWorld3D& world, const springs::SpringNetwork& network)
{
    return world.set_network(network);
}
template <class World>
StepStatus set_network(World& world, const springs::SpringNetwork&)
{
    return world.validate(); // it has no springs, so nothing asks
}

template <class World>
StepStatus add_join(World& world, const Scenario& next)
{
    return set_network(world, next.spring_network3d);
}
StepStatus add_join(pipes::PipeWorld& world, const Scenario& next)
{
    return world.add_pipe(next.pipe_list.back());
}
template <class World>
StepStatus replace_join(World& world, std::size_t, const Scenario& next)
{
    return set_network(world, next.spring_network3d);
}
StepStatus replace_join(pipes::PipeWorld& world, std::size_t index, const Scenario& next)
{
    return world.replace_pipe(index, next.pipe_list[index]);
}

// --- Setting one field: what differs between two readings of an object ---

template <class T>
bool same(const T& a, const T& b)
{
    return a == b;
}
bool same(const math::Vec3& a, const math::Vec3& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}
bool same(const math::Quat& a, const math::Quat& b) { return a.w == b.w && same(a.v, b.v); }

template <class T, class... Member>
void take_changed(T& object, const T& before, const T& after, Member... member)
{
    const auto take = [&](auto m) {
        if (!same(before.*m, after.*m))
        {
            object.*m = after.*m;
        }
    };
    (take(member), ...);
}

template <class Body>
void take_motion(Body& body, const Body& before, const Body& after)
{
    take_changed(body, before, after, &Body::position, &Body::velocity, &Body::mass);
}

void take(nbody::Body3D& b, const nbody::Body3D& before, const nbody::Body3D& after)
{
    take_motion(b, before, after);
}
void take(springs::SpringBody3D& b, const springs::SpringBody3D& before,
          const springs::SpringBody3D& after)
{
    take_motion(b, before, after);
}
void take(particles::Particle3D& b, const particles::Particle3D& before,
          const particles::Particle3D& after)
{
    take_motion(b, before, after);
    take_changed(b, before, after, &particles::Particle3D::radius);
}
void take(charges::ChargedParticle3D& b, const charges::ChargedParticle3D& before,
          const charges::ChargedParticle3D& after)
{
    take_motion(b, before, after);
    take_changed(b, before, after, &charges::ChargedParticle3D::charge);
}
void take(rigid::RigidBody3D& b, const rigid::RigidBody3D& before, const rigid::RigidBody3D& after)
{
    using Body = rigid::RigidBody3D;
    take_motion(b, before, after);
    take_changed(b, before, after, &Body::orientation, &Body::angular_velocity, &Body::inertia,
                 &Body::radius, &Body::half_extents);
}
void take(springs::Spring& s, const springs::Spring& before, const springs::Spring& after)
{
    using springs::Spring;
    take_changed(s, before, after, &Spring::a, &Spring::b, &Spring::rest_length,
                 &Spring::stiffness, &Spring::damping);
}
void take(collide::Plane3& p, const collide::Plane3& before, const collide::Plane3& after)
{
    take_changed(p, before, after, &collide::Plane3::normal, &collide::Plane3::offset);
}

void take(cars::Stretch& s, const cars::Stretch& before, const cars::Stretch& after)
{
    take_changed(s, before, after, &cars::Stretch::length, &cars::Stretch::grade);
}
void take(cars::Car& c, const cars::Car& before, const cars::Car& after)
{
    using cars::Car;
    take_changed(c, before, after, &Car::position, &Car::velocity, &Car::mass, &Car::turning_mass,
                 &Car::drag_constant, &Car::drag_linear, &Car::drag_square, &Car::drive_force,
                 &Car::power, &Car::speed_limit, &Car::grip, &Car::throttle, &Car::brake);
}

void take(pipes::Vessel& v, const pipes::Vessel& before, const pipes::Vessel& after)
{
    using pipes::Vessel;
    take_changed(v, before, after, &Vessel::elevation, &Vessel::area, &Vessel::height,
                 &Vessel::level, &Vessel::inflow);
}
void take(pipes::Pipe& p, const pipes::Pipe& before, const pipes::Pipe& after)
{
    using pipes::End;
    using pipes::Pipe;
    take_changed(p.from, before.from, after.from, &End::vessel, &End::height);
    take_changed(p.to, before.to, after.to, &End::vessel, &End::height);
    take_changed(p, before, after, &Pipe::length, &Pipe::diameter, &Pipe::roughness,
                 &Pipe::wall_friction, &Pipe::loss, &Pipe::opening, &Pipe::jet_diameter,
                 &Pipe::one_way, &Pipe::pump_head, &Pipe::pump_flow, &Pipe::pump_exponent,
                 &Pipe::pump_speed, &Pipe::pump_efficiency, &Pipe::pump_best_flow, &Pipe::flow);
}

// The moments of inertia of a shape are typed, and grow with its mass as those of the same
// shape from a heavier material do.
void follow_mass(Object& object, Real before)
{
    if (object.kind != ObjectKind::Shape3)
    {
        return;
    }
    const Real times = scenario::values_of(object, "mass")[0] / before;
    for (Real& moment : scenario::values_of(object, "Ix"))
    {
        moment *= times;
    }
}

// The network with one spring put in another's place.
springs::SpringNetwork with_spring(const springs::SpringNetwork& network, std::size_t index,
                                   const springs::Spring& spring)
{
    springs::SpringNetwork out;
    for (std::size_t i = 0; i < network.size(); ++i)
    {
        out.add(i == index ? spring : network.springs()[i]);
    }
    return out;
}

// A scenario without its objects or the length of its run: one step is all that the
// limits are asked about, since a run that somebody watches has no end.
Scenario settings_of(const Scenario& s)
{
    Scenario out = scenario::make_draft(s).settings;
    out.steps = 0;
    out.output_every = 0;
    return out;
}

// Puts a push into a world, or returns false and leaves it as it was.
template <class World>
bool push(World& world, std::size_t index, const Push& p)
{
    return !p.at && world.apply_impulse(index, p.impulse);
}
bool push(rigid::Rigid3DWorld& world, std::size_t index, const Push& p)
{
    return world.apply_impulse_at(index, p.impulse, p.at.value_or(world.bodies()[index].position));
}

bool push(cars::CarWorld& world, std::size_t index, const Push& p)
{
    return !p.at && world.apply_impulse(index, p.impulse.x);
}

bool push(pipes::PipeWorld&, std::size_t, const Push&)
{
    return false; // Worlds has turned it away
}

std::size_t extra_bytes(const pipes::PipeWorld& world)
{
    return 2 * (world.pipes().size() * (sizeof(pipes::Pipe) + sizeof(pipes::PipeTally)) +
                world.vessels().size() * (sizeof(pipes::VesselTally) + sizeof(Real)));
}
std::size_t extra_bytes(const cars::CarWorld& world)
{
    return 2 * world.tallies().size() * sizeof(cars::CarTally) +
           world.road_settings().stretches.size() * sizeof(cars::Stretch) +
           world.road().pieces().size() * sizeof(cars::RoadProfile::Piece);
}
std::size_t extra_bytes(const rigid::Rigid3DWorld& world)
{
    return 2 * world.warm_contacts().size() * sizeof(world.warm_contacts().front()) +
           world.settings().ground.size() * sizeof(collide::Plane3);
}
std::size_t extra_bytes(const springs::SpringWorld3D& world)
{
    return world.network().size() * sizeof(springs::Spring) +
           world.forces().size() * sizeof(math::Vec3);
}
template <class World>
std::size_t extra_bytes(const World&)
{
    return 0;
}
} // namespace

// --- The one world that is there ---

template <class F>
auto Worlds::with(F&& f)
{
    return nbody_       ? f(*nbody_)
           : particles_ ? f(*particles_)
           : rigid_     ? f(*rigid_)
           : springs_   ? f(*springs_)
           : cars_      ? f(*cars_)
           : pipes_     ? f(*pipes_)
                        : f(*charges_); // make() has built one of the seven
}

template <class F>
auto Worlds::with(F&& f) const
{
    return const_cast<Worlds*>(this)->with([&](const auto& world) { return f(world); });
}

std::optional<Worlds> Worlds::make(const Scene& scene)
{
    SceneDraft made = to_draft(scene);
    if (!made.problems.empty())
    {
        return std::nullopt;
    }
    made.draft.settings.steps = 0;
    made.draft.settings.output_every = 0;
    const std::optional<Scenario> s = scenario::check(made.draft, true).scenario;
    if (!s)
    {
        return std::nullopt;
    }
    Worlds out;
    out.science_ = scene.science.id;
    out.units_ = scene.units;
    out.started_ = settings_of(*s);
    for (const Object& body : made.draft.bodies)
    {
        out.kinds_.push_back(body.kind);
    }
    out.bodies_ = std::move(made.bodies);
    out.joins_ = std::move(made.springs);
    out.planes_ = std::move(made.planes);
    switch (s->type)
    {
    case ScenarioType::NBody3D:
        out.nbody_ = scenario::make_nbody3d_world(*s);
        break;
    case ScenarioType::Particles3D:
        out.particles_ = scenario::make_particle3d_world(*s);
        break;
    case ScenarioType::Rigid3D:
        out.rigid_ = scenario::make_rigid3d_world(*s);
        break;
    case ScenarioType::Springs3D:
        out.springs_ = scenario::make_spring3d_world(*s);
        break;
    case ScenarioType::Charges3D:
        out.charges_ = scenario::make_charge3d_world(*s);
        break;
    case ScenarioType::Cars:
        out.cars_ = scenario::make_car_world(*s);
        break;
    case ScenarioType::Pipes:
        out.pipes_ = scenario::make_pipe_world(*s);
        out.places_ = s->vessel_places;
        return out;
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
        return std::nullopt; // to_draft() has refused it
    }
    out.with([&]([[maybe_unused]] const auto& world) {
        if constexpr (!is_network<decltype(world)>)
        {
            out.rounding_ = scenario::Rounding(world);
        }
    });
    return out;
}

sim_core::StepResult Worlds::step()
{
    const sim_core::StepResult result = with([](auto& world) { return world.step(); });
    with([&]([[maybe_unused]] const auto& world) {
        if constexpr (requires { world.missed_pairs(); })
        {
            // The world names the pair by its places in the list, which hold for this
            // step only.
            const auto& missed = world.missed_pairs();
            if (missed.count > 0 && !first_missed_)
            {
                const auto at_place = [&](std::size_t place) {
                    return Missed{bodies_[place], label(bodies_[place])};
                };
                first_missed_ = std::pair{at_place(missed.first_a), at_place(missed.first_b)};
            }
        }
        if constexpr (!is_network<decltype(world)>)
        {
            if (result.ok())
            {
                rounding_.add_step(world);
            }
        }
    });
    return result;
}

std::uint64_t Worlds::tick_count() const
{
    return with([](const auto& world) { return world.tick_count(); });
}

Real Worlds::elapsed_time() const
{
    return with([](const auto& world) { return world.elapsed_time(); });
}

Real Worlds::dt() const { return started_.simulation.dt; }

// --- Who sits where ---

const std::vector<Id>& Worlds::ids(EntityKind kind) const
{
    return kind == EntityKind::Spring ? joins_ : kind == EntityKind::Plane ? planes_ : bodies_;
}

std::vector<Id>& Worlds::list(EntityKind kind) { return const_cast<std::vector<Id>&>(ids(kind)); }

std::optional<Entity> Worlds::seat(Id id) const
{
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        const std::vector<Id>& here = ids(kind);
        const auto at = std::find(here.begin(), here.end(), id);
        if (at != here.end())
        {
            return Entity{kind, static_cast<std::size_t>(at - here.begin())};
        }
    }
    return std::nullopt;
}

std::optional<ObjectKind> Worlds::body_kind(Id id) const
{
    const auto at = std::find(bodies_.begin(), bodies_.end(), id);
    return at == bodies_.end() ? std::nullopt
                               : std::optional{kinds_[static_cast<std::size_t>(
                                     at - bodies_.begin())]};
}

Id Worlds::at(const Entity& entity) const
{
    const std::vector<Id>& here = ids(entity.kind);
    return entity.index < here.size() ? here[entity.index] : no_id;
}

// --- Reading ---

Scenario Worlds::moment() const
{
    Scenario now = with([&](const auto& world) { return scenario::moment(started_, world); });
    now.vessel_places = places_;
    return now;
}

std::optional<Object> Worlds::object(Id id) const
{
    const std::optional<Entity> where = seat(id);
    if (!where)
    {
        return std::nullopt;
    }
    Scenario alone = started_;
    with([&](const auto& world) {
        switch (where->kind)
        {
        case EntityKind::Body:
            bodies_of(alone, world).push_back(bodies_in(world)[where->index]);
            if (pipes_)
            {
                alone.vessel_places.push_back(places_[where->index]);
            }
            break;
        case EntityKind::Spring:
            if (pipes_)
            {
                alone.pipe_list.push_back(pipes_->pipes()[where->index]);
            }
            else
            {
                alone.spring_network3d.add(springs_->network().springs()[where->index]);
            }
            break;
        case EntityKind::Plane:
            if (cars_)
            {
                alone.road_settings.stretches.push_back(
                    cars_->road_settings().stretches[where->index]);
            }
            else
            {
                alone.rigid3d_settings.ground.push_back(rigid_->settings().ground[where->index]);
            }
            break;
        }
    });
    Object out = scenario::objects(scenario::make_draft(alone), where->kind).front();
    give_back(out, where->index);
    return out;
}

// Turns an object as a file would have it into the one this scene has: a spring joins
// Ids, and a body is of the kind it was made as.
void Worlds::give_back(Object& object, std::size_t index) const
{
    if (scenario::entity_kind(object.kind) == EntityKind::Spring)
    {
        for (const char* const end : scenario::end_names(object.kind))
        {
            Real& value = scenario::values_of(object, end)[0];
            value = static_cast<Real>(
                value < Real{0} ? no_id : bodies_[static_cast<std::size_t>(value)]);
        }
    }
    if (object.kind == ObjectKind::Box3 && kinds_[index] == ObjectKind::Shape3)
    {
        object = scenario::shape_object(rigid_->bodies()[index]);
    }
    if (object.kind == ObjectKind::Sphere3 && kinds_[index] == ObjectKind::RigidBody3)
    {
        // The same values, with the three moments of inertia after the mass.
        object.kind = ObjectKind::RigidBody3;
        object.values.insert(object.values.begin() + 1, 3, rigid_->bodies()[index].inertia.x);
    }
}

std::vector<Thing> Worlds::things(const Names& names) const
{
    const scenario::Draft draft = scenario::make_draft(moment());
    std::vector<Thing> out;
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Plane, EntityKind::Spring})
    {
        const std::vector<Object>& here = scenario::objects(draft, kind);
        for (std::size_t i = 0; i < here.size(); ++i)
        {
            const auto name = names.find(ids(kind)[i]);
            out.push_back(
                {ids(kind)[i], name == names.end() ? std::string{} : name->second, here[i], {}});
            give_back(out.back().object, i);
        }
    }
    return out;
}

std::string Worlds::label(Id id, const Names& names) const
{
    if (const auto named = names.find(id); named != names.end())
    {
        return named->second;
    }
    if (id == science_)
    {
        return scene::label(Science{id, {}, started_});
    }
    const std::optional<Object> here = object(id);
    return here ? scene::label(Thing{id, {}, *here}) : "Object " + std::to_string(id);
}

std::vector<scenario::Quantity> Worlds::inspect(Id id, const Names& names) const
{
    const std::optional<Entity> where = seat(id);
    if (!where)
    {
        return {};
    }
    std::vector<scenario::Quantity> rows =
        with([&](const auto& world) { return scenario::inspect(world, *where); });
    if (where->kind == EntityKind::Spring)
    {
        // The row names the ends by their places in the list.
        const Ends ends = ends_of(where->index);
        const auto end_label = [&](std::size_t place) {
            return place == pipes::kOutside ? std::string{"the open air"}
                                            : label(bodies_[place], names);
        };
        for (scenario::Quantity& row : rows)
        {
            if (row.label == "Endpoints")
            {
                row.text = end_label(ends.first) + ", " + end_label(ends.second);
            }
        }
    }
    if (where->kind == EntityKind::Body && kinds_[where->index] == ObjectKind::Shape3)
    {
        for (scenario::Quantity& row : rows)
        {
            if (row.label == "Collision shape")
            {
                row.text = "One box around its balance point";
                row.note = "Whatever it looks like, it touches other things with this box.";
            }
        }
    }
    if (where->kind == EntityKind::Body && !pipes_)
    {
        rows.push_back(scenario::scalar(
            "Lost to rounding", scenario::dimension::length, rounding_.lost(where->index),
            "The most that rounding can have taken from its moves since it was put here. "
            "Positions are coarser the further out they are."));
    }
    return rows;
}

std::vector<Worlds::TooFarOut> Worlds::too_far_out() const
{
    std::vector<TooFarOut> out;
    for (const std::size_t i : rounding_.marked())
    {
        const scenario::Rounding::Mark& mark = *rounding_.mark(i);
        out.push_back({bodies_[i], mark.tick,
                       scenario::rounding_text(mark, rounding_.lost(i),
                                               cars_ ? "the start of its road" : "0, 0, 0",
                                               units_ == Units::SI ? "m" : "")});
    }
    std::stable_sort(out.begin(), out.end(), [](const TooFarOut& a, const TooFarOut& b)
                     { return a.tick < b.tick; });
    return out;
}

std::vector<scenario::Quantity> Worlds::readouts(const Names& names) const
{
    std::vector<scenario::Quantity> rows = with(
        [](const auto& world) { return scenario::quantities(scenario::readout(world)); });
    for (scenario::Quantity& row : rows)
    {
        if (row.label == "Speed of charge 0" && !bodies_.empty())
        {
            row.label = "Speed of " + label(bodies_.front(), names);
        }
        if (row.label == "Missed collisions" && first_missed_)
        {
            const auto name = [&](const Missed& missed) {
                const auto named = names.find(missed.id);
                return named == names.end() ? missed.label : named->second;
            };
            row.text = row.text.substr(0, row.text.find(" (")) + " (first: " +
                       name(first_missed_->first) + " and " + name(first_missed_->second) +
                       row.text.substr(row.text.rfind(" in step "));
        }
    }
    if (const std::vector<TooFarOut> far = too_far_out(); !far.empty())
    {
        rows.push_back(scenario::text(
            "Too far out", std::to_string(far.size()) + " (first: " +
                               label(far.front().id, names) + " in step " +
                               std::to_string(far.front().tick) + ')',
            "So far from the middle that small moves do not come out right. What is wrong "
            "with each is said on the object."));
    }
    return rows;
}

std::vector<Change> Worlds::removal(Id id) const
{
    std::vector<Change> out;
    const std::optional<Entity> where = seat(id);
    if (!where)
    {
        return out;
    }
    if (where->kind == EntityKind::Body)
    {
        for (std::size_t i = 0; i < joins_.size(); ++i)
        {
            const Ends ends = ends_of(i);
            if (ends.first == where->index || ends.second == where->index)
            {
                out.emplace_back(Remove{joins_[i]});
            }
        }
    }
    out.emplace_back(Remove{id});
    return out;
}

Worlds::Ends Worlds::ends_of(std::size_t join) const
{
    if (pipes_)
    {
        const pipes::Pipe& pipe = pipes_->pipes()[join];
        return {pipe.from.vessel, pipe.to.vessel};
    }
    const springs::Spring& spring = springs_->network().springs()[join];
    return {spring.a, spring.b};
}

std::vector<Change> Worlds::lifting(Id id, Real elevation) const
{
    std::vector<Change> out;
    const std::optional<Entity> where = seat(id);
    if (!pipes_ || !where || where->kind != EntityKind::Body)
    {
        return out;
    }
    out.emplace_back(Set{id, "elevation", {elevation}});
    const pipes::Vessel& vessel = pipes_->vessels()[where->index];
    const bool lake = vessel.kind == pipes::VesselKind::Lake;
    const Real rise = elevation - vessel.elevation;
    for (std::size_t i = 0; i < joins_.size(); ++i)
    {
        // Of a lake the mouth that is in it, and of the others an end that is in the air.
        const pipes::Pipe& pipe = pipes_->pipes()[i];
        const bool starts_here = pipe.from.vessel == where->index;
        if (!starts_here && pipe.to.vessel != where->index)
        {
            continue;
        }
        const pipes::End& moved = starts_here == lake ? pipe.from : pipe.to;
        if (lake || moved.vessel == pipes::kOutside)
        {
            out.emplace_back(Set{joins_[i], starts_here == lake ? "from_height" : "to_height",
                                 {moved.height + rise}});
        }
    }
    return out;
}

std::optional<Worlds::Stuck> Worlds::stuck() const
{
    const std::optional<std::size_t> junction =
        pipes_ ? pipes_->trapped_junction() : std::nullopt;
    return junction ? std::optional{Stuck{bodies_[*junction], "gets more water than can leave it"}}
                    : std::nullopt;
}

std::uint64_t Worlds::print() const
{
    std::uint64_t hash = 14695981039346656037U; // FNV-1a, eight bytes at a time
    const auto add = [&](std::uint64_t bits) {
        hash = (hash ^ bits) * 1099511628211U;
        hash ^= hash >> 32U; // so that the high bits reach the low ones
    };
    const auto add_all = [&](std::initializer_list<Real> values) {
        for (const Real value : values)
        {
            add(std::bit_cast<std::uint64_t>(value));
        }
    };
    add(tick_count());
    for (const Id id : bodies_)
    {
        add(id);
    }
    with([&](const auto& world) {
        for (const auto& body : bodies_in(world))
        {
            if constexpr (requires { body.level; })
            {
                add_all({body.level});
            }
            else if constexpr (requires { body.position.x; })
            {
                add_all({body.position.x, body.position.y, body.position.z, body.velocity.x,
                         body.velocity.y, body.velocity.z});
            }
            else
            {
                add_all({body.position, body.velocity}); // along a road
            }
            if constexpr (requires { body.orientation; })
            {
                add_all({body.orientation.w, body.orientation.v.x, body.orientation.v.y,
                         body.orientation.v.z, body.angular_velocity.x, body.angular_velocity.y,
                         body.angular_velocity.z});
            }
        }
        if constexpr (is_network<decltype(world)>)
        {
            for (const pipes::Pipe& pipe : world.pipes())
            {
                add_all({pipe.flow});
            }
        }
    });
    return hash;
}

std::size_t Worlds::bytes() const
{
    const std::size_t ids = (bodies_.size() + joins_.size() + planes_.size()) * sizeof(Id) +
                            kinds_.size() * sizeof(kinds_.front()) +
                            places_.size() * sizeof(math::Vec2) + rounding_.bytes();
    return sizeof(Worlds) + ids + with([](const auto& world) {
               // A world keeps the bodies of the step before as well, to go back to.
               const auto& bodies = bodies_in(world);
               return 2 * bodies.size() * sizeof(bodies.front()) + extra_bytes(world);
           });
}

// --- Changing ---

std::vector<Problem> Worlds::apply(const Change& change)
{
    return std::visit([&](const auto& c) { return make_change(c); }, change);
}

// The problems of a scenario as those of this scene. One about a place past the end of
// a list is about the object being added.
std::vector<Problem> Worlds::named(std::vector<scenario::Problem> found, Id added) const
{
    std::vector<Problem> out;
    for (scenario::Problem& p : found)
    {
        Problem problem{
            p.field.empty() ? no_id : science_, {}, std::move(p.field), std::move(p.reason)};
        if (p.entity)
        {
            const Id here = at(*p.entity);
            problem.id = here == no_id ? added : here;
            problem.who = label(problem.id);
        }
        out.push_back(std::move(problem));
    }
    return out;
}

// Why the world has refused to become `next`. Nothing when it has not.
std::vector<Problem> Worlds::refused(const Scenario& next, StepStatus status, Id added) const
{
    if (status == StepStatus::Ok)
    {
        return {};
    }
    std::vector<Problem> out = named(scenario::problems(next), added);
    return out.empty() ? refusal(no_id, {}, scenario::status_text(status)) : out;
}

// Turns the Ids at the ends of a spring into places in the list.
std::optional<Problem> Worlds::take_ends(Id spring, Object& object) const
{
    if (scenario::entity_kind(object.kind) != EntityKind::Spring)
    {
        return std::nullopt;
    }
    const bool is_pipe = object.kind == scenario::ObjectKind::Pipe;
    const auto ends = scenario::end_names(object.kind);
    const auto refuse = [&](const char* end, std::string reason) {
        return Problem{spring, scene::label({spring, {}, object}), end, std::move(reason)};
    };
    const std::span<const Real> a = scenario::values_of(std::as_const(object), ends[0]);
    const std::span<const Real> b = scenario::values_of(std::as_const(object), ends[1]);
    if (!a.empty() && !b.empty() && a[0] == b[0])
    {
        return refuse(ends[1], joined_to_itself(a[0]));
    }
    for (const char* const end : ends)
    {
        for (Real& value : scenario::values_of(object, end))
        {
            if (is_pipe && value == Real{no_id})
            {
                value = Real{-1}; // the open air
                continue;
            }
            const auto joined = std::find_if(bodies_.begin(), bodies_.end(), [&](Id id) {
                return static_cast<Real>(id) == value;
            });
            if (joined == bodies_.end())
            {
                return refuse(end, "joins an object that is not there");
            }
            value = static_cast<Real>(joined - bodies_.begin());
        }
    }
    return std::nullopt;
}

std::vector<Problem> Worlds::make_change(const Add& change)
{
    const Thing& thing = change.thing;
    const std::string who = scene::label(thing);
    if (thing.id == no_id || thing.id > max_id || thing.id == science_ ||
        has(thing.id))
    {
        return refusal(thing.id, who, "needs a number of its own");
    }
    if (std::string error = name_error(thing.name); !error.empty())
    {
        return refusal(thing.id, scene::label({thing.id, {}, thing.object}), std::move(error),
                       "name");
    }
    Object object = thing.object;
    if (std::optional<Problem> problem = take_ends(thing.id, object))
    {
        problem->who = who;
        return {std::move(*problem)};
    }

    const EntityKind kind = scenario::entity_kind(object.kind);
    Scenario read;
    std::vector<Problem> found =
        named(scenario::read_object(started_, object, Entity{kind, count(kind)}, read), thing.id);
    if (found.empty())
    {
        Scenario next = moment();
        found = with([&](auto& world) -> std::vector<Problem> {
            switch (kind)
            {
            case EntityKind::Body:
                bodies_of(next, world).push_back(bodies_of(read, world).front());
                break;
            case EntityKind::Spring:
                if (pipes_)
                {
                    next.pipe_list.push_back(read.pipe_list.front());
                }
                else
                {
                    next.spring_network3d.add(read.spring_network3d.springs().front());
                }
                break;
            case EntityKind::Plane:
                if (cars_)
                {
                    next.road_settings.stretches.push_back(read.road_settings.stretches.front());
                }
                else
                {
                    next.rigid3d_settings.ground.push_back(read.rigid3d_settings.ground.front());
                }
                break;
            }
            if (std::string over = scenario::limit_error(next); !over.empty())
            {
                return refusal(no_id, {}, std::move(over));
            }
            const StepStatus status =
                kind == EntityKind::Body     ? add_body(world, bodies_of(next, world).back())
                : kind == EntityKind::Spring ? add_join(world, next)
                                             : set_settings(world, next);
            return refused(next, status, thing.id);
        });
    }
    for (Problem& problem : found)
    {
        problem.who = problem.id == thing.id ? who : problem.who;
    }
    if (found.empty())
    {
        list(kind).push_back(thing.id);
        if (kind == EntityKind::Body)
        {
            kinds_.push_back(object.kind);
            if (pipes_)
            {
                places_.push_back(read.vessel_places.front());
            }
            with([&]([[maybe_unused]] const auto& world) {
                if constexpr (!is_network<decltype(world)>)
                {
                    rounding_.placed(world, bodies_.size() - 1);
                }
            });
        }
    }
    return found;
}

std::vector<Problem> Worlds::make_change(const Remove& change)
{
    const std::optional<Entity> where = seat(change.id);
    if (!where)
    {
        return refusal(change.id, label(change.id), "is not there");
    }
    if (removal(change.id).size() > 1)
    {
        return refusal(change.id, label(change.id), pipes_ ? "is still held by a pipe" : "is still held by a spring");
    }
    const std::vector<Problem> found = with([&](auto& world) -> std::vector<Problem> {
        if (where->kind == EntityKind::Body)
        {
            return refused(moment(), remove_body(world, where->index));
        }
        Scenario next = moment();
        if (where->kind == EntityKind::Spring)
        {
            if constexpr (is_network<decltype(world)>)
            {
                return refused(next, world.remove_pipe(where->index));
            }
            else
            {
                next.spring_network3d.remove(where->index);
                return refused(next, set_network(world, next.spring_network3d));
            }
        }
        const auto take_out = [&](auto& ground)
        { ground.erase(ground.begin() + static_cast<std::ptrdiff_t>(where->index)); };
        if (cars_)
        {
            take_out(next.road_settings.stretches);
        }
        else
        {
            take_out(next.rigid3d_settings.ground);
        }
        return refused(next, set_settings(world, next));
    });
    if (found.empty())
    {
        std::vector<Id>& here = list(where->kind);
        here.erase(here.begin() + static_cast<std::ptrdiff_t>(where->index));
        if (where->kind == EntityKind::Body)
        {
            kinds_.erase(kinds_.begin() + static_cast<std::ptrdiff_t>(where->index));
            if (pipes_)
            {
                places_.erase(places_.begin() + static_cast<std::ptrdiff_t>(where->index));
            }
            else
            {
                rounding_.removed(where->index);
            }
        }
    }
    return found;
}

std::vector<Problem> Worlds::make_change(const Set& change)
{
    const std::optional<Entity> where = seat(change.id);
    if (!where)
    {
        return refusal(change.id, label(change.id), "is not there");
    }

    // The object as its line would be, with the old value and with the new one.
    Object before = *object(change.id);
    Object after = before;
    std::span<Real> values = scenario::values_of(after, change.field);
    const std::span<Real> axis = scenario::values_of(after, "axisx");
    const std::span<Real> angle = scenario::values_of(after, "angle");
    if (!axis.empty() && change.field == "turn")
    {
        // The axis and the angle stand next to each other in the line.
        values = {axis.data(), axis.size() + angle.size()};
    }
    else if (!axis.empty() && (change.field == "axisx" || change.field == "angle"))
    {
        return refusal(change.id, label(change.id),
                       "is turned by its axis and its angle together, as \"turn\"", change.field);
    }
    if (values.empty() || values.size() != change.values.size())
    {
        return refusal(change.id, label(change.id),
                       values.empty() ? "has no field called " + change.field
                                      : "needs " + std::to_string(values.size()) +
                                            " values there, not " +
                                            std::to_string(change.values.size()),
                       change.field);
    }
    std::copy(change.values.begin(), change.values.end(), values.begin());
    if (change.field == "mass")
    {
        follow_mass(after, scenario::values_of(before, "mass")[0]);
    }

    Scenario old_reading;
    Scenario new_reading;
    std::vector<Problem> found;
    if (std::optional<Problem> problem = take_ends(change.id, after))
    {
        found.push_back(std::move(*problem));
    }
    if (found.empty() && !take_ends(change.id, before))
    {
        found = named(scenario::read_object(started_, before, *where, old_reading));
    }
    if (found.empty())
    {
        found = named(scenario::read_object(started_, after, *where, new_reading));
    }
    // Says it beside the field that was being set, also when the reason is about a value
    // that is worked out from it.
    const auto at_the_field = [&](std::vector<Problem> problems) {
        for (Problem& problem : problems)
        {
            if (problem.id == change.id && (change.field == "turn" ||
                                            (change.field == "mass" && problem.field == "Ix") ||
                                            scenario::values_of(after, problem.field).empty()))
            {
                problem.field = change.field;
            }
        }
        return problems;
    };
    if (!found.empty())
    {
        return at_the_field(std::move(found));
    }

    Scenario next = moment();
    return with([&](auto& world) -> std::vector<Problem> {
        switch (where->kind)
        {
        case EntityKind::Body:
            take(bodies_of(next, world)[where->index], bodies_of(old_reading, world).front(),
                 bodies_of(new_reading, world).front());
            break;
        case EntityKind::Spring:
        {
            if (pipes_)
            {
                take(next.pipe_list[where->index], old_reading.pipe_list.front(),
                     new_reading.pipe_list.front());
                break;
            }
            springs::Spring spring = next.spring_network3d.springs()[where->index];
            take(spring, old_reading.spring_network3d.springs().front(),
                 new_reading.spring_network3d.springs().front());
            next.spring_network3d = with_spring(next.spring_network3d, where->index, spring);
            break;
        }
        case EntityKind::Plane:
            if (cars_)
            {
                take(next.road_settings.stretches[where->index],
                     old_reading.road_settings.stretches.front(),
                     new_reading.road_settings.stretches.front());
            }
            else
            {
                take(next.rigid3d_settings.ground[where->index],
                     old_reading.rigid3d_settings.ground.front(),
                     new_reading.rigid3d_settings.ground.front());
            }
            break;
        }
        // A point that becomes a ball costs more to step.
        if (std::string over = scenario::limit_error(next); !over.empty())
        {
            return refusal(change.id, label(change.id), std::move(over), change.field);
        }
        const StepStatus status =
            where->kind == EntityKind::Body
                ? replace_body(world, where->index, bodies_of(next, world)[where->index])
            : where->kind == EntityKind::Spring ? replace_join(world, where->index, next)
                                                : set_settings(world, next);
        if (status == StepStatus::Ok && where->kind == EntityKind::Body)
        {
            if constexpr (is_network<decltype(world)>)
            {
                if (change.field == "px")
                {
                    places_[where->index] = new_reading.vessel_places.front();
                }
            }
            else if (change.field == "px" || change.field == "position")
            {
                rounding_.placed(world, where->index);
            }
            else if (change.field == "vx" || change.field == "velocity")
            {
                rounding_.pushed(where->index, tick_count());
            }
        }
        return at_the_field(refused(next, status));
    });
}

std::vector<Problem> Worlds::make_change(const SetName& change)
{
    if (!has(change.id) && change.id != science_)
    {
        return refusal(change.id, label(change.id), "is not there");
    }
    std::string error = name_error(change.name);
    return error.empty() ? std::vector<Problem>{}
                         : refusal(change.id, label(change.id), std::move(error), "name");
}

std::vector<Problem> Worlds::make_change(const SetSetting& change)
{
    if (change.science != science_)
    {
        return refusal(change.science, label(change.science), "is not a science of this scene");
    }
    for (const char* const fixed : {"dt", "seed", "steps", "output_every"})
    {
        if (change.name == fixed)
        {
            return refusal(science_, {}, "cannot be changed while the scene runs", change.name);
        }
    }
    const Scenario now = moment();
    std::vector<scenario::Setting> wanted = scenario::settings(now);
    const auto row = std::find_if(wanted.begin(), wanted.end(), [&](const scenario::Setting& r)
                                  { return r.name == change.name; });
    if (row == wanted.end())
    {
        return refusal(science_, {}, "there is no setting called " + change.name, change.name);
    }
    if (row->values.size() != change.values.size())
    {
        return refusal(science_, {},
                       row->label + " needs " + std::to_string(row->values.size()) +
                           " values, not " + std::to_string(change.values.size()),
                       change.name);
    }
    for (std::size_t i = 0; i < change.values.size(); ++i)
    {
        row->values[i].text = scenario::format_exact(change.values[i]);
    }
    const scenario::SettingsResult result = scenario::with_settings(now, wanted);
    if (!result.errors.empty())
    {
        return refusal(science_, {}, row->label + " must be " + row->rule, change.name);
    }
    if (!result.error.empty())
    {
        return refusal(science_, {}, result.error, change.name);
    }
    return with([&](auto& world) {
        return refused(result.scenario, set_settings(world, result.scenario));
    });
}

std::vector<Problem> Worlds::make_change(const Push& change)
{
    const std::optional<Entity> where = seat(change.id);
    if (!where || where->kind != EntityKind::Body)
    {
        return refusal(change.id, label(change.id), where ? "cannot be pushed" : "is not there");
    }
    if (pipes_)
    {
        return refusal(change.id, label(change.id),
                       "cannot be pushed. Water can be poured into a tank");
    }
    if (change.at && !rigid_)
    {
        return refusal(change.id, label(change.id),
                       "is a point, so it can only be pushed at its center");
    }
    if (cars_ && (change.impulse.y != Real{0} || change.impulse.z != Real{0}))
    {
        return refusal(change.id, label(change.id),
                       "can only be pushed along its road, which is the x of a push");
    }
    if (!with([&](auto& world) { return push(world, where->index, change); }))
    {
        return refusal(change.id, label(change.id),
                       "cannot take that push: its speed would not be a usable number");
    }
    rounding_.pushed(where->index, tick_count());
    return {};
}

std::vector<Problem> Worlds::make_change(const Pour& change)
{
    const std::optional<Entity> where = seat(change.id);
    if (!where)
    {
        return refusal(change.id, label(change.id), "is not there");
    }
    if (!pipes_ || where->kind != EntityKind::Body ||
        pipes_->vessels()[where->index].kind != pipes::VesselKind::Tank)
    {
        return refusal(change.id, label(change.id), "is not a tank, so nothing is poured into it");
    }
    if (pipes_->pour(where->index, change.volume) != StepStatus::Ok)
    {
        return refusal(change.id, label(change.id),
                       change.volume < Real{0} ? "does not hold that much water"
                                               : "cannot take that much water");
    }
    return {};
}

// Nothing moves. The world has no recipes, so it judges what it is handed and no more.
std::vector<Problem> Worlds::make_change(const Build& change) const
{
    const std::string who = "Recipe " + std::to_string(change.recipe);
    if (change.recipe == no_id || change.recipe > max_id || change.recipe == science_ ||
        has(change.recipe))
    {
        return refusal(change.recipe, who, "is built without a number of its own");
    }
    std::string error = text_error(change.text);
    return error.empty() ? std::vector<Problem>{}
                         : refusal(change.recipe, who, std::move(error), "text");
}
} // namespace malloy::scene
