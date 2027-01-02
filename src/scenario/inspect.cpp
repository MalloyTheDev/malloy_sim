#include <malloy/scenario/inspect.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

namespace malloy::scenario
{
namespace
{
// The rows every moving object has. A template over the domains' own body
// types, which share these member names and nothing else (ADR 0006).
template <typename Body>
std::vector<Quantity> motion(const Body& body)
{
    return {vector("Position (world)", dimension::length, body.position),
            vector("Velocity (world)", dimension::velocity, body.velocity),
            scalar("Speed", dimension::velocity, math::length(body.velocity)),
            scalar("Mass", dimension::mass, body.mass)};
}

constexpr const char* marker_note =
    "A point has no size. The marker in the view is drawn at a fixed size on screen.";

const char* sign_word(math::Real charge)
{
    return charge > 0 ? "positive" : (charge < 0 ? "negative" : "neutral");
}

// The collider rule the world and the render model use: a box when all three
// half-widths are positive, else a sphere when the radius is.
enum class Shape
{
    None,
    Sphere,
    Box,
};

Shape shape_of(const rigid::RigidBody3D& b)
{
    if (b.half_extents.x > 0 && b.half_extents.y > 0 && b.half_extents.z > 0)
    {
        return Shape::Box;
    }
    return b.radius > 0 ? Shape::Sphere : Shape::None;
}

// --- Water ---

constexpr const char* gauge_note = "Above that of the air.";
constexpr const char* no_step = "Not known: no step can be taken from here";

// A pressure, or why there is none to show.
Quantity pressure_row(const char* label, math::Real value, const pipes::VesselReading* at)
{
    if (at != nullptr && at->unknown)
    {
        return text(label, "None is set here: no open way leads to a tank, a lake or the air");
    }
    if (at != nullptr && at->jolted)
    {
        return text(label, "Not known in this step",
                    "Something was just turned, joined on or ran dry. The pressure of that one "
                    "step depends on the timestep and means nothing.");
    }
    return scalar(label, dimension::pressure, value, gauge_note);
}

constexpr const char* main_note =
    "Of the water that stands over its highest mouth, more than the air outside gives. This lake "
    "stands for the main of a town.";
math::Real main_pressure(const pipes::PipeWorld& world, std::size_t lake)
{
    return pipes::pressure_at_depth(world.pipe_settings(),
                                    pipes::mouth_depth(world.vessels(), world.pipes(), lake));
}

std::vector<Quantity> inspect_vessel(const pipes::PipeWorld& world, std::size_t index,
                                     const std::optional<pipes::Reading>& reading)
{
    using pipes::VesselKind;
    const pipes::Vessel& vessel = world.vessels()[index];
    const pipes::VesselTally& tally = world.vessel_tallies()[index];
    const pipes::PipeSettings& settings = world.pipe_settings();
    const pipes::VesselReading* const now = reading ? &reading->vessels[index] : nullptr;
    std::vector<Quantity> rows;
    const auto put = [&](const char* label, const Dimension& dimension, math::Real value,
                         const char* note = "") {
        rows.push_back(scalar(label, dimension, value, note));
    };
    if (vessel.kind == VesselKind::Lake)
    {
        put("Height of the surface", dimension::length, vessel.elevation);
        if (pipes::is_main(world.vessels(), world.pipes(), index))
        {
            put("Pressure it gives", dimension::pressure, main_pressure(world, index), main_note);
        }
        put("Water it gave", dimension::volume, -tally.lake_volume,
            "Below 0 when it got more than it gave.");
        return rows;
    }
    if (vessel.kind == VesselKind::Tank)
    {
        put("Water depth", dimension::length, vessel.level);
        put("Water in it", dimension::volume, vessel.area * vessel.level);
        put("Height of the surface", dimension::length, vessel.surface());
        put("Pressure at the floor", dimension::pressure,
            pipes::pressure_at_depth(settings, vessel.level), gauge_note);
        if (const auto push = pipes::wall_push(settings, 0, vessel.level, 1))
        {
            put("Push on a wall", dimension::force, push->force, "On a piece of it 1 wide.");
            put("Height of that push", dimension::length, vessel.level - push->along,
                "Above the floor, where all of it together acts.");
        }
        if (now != nullptr)
        {
            put("Running over", dimension::volume_flow, now->spill);
        }
        put("Water that ran over", dimension::volume, tally.spilled_volume);
    }
    else
    {
        put("Height", dimension::length, vessel.elevation);
        rows.push_back(now == nullptr ? text("Pressure", no_step)
                                      : pressure_row("Pressure", now->pressure, now));
    }
    if (now != nullptr)
    {
        put("Filled from outside", dimension::volume_flow, now->inflow, "Below 0 it is taken out.");
    }
    else
    {
        rows.push_back(text("Filled from outside", no_step));
    }
    // What is taken out of a junction dies away with the pressure, so it is never met in full.
    if (now != nullptr && vessel.inflow < 0 && now->inflow > math::Real{0.99} * vessel.inflow)
    {
        rows.push_back(text("Shortage", "There is not enough water for all that is taken here"));
    }
    return rows;
}

std::vector<Quantity> inspect_pipe(const pipes::PipeWorld& world, std::size_t index,
                                   const std::optional<pipes::Reading>& reading)
{
    const pipes::Pipe& pipe = world.pipes()[index];
    const pipes::PipeTally& tally = world.pipe_tallies()[index];
    const pipes::PipeSettings& settings = world.pipe_settings();
    std::vector<Quantity> rows;
    const auto put = [&](const char* label, const Dimension& dimension, math::Real value,
                         const char* note = "") {
        rows.push_back(scalar(label, dimension, value, note));
    };
    const auto end_name = [](const pipes::End& end) {
        return end.vessel == pipes::kOutside ? std::string{"the open air"}
                                             : "Vessel " + std::to_string(end.vessel);
    };
    rows.push_back(text("Endpoints", end_name(pipe.from) + ", " + end_name(pipe.to)));
    const math::Real flow = reading ? reading->pipes[index].flow : pipe.flow;
    put("Flow", dimension::volume_flow, flow, "From the start to the end, and below 0 the other "
                                              "way.");
    put("Speed", dimension::velocity, std::abs(pipes::flow_speed(pipe, flow)));
    if (reading)
    {
        const pipes::PipeReading& now = reading->pipes[index];
        const auto at = [&](const pipes::End& end) {
            return end.vessel == pipes::kOutside ? nullptr : &reading->vessels[end.vessel];
        };
        rows.push_back(pressure_row("Pressure where it starts", now.pressure_from, at(pipe.from)));
        rows.push_back(pressure_row("Pressure where it ends", now.pressure_to, at(pipe.to)));
        put("Reynolds number", dimension::none, now.reynolds,
            "Up to 2000 it runs smoothly, from 4000 on it whirls, and between them nobody can "
            "say.");
        put("Friction factor", dimension::none, now.friction, "Darcy's.");
        put("Lost to the wall", dimension::length, now.wall_loss,
            "As a height of water, like the next one.");
        put("Lost to bends and valve", dimension::length, now.fitting_loss,
            "And on the way out.");
        if (now.boils)
        {
            rows.push_back(text("Warning", "Real water would tear here. Do not trust the numbers "
                                           "of this pipe"));
        }
        else if (now.starved)
        {
            rows.push_back(text("Warning", "Not enough water reaches this pipe"));
        }
        if (pipe.has_pump())
        {
            put("Lift of the pump", dimension::length, now.pump_lift);
            put("Power into the water", dimension::power,
                settings.density * settings.gravity * now.pump_lift * flow);
        }
    }
    else
    {
        rows.push_back(text("Pressure where it starts", no_step));
        rows.push_back(text("Pressure where it ends", no_step));
    }
    if (pipe.has_pump())
    {
        put("Power the pump takes", dimension::power,
            pipes::pump_power(settings, pipe, std::max(flow, math::Real{0})),
            "At its shaft. It takes some against a shut valve too.");
    }
    if (pipe.to.vessel == pipes::kOutside)
    {
        const math::Real jet = pipes::jet_speed(pipe, std::max(flow, math::Real{0}));
        put("Speed of the jet", dimension::velocity, jet);
        put("Push of the jet", dimension::force,
            pipes::jet_force(settings, std::max(flow, math::Real{0}), jet),
            "On a flat wall that it hits square on.");
    }
    put("Bang if shut at once", dimension::pressure,
        pipes::hammer_pressure(settings, pipes::flow_speed(pipe, std::abs(flow))),
        "How much more pressure a stiff pipe full of water would feel. This model has no such "
        "waves, so it is not in any other number here.");
    put("Water moved", dimension::volume, tally.volume,
        "From the start to the end, less what came back.");
    if (pipe.has_pump())
    {
        put("Pump work", dimension::energy, tally.pump_work, "Given to the water.");
        put("Shaft work", dimension::energy, tally.pump_input, "Taken for it.");
    }
    put("Friction heat", dimension::energy, tally.wall_heat + tally.fitting_heat);
    put("Lost by the step", dimension::energy, tally.step_loss,
        "What the size of the timestep has cost. A shorter one loses less.");
    return rows;
}
} // namespace

std::size_t count(const Scenario& s, EntityKind kind)
{
    const bool body = kind == EntityKind::Body;
    switch (s.type)
    {
    case ScenarioType::NBody3D:
        return body ? s.bodies3d.size() : 0;
    case ScenarioType::Particles3D:
        return body ? s.particle_list3d.size() : 0;
    case ScenarioType::Charges3D:
        return body ? s.charge_list3d.size() : 0;
    case ScenarioType::Rigid3D:
        return body                        ? s.rigid_bodies3d.size()
               : kind == EntityKind::Plane ? s.rigid3d_settings.ground.size()
                                           : 0;
    case ScenarioType::Springs3D:
        return body                         ? s.spring_bodies3d.size()
               : kind == EntityKind::Spring ? s.spring_network3d.size()
                                            : 0;
    case ScenarioType::Cars:
        return body                        ? s.car_list.size()
               : kind == EntityKind::Plane ? s.road_settings.stretches.size()
                                           : 0;
    case ScenarioType::Pipes:
        return body                         ? s.vessels.size()
               : kind == EntityKind::Spring ? s.pipe_list.size()
                                            : 0;
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
        return 0;
    }
    return 0;
}

const char* body_noun(ScenarioType type)
{
    switch (domain_of(type))
    {
    case Domain::Gravity:
    case Domain::Rigid:
        return "Body";
    case Domain::Particles:
        return "Particle";
    case Domain::Springs:
        return "Node";
    case Domain::Charges:
        return "Charge";
    case Domain::Cars:
        return "Car";
    case Domain::Pipes:
        return "Vessel";
    }
    return "Body";
}

const char* plural(ScenarioType type, EntityKind kind)
{
    if (kind != EntityKind::Body)
    {
        const Domain domain = domain_of(type);
        return kind == EntityKind::Spring ? (domain == Domain::Pipes ? "Pipes" : "Springs")
               : domain == Domain::Cars   ? "Road"
                                          : "Ground planes";
    }
    switch (domain_of(type))
    {
    case Domain::Gravity:
    case Domain::Rigid:
        return "Bodies";
    case Domain::Particles:
        return "Particles";
    case Domain::Springs:
        return "Nodes";
    case Domain::Charges:
        return "Charges";
    case Domain::Cars:
        return "Cars";
    case Domain::Pipes:
        return "Tanks and junctions";
    }
    return "Bodies";
}

std::string name(ScenarioType type, const Entity& entity)
{
    const char* still = domain_of(type) == Domain::Cars ? "Stretch" : "Plane";
    const char* joins = domain_of(type) == Domain::Pipes ? "Pipe" : "Spring";
    const char* noun = entity.kind == EntityKind::Spring  ? joins
                       : entity.kind == EntityKind::Plane ? still
                                                          : body_noun(type);
    return std::string{noun} + ' ' + std::to_string(entity.index);
}

std::string summary(const Scenario& s, const Entity& entity)
{
    if (entity.index >= count(s, entity.kind))
    {
        return {};
    }
    const std::size_t i = entity.index;
    if (s.type == ScenarioType::Pipes)
    {
        const auto end_name = [](const pipes::End& end) {
            return end.vessel == pipes::kOutside ? std::string{"air"} : std::to_string(end.vessel);
        };
        if (entity.kind == EntityKind::Spring)
        {
            return end_name(s.pipe_list[i].from) + " to " + end_name(s.pipe_list[i].to);
        }
        const pipes::VesselKind kind = s.vessels[i].kind;
        return kind == pipes::VesselKind::Tank       ? "Tank"
               : kind == pipes::VesselKind::Junction ? "Junction"
                                                     : "Lake";
    }
    if (entity.kind == EntityKind::Spring)
    {
        const springs::Spring& spring = s.spring_network3d.springs()[i];
        return std::to_string(spring.a) + " to " + std::to_string(spring.b);
    }
    if (entity.kind == EntityKind::Body && s.type == ScenarioType::Charges3D)
    {
        return sign_word(s.charge_list3d[i].charge);
    }
    if (entity.kind == EntityKind::Plane && s.type == ScenarioType::Cars)
    {
        const cars::Stretch& stretch = s.road_settings.stretches[i];
        return format_number(100 * stretch.grade, 3) + " %";
    }
    if (entity.kind == EntityKind::Body && s.type == ScenarioType::Rigid3D)
    {
        switch (shape_of(s.rigid_bodies3d[i]))
        {
        case Shape::Box:
            return "Box";
        case Shape::Sphere:
            return "Sphere";
        case Shape::None:
            return "No collider";
        }
    }
    return {};
}

std::vector<Quantity> inspect(const nbody::NBody3DWorld& world, const Entity& entity)
{
    if (entity.kind != EntityKind::Body || entity.index >= world.bodies().size())
    {
        return {};
    }
    std::vector<Quantity> rows = motion(world.bodies()[entity.index]);
    rows.push_back(text("Size", "None (point mass)", marker_note));
    return rows;
}

std::vector<Quantity> inspect(const particles::ParticleWorld3D& world, const Entity& entity)
{
    if (entity.kind != EntityKind::Body || entity.index >= world.particles().size())
    {
        return {};
    }
    const particles::Particle3D& p = world.particles()[entity.index];
    std::vector<Quantity> rows = motion(p);
    rows.push_back(p.radius == math::Real{0}
                       ? text("Radius", "0 (point particle)", marker_note)
                       : scalar("Radius", dimension::length, p.radius));
    return rows;
}

std::vector<Quantity> inspect(const charges::Charge3DWorld& world, const Entity& entity)
{
    if (entity.kind != EntityKind::Body || entity.index >= world.particles().size())
    {
        return {};
    }
    const charges::ChargedParticle3D& p = world.particles()[entity.index];
    std::vector<Quantity> rows = motion(p);
    rows.push_back(scalar("Charge", dimension::charge, p.charge));
    rows.push_back(text("Sign of charge", sign_word(p.charge)));
    rows.push_back(text("Size", "None (point charge)", marker_note));
    return rows;
}

std::vector<Quantity> inspect(const springs::SpringWorld3D& world, const Entity& entity)
{
    const std::vector<springs::SpringBody3D>& bodies = world.bodies();
    if (entity.kind == EntityKind::Body && entity.index < bodies.size())
    {
        std::vector<Quantity> rows = motion(bodies[entity.index]);
        rows.push_back(text("Size", "None (point mass)", marker_note));
        return rows;
    }
    const std::vector<springs::Spring>& list = world.network().springs();
    if (entity.kind != EntityKind::Spring || entity.index >= list.size())
    {
        return {};
    }
    const springs::Spring& s = list[entity.index];
    std::vector<Quantity> rows{
        text("Endpoints", "Node " + std::to_string(s.a) + ", Node " + std::to_string(s.b)),
        scalar("Rest length", dimension::length, s.rest_length)};
    if (s.a < bodies.size() && s.b < bodies.size())
    {
        const math::Real length = math::distance(bodies[s.a].position, bodies[s.b].position);
        rows.push_back(scalar("Current length", dimension::length, length));
        rows.push_back(scalar("Extension", dimension::length, length - s.rest_length,
                              "Current length less rest length: positive when stretched."));
    }
    rows.push_back(scalar("Stiffness", dimension::stiffness, s.stiffness));
    rows.push_back(scalar("Damping", dimension::damping, s.damping));
    return rows;
}

std::vector<Quantity> inspect(const rigid::Rigid3DWorld& world, const Entity& entity)
{
    const std::vector<collide::Plane3>& ground = world.settings().ground;
    if (entity.kind == EntityKind::Plane && entity.index < ground.size())
    {
        const collide::Plane3& plane = ground[entity.index];
        return {vector("Normal (world)", dimension::none, plane.normal,
                       "Points out of the solid, into free space."),
                scalar("Plane offset", dimension::length, plane.offset,
                       "The plane is every point p with dot(normal, p) = offset.")};
    }
    if (entity.kind != EntityKind::Body || entity.index >= world.bodies().size())
    {
        return {};
    }
    const rigid::RigidBody3D& b = world.bodies()[entity.index];
    std::vector<Quantity> rows = motion(b);
    rows.push_back(quaternion("Orientation quaternion", b.orientation,
                              "q and -q are the same rotation."));
    rows.push_back(vector("Angular velocity (body frame)", dimension::angular_velocity,
                          b.angular_velocity));
    rows.push_back(vector("Principal moments of inertia (body frame)", dimension::inertia,
                          b.inertia, "About the center of mass."));
    rows.push_back(vector("Spin angular momentum (world)", dimension::angular_momentum,
                          rigid::spin_angular_momentum(b), "About the center of mass."));
    rows.push_back(
        scalar("Rotational kinetic energy", dimension::energy, rigid::rotational_energy(b)));
    switch (shape_of(b))
    {
    case Shape::Box:
        rows.push_back(text("Collision shape", "Box"));
        rows.push_back(
            vector("Half-extents (body frame)", dimension::length, b.half_extents));
        break;
    case Shape::Sphere:
        rows.push_back(text("Collision shape", "Sphere"));
        rows.push_back(scalar("Radius", dimension::length, b.radius));
        break;
    case Shape::None:
        rows.push_back(
            text("Collision shape", "None. Drawn as a box with the same inertia."));
        break;
    }
    return rows;
}

std::vector<Quantity> inspect(const cars::CarWorld& world, const Entity& entity)
{
    const std::vector<cars::Stretch>& stretches = world.road_settings().stretches;
    if (entity.kind == EntityKind::Plane && entity.index < stretches.size())
    {
        // The level road before the start is the first piece of the profile.
        const cars::RoadProfile::Piece& piece = world.road().pieces()[entity.index + 1];
        const cars::Stretch& stretch = stretches[entity.index];
        return {scalar("Length", dimension::length, stretch.length, "Along the road."),
                scalar("Grade", dimension::none, stretch.grade,
                       "Rise over run: 0.06 is a climb of 6 %."),
                scalar("Start", dimension::length, piece.start, "Along the road."),
                scalar("Height at the start", dimension::length, piece.height)};
    }
    if (entity.kind != EntityKind::Body || entity.index >= world.cars().size())
    {
        return {};
    }
    const cars::Car& car = world.cars()[entity.index];
    const cars::CarTally& tally = world.tallies()[entity.index];
    const math::Real gravity = world.road_settings().gravity;
    const math::Real grade = world.road().grade(car.position);
    std::vector<Quantity> rows{
        scalar("Position", dimension::length, car.position, "Along the road, from its start."),
        scalar("Velocity", dimension::velocity, car.velocity,
               "Along the road. Below 0 it rolls back."),
        scalar("Speed", dimension::velocity, std::abs(car.velocity)),
        scalar("Mass", dimension::mass, car.mass),
        scalar("Height", dimension::length, world.road().height(car.position)),
        scalar("Grade", dimension::none, grade, "Rise over run: 0.06 is a climb of 6 %."),
        scalar("Kinetic energy", dimension::energy, cars::kinetic_energy(car),
               "The turning parts are in it.")};
    if (const std::optional<cars::CarForces> f = world.forces(entity.index))
    {
        const auto force = [&](const char* label, math::Real value, const char* note)
        { rows.push_back(scalar(label, dimension::force, value, note)); };
        force("Drive force", f->drive, "Forwards is above 0, as for every force here.");
        force("Hill force", f->hill, "What the slope pulls with.");
        force("Road load", f->road(), "Air, tires and bearings together.");
        force("Brake force", f->brake, "");
        force("Net force", f->net(), "The sum of the four.");
    }
    const std::optional<math::Real> stops =
        cars::stopping_distance(car, car.velocity, grade, gravity); // none when it rolls back
    rows.push_back(stops ? scalar("Stopping distance", dimension::length, *stops,
                                  "From this speed on this slope, once the brakes are fully on.")
                         : text("Stopping distance",
                                car.velocity < 0 ? "Not worked out for a car that rolls back"
                                                 : "It does not stop on this slope"));
    rows.push_back(scalar("Distance driven", dimension::length, tally.distance, "Either way."));
    rows.push_back(scalar("Drive work", dimension::energy, tally.drive_work));
    rows.push_back(scalar("Road heat", dimension::energy, tally.road_heat));
    rows.push_back(scalar("Brake heat", dimension::energy, tally.brake_heat));
    return rows;
}

std::vector<Quantity> inspect(const pipes::PipeWorld& world, const Entity& entity)
{
    const bool vessel = entity.kind == EntityKind::Body && entity.index < world.vessels().size();
    const bool pipe = entity.kind == EntityKind::Spring && entity.index < world.pipes().size();
    if (!vessel && !pipe)
    {
        return {};
    }
    const std::optional<pipes::Reading> reading = world.reading();
    return vessel ? inspect_vessel(world, entity.index, reading)
                  : inspect_pipe(world, entity.index, reading);
}

std::vector<Quantity> main_numbers(const pipes::PipeWorld& world)
{
    const std::optional<pipes::Reading> reading = world.reading();
    std::vector<Quantity> rows;
    for (std::size_t i = 0; i < world.vessels().size(); ++i)
    {
        const pipes::Vessel& vessel = world.vessels()[i];
        switch (vessel.kind)
        {
        case pipes::VesselKind::Tank:
            rows.push_back(scalar("Water depth", dimension::length, vessel.level));
            break;
        case pipes::VesselKind::Junction:
            rows.push_back(reading ? pressure_row("Pressure", reading->vessels[i].pressure,
                                                  &reading->vessels[i])
                                   : text("Pressure", no_step));
            break;
        case pipes::VesselKind::Lake:
            rows.push_back(pipes::is_main(world.vessels(), world.pipes(), i)
                               ? scalar("Pressure it gives", dimension::pressure,
                                        main_pressure(world, i), main_note)
                               : text("Lake", ""));
            break;
        }
    }
    for (std::size_t i = 0; i < world.pipes().size(); ++i)
    {
        rows.push_back(scalar("Flow", dimension::volume_flow,
                              reading ? reading->pipes[i].flow : world.pipes()[i].flow));
    }
    return rows;
}
} // namespace malloy::scenario
