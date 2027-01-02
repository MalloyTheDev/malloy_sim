#include <malloy/scenario/inspect.hpp>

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
    }
    return "Body";
}

const char* plural(ScenarioType type, EntityKind kind)
{
    if (kind != EntityKind::Body)
    {
        return kind == EntityKind::Spring        ? "Springs"
               : domain_of(type) == Domain::Cars ? "Road"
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
    }
    return "Bodies";
}

std::string name(ScenarioType type, const Entity& entity)
{
    const char* still = domain_of(type) == Domain::Cars ? "Stretch" : "Plane";
    const char* noun = entity.kind == EntityKind::Spring  ? "Spring"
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
} // namespace malloy::scenario
