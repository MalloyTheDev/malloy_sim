#include <malloy/scenario/problems.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <optional>
#include <string>
#include <tuple>
#include <utility>

#include <malloy/collide/collide.hpp>
#include <malloy/collide/contact3d.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/run.hpp>

namespace malloy::scenario
{
namespace
{
using math::Real;

constexpr std::size_t max_listed = 100;

// The problems found so far, and which object is being asked about.
class Findings
{
public:
    bool full() const { return list_.size() >= max_listed; }
    void about(std::optional<Entity> entity) { entity_ = entity; }

    // `field` is the name of the value at fault, or empty when it is several.
    void add(const char* field, std::string reason)
    {
        if (!full())
        {
            list_.push_back(Problem{entity_, std::move(reason), field});
        }
    }

    // Adds the reason when `probe`, a valid object but for the one value in
    // question, is not valid. Returns whether the value was refused.
    template <typename Probe>
    bool refuse(const Probe& probe, const char* field, const char* reason)
    {
        const bool refused = !probe.is_valid();
        if (refused)
        {
            add(field, reason);
        }
        return refused;
    }

    std::vector<Problem> take() { return std::move(list_); }

private:
    std::vector<Problem> list_;
    std::optional<Entity> entity_;
};

// An object that is valid whatever a default one is, to put one value into.
template <typename Body>
Body valid()
{
    return Body{};
}

template <typename Body, typename Value>
Body with(Body body, Value Body::*member, const Value& value)
{
    body.*member = value;
    return body;
}

// --- Bodies: what is wrong with one value of `b` ---

// The values every moving object has. True when any of them is refused.
template <typename Body>
bool motion(Findings& found, const Body& b)
{
    const Body ok = valid<Body>();
    bool bad = found.refuse(with(ok, &Body::mass, b.mass), "mass", "mass must be above 0");
    bad |= found.refuse(with(ok, &Body::position, b.position), "px", "position is too far out");
    bad |= found.refuse(with(ok, &Body::velocity, b.velocity), "vx", "velocity is too large");
    return bad;
}

void explain(Findings& found, const nbody::Body2D& b) { motion(found, b); }
void explain(Findings& found, const nbody::Body3D& b) { motion(found, b); }
void explain(Findings& found, const springs::SpringBody2D& b) { motion(found, b); }
void explain(Findings& found, const springs::SpringBody3D& b) { motion(found, b); }

template <typename Particle>
void explain_particle(Findings& found, const Particle& p)
{
    motion(found, p);
    found.refuse(with(valid<Particle>(), &Particle::radius, p.radius), "radius",
                 "radius must be 0 or more");
}
void explain(Findings& found, const particles::Particle2D& p) { explain_particle(found, p); }
void explain(Findings& found, const particles::Particle3D& p) { explain_particle(found, p); }

template <typename Particle>
void explain_charge(Findings& found, const Particle& p)
{
    motion(found, p);
    found.refuse(with(valid<Particle>(), &Particle::charge, p.charge), "q",
                 "charge must be a finite number");
}
void explain(Findings& found, const charges::ChargedParticle2D& p) { explain_charge(found, p); }
void explain(Findings& found, const charges::ChargedParticle3D& p) { explain_charge(found, p); }

constexpr const char* size_reason = "half-widths must be above 0";
constexpr const char* finite_size_reason = "half-widths must be finite numbers";
// A box so small, or so large, that its computed moment of inertia is 0 or infinite.
constexpr const char* inertia_range_reason =
    "size and mass are out of the range a number can hold";

void explain(Findings& found, const rigid::RigidBody2D& b)
{
    using Body = rigid::RigidBody2D;
    const Body ok = valid<Body>();
    // A box's moment of inertia is computed, so a box without a size, or without
    // a mass, has none. The size or the mass is what to mend. A box that is flat in
    // one direction has one, and the world accepts it.
    const math::Vec2& h = b.half_extents;
    const bool box = h.x != Real{0} || h.y != Real{0};
    const Real smallest = std::min(h.x, h.y);
    bool bad = motion(found, b);
    bad |= found.refuse(with(ok, &Body::half_extents, h), "hx",
                        smallest < Real{0} ? size_reason : finite_size_reason);
    if (!bad)
    {
        bad = found.refuse(with(ok, &Body::inertia, b.inertia), box ? "hx" : "inertia",
                           !box                  ? "moment of inertia must be above 0"
                           : smallest == Real{0} ? size_reason
                                                 : inertia_range_reason);
    }
    bad |= found.refuse(with(ok, &Body::radius, b.radius), "radius", "radius must be 0 or more");
    bad |= found.refuse(with(ok, &Body::local_center_of_mass, b.local_center_of_mass), "comx",
                        "center of mass is too far from the body");
    bad |= found.refuse(with(ok, &Body::angle, b.angle), "angle", "angle must be a finite number");
    bad |= found.refuse(with(ok, &Body::angular_velocity, b.angular_velocity), "omega",
                        "angular velocity must be a finite number");
    if (!bad)
    {
        found.add("", "kinetic energy is too large for a number to hold");
    }
}

void explain(Findings& found, const rigid::RigidBody3D& b)
{
    using Body = rigid::RigidBody3D;
    const Body ok = valid<Body>();
    const math::Vec3& h = b.half_extents;
    const bool box = h.x != Real{0} || h.y != Real{0} || h.z != Real{0};
    // Moments that were typed are to mend themselves, and those of a box follow its size.
    const math::Vec3 of_box = rigid::box_inertia(h, b.mass);
    const bool follows = box && b.inertia.x == of_box.x && b.inertia.y == of_box.y &&
                         b.inertia.z == of_box.z;
    bool bad = motion(found, b);
    if (box && !(h.x > Real{0} && h.y > Real{0} && h.z > Real{0}))
    {
        found.add("hx", size_reason);
        bad = true;
    }
    else if (found.refuse(with(ok, &Body::half_extents, h), "hx", finite_size_reason))
    {
        bad = true;
    }
    else if (!bad)
    {
        // Three equal moments are always in proportion, so this asks of each
        // whether it is a moment at all.
        for (const Real moment : {b.inertia.x, b.inertia.y, b.inertia.z})
        {
            if (!bad)
            {
                bad = found.refuse(
                    with(ok, &Body::inertia, math::Vec3{moment, moment, moment}),
                    follows ? "hx" : "Ix",
                    follows ? inertia_range_reason
                            : "moments of inertia must be above 0");
            }
        }
        if (!bad)
        {
            bad = found.refuse(
                with(ok, &Body::inertia, b.inertia), "Ix",
                "one moment of inertia is larger than the other two together, which no "
                "solid body has");
        }
    }
    bad |= found.refuse(with(ok, &Body::radius, b.radius), "radius", "radius must be 0 or more");
    bad |= found.refuse(with(ok, &Body::angular_velocity, b.angular_velocity), "wx",
                        "angular velocity is too large");
    bad |= found.refuse(with(ok, &Body::orientation, b.orientation), "axisx",
                        "rotation is not a rotation");
    if (!bad)
    {
        Body still = b;
        still.velocity = math::Vec3{};
        if (still.is_valid())
        {
            found.add("vx", "mass times velocity is too large for a number to hold");
        }
        else
        {
            found.add("wx", "moments of inertia times angular velocity are too large for a "
                            "number to hold");
        }
    }
}

void explain(Findings& found, const cars::Car& c)
{
    using cars::Car;
    const Car ok = valid<Car>();
    bool bad = found.refuse(with(ok, &Car::mass, c.mass), "mass", "mass must be above 0");
    const auto ask = [&](Real Car::*member, const char* field, const char* reason)
    { bad |= found.refuse(with(ok, member, c.*member), field, reason); };
    ask(&Car::turning_mass, "turning_mass", "turning mass must be 0 or more");
    ask(&Car::drag_constant, "drag_constant", "constant drag must be 0 or more");
    ask(&Car::drag_square, "drag_square", "drag with speed squared must be 0 or more");
    ask(&Car::drive_force, "drive_force", "the most push must be 0 or more");
    ask(&Car::power, "power", "power must be 0 or more");
    ask(&Car::speed_limit, "speed_limit", "speed limit must be 0 or more");
    ask(&Car::grip, "grip", "grip must be 0 or more");
    ask(&Car::throttle, "throttle", "throttle must be from 0 to 1");
    ask(&Car::brake, "brake", "brake must be from 0 to 1");
    ask(&Car::position, "position", "position is too far out");
    ask(&Car::velocity, "velocity", "velocity is too large");
    if (bad)
    {
        return;
    }
    // How far below 0 the drag with speed may be depends on the other two.
    Car drags = with(ok, &Car::drag_constant, c.drag_constant);
    drags.drag_linear = c.drag_linear;
    drags.drag_square = c.drag_square;
    if (!found.refuse(drags, "drag_linear",
                      c.drag_linear < Real{0}
                          ? "the three drags together would push the car at some speed: drag "
                            "with speed must be at least -2 sqrt(constant drag x drag with "
                            "speed squared)"
                          : "drag with speed must be a finite number"))
    {
        found.add("velocity", "at this speed the kinetic energy or the road load is too large for "
                              "a number to hold");
    }
}

void explain(Findings& found, const pipes::Vessel& v)
{
    using pipes::Vessel;
    using pipes::VesselKind;
    const Vessel ok = v.kind == VesselKind::Tank ? Vessel{v.kind, 0.0, 1.0, 1.0} : Vessel{v.kind};
    bool bad = false;
    const auto ask = [&](Real Vessel::*member, const char* field, const char* reason)
    { bad |= found.refuse(with(ok, member, v.*member), field, reason); };
    if (v.kind == VesselKind::Tank)
    {
        ask(&Vessel::area, "area", "ground area must be above 0");
        ask(&Vessel::height, "height", "height of the rim must be above 0");
        ask(&Vessel::level, "level", "water depth must be 0 or more");
    }
    ask(&Vessel::elevation, "elevation", "height is too far out");
    ask(&Vessel::inflow, "inflow", "what comes from outside must be a finite number");
    if (!bad)
    {
        found.add("elevation", "its height and its ground area are too large together for a number "
                               "to hold its energy");
    }
}

// What is wrong with a pipe by itself. True when anything is.
bool explain_pipe(Findings& found, const pipes::Pipe& p)
{
    using pipes::Pipe;
    if (p.is_valid())
    {
        return false;
    }
    const Pipe ok = valid<Pipe>();
    bool bad = false;
    const auto ask = [&](const Pipe& probe, const char* field, const char* reason)
    { bad |= found.refuse(probe, field, reason); };
    ask(with(ok, &Pipe::length, p.length), "length", "length must be above 0");
    ask(with(ok, &Pipe::diameter, p.diameter), "diameter",
        p.diameter > Real{0} ? "inside width is out of the range a number can hold"
                             : "inside width must be above 0");
    ask(with(ok, &Pipe::from, {pipes::kOutside, p.from.height}), "from_height",
        "the height where it starts must be a finite number");
    ask(with(ok, &Pipe::to, {pipes::kOutside, p.to.height}), "to_height",
        "the height where it ends must be a finite number");
    ask(with(ok, &Pipe::wall_friction, p.wall_friction), "wall_friction",
        "wall friction must be 0 or more");
    ask(with(ok, &Pipe::loss, p.loss), "loss", "the loss at bends must be 0 or more");
    ask(with(ok, &Pipe::opening, p.opening), "opening",
        p.opening > Real{0} && p.opening < Real{1}
            ? "an opening this small is the same as shut: make it 0"
            : "open share must be from 0 to 1");
    ask(with(ok, &Pipe::pump_speed, p.pump_speed), "pump_speed", "pump speed must be 0 or more");
    ask(with(ok, &Pipe::pump_exponent, p.pump_exponent), "pump_exponent",
        "the bend of the pump's curve must be from 1 to 20");
    ask(with(ok, &Pipe::pump_efficiency, p.pump_efficiency), "pump_efficiency",
        "efficiency must be above 0 and at most 1");
    if (bad)
    {
        return true;
    }
    // What has to fit something else of the pipe.
    Pipe wide = with(ok, &Pipe::diameter, p.diameter);
    ask(with(wide, &Pipe::roughness, p.roughness), "roughness",
        "roughness must be from 0 to a twentieth of the inside width");
    ask(with(wide, &Pipe::jet_diameter, p.jet_diameter), "jet_diameter",
        "the jet must be from 0 to as wide as the pipe");
    Pipe pump = with(ok, &Pipe::pump_speed, p.pump_speed);
    pump.pump_flow = Real{1};
    ask(with(pump, &Pipe::pump_head, p.pump_head), "pump_head", "most lift must be 0 or more");
    if (!bad)
    {
        pump.pump_head = p.pump_head;
        ask(with(pump, &Pipe::pump_flow, p.pump_flow), "pump_flow",
            p.pump_head > Real{0} ? "a pump needs a most flow above 0"
                                  : "most flow must be 0 or more");
    }
    if (!bad)
    {
        pump.pump_flow = p.pump_flow;
        ask(with(pump, &Pipe::pump_best_flow, p.pump_best_flow), "pump_best_flow",
            "the best flow must be 0, or at least half of the most flow");
        ask(with(ok, &Pipe::flow, std::abs(p.flow)), "flow", "the flow is too large");
    }
    if (!bad)
    {
        if (p.flow < Real{0} && p.is_one_way())
        {
            found.add("flow", "nothing runs back through a check valve or a pump: the flow must be "
                              "0 or more");
        }
        else
        {
            found.add("length", "it is too long or too short for its width for a number to hold");
        }
    }
    return true;
}

// The pipes of a network whose vessels are in order.
void explain_pipes(Findings& found, const Scenario& s)
{
    using pipes::VesselKind;
    for (std::size_t i = 0; i < s.pipe_list.size() && !found.full(); ++i)
    {
        const pipes::Pipe& p = s.pipe_list[i];
        found.about(Entity{EntityKind::Spring, i});
        if (explain_pipe(found, p))
        {
            continue;
        }
        bool there = true;
        for (const auto& [end, field, height] :
             {std::tuple<const pipes::End&, const char*, const char*>{p.from, "from",
                                                                      "from_height"},
              std::tuple<const pipes::End&, const char*, const char*>{p.to, "to", "to_height"}})
        {
            if (end.vessel == pipes::kOutside)
            {
                continue;
            }
            if (end.vessel >= s.vessels.size())
            {
                found.add(field, "there is no vessel " + std::to_string(end.vessel));
                there = false;
            }
            else if (s.vessels[end.vessel].kind == VesselKind::Junction && end.height != Real{0})
            {
                found.add(height, "at a junction the height of its end must be 0");
            }
            else if (s.vessels[end.vessel].kind == VesselKind::Tank && end.height < Real{0})
            {
                found.add(height, "its end is under the floor of the tank");
            }
        }
        if (p.from.vessel == p.to.vessel)
        {
            found.add("to", p.from.vessel == pipes::kOutside
                                ? "both ends are in the open air, and one has to be in water"
                                : "both ends are in the same place");
        }
        else if (there && p.jet_diameter != Real{0} && p.to.vessel != pipes::kOutside &&
                 s.vessels[p.to.vessel].kind == VesselKind::Junction)
        {
            found.add("jet_diameter", "a jet needs an end in the air, a tank or a lake, and not "
                                      "one at a junction");
        }
    }
    found.about(std::nullopt);
}

// Every body the domain refuses. `fits`, when given, is asked about each body
// that is valid by itself, and `field` is the value to mend when it does not.
template <typename Body, typename Fits>
void explain_bodies(Findings& found, const std::vector<Body>& bodies, Fits fits, const char* misfit,
                    const char* field = "radius")
{
    for (std::size_t i = 0; i < bodies.size() && !found.full(); ++i)
    {
        found.about(Entity{EntityKind::Body, i});
        if (!bodies[i].is_valid())
        {
            explain(found, bodies[i]);
        }
        else if (!fits(bodies[i]))
        {
            found.add(field, misfit);
        }
    }
}

template <typename Body>
void explain_bodies(Findings& found, const std::vector<Body>& bodies)
{
    explain_bodies(found, bodies, [](const Body&) { return true; }, "");
}

// --- Settings ---

constexpr const char* too_wide = "diameter is larger than the space between the walls";
constexpr const char* restitution_reason = "restitution must be from 0 to 1";
constexpr const char* friction_reason = "friction must be 0 or more";
constexpr const char* gravity_reason = "gravity is too large";

void explain(Findings& found, const nbody::NBodySettings& s)
{
    using S = nbody::NBodySettings;
    found.refuse(with(valid<S>(), &S::g, s.g), "g", "g must be 0 or more");
    found.refuse(with(valid<S>(), &S::softening, s.softening), "softening",
                 s.softening < Real{0} ? "softening must be 0 or more"
                                       : "softening is too large");
}

template <typename S>
void explain_particle_settings(Findings& found, const S& s)
{
    const S ok = valid<S>();
    found.refuse(with(ok, &S::bounds, s.bounds), "bounds",
                 "the walls' minimum must not be above their maximum");
    found.refuse(with(ok, &S::gravity, s.gravity), "gravity", gravity_reason);
    found.refuse(with(ok, &S::restitution, s.restitution), "restitution", restitution_reason);
    found.refuse(with(ok, &S::friction, s.friction), "friction", friction_reason);
    found.refuse(with(ok, &S::wall_temperature, s.wall_temperature), "wall_temperature",
                 "wall temperatures must be 0 or more");
}
void explain(Findings& found, const particles::ParticleSettings& s)
{
    explain_particle_settings(found, s);
}
void explain(Findings& found, const particles::ParticleSettings3D& s)
{
    explain_particle_settings(found, s);
}

template <typename S>
void explain_charge_settings(Findings& found, const S& s)
{
    const S ok = valid<S>();
    found.refuse(with(ok, &S::k, s.k), "coulomb", "coulomb constant must be 0 or more");
    found.refuse(with(ok, &S::electric, s.electric), "efield", "electric field is too large");
    found.refuse(with(ok, &S::magnetic, s.magnetic), "bfield", "magnetic field is too large");
    found.refuse(with(ok, &S::softening, s.softening), "softening",
                 s.softening < Real{0} ? "softening must be 0 or more"
                                       : "softening is too large");
}
void explain(Findings& found, const charges::ChargeSettings& s)
{
    explain_charge_settings(found, s);
}
void explain(Findings& found, const charges::Charge3DSettings& s)
{
    explain_charge_settings(found, s);
}

template <typename S>
void explain_rigid_settings(Findings& found, const S& s)
{
    const S ok = valid<S>();
    found.refuse(with(ok, &S::gravity, s.gravity), "gravity", gravity_reason);
    found.refuse(with(ok, &S::restitution, s.restitution), "restitution", restitution_reason);
    found.refuse(with(ok, &S::friction, s.friction), "friction", friction_reason);
}
void explain(Findings& found, const rigid::RigidSettings& s) { explain_rigid_settings(found, s); }
void explain(Findings& found, const rigid::Rigid3DSettings& s)
{
    using S = rigid::Rigid3DSettings;
    explain_rigid_settings(found, s);
    found.refuse(with(valid<S>(), &S::force, s.force), "force", "force is too large");
    found.refuse(with(valid<S>(), &S::torque, s.torque), "torque", "torque is too large");
}

template <typename Plane>
void explain_planes(Findings& found, const std::vector<Plane>& planes)
{
    for (std::size_t i = 0; i < planes.size() && !found.full(); ++i)
    {
        found.about(Entity{EntityKind::Plane, i});
        Plane through_origin = planes[i];
        through_origin.offset = Real{0};
        if (!found.refuse(through_origin, "nx", "normal must be one unit long"))
        {
            found.refuse(planes[i], "offset", "offset must be a finite number");
        }
    }
}

void explain(Findings& found, const cars::RoadSettings& s)
{
    using cars::RoadSettings;
    found.refuse(with(valid<RoadSettings>(), &RoadSettings::gravity, s.gravity), "gravity",
                 "gravity must be 0 or more");
}

// The stretches one by one, and then the road they make: a stretch far along it can be too
// short to move its end, and its length can leave the range of a number.
void explain_road(Findings& found, const std::vector<cars::Stretch>& stretches)
{
    bool bad = false;
    for (std::size_t i = 0; i < stretches.size() && !found.full(); ++i)
    {
        const cars::Stretch& stretch = stretches[i];
        found.about(Entity{EntityKind::Plane, i});
        bad |= found.refuse(cars::Stretch{stretch.length, Real{0}}, "length",
                            "length must be above 0");
        bad |= found.refuse(cars::Stretch{Real{1}, stretch.grade}, "grade",
                            "grade is too steep for a number to hold");
    }
    const auto holds = [&](std::size_t count)
    {
        const auto end = stretches.begin() + static_cast<std::ptrdiff_t>(count);
        return cars::RoadSettings{Real{0}, {stretches.begin(), end}}.is_valid();
    };
    if (!bad && !holds(stretches.size()))
    {
        // The first stretch that the road does not hold: what comes after mends nothing.
        std::size_t good = 0;
        std::size_t over = stretches.size();
        while (over - good > 1)
        {
            const std::size_t middle = good + (over - good) / 2;
            (holds(middle) ? good : over) = middle;
        }
        found.about(Entity{EntityKind::Plane, good});
        found.add("length", "the road before it is so long that this length is lost in rounding, "
                            "or the two together are too long");
    }
}

// --- Springs ---

// The springs, when every node is valid. A network is asked about one spring at
// a time, on a world of its two nodes, and then about all of them at once, since
// several springs on one node are stiffer together than each is.
template <typename World, typename Body>
void explain_springs(Findings& found, sim_core::SimulationSettings simulation,
                     const springs::SpringNetwork& network, const std::vector<Body>& nodes)
{
    const std::vector<springs::Spring>& list = network.springs();
    bool bad = false;
    for (std::size_t i = 0; i < list.size() && !found.full(); ++i)
    {
        using springs::Spring;
        const Spring& s = list[i];
        const Spring ok = valid<Spring>();
        found.about(Entity{EntityKind::Spring, i});
        if (s.a >= nodes.size() || s.b >= nodes.size())
        {
            found.add(s.a >= nodes.size() ? "a" : "b",
                      "there is no node " +
                      std::to_string(s.a >= nodes.size() ? s.a : s.b));
            bad = true;
            continue;
        }
        if (s.a == s.b)
        {
            found.add("b", "both ends are node " + std::to_string(s.a));
            bad = true;
            continue;
        }
        bool refused = found.refuse(with(ok, &Spring::rest_length, s.rest_length), "rest_length",
                                    "rest length must be 0 or more");
        refused |= found.refuse(with(ok, &Spring::stiffness, s.stiffness), "stiffness",
                                "stiffness must be 0 or more");
        refused |= found.refuse(with(ok, &Spring::damping, s.damping), "damping",
                                "damping must be 0 or more");
        if (!refused)
        {
            springs::SpringNetwork alone;
            alone.add(Spring{0, 1, s.rest_length, s.stiffness, s.damping});
            const sim_core::StepStatus status =
                World{simulation, alone, {nodes[s.a], nodes[s.b]}}.validate();
            if (status == sim_core::StepStatus::InvalidSettings)
            {
                found.add("", "too stiff for this timestep: lower dt, its stiffness or its "
                          "damping, or make its nodes heavier");
                refused = true;
            }
            else if (status == sim_core::StepStatus::InvalidState)
            {
                found.add("", "its nodes are too far apart or too light");
                refused = true;
            }
        }
        bad |= refused;
    }
    found.about(std::nullopt);
    if (!bad && World{simulation, network, nodes}.validate() != sim_core::StepStatus::Ok)
    {
        found.add("", "the springs that share a node are too stiff together for this timestep: "
                  "lower dt, their stiffness or their damping");
    }
}

// --- Warnings ---

// The box that surely holds a body, for finding the pairs that may touch.
struct Extent
{
    math::Vec3 center{};
    Real reach{0.0};
    std::size_t index{0};
};

// Calls `visit(i, j)`, i < j, for every pair of objects whose reaches meet along
// each axis. Objects are sorted by where they begin along the axis they are most
// spread out on, so this is quick for a wall of them too, and slow only when most
// of them share the same stretch of it. Stops when `visit` returns false.
template <typename Visit>
void near_pairs(std::vector<Extent> extents, Visit visit)
{
    if (extents.empty())
    {
        return;
    }
    math::Vec3 low = extents.front().center;
    math::Vec3 high = low;
    for (const Extent& e : extents)
    {
        low = {std::min(low.x, e.center.x), std::min(low.y, e.center.y),
               std::min(low.z, e.center.z)};
        high = {std::max(high.x, e.center.x), std::max(high.y, e.center.y),
                std::max(high.z, e.center.z)};
    }
    // That axis takes the place of x. Nothing below depends on which is which.
    const math::Vec3 spread = high - low;
    for (Extent& e : extents)
    {
        if (spread.y > spread.x && spread.y >= spread.z)
        {
            std::swap(e.center.x, e.center.y);
        }
        else if (spread.z > spread.x)
        {
            std::swap(e.center.x, e.center.z);
        }
    }

    const auto begin = [](const Extent& e) { return e.center.x - e.reach; };
    std::sort(extents.begin(), extents.end(), [&](const Extent& a, const Extent& b) {
        return std::pair{begin(a), a.index} < std::pair{begin(b), b.index};
    });
    for (std::size_t a = 0; a < extents.size(); ++a)
    {
        const Real end = extents[a].center.x + extents[a].reach;
        for (std::size_t b = a + 1; b < extents.size() && begin(extents[b]) <= end; ++b)
        {
            const Real reach = extents[a].reach + extents[b].reach;
            const math::Vec3 apart = extents[b].center - extents[a].center;
            if (std::abs(apart.y) > reach || std::abs(apart.z) > reach)
            {
                continue;
            }
            if (!visit(std::min(extents[a].index, extents[b].index),
                       std::max(extents[a].index, extents[b].index)))
            {
                return;
            }
        }
    }
}

std::string with_other(ScenarioType type, const char* what, std::size_t other)
{
    return what + name(type, Entity{EntityKind::Body, other});
}

// Objects that are points to their domain, at exactly the same place.
template <typename Body>
void same_places(Findings& found, ScenarioType type, const std::vector<Body>& bodies)
{
    std::vector<std::size_t> order(bodies.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    const auto place = [&](std::size_t i) {
        const math::Vec3& p = bodies[i].position;
        return std::array{p.x, p.y, p.z};
    };
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return std::pair{place(a), a} < std::pair{place(b), b};
    });
    for (std::size_t i = 1; i < order.size() && !found.full(); ++i)
    {
        if (place(order[i - 1]) == place(order[i]))
        {
            found.about(Entity{EntityKind::Body, order[i]});
            found.add("px", with_other(type, "starts at the same point as ", order[i - 1]));
        }
    }
}

collide::Sphere sphere_of(const rigid::RigidBody3D& b) { return {b.position, b.radius}; }
collide::Box3 box_of(const rigid::RigidBody3D& b)
{
    return {b.position, b.half_extents, b.orientation};
}
bool is_box(const rigid::RigidBody3D& b)
{
    return b.half_extents.x > Real{0} && b.half_extents.y > Real{0} && b.half_extents.z > Real{0};
}

// The size that says how deep is too deep: the largest half-width, or the radius.
Real size_of(const rigid::RigidBody3D& b)
{
    return is_box(b) ? std::max({b.half_extents.x, b.half_extents.y, b.half_extents.z})
                     : b.radius;
}

Real depth(const rigid::RigidBody3D& a, const rigid::RigidBody3D& b)
{
    std::optional<collide::Contact3> contact;
    if (is_box(a) && is_box(b))
    {
        contact = collide::contact(box_of(a), box_of(b));
    }
    else if (is_box(a) || is_box(b))
    {
        contact = is_box(a) ? collide::contact(box_of(a), sphere_of(b))
                            : collide::contact(box_of(b), sphere_of(a));
    }
    else
    {
        contact = collide::contact(sphere_of(a), sphere_of(b));
    }
    return contact ? contact->penetration : Real{0};
}

// How far below a plane the lowest point of a body is; negative above it.
Real depth(const rigid::RigidBody3D& b, const collide::Plane3& plane)
{
    Real support = b.radius;
    if (is_box(b))
    {
        const math::Vec3 n = math::rotate(math::conjugate(b.orientation), plane.normal);
        support = std::abs(n.x) * b.half_extents.x + std::abs(n.y) * b.half_extents.y +
                  std::abs(n.z) * b.half_extents.z;
    }
    return support + plane.offset - math::dot(plane.normal, b.position);
}

constexpr Real allowed_depth = 1e-6; // of a size, the contact solver's slop

// A mouth above the water draws nothing, and one above the rim never will.
void warn_of_mouths(Findings& found, const Scenario& s)
{
    for (std::size_t i = 0; i < s.pipe_list.size() && !found.full(); ++i)
    {
        const pipes::Pipe& p = s.pipe_list[i];
        found.about(Entity{EntityKind::Spring, i});
        const auto look = [&](const pipes::End& end, const char* field)
        {
            if (end.vessel == pipes::kOutside)
            {
                return;
            }
            const pipes::Vessel& vessel = s.vessels[end.vessel];
            if (vessel.kind == pipes::VesselKind::Lake && end.height >= vessel.elevation)
            {
                found.add(field, "this end is not under the surface of the lake, so it draws "
                                 "nothing there");
            }
            else if (vessel.kind == pipes::VesselKind::Tank && end.height >= vessel.height)
            {
                found.add(field, "this end is not under the rim of the tank, so it draws nothing "
                                 "there");
            }
        };
        look(p.from, "from_height");
        if (!p.is_one_way())
        {
            look(p.to, "to_height"); // a pipe that only fills the tank may come over its rim
        }
    }
}

void warn(Findings& found, const Scenario& s, const std::vector<rigid::RigidBody3D>& bodies)
{
    std::vector<Extent> extents;
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const rigid::RigidBody3D& b = bodies[i];
        const Real size = size_of(b);
        if (!(size > Real{0}))
        {
            continue; // collides with nothing
        }
        extents.push_back(
            Extent{b.position, is_box(b) ? math::length(b.half_extents) : b.radius, i});
        const std::vector<collide::Plane3>& planes = s.rigid3d_settings.ground;
        for (std::size_t p = 0; p < planes.size() && !found.full(); ++p)
        {
            if (depth(b, planes[p]) > allowed_depth * size)
            {
                found.about(Entity{EntityKind::Body, i});
                found.add("px", "starts below " + name(s.type, Entity{EntityKind::Plane, p}));
            }
        }
    }
    near_pairs(std::move(extents), [&](std::size_t i, std::size_t j) {
        const Real size = std::min(size_of(bodies[i]), size_of(bodies[j]));
        if (depth(bodies[i], bodies[j]) > allowed_depth * size)
        {
            found.about(Entity{EntityKind::Body, j});
            found.add("px", with_other(s.type, "starts inside ", i));
        }
        return !found.full();
    });
}

void warn(Findings& found, const Scenario& s, const std::vector<particles::Particle3D>& list)
{
    const collide::Aabb3& walls = s.particle3d_settings.bounds;
    std::vector<Extent> extents;
    for (std::size_t i = 0; i < list.size(); ++i)
    {
        const particles::Particle3D& p = list[i];
        const math::Vec3 low = p.position - walls.min;
        const math::Vec3 high = walls.max - p.position;
        const Real room = std::min({low.x, low.y, low.z, high.x, high.y, high.z});
        if (p.radius - room > allowed_depth * p.radius)
        {
            found.about(Entity{EntityKind::Body, i});
            found.add("px", room < Real{0} ? "starts outside the walls" : "starts partly in a wall");
        }
        extents.push_back(Extent{p.position, p.radius, i});
    }
    near_pairs(std::move(extents), [&](std::size_t i, std::size_t j) {
        const Real apart = math::distance(list[i].position, list[j].position);
        const Real together = list[i].radius + list[j].radius;
        if (together - apart > allowed_depth * std::min(list[i].radius, list[j].radius))
        {
            found.about(Entity{EntityKind::Body, j});
            found.add("px", with_other(s.type, "starts inside ", i));
        }
        return !found.full();
    });
}
} // namespace

std::string describe(ScenarioType type, const Problem& problem)
{
    return problem.entity ? name(type, *problem.entity) + ": " + problem.reason : problem.reason;
}

std::string describe(ScenarioType type, const Problem& problem, const SourceLines& lines)
{
    std::string text = describe(type, problem);
    if (problem.entity)
    {
        const std::vector<std::size_t>& of_kind =
            problem.entity->kind == EntityKind::Spring  ? lines.springs
            : problem.entity->kind == EntityKind::Plane ? lines.planes
                                                        : lines.bodies;
        if (problem.entity->index < of_kind.size())
        {
            text = "line " + std::to_string(of_kind[problem.entity->index]) + ": " + text;
        }
    }
    return text;
}

std::vector<Problem> problems(const Scenario& s)
{
    const sim_core::StepStatus status = validate(s);
    if (status == sim_core::StepStatus::Ok)
    {
        return {};
    }

    Findings found;
    found.refuse(s.simulation, "dt", "dt must be above 0");
    switch (s.type)
    {
    case ScenarioType::NBody:
        explain(found, s.nbody_settings);
        explain_bodies(found, s.bodies);
        break;
    case ScenarioType::NBody3D:
        explain(found, s.nbody_settings);
        explain_bodies(found, s.bodies3d);
        break;
    case ScenarioType::Particles:
    {
        explain(found, s.particle_settings);
        const collide::Aabb& walls = s.particle_settings.bounds;
        const auto fits = [&](const particles::Particle2D& p) {
            return !walls.is_valid() ||
                   particles::ParticleWorld{{1.0},
                                            with(particles::ParticleSettings{},
                                                 &particles::ParticleSettings::bounds, walls),
                                            {p}}
                           .validate() == sim_core::StepStatus::Ok;
        };
        explain_bodies(found, s.particle_list, fits, too_wide);
        break;
    }
    case ScenarioType::Particles3D:
    {
        explain(found, s.particle3d_settings);
        const collide::Aabb3& walls = s.particle3d_settings.bounds;
        const auto fits = [&](const particles::Particle3D& p) {
            return !walls.is_valid() ||
                   particles::ParticleWorld3D{
                       {1.0},
                       with(particles::ParticleSettings3D{},
                            &particles::ParticleSettings3D::bounds, walls),
                       {p}}
                           .validate() == sim_core::StepStatus::Ok;
        };
        explain_bodies(found, s.particle_list3d, fits, too_wide);
        break;
    }
    case ScenarioType::Rigid:
        explain(found, s.rigid_settings);
        explain_bodies(found, s.rigid_bodies);
        explain_planes(found, s.rigid_settings.ground);
        break;
    case ScenarioType::Rigid3D:
        explain(found, s.rigid3d_settings);
        explain_bodies(found, s.rigid_bodies3d);
        explain_planes(found, s.rigid3d_settings.ground);
        break;
    case ScenarioType::Charges:
        explain(found, s.charge_settings);
        explain_bodies(found, s.charge_list);
        break;
    case ScenarioType::Charges3D:
        explain(found, s.charge3d_settings);
        explain_bodies(found, s.charge_list3d);
        break;
    case ScenarioType::Springs:
        explain_bodies(found, s.spring_bodies);
        break;
    case ScenarioType::Cars:
    {
        explain(found, s.road_settings);
        const auto fits = [&](const cars::Car& car)
        {
            return !s.simulation.is_valid() ||
                   cars::CarWorld{s.simulation, {}, {car}}.validate() == sim_core::StepStatus::Ok;
        };
        explain_bodies(found, s.car_list, fits,
                       "too fast for this timestep: its drag would change too much within one "
                       "step. Lower dt or its speed",
                       "velocity");
        explain_road(found, s.road_settings.stretches);
        break;
    }
    case ScenarioType::Pipes:
    {
        using S = pipes::PipeSettings;
        const S ok = valid<S>();
        const S& water = s.pipe_settings;
        found.refuse(with(ok, &S::gravity, water.gravity), "gravity", "gravity must be above 0");
        found.refuse(with(ok, &S::density, water.density), "density", "density must be above 0");
        found.refuse(with(ok, &S::viscosity, water.viscosity), "viscosity",
                     "viscosity must be 0 or more");
        found.refuse(with(ok, &S::vapor_pressure, water.vapor_pressure), "vapor_pressure",
                     "vapor pressure must be 0 or more");
        found.refuse(with(ok, &S::air_pressure, water.air_pressure), "air_pressure",
                     "air pressure must be 0 or more");
        explain_bodies(found, s.vessels);
        explain_pipes(found, s);
        break;
    }
    case ScenarioType::Springs3D:
        explain_bodies(found, s.spring_bodies3d);
        break;
    }
    std::vector<Problem> list = found.take();

    // A spring is judged with its nodes and the timestep, so it is asked about
    // only when those are in order.
    const bool three = s.type == ScenarioType::Springs3D;
    if (list.empty() && (three || s.type == ScenarioType::Springs))
    {
        Findings springs;
        if (three)
        {
            explain_springs<springs::SpringWorld3D>(springs, s.simulation, s.spring_network3d,
                                                    s.spring_bodies3d);
        }
        else
        {
            explain_springs<springs::SpringWorld>(springs, s.simulation, s.spring_network,
                                                  s.spring_bodies);
        }
        list = springs.take();
    }
    if (list.empty())
    {
        list.push_back(Problem{std::nullopt, status_text(status), {}}); // never silence a refusal
    }
    return list;
}

std::vector<Problem> warnings(const Scenario& s)
{
    Findings found;
    switch (s.type)
    {
    case ScenarioType::NBody3D:
        same_places(found, s.type, s.bodies3d);
        break;
    case ScenarioType::Charges3D:
        same_places(found, s.type, s.charge_list3d);
        break;
    case ScenarioType::Springs3D:
        for (std::size_t i = 0; i < s.spring_network3d.size() && !found.full(); ++i)
        {
            const springs::Spring& spring = s.spring_network3d.springs()[i];
            const std::vector<springs::SpringBody3D>& nodes = s.spring_bodies3d;
            if (spring.a < nodes.size() && spring.b < nodes.size() &&
                math::distance(nodes[spring.a].position, nodes[spring.b].position) == Real{0})
            {
                found.about(Entity{EntityKind::Spring, i});
                found.add("", "its nodes start at the same point, so it pulls in no direction");
            }
        }
        break;
    case ScenarioType::Particles3D:
        warn(found, s, s.particle_list3d);
        break;
    case ScenarioType::Rigid3D:
        warn(found, s, s.rigid_bodies3d);
        break;
    case ScenarioType::Pipes:
        warn_of_mouths(found, s);
        break;
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
    case ScenarioType::Cars: // one passes through another
        break;
    }
    return found.take();
}
} // namespace malloy::scenario
