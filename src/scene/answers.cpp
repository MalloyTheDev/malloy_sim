#include <malloy/scene/answers.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <numbers>

#include <malloy/cars/cars.hpp>
#include <malloy/charges/charges.hpp>
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <malloy/pipes/pipes.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/springs/springs.hpp>

namespace malloy::scene
{
namespace
{
using math::Vec3;
namespace dimension = scenario::dimension;
using scenario::EntityKind;

using Rows = std::vector<scenario::Quantity>;

constexpr const char* energy_label = "Total energy";
constexpr const char* momentum_label = "Linear momentum (world)";
constexpr const char* turning_name = "Angular momentum";
constexpr const char* turning_label = "Angular momentum (world, about origin)";

// What thousands of steps leave behind in the last digits of a number.
constexpr Real digits = 1e-10;

bool only_rounding(const Answer& a)
{
    return std::abs(a.apart()) <=
           digits * std::max({a.size, std::abs(a.known), std::abs(a.measured)});
}

bool none(const Vec3& v)
{
    return math::length(v) == Real{0};
}

// A readout by its label. Every type that asks for one has it.
Real number(const Rows& rows, const char* label)
{
    for (const scenario::Quantity& row : rows)
    {
        if (row.label == label && row.components.size() == 1)
        {
            return row.components[0].value;
        }
    }
    return std::numeric_limits<Real>::quiet_NaN();
}

Vec3 whole(const Rows& rows, const char* label)
{
    for (const scenario::Quantity& row : rows)
    {
        if (row.label == label && row.components.size() == 3)
        {
            return {row.components[0].value, row.components[1].value, row.components[2].value};
        }
    }
    const Real missing = std::numeric_limits<Real>::quiet_NaN();
    return {missing, missing, missing};
}

// What energies are made of: twice that of motion covers the other kinds too, beside the sum.
template <typename Body>
Real moving_energy(const std::vector<Body>& bodies)
{
    Real size = 0;
    for (const Body& b : bodies)
    {
        size += b.mass * math::length_squared(b.velocity);
    }
    return size;
}

// The same of momenta, and of angular momenta about the origin.
template <typename Body>
Real moving(const std::vector<Body>& bodies)
{
    Real size = 0;
    for (const Body& b : bodies)
    {
        size += b.mass * math::length(b.velocity);
    }
    return size;
}

template <typename Body>
Real turning(const std::vector<Body>& bodies)
{
    Real size = 0;
    for (const Body& b : bodies)
    {
        size += b.mass * math::length(b.velocity) * math::length(b.position);
    }
    return size;
}

Answer energy(const Moment& from, const Moment& to, Real size, const char* reason,
              bool keeps = true)
{
    return {energy_label,
            reason,
            energy_label,
            dimension::energy,
            number(to.readouts, energy_label),
            number(from.readouts, energy_label),
            Real{0},
            !keeps,
            size};
}

// How long a vector of the readouts is beside the one that is known.
Answer vector_answer(const char* name, const char* label, const scenario::Dimension& of,
                     const Moment& to, const Vec3& known, const char* reason, Real size)
{
    return {name,
            reason,
            std::string{label} + " magnitude",
            of,
            math::length(whole(to.readouts, label)),
            math::length(known),
            Real{0},
            false,
            size};
}

Answer momentum(const Moment& to, const Vec3& known, const char* reason, Real size)
{
    return vector_answer("Momentum", momentum_label, dimension::momentum, to, known, reason, size);
}

// The distance between two things that only act on each other, from how they stood.
std::optional<Answer> distance(const nbody::RelativeMotion& start, Real strength, Real time,
                               Real measured, const char* reason)
{
    const auto there = nbody::two_body_motion(start, strength, time);
    if (!there)
    {
        return std::nullopt;
    }
    constexpr const char* name = "Distance between the two";
    return Answer{name, reason, name, dimension::length, measured,
                  math::length(there->position)};
}

void gravity(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const auto& then = from.worlds.nbody()->bodies();
    const auto& bodies = to.worlds.nbody()->bodies();
    const nbody::NBodySettings& settings = from.worlds.nbody()->nbody_settings();
    if (bodies.size() == 2 && settings.softening == Real{0})
    {
        const nbody::RelativeMotion start{then[1].position - then[0].position,
                                          then[1].velocity - then[0].velocity};
        if (auto apart = distance(start, settings.g * (then[0].mass + then[1].mass), time,
                                  math::distance(bodies[0].position, bodies[1].position),
                                  "Two bodies go round each other on a path that Kepler's laws "
                                  "give exactly."))
        {
            out.push_back(std::move(*apart));
        }
    }
    out.push_back(
        energy(from, to, moving_energy(then) + moving_energy(bodies),
               "Gravity moves energy from one body to another and makes none."));
    out.push_back(vector_answer(turning_name, turning_label, dimension::angular_momentum, to,
                                whole(from.readouts, turning_label),
                                "Bodies that only pull each other keep it between them.",
                                turning(then) + turning(bodies)));
}

void charged(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const auto& then = from.worlds.charges()->particles();
    const auto& all = to.worlds.charges()->particles();
    const charges::Charge3DSettings& settings = from.worlds.charges()->charge_settings();
    if (all.size() == 1)
    {
        const charges::ChargedParticle3D exact =
            charges::in_uniform_fields(then[0], settings, time);
        constexpr const char* name = "How far it has come";
        out.push_back({name,
                       "One charge in fields that are the same everywhere moves on a path with an "
                       "exact formula.",
                       name, dimension::length, math::distance(all[0].position, then[0].position),
                       math::distance(exact.position, then[0].position), Real{0}, false,
                       (math::length(then[0].velocity) + math::length(all[0].velocity)) *
                           std::abs(time)});
    }
    else if (all.size() == 2 && settings.softening == Real{0} && none(settings.electric) &&
             none(settings.magnetic))
    {
        const nbody::RelativeMotion start{then[1].position - then[0].position,
                                          then[1].velocity - then[0].velocity};
        const Real strength = -settings.k * then[0].charge * then[1].charge *
                              (Real{1} / then[0].mass + Real{1} / then[1].mass);
        if (auto apart = distance(start, strength, time,
                                  math::distance(all[0].position, all[1].position),
                                  "The force between two charges falls with the square of the "
                                  "distance, like gravity, and their path has an exact formula."))
        {
            out.push_back(std::move(*apart));
        }
    }
    out.push_back(energy(from, to, moving_energy(then) + moving_energy(all),
                         "The electric forces give back what they take, and a magnetic one does "
                         "no work."));
}

Real total(const particles::WallImpulse3D& i)
{
    return i.min_x + i.max_x + i.min_y + i.max_y + i.min_z + i.max_z;
}

// Heat comes in from a wall with a temperature, and falling makes some.
bool left_alone(const particles::ParticleSettings3D& settings)
{
    const particles::WallTemperature3D& walls = settings.wall_temperature;
    return none(settings.gravity) && !(walls.min_x > Real{0} || walls.max_x > Real{0} ||
                                       walls.min_y > Real{0} || walls.max_y > Real{0} ||
                                       walls.min_z > Real{0} || walls.max_z > Real{0});
}

bool loses_nothing(const particles::ParticleSettings3D& settings)
{
    return settings.restitution == Real{1} && settings.friction == Real{0};
}

// Equal balls that can meet, and enough of them for an average to mean something.
bool is_gas(const particles::ParticleWorld3D& world)
{
    constexpr std::size_t enough = 20;
    const auto& all = world.particles();
    if (all.size() < enough || !(all.front().radius > Real{0}) ||
        !left_alone(world.particle_settings()) || !loses_nothing(world.particle_settings()))
    {
        return false;
    }
    return std::all_of(all.begin(), all.end(), [&](const auto& p) {
        return p.radius == all.front().radius && p.mass == all.front().mass;
    });
}

// Whether they move as much in each direction as in the others, as far as so few do by chance.
// Balls that all go one way may never meet, and press on two walls alone.
bool every_way(const std::vector<particles::Particle3D>& all)
{
    Vec3 parts{};
    for (const particles::Particle3D& p : all)
    {
        parts.x += p.velocity.x * p.velocity.x;
        parts.y += p.velocity.y * p.velocity.y;
        parts.z += p.velocity.z * p.velocity.z;
    }
    const Real third = (parts.x + parts.y + parts.z) / 3;
    // The share of one direction strays by sqrt(4/45 N) where speeds are equal and by
    // sqrt(8/45 N) where they have settled. Three times the second, beside a third.
    const Real most = Real{3} * std::sqrt(Real{8} / (Real{5} * static_cast<Real>(all.size())));
    return std::max({std::abs(parts.x - third), std::abs(parts.y - third),
                     std::abs(parts.z - third)}) <= most * third;
}

// What a settled gas comes to: its pressure and its speeds.
void averages(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const particles::ParticleWorld3D& then = *from.worlds.particles();
    const particles::ParticleWorld3D& now = *to.worlds.particles();
    const particles::ParticleSettings3D& settings = then.particle_settings();
    const auto& all = now.particles();
    const particles::Particle3D& one = all.front();
    const collide::Aabb3& box = settings.bounds;
    const Real temperature = particles::temperature3d(then.particles());
    const Vec3 wide = box.max - box.min;
    const Real area = Real{2} * (wide.x * wide.y + wide.y * wide.z + wide.z * wide.x);
    // The formula holds in a box that is many balls wide and not crowded (thermo.hpp).
    const Real ball = Real{4} / 3 * std::numbers::pi_v<Real> * one.radius * one.radius * one.radius;
    const bool roomy =
        ball * static_cast<Real>(all.size()) <= Real{0.04} * (wide.x * wide.y * wide.z) &&
        std::min({wide.x, wide.y, wide.z}) >= Real{16} * one.radius;
    const auto known = particles::settled_pressure3d(all.size(), one.radius, box, temperature);
    if (known && roomy && time > Real{0} && every_way(then.particles()))
    {
        // By chance each ball has met the walls of each direction about once more or less than
        // it would on average. Twice what that comes to, and 3 % for the formula.
        const Real bounce =
            std::sqrt(Real{2} * std::numbers::pi_v<Real> * one.mass * temperature);
        const Real scatter = std::sqrt(Real{3} * static_cast<Real>(all.size())) * bounce /
                             (area * time);
        constexpr const char* name = "Wall pressure, average so far";
        out.push_back({name,
                       "So many balls of this size and temperature press on a box by the "
                       "equation of Carnahan and Starling.",
                       name, dimension::pressure,
                       (total(now.wall_impulse()) - total(then.wall_impulse())) / (area * time),
                       *known, Real{2} * scatter + *known * Real{0.03}});
    }
    const Real mixed = Real{5} * particles::mean_free_time3d(all.size(), one.mass, one.radius, box,
                                                             temperature);
    if (time >= mixed && every_way(all))
    {
        constexpr Real share = particles::settled_slow_fraction3d;
        constexpr const char* name = "Slower than the rms speed";
        out.push_back({name,
                       "The share of them. Balls that have met often enough have the speeds of Maxwell "
                       "and Boltzmann, and the root mean square is one of these.",
                       name, dimension::none, particles::slow_fraction3d(all), share,
                       Real{2} * std::sqrt(share * (Real{1} - share) /
                                           static_cast<Real>(all.size()))});
    }
}

void gas(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const particles::ParticleWorld3D& now = *to.worlds.particles();
    if (!left_alone(now.particle_settings()) || now.particles().empty())
    {
        return;
    }
    if (is_gas(now))
    {
        averages(from, to, time, out);
    }
    const bool keeps = loses_nothing(now.particle_settings());
    out.push_back(energy(from, to, Real{0},
                         keeps ? "Nothing is lost when a ball bounces off another or off a wall."
                               : "Every bounce turns some of it into heat, and none comes back.",
                         keeps));
}

void solids(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const rigid::Rigid3DSettings& settings = from.worlds.rigid()->settings();
    const auto& then = from.worlds.rigid()->bodies();
    const auto& now = to.worlds.rigid()->bodies();
    if (then.empty())
    {
        return;
    }
    const bool free = settings.ground.empty();
    const bool alone = free && then.size() == 1;
    if (none(settings.torque))
    {
        out.push_back(energy(from, to, moving_energy(then) + moving_energy(now),
                             alone ? "It touches nothing, so nothing is lost."
                                   : "Contacts can turn it into heat, and none comes back.",
                             alone));
    }
    if (free)
    {
        // Contacts push both ways, so the whole of it falls as one point does.
        Real mass = 0;
        for (const rigid::RigidBody3D& b : then)
        {
            mass += b.mass;
        }
        const Vec3 pull = settings.gravity * mass + settings.force * static_cast<Real>(then.size());
        out.push_back(momentum(to, whole(from.readouts, momentum_label) + pull * time,
                               none(pull) ? "Bodies that only touch each other keep it between "
                                            "them."
                                          : "It grows by the pull on all of them, and by nothing "
                                            "else.",
                               moving(then) + moving(now)));
    }
    if (free && none(settings.gravity) && none(settings.force))
    {
        out.push_back(vector_answer(
            turning_name, turning_label, dimension::angular_momentum, to,
            whole(from.readouts, turning_label) +
                settings.torque * (static_cast<Real>(then.size()) * time),
            none(settings.torque) ? "Nothing outside turns them, so it stays."
                                  : "It grows by the torque on all of them, and by nothing else.",
            turning(then) + turning(now)));
    }
}

void sprung(const Moment& from, const Moment& to, std::vector<Answer>& out)
{
    const springs::SpringWorld3D& then = *from.worlds.springs();
    if (then.bodies().empty())
    {
        return;
    }
    const auto& all = then.network().springs();
    const bool keeps = std::all_of(all.begin(), all.end(),
                                   [](const auto& s) { return s.damping == Real{0}; });
    const auto& now = to.worlds.springs()->bodies();
    out.push_back(energy(from, to, moving_energy(then.bodies()) + moving_energy(now),
                         keeps ? "Springs without damping give back all that they take."
                               : "Damping turns it into heat, and none comes back.",
                         keeps));
    out.push_back(momentum(to, whole(from.readouts, momentum_label),
                           "A spring pulls its two ends equally, so it stays.",
                           moving(then.bodies()) + moving(now)));
}

void driven(const Moment& from, const Moment& to, std::vector<Answer>& out)
{
    if (from.worlds.cars()->cars().empty())
    {
        return;
    }
    constexpr const char* label = "Energy balance";
    Real size = 0;
    for (const char* part : {"Kinetic energy", "Potential energy", "Drive work", "Road heat",
                             "Brake heat"})
    {
        size += std::abs(number(to.readouts, part));
    }
    out.push_back({label,
                   "What the cars have, and what became heat, less the work of their engines.",
                   label, dimension::energy, number(to.readouts, label),
                   number(from.readouts, label), Real{0}, false, size});
}

// "#2: Water depth", see channel_name().
std::string line_of(Id id, const char* what)
{
    return '#' + std::to_string(id) + ": " + what;
}
constexpr const char* depth_name = "Water depth";

// A tank that empties through one hole: v = sqrt(2 g h / (1 + K r^4)) at the jet, where r is how
// much narrower than the bore it is, so the root of the depth over the outlet falls evenly
// (Torricelli). The moment that the water in the hole needs to get going is left out, so there is
// no answer where that counts: for a hole that is wide or long beside its tank.
void emptying(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    const pipes::PipeWorld& start = *from.worlds.pipes();
    if (start.vessels().size() != 1 || start.pipes().size() != 1)
    {
        return;
    }
    const pipes::Vessel& tank = start.vessels().front();
    const pipes::Pipe& hole = start.pipes().front();
    if (tank.kind != pipes::VesselKind::Tank || tank.inflow != Real{0} ||
        hole.from.vessel != 0 || hole.to.vessel != pipes::kOutside ||
        hole.wall_friction != Real{0} || hole.opening != Real{1} || hole.has_pump())
    {
        return;
    }
    const Real outlet = hole.to.height - tank.elevation; // over the floor
    const Real level = std::min(tank.level, tank.height); // the rest runs over at once
    const Real over = level - outlet;
    if (!(over > Real{0}) || !(level > hole.from.height))
    {
        return;
    }
    const Real g = start.pipe_settings().gravity;
    const Real jet = hole.jet_diameter > Real{0} ? hole.jet_diameter : hole.diameter;
    const Real narrower = (jet / hole.diameter) * (jet / hole.diameter);
    const Real speed = std::sqrt(2 * g / (1 + hole.loss * narrower * narrower)); // over 1 m
    const Real fall = std::numbers::pi_v<Real> * jet * jet / (8 * tank.area) * speed;
    const Real going = hole.length * narrower * speed / (g * std::sqrt(over)); // s
    if (!(2 * fall * going < Real{1e-3} * std::sqrt(over)))
    {
        return;
    }
    const Real root = std::max(std::sqrt(over) - fall * time, Real{0});
    const Real known = std::max(outlet + root * root, hole.from.height);
    Answer answer{depth_name,
                  "The speed of the water in a hole goes with the root of the depth over it "
                  "(Torricelli), so the depth falls ever more slowly. The moment before the water "
                  "gets going is left out. How far they are apart is a part of the depth at the "
                  "start.",
                  line_of(to.worlds.ids(EntityKind::Body).front(), depth_name), dimension::length,
                  to.worlds.pipes()->vessels().front().level, known};
    answer.whole = level;
    out.push_back(std::move(answer));
}

void plumbed(const Moment& from, const Moment& to, Real time, std::vector<Answer>& out)
{
    if (from.worlds.pipes()->vessels().empty())
    {
        return;
    }
    emptying(from, to, time, out);
    const auto balance = [&](const char* label, const scenario::Dimension& of, const char* reason,
                             std::initializer_list<const char*> parts) {
        Real size = 0;
        for (const char* const part : parts)
        {
            size += std::abs(number(to.readouts, part));
        }
        out.push_back({label, reason, label, of, number(to.readouts, label),
                       number(from.readouts, label), Real{0}, false, size});
    };
    balance("Water balance", dimension::volume,
            "The water that is there and that left, less the water that came.",
            {"Water in tanks", "Water from outside", "Water that left"});
    balance("Energy balance", dimension::energy,
            "What the water has, and what became heat or left with it, less the work of the pumps.",
            {"Kinetic energy", "Potential energy", "Pump work", "Energy brought", "Friction heat",
             "Stopped water", "Lost by the step"});
}
} // namespace

std::vector<Answer> known_answers(const Moment& from, const Moment& to)
{
    std::vector<Answer> out;
    const Worlds& now = to.worlds;
    if (from.worlds.type() != now.type())
    {
        return out;
    }
    const Real time = now.elapsed_time() - from.worlds.elapsed_time();
    if (now.nbody() != nullptr && !now.nbody()->bodies().empty())
    {
        gravity(from, to, time, out);
    }
    else if (now.charges() != nullptr && !now.charges()->particles().empty())
    {
        charged(from, to, time, out);
    }
    else if (now.particles() != nullptr)
    {
        gas(from, to, time, out);
    }
    else if (now.rigid() != nullptr)
    {
        solids(from, to, time, out);
    }
    else if (now.springs() != nullptr)
    {
        sprung(from, to, out);
    }
    else if (now.cars() != nullptr)
    {
        driven(from, to, out);
    }
    else if (now.pipes() != nullptr)
    {
        plumbed(from, to, time, out);
    }
    std::erase_if(out, [](const Answer& a) {
        return !std::isfinite(a.measured) || !std::isfinite(a.known) || !std::isfinite(a.chance);
    });
    return out;
}

std::vector<scenario::Quantity> of_things(const Worlds& worlds)
{
    std::vector<scenario::Quantity> out;
    const pipes::PipeWorld* const water = worlds.pipes();
    if (water == nullptr)
    {
        return out;
    }
    std::size_t tanks = 0;
    for (std::size_t i = 0; i < water->vessels().size() && tanks < most_lines; ++i)
    {
        if (water->vessels()[i].kind == pipes::VesselKind::Tank)
        {
            out.push_back(scenario::scalar(line_of(worlds.ids(EntityKind::Body)[i], depth_name),
                                           dimension::length, water->vessels()[i].level));
            ++tanks;
        }
    }
    for (std::size_t i = 0; i < std::min(water->pipes().size(), most_lines); ++i)
    {
        out.push_back(scenario::scalar(line_of(worlds.ids(EntityKind::Spring)[i], "Flow"),
                                       dimension::volume_flow, water->pipes()[i].flow));
    }
    return out;
}

std::string channel_name(const std::string& channel, const Timeline& run)
{
    const std::size_t end = channel.find(':');
    Id id = no_id;
    if (channel.empty() || channel.front() != '#' || end == std::string::npos ||
        std::from_chars(channel.data() + 1, channel.data() + end, id).ptr != channel.data() + end)
    {
        return channel;
    }
    std::string name = run.label(id);
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring})
    {
        const std::vector<Id>& all = run.worlds().ids(kind);
        if (std::any_of(all.begin(), all.end(),
                        [&](Id other) { return other != id && run.label(other) == name; }))
        {
            name += " (" + run.plain_label(id) + ')';
            break;
        }
    }
    return name + channel.substr(end);
}

std::string apart_text(const Answer& a)
{
    const Real apart = a.apart();
    if (apart == Real{0})
    {
        return "0";
    }
    if (only_rounding(a))
    {
        return "rounding";
    }
    if (a.at_most && apart < Real{0})
    {
        return "below it";
    }
    if (a.too_early())
    {
        return "too early";
    }
    if (std::abs(apart) <= a.chance)
    {
        return "within chance";
    }
    const std::string sign = apart > Real{0} ? "+" : "";
    // A percentage of next to nothing says nothing.
    constexpr Real small = 1e-6;
    const Real whole = a.whole > Real{0} ? a.whole : std::abs(a.known);
    if (whole > small * a.size)
    {
        return sign + scenario::format_number(apart / whole * 100, 3) + " %";
    }
    return sign + scenario::format_number(apart, 3);
}

Real farthest(const std::vector<Real>& apart)
{
    Real most = 0;
    for (const Real value : apart)
    {
        most = std::isfinite(value) ? std::max(most, std::abs(value)) : most;
    }
    return most;
}

std::string known_channel(const std::string& channel)
{
    return channel + ", known";
}

std::string apart_channel(const std::string& channel)
{
    return channel + ", apart";
}

bool beside_another(const std::string& channel)
{
    return channel.ends_with(known_channel({})) || channel.ends_with(apart_channel({}));
}

std::vector<scenario::Quantity> with_answers(std::vector<scenario::Quantity> readouts,
                                             const std::vector<Answer>& answers)
{
    const auto add = [&readouts](const std::string& label, const Answer& a, Real value) {
        readouts.push_back(scenario::scalar(label, a.dimension, value));
    };
    for (const Answer& a : answers)
    {
        const bool there = std::any_of(readouts.begin(), readouts.end(), [&a](const auto& row) {
            return row.label == a.channel || row.label + " magnitude" == a.channel;
        });
        if (!there)
        {
            add(a.channel, a, a.measured);
        }
        add(known_channel(a.channel), a, a.known);
        if (!a.at_most && a.chance == Real{0})
        {
            add(apart_channel(a.channel), a, only_rounding(a) ? Real{0} : a.apart());
        }
    }
    return readouts;
}

SpeedRecord::SpeedRecord(const Worlds& from)
{
    const particles::ParticleWorld3D* world = from.particles();
    if (world == nullptr || !is_gas(*world) || !every_way(world->particles()))
    {
        return;
    }
    mass_ = world->particles().front().mass;
    temperature_ = particles::temperature3d(world->particles());
    // Hardly one in 10,000 is faster than that in a settled gas.
    const Real top = std::sqrt(Real{22} * temperature_ / mass_);
    top_ = std::isfinite(top) ? top : Real{0};
}

void SpeedRecord::record(std::uint64_t tick, const Worlds& worlds)
{
    if (!counts() || worlds.particles() == nullptr ||
        (!counts_.empty() && tick <= counts_.back().tick))
    {
        return;
    }
    if (counts_.size() >= most)
    {
        std::size_t kept = 0;
        for (std::size_t i = 0; i < counts_.size(); i += 2)
        {
            std::swap(counts_[kept++], counts_[i]);
        }
        counts_.resize(kept);
    }
    counts_.push_back(
        {tick, particles::count_speeds3d(worlds.particles()->particles(), top_, bars)});
}

void SpeedRecord::forget_after(std::uint64_t tick)
{
    while (!counts_.empty() && counts_.back().tick > tick)
    {
        counts_.pop_back();
    }
}

std::optional<SpeedRecord::Spread> SpeedRecord::at(std::uint64_t tick) const
{
    if (!counts() || counts_.empty() || counts_.front().tick > tick)
    {
        return std::nullopt;
    }
    const std::uint64_t begin = counts_.front().tick + (tick - counts_.front().tick) / 3;
    Spread spread;
    spread.width = top_ / static_cast<Real>(bars);
    std::vector<std::size_t> sums(bars + 1, 0);
    std::size_t all = 0;
    // The last one up to `tick` counts always, so there is one.
    for (auto count = counts_.rbegin(); count != counts_.rend(); ++count)
    {
        if (count->tick > tick)
        {
            continue;
        }
        if (all > 0 && count->tick < begin)
        {
            break;
        }
        spread.last = all == 0 ? count->tick : spread.last;
        spread.first = count->tick;
        for (std::size_t i = 0; i < sums.size(); ++i)
        {
            sums[i] += count->balls[i];
            all += count->balls[i];
        }
    }
    spread.measured.reserve(bars);
    for (std::size_t i = 0; i < bars; ++i)
    {
        spread.measured.push_back(static_cast<Real>(sums[i]) / static_cast<Real>(all));
    }
    spread.known.reserve(bars * finer + 1);
    for (std::size_t i = 0; i <= bars * finer; ++i)
    {
        const Real speed = spread.width * static_cast<Real>(i) / static_cast<Real>(finer);
        spread.known.push_back(particles::settled_speeds3d(speed, mass_, temperature_) *
                               spread.width);
    }
    return spread;
}
} // namespace malloy::scene
