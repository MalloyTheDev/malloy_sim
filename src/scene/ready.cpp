#include <malloy/scene/ready.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <span>
#include <utility>

#include <malloy/cars/real_cars.hpp>
#include <malloy/math/mat3.hpp>
#include <malloy/math/quat.hpp>
#include <malloy/nbody/orbit.hpp>
#include <malloy/pipes/measures.hpp>
#include <malloy/scene/forecast.hpp>

namespace malloy::scene
{
using math::Vec3;
using scenario::EntityKind;
using scenario::Object;
using scenario::ObjectKind;
using scenario::ScenarioType;

namespace
{
constexpr Real pi = 3.14159265358979323846;

// --- What there is ---

constexpr const char* real_car_note =
    " Weight with its driver and the drags as the US EPA publishes them. The push, the power at "
    "the road, the turning mass and the grip are guesses, the same for every car.";

// A body in space, against the heaviest one. The shares are those of the Solar System, in
// round numbers: Earth, Mars, Venus, Saturn, Uranus and the Moon, each against the Sun.
struct Heavenly
{
    const char* id;
    const char* name;
    const char* group;
    Real share;
    const char* note;
};
constexpr std::array heavenly{
    Heavenly{"ocean_world", "Ocean world", "Worlds", 3.0e-6,
             "As heavy beside the heaviest body here as the Earth is beside the Sun."},
    Heavenly{"red_world", "Red world", "Worlds", 3.2e-7,
             "As heavy beside the heaviest body here as Mars is beside the Sun."},
    Heavenly{"cloud_world", "Cloud world", "Worlds", 2.4e-6,
             "As heavy beside the heaviest body here as Venus is beside the Sun."},
    Heavenly{"ringed_giant", "Ringed giant", "Worlds", 2.9e-4,
             "As heavy beside the heaviest body here as Saturn is beside the Sun. The ring is "
             "only drawn."},
    Heavenly{"ice_giant", "Ice giant", "Worlds", 4.4e-5,
             "As heavy beside the heaviest body here as Uranus is beside the Sun."},
    Heavenly{"star", "Star", "Stars", 1.0,
             "As heavy as the heaviest body here. The two then go round each other."},
    Heavenly{"moon", "Moon", "Small bodies", 3.7e-8,
             "As heavy beside the heaviest body here as the Moon is beside the Sun. It goes round "
             "the selected body."},
    Heavenly{"comet", "Comet", "Small bodies", 1.0e-15,
             "Too light to pull on anything. It starts with half the speed of a round path, so it "
             "falls in close and comes back."},
};
constexpr Real comet_speed = 0.5; // of a round path

struct Piece
{
    const char* id;
    const char* name;
    Real grade;
    const char* note;
};
constexpr Real piece_length = 100.0; // m
constexpr std::array pieces{
    Piece{"level_road", "Level road", 0.0, "100 m, at the end of the road."},
    Piece{"uphill", "Uphill", 0.05, "100 m that climb 5 m, at the end of the road."},
    Piece{"downhill", "Downhill", -0.05, "100 m that fall 5 m, at the end of the road."},
    Piece{"steep_hill", "Steep hill", 0.12, "100 m that climb 12 m, at the end of the road."},
};

// --- Values ---

Object blank(ObjectKind kind)
{
    Object made{kind, {}};
    for (const scenario::Field& field : scenario::fields(kind))
    {
        made.values.insert(made.values.end(), field.count, field.start);
    }
    for (const char* const direction : {"axisx", "nx"})
    {
        if (const std::span<Real> at = scenario::values_of(made, direction); !at.empty())
        {
            at.back() = Real{1};
        }
    }
    return made;
}

void set(Object& object, std::string_view field, std::initializer_list<Real> values)
{
    const std::span<Real> at = scenario::values_of(object, field);
    std::copy(values.begin(), values.end(), at.begin());
}
void set(Object& object, std::string_view field, const Vec3& v)
{
    set(object, field, {v.x, v.y, v.z});
}

// With three digits, as a person would have typed it. A place keeps more.
Real plain(Real value, int digits = 3)
{
    std::array<char, 64> text{};
    const auto written = std::to_chars(text.data(), text.data() + text.size(), value,
                                       std::chars_format::general, digits);
    Real rounded = value;
    std::from_chars(text.data(), written.ptr, rounded);
    return rounded;
}

// A pump with this on its nameplate, each value in an order in which it can be set by itself.
std::vector<std::pair<const char*, Real>> pump_values()
{
    pipes::Pipe rated;
    pipes::fit_pump(rated, 20.0, 0.003, 0.6); // m, m3/s
    return {{"pump_flow", rated.pump_flow},
            {"pump_best_flow", rated.pump_best_flow},
            {"pump_exponent", rated.pump_exponent},
            {"pump_efficiency", rated.pump_efficiency},
            {"pump_head", plain(rated.pump_head)}};
}
Vec3 plain(const Vec3& v) { return Vec3{plain(v.x, 6), plain(v.y, 6), plain(v.z, 6)}; }
// The same for a thing of that size, which may be far out: good to a hundredth of it.
Vec3 plain(const Vec3& v, Real size)
{
    const auto digits = [size](Real x) {
        const Real more = std::log10(std::abs(x) / size) + Real{3};
        return static_cast<int>(more > Real{6} ? std::min(std::ceil(more), Real{17}) : Real{6});
    };
    return Vec3{plain(v.x, digits(v.x)), plain(v.y, digits(v.y)), plain(v.z, digits(v.z))};
}

// The one in the middle of those above 0, or `otherwise` when there is none.
Real middle_of(std::vector<Real> values, Real otherwise)
{
    std::erase_if(values, [](Real v) { return !(v > Real{0}) || !math::is_finite(v); });
    if (values.empty())
    {
        return otherwise;
    }
    const auto half = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), half, values.end());
    return *half;
}

// `f(one)` of each of a list.
template <typename List, typename F>
std::vector<Real> each(const List& list, F&& f)
{
    std::vector<Real> out;
    out.reserve(list.size());
    for (const auto& one : list)
    {
        out.push_back(f(one));
    }
    return out;
}

// The middle one of what the things say that the run began with, or `otherwise`. Not of those
// that are there now, or what somebody adds would be the measure of what they add next.
template <typename F>
Real usual(const Timeline& run, Real otherwise, F&& f)
{
    return middle_of(each(run.start().things, [&](const Thing& one) { return f(one.object); }),
                     otherwise);
}
// The size of a field, whatever its sign or direction, and 0 for a kind that has none.
Real size_of(const Object& object, std::string_view field)
{
    Real sum{0};
    for (const Real v : scenario::values_of(object, field))
    {
        sum = std::hypot(sum, v);
    }
    return sum;
}
Real usual(const Timeline& run, std::string_view field, Real otherwise)
{
    return usual(run, otherwise, [&](const Object& object) { return size_of(object, field); });
}

// "Crate", or "Crate 2" when something is called that already.
std::string free_name(const Timeline& run, const std::string& name)
{
    const Names& names = run.names();
    const auto taken = [&](const std::string& wanted) {
        return std::any_of(names.begin(), names.end(),
                           [&](const auto& known) { return known.second == wanted; });
    };
    std::string free = name;
    for (std::size_t n = 2; taken(free); ++n)
    {
        free = name + ' ' + std::to_string(n);
    }
    return free;
}

// --- Solid bodies ---

// How far a solid body reaches from its middle along each axis of the world.
Vec3 reach(const rigid::RigidBody3D& body)
{
    if (body.half_extents.x == Real{0} && body.half_extents.y == Real{0} &&
        body.half_extents.z == Real{0})
    {
        return Vec3{body.radius, body.radius, body.radius};
    }
    const math::Mat3 turned = math::to_mat3(body.orientation);
    std::array<Real, 3> out{};
    for (int row = 0; row < 3; ++row)
    {
        out[static_cast<std::size_t>(row)] =
            std::abs(math::element(turned, row, 0)) * body.half_extents.x +
            std::abs(math::element(turned, row, 1)) * body.half_extents.y +
            std::abs(math::element(turned, row, 2)) * body.half_extents.z;
    }
    return Vec3{out[0], out[1], out[2]};
}

// And how far along a direction.
Real reach_along(const Vec3& half, bool ball, const Vec3& n)
{
    return ball ? half.x
                : std::abs(n.x) * half.x + std::abs(n.y) * half.y + std::abs(n.z) * half.z;
}

// From `at` straight up as far as it takes to be clear of the floor and of every other body,
// by the boxes round them.
Vec3 raised(const rigid::Rigid3DWorld& world, const Vec3& up, Vec3 at, const Vec3& half, bool ball)
{
    for (const collide::Plane3& plane : world.settings().ground)
    {
        const Real missing =
            plane.offset + reach_along(half, ball, plane.normal) - math::dot(plane.normal, at);
        const Real climb = math::dot(plane.normal, up);
        if (missing > Real{0})
        {
            // Out of a wall it goes sideways.
            at += climb > Real{0.1} ? up * (missing / climb) : plane.normal * missing;
        }
    }
    // Going up, it never comes back to one that it has passed, so each body lifts it at most
    // once. The count says so as well.
    bool moved = true;
    for (std::size_t lifts = 0; moved && lifts <= world.bodies().size(); ++lifts)
    {
        moved = false;
        for (const rigid::RigidBody3D& other : world.bodies())
        {
            const Vec3 both = reach(other) + half;
            const Vec3 apart = at - other.position;
            // The least way up after which they are apart along one of the axes.
            Real lift = std::numeric_limits<Real>::infinity();
            const std::array<std::array<Real, 3>, 3> axes{{{both.x, apart.x, up.x},
                                                           {both.y, apart.y, up.y},
                                                           {both.z, apart.z, up.z}}};
            bool clear = false;
            // What touches can be nearer by a rounding error, which grows with the distance
            // from the origin, and may stay.
            const Real slack = Real{16} * std::numeric_limits<Real>::epsilon() *
                               (math::length(at) + math::length(other.position));
            for (const auto& [together, from, rise] : axes)
            {
                clear = clear || std::abs(from) >= together * Real{1 - 1e-9} - slack;
                if (std::abs(rise) > Real{1e-6})
                {
                    lift = std::min(lift, (rise > Real{0} ? together - from : together + from) /
                                              std::abs(rise));
                }
            }
            if (!clear && math::is_finite(lift))
            {
                at += up * lift;
                moved = true;
            }
        }
    }
    return at;
}

struct Measures
{
    Real size{1.0};    // across
    Real density{1.0}; // of mass
};

// One meter, and as heavy as wood. Without units it is what the run began with.
Measures measures(const Timeline& run)
{
    if (run.start().units == Units::SI)
    {
        return {1.0, 500.0};
    }
    const auto widest = [](const Object& body) {
        Real most = size_of(body, "radius");
        for (const Real half : scenario::values_of(body, "hx"))
        {
            most = std::max(most, half);
        }
        return Real{2} * most;
    };
    const auto density = [](const Object& body) {
        const std::span<const Real> half = scenario::values_of(body, "hx");
        const Real volume = half.size() == 3
                                ? Real{8} * half[0] * half[1] * half[2]
                                : Real{4} / Real{3} * pi * std::pow(size_of(body, "radius"), 3);
        return volume > Real{0} ? size_of(body, "mass") / volume : Real{0};
    };
    return {usual(run, 1.0, widest), usual(run, 1.0, density)};
}

Object box_of(const Measures& m, const Vec3& half, Real density)
{
    Object box = blank(ObjectKind::Box3);
    const Vec3 h{plain(half.x * m.size), plain(half.y * m.size), plain(half.z * m.size)};
    set(box, "hx", h);
    set(box, "mass", {plain(Real{8} * h.x * h.y * h.z * density * m.density)});
    return box;
}

Object ball_of(const Measures& m, Real radius, Real density)
{
    Object ball = blank(ObjectKind::Sphere3);
    const Real r = plain(radius * m.size);
    set(ball, "radius", {r});
    set(ball, "mass", {plain(Real{4} / Real{3} * pi * r * r * r * density * m.density)});
    return ball;
}

// A plane under all there is, or beside it.
Object plane_of(const rigid::Rigid3DWorld& world, const Vec3& normal, Real gap)
{
    Real offset = std::numeric_limits<Real>::infinity();
    for (const rigid::RigidBody3D& body : world.bodies())
    {
        const bool ball = body.half_extents.x == Real{0};
        offset = std::min(offset, math::dot(normal, body.position) -
                                      reach_along(reach(body), ball, normal));
    }
    Object plane = blank(ObjectKind::Plane3);
    set(plane, "nx", normal);
    // Rounded away from them, so that none starts in the ground.
    const Real wanted = offset - gap;
    const Real step = std::pow(Real{10}, std::floor(std::log10(std::abs(wanted))) - Real{5});
    // (A rounding error of the sum above is no step.)
    const Real round = plain(std::floor(wanted / step + Real{1e-6}) * step, 7);
    set(plane, "offset",
        {!math::is_finite(offset) ? -gap : round - wanted <= Real{1e-6} * step ? round : wanted});
    return plane;
}

// --- Points in space ---

// Half of how far the things are from their middle, as the run began.
Real spacing_of(const Timeline& run)
{
    const std::vector<Thing>& things = run.start().things;
    Vec3 middle{};
    Real count{0};
    const auto place = [](const Object& object) {
        const std::span<const Real> at = scenario::values_of(object, "px");
        return at.size() == 3 ? std::optional{Vec3{at[0], at[1], at[2]}} : std::nullopt;
    };
    for (const Thing& thing : things)
    {
        if (const std::optional<Vec3> at = place(thing.object))
        {
            middle += *at;
            count += Real{1};
        }
    }
    middle = count > Real{0} ? middle / count : middle;
    return plain(usual(run, 2.0, [&](const Object& object) {
                     const std::optional<Vec3> at = place(object);
                     return at ? math::distance(*at, middle) : Real{0};
                 }) *
                 Real{0.5});
}

// From a place along x until nothing is nearer than `gap` to it, or to any of so many that
// begin there and are as far apart along z.
Vec3 clear_of(const std::vector<Vec3>& places, Vec3 at, Real gap, int many = 1)
{
    // What each of them keeps free of the line along x, by where it begins.
    std::vector<std::pair<Real, Real>> taken;
    for (const Vec3& p : places)
    {
        for (int i = 0; i < many; ++i)
        {
            const Real aside = std::hypot(p.y - at.y, p.z - at.z - gap * static_cast<Real>(i));
            if (aside < gap * Real{1 - 1e-9})
            {
                const Real half = std::sqrt(gap * gap - aside * aside);
                taken.emplace_back(p.x - half, p.x + half);
            }
        }
    }
    std::sort(taken.begin(), taken.end());
    for (const auto& [from, to] : taken)
    {
        const bool inside = at.x > from + Real{1e-9} * gap && at.x < to - Real{1e-9} * gap;
        at.x = inside ? to : at.x;
    }
    return at;
}

template <typename Bodies>
std::vector<Vec3> places_of(const Bodies& bodies)
{
    std::vector<Vec3> out;
    out.reserve(bodies.size());
    for (const auto& body : bodies)
    {
        out.push_back(body.position);
    }
    return out;
}

// --- Bodies in space ---

std::size_t heaviest_of(const std::vector<nbody::Body3D>& bodies)
{
    const auto most =
        std::max_element(bodies.begin(), bodies.end(),
                         [](const auto& a, const auto& b) { return a.mass < b.mass; });
    return static_cast<std::size_t>(most - bodies.begin());
}

// How near to a body, on its way round a heavier one, its own pull decides where things go.
Real hill_radius(const nbody::Body3D& body, const nbody::Body3D& heavier)
{
    return math::distance(body.position, heavier.position) *
           std::cbrt(body.mass / (Real{3} * heavier.mass));
}

// Which body decides where things go at a place.
std::optional<std::size_t> holder(const std::vector<nbody::Body3D>& bodies, const Vec3& place)
{
    if (bodies.empty())
    {
        return std::nullopt;
    }
    const std::size_t main = heaviest_of(bodies);
    std::size_t out = main;
    Real least = std::numeric_limits<Real>::infinity();
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const Real hill = hill_radius(bodies[i], bodies[main]);
        if (i != main && bodies[i].mass < bodies[main].mass && hill < least &&
            math::distance(bodies[i].position, place) < Real{0.5} * hill)
        {
            out = i;
            least = hill;
        }
    }
    return out;
}

// What most things go round a body about: the spin of the lighter ones that it holds, or that
// of its own way round the heaviest.
Vec3 axis_about(const std::vector<nbody::Body3D>& bodies, std::size_t center)
{
    const std::size_t main = heaviest_of(bodies);
    const auto turning = [&](std::size_t about, auto&& counts) {
        Vec3 sum{};
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            if (i != about && counts(i))
            {
                sum += math::cross(bodies[i].position - bodies[about].position,
                                   bodies[i].velocity - bodies[about].velocity) *
                       bodies[i].mass;
            }
        }
        return math::normalize(sum);
    };
    const Real near = Real{0.5} * hill_radius(bodies[center], bodies[main]);
    Vec3 axis = turning(center, [&](std::size_t i) {
        return center == main ||
               (bodies[i].mass < bodies[center].mass &&
                math::distance(bodies[i].position, bodies[center].position) < near);
    });
    if (!(math::length(axis) > Real{0}) && center != main)
    {
        axis = turning(main, [&](std::size_t i) { return i == center; });
    }
    return !(math::length(axis) > Real{0}) ? Vec3{0.0, 0.0, 1.0} : axis;
}

// A place for something to go round a body, where no other body comes near: the first free
// distance from `from` on, and another way round for each one that is there.
Vec3 free_round(const std::vector<nbody::Body3D>& bodies, std::size_t center, const Vec3& axis,
                Real from, Real most)
{
    constexpr Real golden = 2.399963229728653; // radians, which never falls into step
    const Vec3& middle = bodies[center].position;
    const std::vector<Real> taken = each(
        bodies, [&](const nbody::Body3D& b) { return math::distance(b.position, middle); });
    Real r = from;
    for (std::size_t tries = 0; tries <= 2 * bodies.size() && r * Real{1.25} < most; ++tries)
    {
        if (std::none_of(taken.begin(), taken.end(),
                         [&](Real other) { return std::abs(other - r) < Real{0.12} * r; }))
        {
            break;
        }
        r *= Real{1.25};
    }
    const Vec3 side = math::normalize(
        math::cross(axis, std::abs(axis.y) < Real{0.8} ? Vec3{0.0, 1.0, 0.0}
                                                       : Vec3{1.0, 0.0, 0.0}));
    const Real angle = golden * static_cast<Real>(bodies.size());
    return middle + plain(math::rotate(math::from_axis_angle(axis, angle), side) * r);
}

// --- The makers, one for each science ---

struct Maker
{
    Timeline& run;
    const Spot& spot;
    Making out{};

    const Worlds& worlds() const { return run.worlds(); }
    Units units() const { return run.start().units; }

    Id add(Object object, const std::string& name)
    {
        const Id id = run.new_id();
        out.changes.emplace_back(Add{Thing{id, name.empty() ? name : free_name(run, name),
                                           std::move(object)}});
        out.first = out.first == no_id ? id : out.first;
        return id;
    }

    void solid(const rigid::Rigid3DWorld& world, std::string_view id)
    {
        const Measures m = measures(run);
        const Vec3 up = up_in(worlds());
        if (id == "floor" || id == "slope" || id == "wall")
        {
            // A slope of 15 degrees, and a wall that is a body's width away.
            const Vec3 aside = math::normalize(
                math::cross(up, std::abs(up.y) < Real{0.8} ? Vec3{0.0, 1.0, 0.0}
                                                           : Vec3{1.0, 0.0, 0.0}));
            const Real lean = id == "slope" ? pi / 12 : Real{0};
            Vec3 normal = lean == Real{0} ? up : up * std::cos(lean) + aside * std::sin(lean);
            normal = id == "wall" ? math::cross(up, aside) : normal; // behind them, as one looks
            add(plane_of(world, normal, id == "wall" ? plain(m.size) : Real{0}),
                id == "floor"   ? "Floor"
                : id == "slope" ? "Slope"
                                : "Wall");
            return;
        }
        const bool ball = id == "ball" || id == "heavy_ball";
        Object body = id == "ball"         ? ball_of(m, 0.5, 1.0)
                      : id == "heavy_ball" ? ball_of(m, 0.3, 16.0)
                      : id == "small_box"  ? box_of(m, Vec3{0.25, 0.25, 0.25}, 1.0)
                      : id == "plank"      ? box_of(m, Vec3{1.0, 0.2, 0.05}, 1.0)
                                           : box_of(m, Vec3{0.5, 0.5, 0.5}, 1.0);
        const std::span<const Real> size =
            scenario::values_of(std::as_const(body), ball ? "radius" : "hx");
        const Vec3 half = ball ? Vec3{size[0], size[0], size[0]} : Vec3{size[0], size[1], size[2]};
        const Vec3 wanted = spot.exact ? spot.at : on_floor(worlds(), spot.at);
        const Vec3 at = raised(world, up, plain(wanted, m.size), half, ball);
        if (id != "tower")
        {
            set(body, "px", at);
            add(std::move(body), id == "ball"         ? "Ball"
                                 : id == "heavy_ball" ? "Heavy ball"
                                 : id == "small_box"  ? "Small box"
                                 : id == "plank"      ? "Plank"
                                                      : "Box");
            return;
        }
        // So far up that each is clear of the one below it, along one of the axes.
        const Vec3 story = up * (Real{2} * half.x /
                                 std::max({std::abs(up.x), std::abs(up.y), std::abs(up.z)}));
        // All of it goes higher when one of them would be in something, which each body does to
        // it at most once.
        Vec3 foot = at;
        bool moved = true;
        for (std::size_t lifts = 0; moved && lifts <= world.bodies().size(); ++lifts)
        {
            moved = false;
            for (int floor = 1; floor < 5 && !moved; ++floor)
            {
                const Vec3 here = foot + story * static_cast<Real>(floor);
                const Vec3 more = raised(world, up, here, half, ball) - here;
                moved = math::length(more) > Real{1e-6} * half.x;
                foot = moved ? raised(world, up, foot + more, half, ball) : foot;
            }
        }
        for (int floor = 0; floor < 5; ++floor)
        {
            set(body, "px", foot + story * static_cast<Real>(floor));
            add(body, {});
        }
    }

    // What an entry of `heavenly` stands for in a scene without units.
    Real share_of_heaviest(const Heavenly& kind) const
    {
        Real heaviest{0}; // that the run began with
        for (const Thing& thing : run.start().things)
        {
            heaviest = std::max(heaviest, size_of(thing.object, "mass"));
        }
        return plain((heaviest > Real{0} ? heaviest : Real{1}) * kind.share);
    }

    void space(const nbody::NBody3DWorld& world, std::string_view id)
    {
        const std::vector<nbody::Body3D>& bodies = world.bodies();
        const nbody::RealBody& sun = nbody::real_bodies().front();
        const nbody::RealBody& earth = *nbody::real_body("earth");
        const nbody::RealBody* const real = units() == Units::SI ? nbody::real_body(id) : nullptr;
        const auto kind = std::find_if(heavenly.begin(), heavenly.end(),
                                       [id](const Heavenly& one) { return id == one.id; });
        const Real mass = real != nullptr          ? real->mass
                          : units() == Units::SI ? plain(sun.mass * kind->share)
                                                 : share_of_heaviest(*kind);
        const std::string name{real != nullptr ? real->name : std::string_view{kind->name}};
        Object body = blank(ObjectKind::Body3);
        set(body, "mass", {mass});
        if (bodies.empty())
        {
            set(body, "px", plain(spot.at));
            add(std::move(body), name);
            return;
        }
        const std::size_t main = heaviest_of(bodies);
        const bool moon = id == "moon";
        // A real one goes as far out as it is, when what it goes round is the real one too.
        const auto stands_for = [&](std::size_t i, const nbody::RealBody& one) {
            return units() == Units::SI && std::abs(bodies[i].mass - one.mass) < one.mass / 20;
        };
        std::size_t center = main;
        Vec3 at = spot.at;
        if (spot.exact)
        {
            center = *holder(bodies, at);
        }
        else if (const std::optional<scenario::Entity> beside = worlds().seat(spot.beside);
                 moon && beside && beside->index != main && bodies[beside->index].mass > mass)
        {
            center = beside->index;
            const Real hill = hill_radius(bodies[center], bodies[main]);
            at = free_round(bodies, center, axis_about(bodies, center),
                            real != nullptr && stands_for(center, earth) ? real->distance
                                                                         : Real{0.2} * hill,
                            Real{0.5} * hill);
        }
        else
        {
            const Vec3& middle = bodies[main].position;
            // With nothing to go by, a year: as far as the Earth is from the Sun, by the mass
            // in the middle. Without units it is one of two thousand steps.
            const Real year = Real{2000} * worlds().dt() / (Real{2} * pi);
            const Real first = units() == Units::SI
                                   ? nbody::astronomical_unit *
                                         std::cbrt(bodies[main].mass / sun.mass)
                                   : std::cbrt(world.nbody_settings().g * bodies[main].mass *
                                               year * year);
            const Real far = middle_of(
                each(bodies, [&](const auto& b) { return math::distance(b.position, middle); }),
                first);
            const Real away = plain(far > Real{0} ? far : Real{1});
            const bool known = real != nullptr && !moon && real->distance > Real{0} &&
                               stands_for(main, sun);
            at = free_round(bodies, main, axis_about(bodies, main),
                            known                          ? real->distance
                            : id == "star" || id == "sun" ? Real{3} * away
                                                           : away,
                            std::numeric_limits<Real>::infinity());
        }
        const nbody::Body3D& round = bodies[center];
        const Vec3 speed = nbody::circular_velocity(round, mass, at, axis_about(bodies, center),
                                                    world.nbody_settings()) -
                           round.velocity;
        const bool comet = id == "comet";
        // Two that are about as heavy share the speed, so that what is in the middle of them
        // moves on as the one did. The push that takes is too small to matter for the rest.
        const bool pair = id == "star" || id == "sun";
        const Real part = pair ? round.mass / (round.mass + mass) : comet ? comet_speed : Real{1};
        set(body, "px", at);
        set(body, "vx", round.velocity + speed * part);
        add(std::move(body), name);
        if (pair)
        {
            out.changes.emplace_back(Push{worlds().ids(EntityKind::Body)[center],
                                          speed * (-part * mass), {}});
        }
    }

    void particle(const particles::ParticleWorld3D& world, std::string_view id)
    {
        const collide::Aabb3& walls = world.particle_settings().bounds;
        const Vec3 wide = walls.max - walls.min;
        const Real side = std::min({wide.x, wide.y, wide.z});
        const auto& all = world.particles();
        const Real most = usual(run, "radius", side / 20);
        const Real factor = id == "big_ball" ? Real{2.5} : Real{1};
        const Real radius = plain(std::min(most * factor, side / 4));
        Object ball = blank(ObjectKind::Particle3);
        set(ball, "radius", {radius});
        // All of one stuff.
        set(ball, "mass", {plain(usual(run, "mass", 1.0) * std::pow(radius / most, 3))});
        if (id == "fast_ball")
        {
            set(ball, "vx", Vec3{plain(Real{5} * usual(run, "vx", side)), 0.0, 0.0});
        }
        const auto between = [radius](Real x, Real low, Real high) {
            return std::min(std::max(x, low + radius), high - radius);
        };
        const auto inside = [&](const Vec3& p) {
            return Vec3{between(p.x, walls.min.x, walls.max.x),
                        between(p.y, walls.min.y, walls.max.y),
                        between(p.z, walls.min.z, walls.max.z)};
        };
        const Vec3 at = inside(plain(spot.at, radius)); // the walls may need more digits than that
        set(ball, "px", at);
        if (std::any_of(all.begin(), all.end(), [&](const auto& p) {
                return math::distance(p.position, at) < p.radius + radius;
            }))
        {
            scenario::place_between_walls(ball, scenario::make_draft(worlds().moment()));
        }
        add(std::move(ball), id == "big_ball"    ? "Big ball"
                             : id == "fast_ball" ? "Fast ball"
                                                 : "Ball");
    }

    void spring(const springs::SpringWorld3D& world, std::string_view id)
    {
        const auto& nodes = world.bodies();
        const Real length = plain(usual(run, "rest_length", spacing_of(run)));
        const Real heavy = plain(usual(run, "mass", 1.0));
        Object joined = blank(ObjectKind::Spring);
        set(joined, "stiffness", {plain(usual(run, "stiffness", 10.0))});
        set(joined, "damping", {plain(usual(run, "damping", 0.0))});
        const auto node = [&](Real mass, const Vec3& at) {
            Object made = blank(ObjectKind::SpringNode3);
            set(made, "mass", {mass});
            set(made, "px", at);
            return made;
        };
        const auto join = [&](Id a, Id b, Real rest) {
            set(joined, "a", {static_cast<Real>(a)});
            set(joined, "b", {static_cast<Real>(b)});
            set(joined, "rest_length", {rest});
            add(joined, {});
        };
        std::vector<Vec3> places = places_of(nodes);
        const Vec3 wanted = plain(spot.at, length);
        const Vec3 free = spot.exact ? wanted
                                     : clear_of(places, wanted, length, id == "chain" ? 5 : 1);
        if (id == "ball" || id == "heavy_ball")
        {
            add(node(id == "ball" ? heavy : plain(Real{10} * heavy), free),
                id == "ball" ? "Ball" : "Heavy ball");
            return;
        }
        if (id == "chain")
        {
            // Along z, where the next chain beside it does not get in the way.
            Id before = no_id;
            for (int link = 0; link < 5; ++link)
            {
                const Id here =
                    add(node(heavy, free + Vec3{0.0, 0.0, length * static_cast<Real>(link)}), {});
                if (before != no_id)
                {
                    join(before, here, length);
                }
                before = here;
            }
            return;
        }
        // A ball on a spring, which is at rest as long as it is and holds on to the selected
        // one, or to the nearest.
        std::optional<std::size_t> held;
        if (const std::optional<scenario::Entity> beside = worlds().seat(spot.beside);
            beside && beside->kind == EntityKind::Body)
        {
            held = beside->index;
        }
        else if (!nodes.empty())
        {
            held = static_cast<std::size_t>(
                std::min_element(places.begin(), places.end(),
                                 [&](const Vec3& a, const Vec3& b) {
                                     return math::distance(a, wanted) < math::distance(b, wanted);
                                 }) -
                places.begin());
        }
        if (!held)
        {
            const Id first = add(node(heavy, wanted), "Ball");
            join(first, add(node(heavy, wanted + Vec3{length, 0.0, 0.0}), {}), length);
            return;
        }
        const Vec3& from = places[*held];
        const Vec3 at =
            spot.exact ? wanted : clear_of(places, from + Vec3{length, 0.0, 0.0}, length);
        const Real rest = math::distance(at, from);
        const Id ball = add(node(heavy, at), "Ball");
        join(worlds().ids(EntityKind::Body)[*held], ball, rest);
    }

    void charge(const charges::Charge3DWorld& world, std::string_view id)
    {
        const std::vector<Vec3> places = places_of(world.particles());
        Object made = blank(ObjectKind::Charge3);
        const Real q = plain(usual(run, "q", 1.0));
        set(made, "mass", {plain(usual(run, "mass", 1.0))});
        set(made, "q", {id == "positive" ? q : id == "negative" ? -q : Real{0}});
        const Real apart = spacing_of(run);
        const Vec3 wanted = plain(spot.at, apart);
        set(made, "px", spot.exact ? wanted : clear_of(places, wanted, apart));
        add(std::move(made), id == "positive"   ? "Positive charge"
                             : id == "negative" ? "Negative charge"
                                                : "Neutral particle");
    }

    void road(const cars::CarWorld& world, std::string_view id)
    {
        for (const Piece& piece : pieces)
        {
            if (id == piece.id)
            {
                Object stretch = blank(ObjectKind::Stretch);
                set(stretch, "length", {piece_length});
                set(stretch, "grade", {piece.grade});
                add(std::move(stretch), piece.name);
                return;
            }
        }
        Object made = blank(ObjectKind::Car);
        std::string name = "Car";
        if (const cars::RealCar* const listed = cars::find_real_car(id))
        {
            const cars::Car car = cars::make_car(*listed);
            set(made, "mass", {car.mass});
            set(made, "turning_mass", {car.turning_mass});
            set(made, "drag_constant", {car.drag_constant});
            set(made, "drag_linear", {car.drag_linear});
            set(made, "drag_square", {car.drag_square});
            set(made, "drive_force", {car.drive_force});
            set(made, "power", {car.power});
            set(made, "grip", {car.grip});
            name = std::string{listed->name};
        }
        // Where no other stands within the length of a car and a half, from there on.
        constexpr Real gap = 7.0;
        Real at = world.road().position(spot.at.x);
        std::vector<Real> taken = each(world.cars(), [](const auto& c) { return c.position; });
        std::sort(taken.begin(), taken.end());
        for (const Real other : taken)
        {
            at = std::abs(other - at) < gap ? other + gap : at;
        }
        set(made, "position", {plain(at, 7)});
        add(std::move(made), name);
    }

    // --- Water ---

    // Everything about a network is in meters, with units or without, since water is the same
    // stuff in both.
    Vec3 place(Id id) const { return motion_of(worlds(), id)->position; }

    Id vessel(ObjectKind kind, const Vec3& at, std::initializer_list<std::pair<const char*, Real>> values,
              const char* name)
    {
        Object made = blank(kind);
        for (const auto& [field, value] : values)
        {
            set(made, field, {value});
        }
        set(made, "elevation", {at.z});
        set(made, "px", {at.x, at.y});
        return add(std::move(made), name);
    }

    // A free place on the ground, near the wanted one, and so high over it. What a hand put
    // somewhere is so high over that place.
    Vec3 ground(Real height) const
    {
        const Vec3 wanted = plain(spot.at);
        if (spot.exact)
        {
            return {wanted.x, wanted.y, wanted.z + height};
        }
        std::vector<Vec3> taken;
        for (const Id id : worlds().ids(EntityKind::Body))
        {
            const Vec3 other = place(id);
            taken.push_back({other.x, other.y, 0.0});
        }
        const Vec3 free = clear_of(taken, {wanted.x, wanted.y, 0.0}, 3.0);
        return {free.x, free.y, pipes::ground_height(worlds().pipes()->vessels()) + height};
    }

    void plumbing(const pipes::PipeWorld& world, std::string_view id)
    {
        using pipes::VesselKind;
        const auto tank_at = [&](const Vec3& at) {
            return vessel(ObjectKind::Tank, at, {{"area", 1.0}, {"height", 1.5}, {"level", 1.0}},
                          "Tank");
        };
        if (id == "tank")
        {
            tank_at(ground(0.0));
            return;
        }
        if (id == "tower")
        {
            vessel(ObjectKind::Tank, ground(20.0), {{"area", 10.0}, {"height", 3.0}, {"level", 2.0}},
                   "Water tower");
            return;
        }
        if (id == "lake" || id == "mains")
        {
            vessel(ObjectKind::Lake, ground(id == "lake" ? Real{0} : Real{41}), {},
                   id == "lake" ? "Lake" : "Town mains");
            return;
        }
        if (id == "junction")
        {
            vessel(ObjectKind::Junction, ground(0.0), {}, "Junction");
            return;
        }

        // The rest are pipes. They start at what is selected, or at what is nearest, and a tank
        // is made for one that has nothing to start at or to go to.
        struct Mouth
        {
            Id vessel{no_id};
            Real height{0.0};  // as the pipe counts it
            Real outside{0.0}; // of an end in the air beside it
            Vec3 at{};
            bool lake{false};
        };
        const Real above = pipes::ground_height(world.vessels()) + 1;
        const auto mouth_of = [&](std::size_t i) {
            const pipes::Vessel& v = world.vessels()[i];
            const Id here = worlds().ids(EntityKind::Body)[i];
            if (v.kind != VesselKind::Lake)
            {
                return Mouth{here, 0.0, v.elevation, place(here)};
            }
            // Where the others are in this lake, or 1 m under its surface. That of a town's main
            // is in the ground.
            const bool first = std::none_of(world.pipes().begin(), world.pipes().end(),
                                            [i](const pipes::Pipe& pipe) {
                                                return pipe.from.vessel == i || pipe.to.vessel == i;
                                            });
            const bool mains = pipes::is_main(world.vessels(), world.pipes(), i);
            const Real mouth =
                v.elevation - (first && !mains
                                   ? Real{1}
                                   : pipes::mouth_depth(world.vessels(), world.pipes(), i));
            return Mouth{here, plain(mouth, 9), mains ? plain(mouth + 1, 9) : std::min(above, mouth),
                         place(here), true};
        };
        const auto nearest = [&](const Vec3& to, Id but, bool tanks_only) {
            std::optional<Mouth> best;
            for (std::size_t i = 0; i < world.vessels().size(); ++i)
            {
                const Mouth one = mouth_of(i);
                if (one.vessel != but &&
                    (!tanks_only || world.vessels()[i].kind == VesselKind::Tank) &&
                    (!best || math::distance(one.at, to) < math::distance(best->at, to)))
                {
                    best = one;
                }
            }
            return best;
        };
        const auto new_tank = [&](const Vec3& at) {
            return Mouth{tank_at(at), 0.0, at.z, at};
        };
        const bool hole = id == "hole";
        std::optional<Mouth> from;
        if (const std::optional<scenario::Entity> beside = worlds().seat(spot.beside);
            beside && beside->kind == EntityKind::Body &&
            (!hole || world.vessels()[beside->index].kind == VesselKind::Tank))
        {
            from = mouth_of(beside->index);
        }
        if (!from)
        {
            from = nearest(spot.at, no_id, hole);
        }
        if (!from)
        {
            from = new_tank(ground(0.0));
        }

        Object pipe = blank(ObjectKind::Pipe);
        set(pipe, "from", {static_cast<Real>(from->vessel)});
        set(pipe, "from_height", {from->height});
        set(pipe, "to", {static_cast<Real>(no_id)}); // the open air
        if (hole)
        {
            constexpr Real width = 0.012;
            const pipes::Pipe cut = pipes::hole({}, {}, width);
            set(pipe, "length", {cut.length});
            set(pipe, "diameter", {cut.diameter});
            set(pipe, "jet_diameter", {cut.jet_diameter});
            set(pipe, "roughness", {cut.roughness});
            set(pipe, "wall_friction", {cut.wall_friction});
            set(pipe, "to_height", {from->outside});
            out.first = add(std::move(pipe), "Hole");
            return;
        }
        if (id == "tap")
        {
            set(pipe, "diameter", {0.015});
            set(pipe, "jet_diameter", {0.01});
            set(pipe, "loss", {3.0});
            set(pipe, "to_height", {from->outside});
            out.first = add(std::move(pipe), "Tap");
            return;
        }
        const bool pump = id == "pump";
        std::optional<Mouth> to = nearest(from->at, from->vessel, false);
        if (!to)
        {
            // Beside it, and on the ground below a town's mains. A pump gets something to lift.
            const Real floor = pump         ? from->at.z + 10
                               : from->lake ? std::min(from->at.z, above - 1)
                                            : from->at.z;
            to = new_tank({from->at.x + 3, from->at.y, floor});
        }
        set(pipe, "length", {plain(std::max(math::distance(from->at, to->at), Real{1}))});
        set(pipe, "loss", {1.0});
        set(pipe, "to", {static_cast<Real>(to->vessel)});
        set(pipe, "to_height", {to->height});
        if (pump)
        {
            for (const auto& [field, value] : pump_values())
            {
                set(pipe, field, {value});
            }
        }
        out.first = add(std::move(pipe), pump ? "Pump" : "Pipe");
    }
};
} // namespace

std::vector<Ready> ready_things(const Timeline& run)
{
    std::vector<Ready> out;
    const auto put = [&](const char* id, const char* name, const char* group, std::string note) {
        out.push_back({id, name, group, std::move(note)});
    };
    switch (run.worlds().type())
    {
    case ScenarioType::Rigid3D:
        put("box", "Box", "Solids", "As wide as most things here. In a scene with units 1 m, and "
                                    "as heavy as wood, 500 kg for each cubic meter.");
        put("small_box", "Small box", "Solids", "Half as wide as the box, of the same stuff.");
        put("ball", "Ball", "Solids", "As wide as the box, and solid, of the same stuff.");
        put("heavy_ball", "Heavy ball", "Solids",
            "Three fifths as wide, and 16 times as heavy for its size, as steel is beside wood.");
        put("plank", "Plank", "Solids", "Twice as long as the box is wide, and thin.");
        put("tower", "Tower", "Solids", "Five boxes, one on the other.");
        put("floor", "Floor", "Ground", "Level, without an end, and under everything here.");
        put("slope", "Slope", "Ground", "Leans by 15 degrees, without an end, and under everything "
                                        "here.");
        put("wall", "Wall", "Ground", "Upright, without an end, and beside everything here.");
        break;
    case ScenarioType::NBody3D:
        if (run.start().units == Units::SI)
        {
            const auto real = [&](std::string_view id, const char* group, std::string note) {
                const nbody::RealBody& one = *nbody::real_body(id);
                out.push_back({std::string{one.id}, std::string{one.name}, group,
                               std::move(note)});
            };
            for (const char* const planet : {"earth", "mercury", "venus", "mars", "jupiter",
                                             "saturn", "uranus", "neptune"})
            {
                real(planet, "Planets",
                     "With its real mass. Beside the Sun it goes as far out as it really is, if "
                     "there is room, and on a round path, which the real one is not quite.");
            }
            real("sun", "Stars",
                 "With its real mass. It and the heaviest body here then go round each other.");
            real("moon", "Small bodies",
                 "With its real mass. It goes round the selected body, and as far from the Earth "
                 "as it really is if there is room.");
            const Heavenly& comet = heavenly.back();
            put(comet.id, comet.name, comet.group, comet.note);
            break;
        }
        for (const Heavenly& kind : heavenly)
        {
            put(kind.id, kind.name, kind.group, kind.note);
        }
        break;
    case ScenarioType::Particles3D:
        put("ball", "Ball", "Balls", "As large and as heavy as most here, and at rest.");
        put("big_ball", "Big ball", "Balls", "Two and a half times as wide, of the same stuff, "
                                             "and at rest.");
        put("fast_ball", "Fast ball", "Balls", "Like the others, and five times as fast.");
        break;
    case ScenarioType::Springs3D:
        put("sprung_ball", "Ball on a spring", "Springs",
            "On a spring from the selected ball, or from the nearest one.");
        put("chain", "Chain", "Springs", "Five balls with a spring between each two.");
        put("ball", "Ball", "Balls", "As heavy as most here, and joined to nothing.");
        put("heavy_ball", "Heavy ball", "Balls", "Ten times as heavy, and joined to nothing.");
        break;
    case ScenarioType::Charges3D:
        put("positive", "Positive charge", "Charges", "As strong and as heavy as most here.");
        put("negative", "Negative charge", "Charges", "As strong and as heavy as most here.");
        put("neutral", "Neutral particle", "Charges", "As heavy as most here, without a charge.");
        break;
    case ScenarioType::Cars:
        put("car", "Ordinary car", "Cars", "A middle-sized car in round numbers, which are all "
                                           "guesses.");
        for (const cars::RealCar& car : cars::real_cars())
        {
            out.push_back({std::string{car.id}, std::string{car.name}, "Cars",
                           std::string{car.listed_as} + '.' + real_car_note});
        }
        for (const Piece& piece : pieces)
        {
            put(piece.id, piece.name, "Road", piece.note);
        }
        break;
    case ScenarioType::Pipes:
        put("tank", "Tank", "Tanks", "1 square meter of ground, 1.5 m high, with 1 m of water.");
        put("tower", "Water tower", "Tanks", "20 m up, 10 square meters of ground, with 2 m of "
                                             "water.");
        put("lake", "Lake", "Supply", "Its surface stays where it is, whatever flows in or out.");
        put("mains", "Town mains", "Supply", "As a lake 41 m up, which is 4 bar at height 0.");
        put("pipe", "Pipe", "Pipes", "50 mm wide and smooth, from the selected thing to the one "
                                     "nearest to it. What its bends lose is a guess.");
        put("pump", "Pump", "Pipes", "In a pipe as the other. It lifts 20 m at 3 L/s, and the rest "
                                     "of its curve is a guess.");
        put("tap", "Tap", "Pipes", "1 m of 15 mm pipe out of the selected thing into the open air, "
                                   "with a guess at what its bends lose.");
        put("hole", "Hole", "Pipes", "12 mm wide with a sharp edge, at the foot of the selected "
                                     "tank.");
        put("junction", "Junction", "Pipes", "Where pipes meet. It holds no water.");
        break;
    case ScenarioType::NBody:
    case ScenarioType::Particles:
    case ScenarioType::Rigid:
    case ScenarioType::Springs:
    case ScenarioType::Charges:
        break; // none of the 2D types fits a scene
    }
    return out;
}

Making make_ready(Timeline& run, std::string_view id, const Spot& spot)
{
    const std::vector<Ready> known = ready_things(run);
    if (!math::is_finite(spot.at) ||
        std::none_of(known.begin(), known.end(), [&](const Ready& one) { return one.id == id; }))
    {
        return {};
    }
    Maker maker{run, spot};
    const Worlds& worlds = run.worlds();
    if (const auto* const solids = worlds.rigid())
    {
        maker.solid(*solids, id);
    }
    else if (const auto* const space = worlds.nbody())
    {
        maker.space(*space, id);
    }
    else if (const auto* const gas = worlds.particles())
    {
        maker.particle(*gas, id);
    }
    else if (const auto* const springs = worlds.springs())
    {
        maker.spring(*springs, id);
    }
    else if (const auto* const charges = worlds.charges())
    {
        maker.charge(*charges, id);
    }
    else if (const auto* const cars = worlds.cars())
    {
        maker.road(*cars, id);
    }
    else if (const auto* const water = worlds.pipes())
    {
        maker.plumbing(*water, id);
    }
    return std::move(maker.out);
}

std::vector<Change> with_pump(const Worlds& worlds, Id pipe)
{
    std::vector<Change> out;
    const std::optional<Object> there = worlds.object(pipe);
    if (there && there->kind == ObjectKind::Pipe &&
        !(scenario::values_of(*there, "pump_head")[0] > Real{0}))
    {
        // Nothing runs back through a pump, so what does is stopped, as its valve would.
        if (scenario::values_of(*there, "flow")[0] < Real{0})
        {
            out.emplace_back(Set{pipe, "flow", {Real{0}}});
        }
        for (const auto& [field, value] : pump_values())
        {
            out.emplace_back(Set{pipe, field, {value}});
        }
    }
    return out;
}

Vec3 up_in(const Worlds& worlds)
{
    const auto* const world = worlds.rigid();
    const Vec3 up = world == nullptr ? Vec3{} : math::normalize(-world->settings().gravity);
    return !(math::length(up) > Real{0}) ? Vec3{0.0, 0.0, 1.0} : up;
}

Vec3 on_floor(const Worlds& worlds, const Vec3& place)
{
    const auto* const world = worlds.rigid();
    if (world == nullptr)
    {
        return place;
    }
    const Vec3 up = up_in(worlds);
    std::optional<Real> highest; // how far up from the place a floor is
    for (const collide::Plane3& plane : world->settings().ground)
    {
        const Real climb = math::dot(plane.normal, up);
        if (climb > Real{0.1})
        {
            const Real rise = (plane.offset - math::dot(plane.normal, place)) / climb;
            highest = highest ? std::max(*highest, rise) : rise;
        }
    }
    return highest ? place + up * *highest : place;
}

std::optional<Id> held_by(const Worlds& worlds, const Vec3& place)
{
    const auto* const world = worlds.nbody();
    const std::optional<std::size_t> out =
        world == nullptr ? std::nullopt : holder(world->bodies(), place);
    return out ? std::optional<Id>{worlds.ids(EntityKind::Body)[*out]} : std::nullopt;
}
} // namespace malloy::scene
