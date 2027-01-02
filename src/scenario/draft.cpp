#include <malloy/scenario/draft.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <sstream>
#include <string_view>
#include <utility>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scenario/load.hpp>

namespace malloy::scenario
{
namespace
{
using math::Real;
using math::Vec3;

constexpr const char* index_note = "Nodes are counted from 0, in the order of the list.";
constexpr const char* axis_note =
    "The direction the body is turned about. Its length does not matter, and 0 0 0 is no "
    "rotation whatever the angle.";
constexpr const char* normal_note =
    "Points out of the solid, into free space. Its length does not matter.";
constexpr const char* offset_note = "How far the plane is from the origin, along its normal.";
constexpr const char* collider_note = "0 is a body that collides with nothing.";
constexpr const char* touching_box_note =
    "Of the one box that it touches other things with, around its balance point and along its "
    "own axes. They change neither its mass nor how it turns.";
constexpr const char* moments_note =
    "About the center of mass. None can be larger than the other two together.";

// Fields that several kinds share.
constexpr Field mass{"Mass", "mass", dimension::mass, 1, 1.0};
constexpr Field position2{"Position (world)", "px py", dimension::length, 2};
constexpr Field velocity2{"Velocity (world)", "vx vy", dimension::velocity, 2};
constexpr Field position3{"Position (world)", "px py pz", dimension::length, 3};
constexpr Field velocity3{"Velocity (world)", "vx vy vz", dimension::velocity, 3};
constexpr Field angle2{"Angle (radians)", "angle", dimension::none};
constexpr Field spin2{"Angular velocity", "omega", dimension::angular_velocity};
constexpr Field axis{"Rotation axis",      "axisx axisy axisz", dimension::none, 3, 0.0,
                     false, axis_note};
constexpr Field angle{"Rotation angle (radians)", "angle", dimension::none};
constexpr Field spin3{"Angular velocity (body frame)", "wx wy wz",
                      dimension::angular_velocity, 3};
constexpr Field charge{"Charge",
                       "q",
                       dimension::charge,
                       1,
                       1.0,
                       false,
                       "Positive, negative, or 0 for a neutral particle."};

constexpr Field body_fields[] = {mass, position2, velocity2};
constexpr Field body3_fields[] = {mass, position3, velocity3};
constexpr Field particle_fields[] = {
    mass, {"Radius", "radius", dimension::length, 1, 0.1}, position2, velocity2};
constexpr Field particle3_fields[] = {
    mass, {"Radius", "radius", dimension::length, 1, 0.1}, position3, velocity3};
constexpr Field charge_fields[] = {mass, charge, position2, velocity2};
constexpr Field charge3_fields[] = {mass, charge, position3, velocity3};
constexpr Field spring_fields[] = {
    {"First node", "a", dimension::none, 1, 0.0, true, index_note},
    {"Second node", "b", dimension::none, 1, 0.0, true, index_note},
    {"Rest length", "rest_length", dimension::length, 1, 1.0},
    {"Stiffness", "stiffness", dimension::stiffness, 1, 10.0},
    {"Damping", "damping", dimension::damping}};
constexpr Field rigid_body_fields[] = {
    mass,
    {"Moment of inertia", "inertia", dimension::inertia, 1, 1.0, false,
     "About the center of mass."},
    {"Radius", "radius", dimension::length, 1, 0.5, false, collider_note},
    {"Center of mass (body frame)", "comx comy", dimension::length, 2},
    position2,
    angle2,
    velocity2,
    spin2};
constexpr Field rigid_static_fields[] = {
    {"Radius", "radius", dimension::length, 1, 0.5, false, collider_note}, position2, angle2};
constexpr Field rigid_box_fields[] = {
    mass,      {"Half-widths (body frame)", "hx hy", dimension::length, 2, 0.5}, position2,
    angle2,    velocity2,
    spin2};
constexpr Field box3_fields[] = {
    mass,      {"Half-widths (body frame)", "hx hy hz", dimension::length, 3, 0.5},
    position3, axis,
    angle,     velocity3,
    spin3};
constexpr Field shape3_fields[] = {
    mass,
    {"Principal moments of inertia (body frame)", "Ix Iy Iz", dimension::inertia, 3, 1.0, false,
     moments_note},
    {"Half-widths (body frame)", "hx hy hz", dimension::length, 3, 0.5, false, touching_box_note},
    position3,
    axis,
    angle,
    velocity3,
    spin3};
constexpr Field sphere3_fields[] = {
    mass,  {"Radius", "radius", dimension::length, 1, 0.5}, position3, axis, angle,
    velocity3, spin3};
constexpr Field rigid_body3_fields[] = {
    mass,
    {"Principal moments of inertia (body frame)", "Ix Iy Iz", dimension::inertia, 3, 1.0,
     false, moments_note},
    {"Radius", "radius", dimension::length, 1, 0.0, false, collider_note},
    position3,
    axis,
    angle,
    velocity3,
    spin3};
constexpr Field ground_fields[] = {
    {"Normal (world)", "nx ny", dimension::none, 2, 0.0, false, normal_note},
    {"Plane offset", "offset", dimension::length, 1, 0.0, false, offset_note}};
constexpr Field plane3_fields[] = {
    {"Normal (world)", "nx ny nz", dimension::none, 3, 0.0, false, normal_note},
    {"Plane offset", "offset", dimension::length, 1, 0.0, false, offset_note}};

// An ordinary car in round numbers, for a new one. malloy/cars/real_cars.hpp has real ones.
constexpr Field car_fields[] = {
    {"Mass", "mass", dimension::mass, 1, 1500.0, false, "Everything that stands on the wheels."},
    {"Turning mass", "turning_mass", dimension::mass, 1, 45.0, false,
     "Wheels and other turning parts, as the extra mass that they are to a change of speed."},
    {"Constant drag", "drag_constant", dimension::force, 1, 120.0, false,
     "The road load is this, plus the drag that grows with the speed, plus the drag that grows "
     "with its square. Coast-down tests publish the three as A, B and C."},
    {"Drag with speed", "drag_linear", dimension::damping, 1, 3.0, false,
     "Published values are often below 0. At the lowest, -2 sqrt(A C), the road load is nothing "
     "at one speed."},
    {"Drag with speed squared", "drag_square", dimension::square_drag, 1, 0.4},
    {"Most push", "drive_force", dimension::force, 1, 6000.0, false,
     "At the road, not at the engine."},
    {"Power at the road", "power", dimension::power, 1, 75000.0, false,
     "What the engine gives less what is lost on the way."},
    {"Speed limit", "speed_limit", dimension::velocity, 1, 0.0, false,
     "The drive holds the car at this speed and never brakes for it. 0 is no limit."},
    {"Grip", "grip", dimension::none, 1, 0.9, false,
     "The hardest stop its tires give on a level road, as a share of gravity."},
    {"Throttle", "throttle", dimension::none, 1, 0.0, false, "From 0 to 1."},
    {"Brake", "brake", dimension::none, 1, 0.0, false, "From 0 to 1."},
    {"Position", "position", dimension::length, 1, 0.0, false, "Along the road, from its start."},
    {"Velocity", "velocity", dimension::velocity, 1, 0.0, false,
     "Along the road. Below 0 it rolls back."}};
constexpr Field stretch_fields[] = {
    {"Length", "length", dimension::length, 1, 100.0, false,
     "Along the road. Each stretch begins where the one before it ends."},
    {"Grade", "grade", dimension::none, 1, 0.0, false, "Rise over run: 0.06 is a climb of 6 %."}};

// Water.
constexpr const char* end_note = "A tank, a junction or a lake, or the open air.";
constexpr const char* end_height_note =
    "Above the floor of a tank, and 0 at a junction. In a lake and in the air it counts from "
    "height 0, and in a lake it has to be under the surface.";
constexpr const char* rough_note =
    "The height of the bumps of the wall: about 0.0000015 m for plastic and 0.000045 m for steel. "
    "At most a twentieth of the width.";
constexpr Field vessel_place{"Place on the ground",
                             "px py",
                             dimension::length,
                             2,
                             0.0,
                             false,
                             "For the picture alone. The water knows only heights."};
constexpr Field elevation_of_floor{"Height of the floor", "elevation", dimension::length};
constexpr Field vessel_inflow{"Filled from outside",
                              "inflow",
                              dimension::volume_flow,
                              1,
                              0.0,
                              false,
                              "Below 0 it is taken out, and only while there is water."};
constexpr Field tank_fields[] = {
    {"Ground area", "area", dimension::area, 1, 1.0, false, "Its walls are upright."},
    {"Height of the rim", "height", dimension::length, 1, 1.0, false,
     "Above the floor. What stands higher runs over."},
    {"Water depth", "level", dimension::length, 1, 0.5},
    elevation_of_floor,
    vessel_inflow,
    vessel_place};
constexpr Field junction_fields[] = {
    {"Height", "elevation", dimension::length}, vessel_inflow, vessel_place};
constexpr Field lake_fields[] = {
    {"Height of the surface", "elevation", dimension::length, 1, 0.0, false,
     "It stays there. For a town's mains, about 10.2 m above the pipe for each bar."},
    vessel_place};
constexpr Field pipe_fields[] = {
    {"Length", "length", dimension::length, 1, 1.0, false,
     "How much water has to be set moving."},
    {"Inside width", "diameter", dimension::length, 1, 0.05},
    {"From", "from", dimension::none, 1, -1.0, true, end_note},
    {"Height where it starts", "from_height", dimension::length, 1, 0.0, false, end_height_note},
    {"To", "to", dimension::none, 1, -1.0, true, end_note},
    {"Height where it ends", "to_height", dimension::length, 1, 0.0, false, end_height_note},
    {"Roughness", "roughness", dimension::length, 1, 0.0000015, false, rough_note},
    {"Wall friction", "wall_friction", dimension::none, 1, 1.0, false,
     "Times what the friction law gives. 0 is a hole in a thin wall."},
    {"Bends and way in", "loss", dimension::none, 1, 0.0, false,
     "Their K, which is how often the energy of the speed is lost: about 0.5 for a plain way in "
     "and 0.3 to 1 for a bend."},
    {"Open share", "opening", dimension::none, 1, 1.0, false,
     "Of a valve or a tap, from 0, shut, to 1. Rough above 0.6."},
    {"Width of the jet", "jet_diameter", dimension::length, 1, 0.0, false,
     "Where it leaves into the air or a tank, if that is narrower than the pipe. 0 is as wide."},
    {"One way", "one_way", dimension::none, 1, 0.0, false,
     "1 is a check valve, which lets nothing back. A pump has one in any case."},
    {"Most lift", "pump_head", dimension::length, 1, 0.0, false,
     "Of a pump, at full speed when nothing flows. 0 is no pump."},
    {"Most flow", "pump_flow", dimension::volume_flow, 1, 0.0, false,
     "Where the pump lifts no more."},
    {"Bend of its curve", "pump_exponent", dimension::none, 1, 2.0, false,
     "From 1 to 20. The lift is the most lift times 1 - (flow / most flow)^this."},
    {"Pump speed", "pump_speed", dimension::none, 1, 1.0, false, "1 is full speed, 0 is off."},
    {"Efficiency", "pump_efficiency", dimension::none, 1, 1.0, false,
     "What the water gets of the power of the shaft, at its best. Real ones have 0.5 to 0.85."},
    {"Best flow", "pump_best_flow", dimension::volume_flow, 1, 0.0, false,
     "Where that is, and at least half of the most flow. 0 is as good at every flow."},
    {"Flow", "flow", dimension::volume_flow, 1, 0.0, false,
     "At this moment. Below 0 it runs from the end to the start."}};

bool same(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

std::string_view first_name(const Field& field)
{
    const std::string_view names{field.names};
    return names.substr(0, names.find(' '));
}

// How many numbers an object of a kind has.
std::size_t value_count(ObjectKind kind)
{
    std::size_t total = 0;
    for (const Field& field : fields(kind))
    {
        total += field.count;
    }
    return total;
}

// The name of the field that holds the value at `at`.
std::string name_at(ObjectKind kind, std::size_t at)
{
    for (const Field& field : fields(kind))
    {
        if (at < field.count)
        {
            return std::string{first_name(field)};
        }
        at -= field.count;
    }
    return {};
}

// The same as a vector, with 0 for the components a 2D field does not have.
Vec3 vector_of(const Object& object, std::string_view first)
{
    const std::span<const Real> v = values_of(object, first);
    return Vec3{v.empty() ? Real{0} : v[0], v.size() < 2 ? Real{0} : v[1],
                v.size() < 3 ? Real{0} : v[2]};
}

// The radius of a sphere that holds the object: 0 for a point.
Real reach_of(const Object& object)
{
    return std::max(math::length(vector_of(object, "hx")), vector_of(object, "radius").x);
}

// How far the objects of a list must stay apart to be seen apart: a point has no
// size, so it is given one.
Real clearance(const Object& object)
{
    const Real reach = reach_of(object);
    return reach > Real{0} ? reach : Real{0.5};
}

// `value` rounded to this many significant decimal digits.
Real round_to_digits(Real value, int digits)
{
    std::array<char, 64> text;
    const std::to_chars_result written = std::to_chars(
        text.data(), text.data() + text.size(), value, std::chars_format::general, digits);
    Real rounded = value;
    std::from_chars(text.data(), written.ptr, rounded);
    return rounded;
}

// The next plain number at or above `x`, for a place a person will read: in
// steps of a tenth of the largest power of ten that is not above `size`.
Real next_plain(Real x, Real size)
{
    const Real step = std::pow(Real{10}, std::floor(std::log10(size)) - Real{1});
    // The quotient is rounded first: another math library's last digit in `step` would
    // otherwise turn 308 into 309.
    const Real plain = round_to_digits(std::ceil(round_to_digits(x / step, 14)) * step, 15);
    return math::is_finite(plain) ? plain : x;
}

Object blank_object(ObjectKind kind)
{
    Object object{kind, {}};
    for (const Field& field : fields(kind))
    {
        object.values.insert(object.values.end(), field.count, field.start);
    }
    // A direction has to point somewhere.
    for (const char* const name : {"axisx", "nx"})
    {
        const std::span<Real> direction = values_of(object, name);
        if (!direction.empty())
        {
            direction.back() = Real{1};
        }
    }
    return object;
}

// Lifts an unturned rigid body onto any plane it would start inside.
void place_on_planes(Object& object, const Draft& draft)
{
    const std::span<Real> position = values_of(object, "px");
    const Vec3 half = vector_of(object, "hx");
    const Real radius = vector_of(object, "radius").x;
    for (const Object& plane : draft.planes)
    {
        const Vec3 direction = vector_of(plane, "nx");
        const Real length = math::length(direction);
        if (!(length > Real{0}) || !math::is_finite(length))
        {
            continue;
        }
        const Vec3 n = direction / length;
        const Real support = same(half, Vec3{}) ? radius
                                            : std::abs(n.x) * half.x + std::abs(n.y) * half.y +
                                                  std::abs(n.z) * half.z;
        const Vec3 p = vector_of(object, "px");
        const Real missing = support + vector_of(plane, "offset").x - math::dot(n, p);
        if (missing > Real{0})
        {
            const Vec3 lifted = p + n * missing;
            position[0] = lifted.x;
            position[1] = lifted.y;
            if (position.size() > 2)
            {
                position[2] = lifted.z;
            }
        }
    }
}

// --- From a scenario ---

void append(std::vector<Real>& out, Real v) { out.push_back(v); }
void append(std::vector<Real>& out, const math::Vec2& v) { out.insert(out.end(), {v.x, v.y}); }
void append(std::vector<Real>& out, const Vec3& v) { out.insert(out.end(), {v.x, v.y, v.z}); }

template <typename... Parts>
Object object(ObjectKind kind, const Parts&... parts)
{
    Object made{kind, {}};
    (append(made.values, parts), ...);
    return made;
}

// The largest component of a vector, which scales a direction a person typed as
// 1 1 0 back to 1 1 0.
Real largest(const Vec3& v) { return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)}); }

// A parser's message without the "line 12: " in front, for text whose lines the
// reader has not seen.
std::string without_line(const ScenarioParseResult& parsed)
{
    const std::string prefix = "line " + std::to_string(parsed.error_line) + ": ";
    return parsed.error.starts_with(prefix) ? parsed.error.substr(prefix.size()) : parsed.error;
}

// An object of a kind that a scenario of this type does not have.
std::optional<Problem> wrong_kind(ScenarioType type, const Object& object, const Entity& entity)
{
    const std::vector<ObjectKind> known = kinds(type);
    if (std::find(known.begin(), known.end(), object.kind) != known.end())
    {
        return std::nullopt;
    }
    return Problem{entity,
                   std::string{"a scenario of type "} + type_name(type) + " has no " +
                       key(object.kind),
                   {}};
}

// What a file cannot say, or says in other words: an object with too few or too many
// numbers, a number that is not one, the radius a ball's computed moments of
// inertia come from, and a shape that would touch nothing.
std::optional<Problem> bad_values(const Object& object, const Entity& entity)
{
    const std::vector<Real>& values = object.values;
    const std::size_t needed = value_count(object.kind);
    if (values.size() != needed)
    {
        return Problem{entity,
                       "has " + std::to_string(values.size()) + " values where its kind has " +
                           std::to_string(needed),
                       {}};
    }
    const auto bad =
        std::find_if(values.begin(), values.end(), [](Real v) { return !math::is_finite(v); });
    if (bad != values.end())
    {
        return Problem{entity, "every value must be a finite number",
                       name_at(object.kind, static_cast<std::size_t>(bad - values.begin()))};
    }
    if (object.kind == ObjectKind::Sphere3 && vector_of(object, "radius").x == Real{0})
    {
        return Problem{entity, "radius must be above 0", "radius"};
    }
    if (const Vec3 half = vector_of(object, "hx");
        object.kind == ObjectKind::Shape3 &&
        !(half.x > Real{0} && half.y > Real{0} && half.z > Real{0}))
    {
        return Problem{entity, "half-widths must be above 0", "hx"};
    }
    if (object.kind == ObjectKind::Pipe)
    {
        for (const char* const end : end_names(object.kind))
        {
            const Real vessel = vector_of(object, end).x;
            if (vessel < Real{-1} || vessel != std::floor(vessel))
            {
                return Problem{entity, "the number of a vessel must be a whole number from -1", end};
            }
        }
        const Real one_way = vector_of(object, "one_way").x;
        if (one_way != Real{0} && one_way != Real{1})
        {
            return Problem{entity, "one way must be 0 or 1", "one_way"};
        }
    }
    if (object.kind == ObjectKind::Spring)
    {
        // The parser takes -1 for the largest number there is, and stops at the
        // point of 0.5.
        for (const char* const end : {"a", "b"})
        {
            const Real node = vector_of(object, end).x;
            if (node < Real{0} || node != std::floor(node))
            {
                return Problem{entity, "the number of a node must be a whole number from 0", end};
            }
        }
    }
    return std::nullopt;
}

// What the parser says about an object's line, naming the value where it can be told.
Problem parser_problem(const ScenarioParseResult& parsed, const Object& object,
                       const Entity& entity)
{
    Problem problem{entity, without_line(parsed), {}};
    if (entity.kind == EntityKind::Plane && !(math::length(vector_of(object, "nx")) > Real{0}))
    {
        problem.field = "nx";
    }
    else if (problem.reason.find(" requires: ") != std::string::npos)
    {
        // The line has all its numbers, and they are numbers, so one that is worked out
        // from them, such as a ball's moment of inertia, has left the range of a double.
        problem.reason = "its values are too large or too small to work with";
    }
    return problem;
}

// The setting a line of a written draft sets, by the name a Problem uses, or empty
// when there is no such line.
std::string setting_on_line(std::string_view text, std::size_t line)
{
    for (std::size_t skipped = 1; line != 0 && skipped < line; ++skipped)
    {
        text.remove_prefix(std::min(text.find('\n'), text.size() - 1) + 1);
    }
    std::string name{line == 0 ? std::string_view{} : text.substr(0, text.find(' '))};
    if (name.ends_with('3'))
    {
        name.pop_back(); // the 3D spelling: gravity3, bounds3, efield3, bfield3
    }
    return name;
}

std::vector<Object> spring_objects(const springs::SpringNetwork& network)
{
    std::vector<Object> out;
    for (const springs::Spring& spring : network.springs())
    {
        out.push_back(object(ObjectKind::Spring, static_cast<Real>(spring.a),
                             static_cast<Real>(spring.b), spring.rest_length, spring.stiffness,
                             spring.damping));
    }
    return out;
}

struct Turn
{
    Vec3 axis{0.0, 0.0, 1.0};
    Real angle{0.0};
};

bool same(const math::Quat& a, const math::Quat& b) { return a.w == b.w && same(a.v, b.v); }

// The smallest component that is not 0, or 0 when they all are.
Real smallest(const Vec3& v)
{
    Real least{0};
    for (const Real component : {std::abs(v.x), std::abs(v.y), std::abs(v.z)})
    {
        least = component > Real{0} && (least == Real{0} || component < least) ? component : least;
    }
    return least;
}

// The scaling left rounding in the last places, which a typed direction had not.
Vec3 rounded(const Vec3& v)
{
    return Vec3{round_to_digits(v.x, 14), round_to_digits(v.y, 14), round_to_digits(v.z, 14)};
}

// An axis and an angle for an orientation, the plainest that give it exactly:
// first with the axis scaled to a largest component of 1, then to a smallest one,
// and the angle in as few digits as will do, which is usually what was typed.
Turn turn_of(const math::Quat& q)
{
    if (same(q, math::Quat{}))
    {
        return {};
    }
    const Real sine = math::length(q.v);
    if (!(sine > Real{0}))
    {
        return Turn{Vec3{0.0, 0.0, 1.0}, Real{2} * std::atan2(sine, q.w)};
    }
    const Real exact = Real{2} * std::atan2(sine, q.w);
    const Vec3 axes[] = {rounded(q.v / largest(q.v)), rounded(q.v / smallest(q.v)),
                         q.v / largest(q.v), q.v / sine, q.v};
    for (const Vec3& candidate : axes)
    {
        for (int digits = 1; digits <= 17; ++digits)
        {
            const Real rounded = round_to_digits(exact, digits);
            if (same(math::from_axis_angle(candidate, rounded), q))
            {
                return Turn{candidate, rounded};
            }
        }
    }
    return Turn{q.v, exact};
}

// The values of a car in the order of its fields, one member for each.
constexpr std::array car_members{
    &cars::Car::mass,        &cars::Car::turning_mass, &cars::Car::drag_constant,
    &cars::Car::drag_linear, &cars::Car::drag_square,  &cars::Car::drive_force,
    &cars::Car::power,       &cars::Car::speed_limit,  &cars::Car::grip,
    &cars::Car::throttle,    &cars::Car::brake,        &cars::Car::position,
    &cars::Car::velocity};
static_assert(car_members.size() == std::size(car_fields));

Object car_object(const cars::Car& car)
{
    Object made{ObjectKind::Car, {}};
    for (const auto member : car_members)
    {
        made.values.push_back(car.*member);
    }
    return made;
}

// The numbers of a vessel and of a pipe in the order of their fields, each handed to `visit`.
// What a picture has beside them comes after.
template <typename Vessel, typename Visit>
void visit_numbers(Vessel& vessel, ObjectKind kind, Visit visit)
{
    if (kind == ObjectKind::Tank)
    {
        visit(vessel.area);
        visit(vessel.height);
        visit(vessel.level);
    }
    visit(vessel.elevation);
    if (kind != ObjectKind::Lake)
    {
        visit(vessel.inflow);
    }
}
template <typename Pipe, typename Visit>
void visit_numbers(Pipe& pipe, Visit visit)
{
    visit(pipe.length);
    visit(pipe.diameter);
    visit(pipe.from.vessel);
    visit(pipe.from.height);
    visit(pipe.to.vessel);
    visit(pipe.to.height);
    visit(pipe.roughness);
    visit(pipe.wall_friction);
    visit(pipe.loss);
    visit(pipe.opening);
    visit(pipe.jet_diameter);
    visit(pipe.one_way);
    visit(pipe.pump_head);
    visit(pipe.pump_flow);
    visit(pipe.pump_exponent);
    visit(pipe.pump_speed);
    visit(pipe.pump_efficiency);
    visit(pipe.pump_best_flow);
    visit(pipe.flow);
}

Object vessel_object(const pipes::Vessel& vessel, const math::Vec2& place)
{
    using pipes::VesselKind;
    Object made{vessel.kind == VesselKind::Tank       ? ObjectKind::Tank
                : vessel.kind == VesselKind::Junction ? ObjectKind::Junction
                                                      : ObjectKind::Lake,
                {}};
    visit_numbers(vessel, made.kind, [&](Real value) { made.values.push_back(value); });
    append(made.values, place);
    return made;
}

Object pipe_object(const pipes::Pipe& pipe)
{
    struct Writer
    {
        std::vector<Real>& out;
        void operator()(const Real& value) const { out.push_back(value); }
        void operator()(const bool& yes) const { out.push_back(yes ? Real{1} : Real{0}); }
        void operator()(const std::size_t& vessel) const
        {
            out.push_back(vessel == pipes::kOutside ? Real{-1} : static_cast<Real>(vessel));
        }
    };
    Object made{ObjectKind::Pipe, {}};
    visit_numbers(pipe, Writer{made.values});
    return made;
}

// Puts an object of a network into a scenario. It must be one of them, with values that
// bad_values() has nothing to say about.
void put_in_network(Scenario& s, const Object& object)
{
    std::size_t at = 0;
    if (object.kind == ObjectKind::Pipe)
    {
        struct Reader
        {
            const std::vector<Real>& in;
            std::size_t& at;
            void operator()(Real& value) const { value = in[at++]; }
            void operator()(bool& yes) const { yes = in[at++] != Real{0}; }
            void operator()(std::size_t& vessel) const
            {
                // One past any list that there can be stands for every larger number.
                constexpr Real largest = 1e9;
                const Real value = in[at++];
                vessel = value < Real{0} ? pipes::kOutside
                                         : static_cast<std::size_t>(std::min(value, largest));
            }
        };
        pipes::Pipe pipe;
        visit_numbers(pipe, Reader{object.values, at});
        s.pipe_list.push_back(pipe);
        return;
    }
    pipes::Vessel vessel;
    vessel.kind = object.kind == ObjectKind::Tank       ? pipes::VesselKind::Tank
                  : object.kind == ObjectKind::Junction ? pipes::VesselKind::Junction
                                                        : pipes::VesselKind::Lake;
    visit_numbers(vessel, object.kind, [&](Real& value) { value = object.values[at++]; });
    s.vessels.push_back(vessel);
    s.vessel_places.push_back({object.values[at], object.values[at + 1]});
}

// Whether no scenario file has this type, so that no text stands between its objects and the
// world.
bool has_no_file(ScenarioType type)
{
    return type == ScenarioType::Cars || type == ScenarioType::Pipes;
}

// The settings of a scenario that has no file, without the objects that it may have: those of
// a draft stand beside them.
Scenario bare(const Scenario& settings)
{
    Scenario s;
    s.type = settings.type;
    s.simulation = settings.simulation;
    s.steps = settings.steps;
    s.output_every = settings.output_every;
    s.road_settings.gravity = settings.road_settings.gravity;
    s.pipe_settings = settings.pipe_settings;
    return s;
}

// Puts an object of a road into a scenario. It must be one of them, with all its values.
void put_on_road(Scenario& s, const Object& object)
{
    if (object.kind == ObjectKind::Stretch)
    {
        s.road_settings.stretches.push_back({object.values[0], object.values[1]});
        return;
    }
    cars::Car car;
    for (std::size_t i = 0; i < car_members.size(); ++i)
    {
        car.*car_members[i] = object.values[i];
    }
    s.car_list.push_back(car);
}

void put(Scenario& s, const Object& object)
{
    if (s.type == ScenarioType::Pipes)
    {
        put_in_network(s, object);
    }
    else
    {
        put_on_road(s, object);
    }
}

// A direction whose unit vector is exactly `normal`, scaled as above when that
// gives it.
Vec3 direction_of(const Vec3& normal)
{
    for (const Vec3& scaled : {rounded(normal / largest(normal)),
                               rounded(normal / smallest(normal)), normal / largest(normal)})
    {
        if (same(scaled / math::length(scaled), normal))
        {
            return scaled;
        }
    }
    return normal;
}
} // namespace

math::Real ball_inertia(math::Real mass_value, math::Real radius)
{
    return Real{2} / Real{5} * mass_value * radius * radius;
}

std::span<const Field> fields(ObjectKind kind)
{
    switch (kind)
    {
    case ObjectKind::Body:
    case ObjectKind::SpringNode:
        return body_fields;
    case ObjectKind::Body3:
    case ObjectKind::SpringNode3:
        return body3_fields;
    case ObjectKind::Particle:
        return particle_fields;
    case ObjectKind::Particle3:
        return particle3_fields;
    case ObjectKind::RigidBody:
        return rigid_body_fields;
    case ObjectKind::RigidStatic:
        return rigid_static_fields;
    case ObjectKind::RigidBox:
        return rigid_box_fields;
    case ObjectKind::Box3:
        return box3_fields;
    case ObjectKind::Shape3:
        return shape3_fields;
    case ObjectKind::Sphere3:
        return sphere3_fields;
    case ObjectKind::RigidBody3:
        return rigid_body3_fields;
    case ObjectKind::Spring:
        return spring_fields;
    case ObjectKind::Charge:
        return charge_fields;
    case ObjectKind::Charge3:
        return charge3_fields;
    case ObjectKind::Ground:
        return ground_fields;
    case ObjectKind::Plane3:
        return plane3_fields;
    case ObjectKind::Car:
        return car_fields;
    case ObjectKind::Stretch:
        return stretch_fields;
    case ObjectKind::Tank:
        return tank_fields;
    case ObjectKind::Junction:
        return junction_fields;
    case ObjectKind::Lake:
        return lake_fields;
    case ObjectKind::Pipe:
        return pipe_fields;
    }
    return {};
}

std::span<math::Real> values_of(Object& object, std::string_view name)
{
    std::size_t offset = 0;
    for (const Field& field : fields(object.kind))
    {
        if (first_name(field) == name)
        {
            return offset + field.count <= object.values.size()
                       ? std::span{object.values}.subspan(offset, field.count)
                       : std::span<Real>{};
        }
        offset += field.count;
    }
    return {};
}

std::span<const math::Real> values_of(const Object& object, std::string_view name)
{
    return values_of(const_cast<Object&>(object), name);
}

std::optional<std::size_t> field_of(ObjectKind kind, std::string_view name)
{
    const std::span<const Field> list = fields(kind);
    const auto at = std::find_if(list.begin(), list.end(),
                                 [&](const Field& field) { return first_name(field) == name; });
    return at == list.end() ? std::nullopt
                            : std::optional{static_cast<std::size_t>(at - list.begin())};
}

const char* kind_name(ObjectKind kind)
{
    switch (kind)
    {
    case ObjectKind::Body:
    case ObjectKind::Body3:
        return "Body";
    case ObjectKind::Particle:
    case ObjectKind::Particle3:
        return "Particle";
    case ObjectKind::RigidBody:
        return "Disc";
    case ObjectKind::RigidStatic:
        return "Immovable disc";
    case ObjectKind::RigidBox:
    case ObjectKind::Box3:
        return "Box";
    case ObjectKind::Shape3:
        return "Model";
    case ObjectKind::Sphere3:
        return "Sphere";
    case ObjectKind::RigidBody3:
        return "Body with typed inertia";
    case ObjectKind::SpringNode:
    case ObjectKind::SpringNode3:
        return "Node";
    case ObjectKind::Spring:
        return "Spring";
    case ObjectKind::Charge:
    case ObjectKind::Charge3:
        return "Charge";
    case ObjectKind::Ground:
    case ObjectKind::Plane3:
        return "Ground plane";
    case ObjectKind::Car:
        return "Car";
    case ObjectKind::Stretch:
        return "Stretch of road";
    case ObjectKind::Tank:
        return "Tank";
    case ObjectKind::Junction:
        return "Junction";
    case ObjectKind::Lake:
        return "Lake";
    case ObjectKind::Pipe:
        return "Pipe";
    }
    return "Object";
}

const char* key(ObjectKind kind)
{
    switch (kind)
    {
    case ObjectKind::Body:
        return "body";
    case ObjectKind::Body3:
        return "body3";
    case ObjectKind::Particle:
        return "particle";
    case ObjectKind::Particle3:
        return "particle3";
    case ObjectKind::RigidBody:
        return "rigid_body";
    case ObjectKind::RigidStatic:
        return "rigid_static";
    case ObjectKind::RigidBox:
        return "rigid_box";
    case ObjectKind::Box3:
        return "rigid_box3d";
    case ObjectKind::Shape3:
        return "rigid_shape3d";
    case ObjectKind::Sphere3:
    case ObjectKind::RigidBody3:
        return "rigid_body3d";
    case ObjectKind::SpringNode:
        return "spring_body";
    case ObjectKind::SpringNode3:
        return "spring_body3";
    case ObjectKind::Spring:
        return "spring";
    case ObjectKind::Charge:
        return "charge";
    case ObjectKind::Charge3:
        return "charge3";
    case ObjectKind::Ground:
        return "ground";
    case ObjectKind::Plane3:
        return "plane3";
    case ObjectKind::Car:
        return "car";
    case ObjectKind::Stretch:
        return "stretch";
    case ObjectKind::Tank:
        return "tank";
    case ObjectKind::Junction:
        return "junction";
    case ObjectKind::Lake:
        return "lake";
    case ObjectKind::Pipe:
        return "pipe";
    }
    return "";
}

EntityKind entity_kind(ObjectKind kind)
{
    if (kind == ObjectKind::Spring || kind == ObjectKind::Pipe)
    {
        return EntityKind::Spring;
    }
    return kind == ObjectKind::Ground || kind == ObjectKind::Plane3 || kind == ObjectKind::Stretch
               ? EntityKind::Plane
               : EntityKind::Body;
}

std::optional<DailyUnit> daily_unit(ObjectKind kind, const Field& field)
{
    const std::string_view name = first_name(field);
    if (field.dimension == dimension::volume_flow)
    {
        return DailyUnit{"L/s", 1000};
    }
    if (kind == ObjectKind::Pipe &&
        (name == "diameter" || name == "jet_diameter" || name == "roughness"))
    {
        return DailyUnit{"mm", 1000};
    }
    return std::nullopt;
}

std::array<const char*, 2> end_names(ObjectKind kind)
{
    return kind == ObjectKind::Pipe ? std::array{"from", "to"} : std::array{"a", "b"};
}

const std::vector<Object>& objects(const Draft& draft, EntityKind kind)
{
    return kind == EntityKind::Spring  ? draft.springs
           : kind == EntityKind::Plane ? draft.planes
                                       : draft.bodies;
}

const Object* find(const Draft& draft, const Entity& entity)
{
    const std::vector<Object>& list = objects(draft, entity.kind);
    return entity.index < list.size() ? &list[entity.index] : nullptr;
}

Object* find(Draft& draft, const Entity& entity)
{
    return const_cast<Object*>(find(std::as_const(draft), entity));
}

Draft blank_draft(ScenarioType type)
{
    Draft draft;
    draft.settings.type = type;
    draft.settings.steps = 10000;
    if (type == ScenarioType::Rigid3D)
    {
        rigid::Rigid3DSettings& settings = draft.settings.rigid3d_settings;
        settings.gravity = Vec3{0.0, 0.0, -9.8};
        settings.restitution = 0.0;
        settings.friction = 0.5;
        draft.planes.push_back(blank_object(ObjectKind::Plane3));
    }
    return draft;
}

Object shape_object(const rigid::RigidBody3D& b)
{
    const Turn turn = turn_of(b.orientation);
    return object(ObjectKind::Shape3, b.mass, b.inertia, b.half_extents, b.position, turn.axis,
                  turn.angle, b.velocity, b.angular_velocity);
}

Draft make_draft(const Scenario& s, std::string name, std::string notes)
{
    Draft draft;
    draft.name = std::move(name);
    draft.notes = std::move(notes);

    // The settings alone. Copying the lists only to clear them again would
    // double a large scenario.
    draft.settings.type = s.type;
    draft.settings.simulation = s.simulation;
    draft.settings.steps = s.steps;
    draft.settings.output_every = s.output_every;

    std::vector<Object>& bodies = draft.bodies;
    switch (s.type)
    {
    case ScenarioType::NBody:
        draft.settings.nbody_settings = s.nbody_settings;
        for (const nbody::Body2D& b : s.bodies)
        {
            bodies.push_back(object(ObjectKind::Body, b.mass, b.position, b.velocity));
        }
        break;
    case ScenarioType::NBody3D:
        draft.settings.nbody_settings = s.nbody_settings;
        for (const nbody::Body3D& b : s.bodies3d)
        {
            bodies.push_back(object(ObjectKind::Body3, b.mass, b.position, b.velocity));
        }
        break;
    case ScenarioType::Particles:
        draft.settings.particle_settings = s.particle_settings;
        for (const particles::Particle2D& p : s.particle_list)
        {
            bodies.push_back(
                object(ObjectKind::Particle, p.mass, p.radius, p.position, p.velocity));
        }
        break;
    case ScenarioType::Particles3D:
        draft.settings.particle3d_settings = s.particle3d_settings;
        for (const particles::Particle3D& p : s.particle_list3d)
        {
            bodies.push_back(
                object(ObjectKind::Particle3, p.mass, p.radius, p.position, p.velocity));
        }
        break;
    case ScenarioType::Charges:
        draft.settings.charge_settings = s.charge_settings;
        for (const charges::ChargedParticle2D& p : s.charge_list)
        {
            bodies.push_back(
                object(ObjectKind::Charge, p.mass, p.charge, p.position, p.velocity));
        }
        break;
    case ScenarioType::Charges3D:
        draft.settings.charge3d_settings = s.charge3d_settings;
        for (const charges::ChargedParticle3D& p : s.charge_list3d)
        {
            bodies.push_back(
                object(ObjectKind::Charge3, p.mass, p.charge, p.position, p.velocity));
        }
        break;
    case ScenarioType::Springs:
        for (const springs::SpringBody2D& b : s.spring_bodies)
        {
            bodies.push_back(object(ObjectKind::SpringNode, b.mass, b.position, b.velocity));
        }
        draft.springs = spring_objects(s.spring_network);
        break;
    case ScenarioType::Springs3D:
        for (const springs::SpringBody3D& b : s.spring_bodies3d)
        {
            bodies.push_back(object(ObjectKind::SpringNode3, b.mass, b.position, b.velocity));
        }
        draft.springs = spring_objects(s.spring_network3d);
        break;
    case ScenarioType::Rigid:
        draft.settings.rigid_settings = s.rigid_settings;
        draft.settings.rigid_settings.ground.clear();
        for (const collide::Halfplane& plane : s.rigid_settings.ground)
        {
            const Vec3 normal = direction_of(Vec3{plane.normal.x, plane.normal.y, 0.0});
            draft.planes.push_back(
                object(ObjectKind::Ground, math::Vec2{normal.x, normal.y}, plane.offset));
        }
        for (const rigid::RigidBody2D& b : s.rigid_bodies)
        {
            if (b.half_extents.x != Real{0} || b.half_extents.y != Real{0})
            {
                bodies.push_back(object(ObjectKind::RigidBox, b.mass, b.half_extents,
                                        b.position, b.angle, b.velocity, b.angular_velocity));
            }
            else if (b.is_static() && b.velocity.x == Real{0} && b.velocity.y == Real{0} &&
                     b.angular_velocity == Real{0} && b.local_center_of_mass.x == Real{0} &&
                     b.local_center_of_mass.y == Real{0})
            {
                bodies.push_back(
                    object(ObjectKind::RigidStatic, b.radius, b.position, b.angle));
            }
            else
            {
                // An immovable body that moves comes here too. No key can hold it,
                // and the parser refuses the infinite mass this one writes.
                bodies.push_back(object(ObjectKind::RigidBody, b.mass, b.inertia, b.radius,
                                        b.local_center_of_mass, b.position, b.angle,
                                        b.velocity, b.angular_velocity));
            }
        }
        break;
    case ScenarioType::Rigid3D:
        draft.settings.rigid3d_settings = s.rigid3d_settings;
        draft.settings.rigid3d_settings.ground.clear();
        for (const collide::Plane3& plane : s.rigid3d_settings.ground)
        {
            draft.planes.push_back(
                object(ObjectKind::Plane3, direction_of(plane.normal), plane.offset));
        }
        for (const rigid::RigidBody3D& b : s.rigid_bodies3d)
        {
            const Turn turn = turn_of(b.orientation);
            const Real ball = ball_inertia(b.mass, b.radius);
            const Vec3& half = b.half_extents;
            const bool sized = !same(half, Vec3{});
            const bool box = sized && same(b.inertia, rigid::box_inertia(half, b.mass));
            // One with a half-width of 0 touches nothing with its box, so it is no shape.
            const bool flat = half.x >= Real{0} && half.y >= Real{0} && half.z >= Real{0} &&
                              (half.x == Real{0} || half.y == Real{0} || half.z == Real{0});
            if (sized && !box && !flat)
            {
                bodies.push_back(shape_object(b));
            }
            else if (box)
            {
                bodies.push_back(object(ObjectKind::Box3, b.mass, b.half_extents, b.position,
                                        turn.axis, turn.angle, b.velocity,
                                        b.angular_velocity));
            }
            else if (b.radius > Real{0} && same(b.inertia, Vec3{ball, ball, ball}))
            {
                bodies.push_back(object(ObjectKind::Sphere3, b.mass, b.radius, b.position,
                                        turn.axis, turn.angle, b.velocity,
                                        b.angular_velocity));
            }
            else
            {
                bodies.push_back(object(ObjectKind::RigidBody3, b.mass, b.inertia, b.radius,
                                        b.position, turn.axis, turn.angle, b.velocity,
                                        b.angular_velocity));
            }
        }
        break;
    case ScenarioType::Cars:
        draft.settings.road_settings.gravity = s.road_settings.gravity;
        for (const cars::Stretch& stretch : s.road_settings.stretches)
        {
            draft.planes.push_back(object(ObjectKind::Stretch, stretch.length, stretch.grade));
        }
        for (const cars::Car& car : s.car_list)
        {
            bodies.push_back(car_object(car));
        }
        break;
    case ScenarioType::Pipes:
        draft.settings.pipe_settings = s.pipe_settings;
        for (std::size_t i = 0; i < s.vessels.size(); ++i)
        {
            bodies.push_back(vessel_object(
                s.vessels[i], i < s.vessel_places.size() ? s.vessel_places[i] : math::Vec2{}));
        }
        for (const pipes::Pipe& pipe : s.pipe_list)
        {
            draft.springs.push_back(pipe_object(pipe));
        }
        break;
    }
    return draft;
}

Scenario moment(const Scenario& started, const nbody::NBody3DWorld& world)
{
    Scenario now = started;
    now.nbody_settings = world.nbody_settings();
    now.bodies3d = world.bodies();
    return now;
}

Scenario moment(const Scenario& started, const particles::ParticleWorld3D& world)
{
    Scenario now = started;
    now.particle3d_settings = world.particle_settings();
    now.particle_list3d = world.particles();
    now.particle3d_settings.seed = world.random_state();
    return now;
}

Scenario moment(const Scenario& started, const rigid::Rigid3DWorld& world)
{
    Scenario now = started;
    now.rigid3d_settings = world.settings();
    now.rigid_bodies3d = world.bodies();
    return now;
}

Scenario moment(const Scenario& started, const springs::SpringWorld3D& world)
{
    Scenario now = started;
    now.spring_network3d = world.network();
    now.spring_bodies3d = world.bodies();
    return now;
}

Scenario moment(const Scenario& started, const charges::Charge3DWorld& world)
{
    Scenario now = started;
    now.charge3d_settings = world.charge_settings();
    now.charge_list3d = world.particles();
    return now;
}

Scenario moment(const Scenario& started, const cars::CarWorld& world)
{
    Scenario now = started;
    now.road_settings = world.road_settings();
    now.car_list = world.cars();
    return now;
}

Scenario moment(const Scenario& started, const pipes::PipeWorld& world)
{
    Scenario now = started;
    now.pipe_settings = world.pipe_settings();
    now.vessels = world.vessels();
    now.pipe_list = world.pipes();
    now.vessel_places.clear();
    return now;
}

std::vector<ObjectKind> kinds(ScenarioType type)
{
    switch (type)
    {
    case ScenarioType::NBody:
        return {ObjectKind::Body};
    case ScenarioType::NBody3D:
        return {ObjectKind::Body3};
    case ScenarioType::Particles:
        return {ObjectKind::Particle};
    case ScenarioType::Particles3D:
        return {ObjectKind::Particle3};
    case ScenarioType::Rigid:
        return {ObjectKind::RigidBody, ObjectKind::RigidBox, ObjectKind::RigidStatic,
                ObjectKind::Ground};
    case ScenarioType::Rigid3D:
        return {ObjectKind::Box3, ObjectKind::Sphere3, ObjectKind::Plane3,
                ObjectKind::RigidBody3, ObjectKind::Shape3};
    case ScenarioType::Springs:
        return {ObjectKind::SpringNode, ObjectKind::Spring};
    case ScenarioType::Springs3D:
        return {ObjectKind::SpringNode3, ObjectKind::Spring};
    case ScenarioType::Charges:
        return {ObjectKind::Charge};
    case ScenarioType::Charges3D:
        return {ObjectKind::Charge3};
    case ScenarioType::Cars:
        return {ObjectKind::Car, ObjectKind::Stretch};
    case ScenarioType::Pipes:
        return {ObjectKind::Tank, ObjectKind::Pipe, ObjectKind::Junction, ObjectKind::Lake};
    }
    return {};
}

void place_between_walls(Object& object, const Draft& draft)
{
    const bool three = object.kind == ObjectKind::Particle3;
    Vec3 low{};
    Vec3 high{};
    if (three)
    {
        low = draft.settings.particle3d_settings.bounds.min;
        high = draft.settings.particle3d_settings.bounds.max;
    }
    else
    {
        const collide::Aabb& box = draft.settings.particle_settings.bounds;
        low = Vec3{box.min.x, box.min.y, 0.0};
        high = Vec3{box.max.x, box.max.y, 0.0};
    }
    const Vec3 middle = (low + high) * Real{0.5};
    const std::span<Real> position = values_of(object, "px");
    const auto put = [&](const Vec3& p) {
        position[0] = p.x;
        position[1] = p.y;
        if (three)
        {
            position[2] = p.z;
        }
    };
    put(middle);

    const Real pitch = Real{2.5} * clearance(object);
    const auto cells = [&](Real length) {
        // At most 32 a side, so that this stays quick in a large box, and one when
        // the walls are not in order and every comparison is false.
        const Real fit = length / pitch;
        return fit >= Real{32} ? 32 : fit >= Real{1} ? static_cast<int>(fit) : 1;
    };
    const int nx = cells(high.x - low.x);
    const int ny = cells(high.y - low.y);
    const int nz = three ? cells(high.z - low.z) : 1;
    const Vec3 first = middle - Vec3{static_cast<Real>(nx - 1), static_cast<Real>(ny - 1),
                                     static_cast<Real>(nz - 1)} *
                                    (Real{0.5} * pitch);

    // Each particle takes the cells whose middles its bounding box, grown by the
    // new object's size, covers.
    std::vector<bool> taken(static_cast<std::size_t>(nx) * ny * nz);
    std::size_t left = taken.size();
    for (const Object& other : draft.bodies)
    {
        if (left == 0)
        {
            return; // no room: it stays in the middle
        }
        const Vec3 from_first = vector_of(other, "px") - first;
        const Real near = clearance(other) + clearance(object);
        const auto low_cell = [&](Real x) {
            return static_cast<int>(std::ceil(std::clamp((x - near) / pitch, Real{0}, Real{32})));
        };
        const auto high_cell = [&](Real x, int count) {
            return static_cast<int>(
                std::floor(std::clamp((x + near) / pitch, Real{-1}, static_cast<Real>(count - 1))));
        };
        if (!math::is_finite(from_first) || !math::is_finite(near))
        {
            continue;
        }
        for (int z = low_cell(from_first.z); z <= high_cell(from_first.z, nz); ++z)
        {
            for (int y = low_cell(from_first.y); y <= high_cell(from_first.y, ny); ++y)
            {
                for (int x = low_cell(from_first.x); x <= high_cell(from_first.x, nx); ++x)
                {
                    const std::size_t cell = (static_cast<std::size_t>(z) * ny + y) * nx + x;
                    left -= taken[cell] ? 0 : 1;
                    taken[cell] = true;
                }
            }
        }
    }
    const auto free = std::find(taken.begin(), taken.end(), false);
    if (free != taken.end())
    {
        const int i = static_cast<int>(free - taken.begin());
        const Vec3 p = first + Vec3{static_cast<Real>(i % nx), static_cast<Real>(i / nx % ny),
                                    static_cast<Real>(i / (nx * ny))} *
                                   pitch;
        put(Vec3{round_to_digits(p.x, 12), round_to_digits(p.y, 12), round_to_digits(p.z, 12)});
    }
}

std::optional<Object> new_object(ObjectKind kind, const Draft& draft)
{
    Object made = blank_object(kind);
    if (kind == ObjectKind::Spring)
    {
        const std::size_t count = draft.bodies.size();
        if (count < 2)
        {
            return std::nullopt;
        }
        made.values[0] = static_cast<Real>(count - 2);
        made.values[1] = static_cast<Real>(count - 1);
        values_of(made, "rest_length")[0] =
            math::distance(vector_of(draft.bodies[count - 2], "px"),
                           vector_of(draft.bodies[count - 1], "px"));
        return made;
    }
    if (kind == ObjectKind::Pipe)
    {
        // Between the last two, or out of the only one, with its mouths under water.
        const std::size_t count = draft.bodies.size();
        if (count == 0)
        {
            return std::nullopt;
        }
        const Object& first = draft.bodies[count < 2 ? 0 : count - 2];
        const auto height = [](const Object& vessel) {
            return vessel.kind == ObjectKind::Lake ? vector_of(vessel, "elevation").x - Real{1}
                                                   : Real{0};
        };
        values_of(made, "from")[0] = static_cast<Real>(count < 2 ? 0 : count - 2);
        values_of(made, "from_height")[0] = height(first);
        if (count < 2)
        {
            values_of(made, "to_height")[0] =
                vector_of(first, "elevation").x + vector_of(made, "from_height").x;
            return made;
        }
        values_of(made, "to")[0] = static_cast<Real>(count - 1);
        values_of(made, "to_height")[0] = height(draft.bodies[count - 1]);
        return made;
    }
    if (kind == ObjectKind::Particle || kind == ObjectKind::Particle3)
    {
        place_between_walls(made, draft);
        return made;
    }
    if (entity_kind(kind) == EntityKind::Plane || kind == ObjectKind::Car)
    {
        return made; // one car passes through another, so it can stand anywhere
    }

    // Past the rightmost body, by a tenth of its own size.
    if (!draft.bodies.empty())
    {
        Real right = -std::numeric_limits<Real>::infinity();
        for (const Object& body : draft.bodies)
        {
            right = std::max(right, vector_of(body, "px").x + clearance(body));
        }
        right = math::is_finite(right) ? right : Real{0};
        const Real size = clearance(made);
        values_of(made, "px")[0] = next_plain(right + Real{1.1} * size, size);
    }
    place_on_planes(made, draft);
    return made;
}

Entity add(Draft& draft, Object object)
{
    const EntityKind kind = entity_kind(object.kind);
    std::vector<Object>& list = kind == EntityKind::Spring  ? draft.springs
                                : kind == EntityKind::Plane ? draft.planes
                                                            : draft.bodies;
    list.push_back(std::move(object));
    return Entity{kind, list.size() - 1};
}

std::optional<Entity> duplicate(Draft& draft, const Entity& entity)
{
    const Object* const original = find(std::as_const(draft), entity);
    if (original == nullptr)
    {
        return std::nullopt;
    }
    Object copy = *original;
    const bool particle =
        copy.kind == ObjectKind::Particle || copy.kind == ObjectKind::Particle3;
    if (particle && !values_of(copy, "px").empty())
    {
        place_between_walls(copy, draft);
        return add(draft, std::move(copy));
    }
    if (const std::span<Real> position = values_of(copy, "px"); !position.empty())
    {
        // One width along x, and another for as long as something is there, up to a
        // thousand, which is enough for a row a person would make.
        const Real size = clearance(copy);
        const Real from = position[0];
        for (int steps = 1; steps <= 1000; ++steps)
        {
            position[0] = next_plain(from + Real{2.1} * size * steps, size);
            const Vec3 here = vector_of(copy, "px");
            if (std::none_of(draft.bodies.begin(), draft.bodies.end(), [&](const Object& other) {
                    return math::distance(vector_of(other, "px"), here) < size + clearance(other);
                }))
            {
                break;
            }
        }
    }
    return add(draft, std::move(copy));
}

bool remove(Draft& draft, const Entity& entity)
{
    if (find(std::as_const(draft), entity) == nullptr)
    {
        return false;
    }
    const auto at = static_cast<std::ptrdiff_t>(entity.index);
    if (entity.kind == EntityKind::Spring)
    {
        draft.springs.erase(draft.springs.begin() + at);
        return true;
    }
    if (entity.kind == EntityKind::Plane)
    {
        draft.planes.erase(draft.planes.begin() + at);
        return true;
    }
    draft.bodies.erase(draft.bodies.begin() + at);
    const Real gone = static_cast<Real>(entity.index);
    std::erase_if(draft.springs, [&](const Object& spring) {
        const std::array<const char*, 2> ends = end_names(spring.kind);
        return vector_of(spring, ends[0]).x == gone || vector_of(spring, ends[1]).x == gone;
    });
    for (Object& spring : draft.springs)
    {
        for (const char* const end : end_names(spring.kind))
        {
            for (Real& node : values_of(spring, end))
            {
                node -= node > gone ? Real{1} : Real{0};
            }
        }
    }
    return true;
}

std::string add_gas(Draft& draft, int nx, int ny, int nz, math::Real mass_value,
                    math::Real radius, math::Real speed)
{
    const bool three = draft.settings.type == ScenarioType::Particles3D;
    if (!three && draft.settings.type != ScenarioType::Particles)
    {
        return "only a particle scenario can hold a gas";
    }
    // The parser expands the line, so its limits and its layout are the ones a
    // file gets. Only the walls matter to it. The particles already here, and the
    // other settings, are looked at when the draft is checked.
    Draft walls;
    walls.settings.type = draft.settings.type;
    walls.settings.steps = 0;
    walls.settings.particle_settings.bounds = draft.settings.particle_settings.bounds;
    walls.settings.particle3d_settings.bounds = draft.settings.particle3d_settings.bounds;
    std::string line = three ? "lattice3" : "lattice";
    for (const int cells : {nx, ny})
    {
        line += ' ' + std::to_string(cells);
    }
    if (three)
    {
        line += ' ' + std::to_string(nz);
    }
    for (const Real value : {mass_value, radius, speed})
    {
        line += ' ' + format_exact(value);
    }
    std::istringstream text(write_draft(walls) + line + '\n');
    ScenarioParseResult parsed = parse_scenario(text);
    if (!parsed.ok)
    {
        return without_line(parsed);
    }
    Draft gas = make_draft(parsed.scenario);
    draft.bodies.insert(draft.bodies.end(), std::make_move_iterator(gas.bodies.begin()),
                        std::make_move_iterator(gas.bodies.end()));
    return {};
}

std::vector<Problem> read_object(const Scenario& settings, const Object& object,
                                 const Entity& entity, Scenario& out)
{
    if (std::optional<Problem> problem = wrong_kind(settings.type, object, entity))
    {
        return {std::move(*problem)};
    }
    if (std::optional<Problem> problem = bad_values(object, entity))
    {
        return {std::move(*problem)};
    }
    if (has_no_file(settings.type))
    {
        out = bare(settings);
        put(out, object);
        return {};
    }
    Draft draft;
    draft.settings = settings;
    add(draft, object);
    std::istringstream text(write_draft(draft));
    ScenarioParseResult parsed = parse_scenario(text);
    if (!parsed.ok)
    {
        return {parser_problem(parsed, object, entity)};
    }
    out = std::move(parsed.scenario);
    return {};
}

DraftCheck check(const Draft& draft, bool may_be_empty)
{
    DraftCheck result;
    SourceLines lines;
    result.text = write_draft(draft, &lines);

    // At most as many as problems() lists.
    constexpr std::size_t max_listed = 100;
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Plane, EntityKind::Spring})
    {
        const std::vector<Object>& list = objects(draft, kind);
        for (std::size_t i = 0; i < list.size() && result.problems.size() < max_listed; ++i)
        {
            const Entity entity{kind, i};
            std::optional<Problem> problem = wrong_kind(draft.settings.type, list[i], entity);
            if (problem || (problem = bad_values(list[i], entity)))
            {
                result.problems.push_back(std::move(*problem));
            }
        }
    }
    if (!result.problems.empty())
    {
        return result;
    }

    ScenarioParseResult parsed;
    if (has_no_file(draft.settings.type))
    {
        parsed.scenario = bare(draft.settings);
        for (const std::vector<Object>* const list :
             {&draft.planes, &draft.bodies, &draft.springs})
        {
            for (const Object& object : *list)
            {
                put(parsed.scenario, object);
            }
        }
        parsed.error = limit_error(parsed.scenario);
        parsed.ok = parsed.error.empty();
    }
    else
    {
        std::istringstream text(result.text);
        parsed = parse_scenario(text);
    }
    if (!parsed.ok)
    {
        Problem problem{std::nullopt, without_line(parsed), {}};
        const auto look_in = [&](const std::vector<std::size_t>& list, EntityKind kind) {
            const auto at = std::lower_bound(list.begin(), list.end(), parsed.error_line);
            if (at != list.end() && *at == parsed.error_line)
            {
                problem.entity = Entity{kind, static_cast<std::size_t>(at - list.begin())};
            }
        };
        look_in(lines.bodies, EntityKind::Body);
        look_in(lines.springs, EntityKind::Spring);
        look_in(lines.planes, EntityKind::Plane);
        if (problem.entity)
        {
            problem = parser_problem(parsed, *find(draft, *problem.entity), *problem.entity);
        }
        else
        {
            problem.field = setting_on_line(result.text, parsed.error_line);
        }
        result.problems.push_back(std::move(problem));
        return result;
    }
    if (!may_be_empty && entity_count(parsed.scenario) == 0)
    {
        result.problems.push_back({std::nullopt, "there is nothing to simulate yet", {}});
        return result;
    }
    result.problems = problems(parsed.scenario);
    if (result.problems.empty())
    {
        result.warnings = warnings(parsed.scenario);
        result.scenario = std::move(parsed.scenario);
    }
    return result;
}

math::Vec3 readable_axis(const math::Vec3& typed)
{
    const Real size = std::max({std::abs(typed.x), std::abs(typed.y), std::abs(typed.z)});
    if (!(size > Real{0}) || !std::isfinite(size) || (size >= Real{0.01} && size < Real{1000}))
    {
        return typed;
    }
    const math::Vec3 near_one = typed / size; // whose length does not run out of digits
    return near_one / math::length(near_one);
}

AxisAngle turned_further(const AxisAngle& from, const math::Vec3& about, Real by)
{
    const Turn turn = turn_of(math::normalize(math::from_axis_angle(about, by) *
                                              math::from_axis_angle(from.axis, from.angle)));
    return {readable_axis(turn.axis), turn.angle};
}

Real degrees_of(Real radians)
{
    return round_to_digits(radians * Real{180} / std::numbers::pi_v<Real>, 12);
}
} // namespace malloy::scenario
