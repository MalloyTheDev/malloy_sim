#include "world_picture.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <malloy/view3d/mesh.hpp>

namespace viewer
{
namespace view3d = malloy::view3d;
namespace math = malloy::math;
using view3d::Real;
using view3d::Role;
using view3d::Vec3;

namespace
{
constexpr std::size_t most_trail_parts = 300;   // of one body
constexpr std::size_t most_coils = 200;         // more springs than this are straight lines
constexpr int coil_turns = 9;
constexpr int coil_steps = 12; // to a turn
constexpr Real pi = 3.14159265358979323846;

constexpr Rgb positive{224, 58, 46};
constexpr Rgb negative{48, 104, 226};
constexpr Rgb neutral{170, 172, 180};
constexpr Rgb at_rest{184, 190, 202};
constexpr Rgb node{178, 188, 206};
constexpr Rgb wall{150, 164, 190};
constexpr Rgb electric{240, 208, 60};
constexpr Rgb magnetic{70, 206, 232};
constexpr Rgb no_shape{132, 112, 204};
constexpr std::array<Rgb, 3> axis{{{240, 92, 84}, {104, 212, 110}, {100, 152, 250}}};
constexpr std::array<Rgb, 5> ball_colors{
    {{206, 44, 34}, {40, 104, 190}, {222, 148, 30}, {30, 148, 132}, {136, 82, 190}}};
constexpr std::array<Rgb, 5> block_colors{
    {{192, 138, 82}, {206, 158, 92}, {176, 116, 66}, {58, 128, 186}, {200, 148, 86}}};
constexpr std::array<Rgb, 4> gas_colors{
    {{92, 156, 232}, {226, 230, 238}, {236, 148, 74}, {60, 106, 196}}};

Rgb mix(const Rgb& a, const Rgb& b, Real t)
{
    const auto channel = [t](std::uint8_t x, std::uint8_t y) {
        return static_cast<std::uint8_t>(std::clamp(std::lround(x + (y - x) * t), 0L, 255L));
    };
    return Rgb{channel(a.r, b.r), channel(a.g, b.g), channel(a.b, b.b)};
}

// World places and lengths in the units of a picture.
class Scale
{
public:
    Scale(const Vec3& origin, Real unit) : origin_{origin}, unit_{unit} {}

    Float3 place(const Vec3& p) const { return direction((p - origin_) / unit_); }
    float length(Real l) const { return static_cast<float>(l / unit_); }
    static Float3 direction(const Vec3& d)
    {
        return Float3{static_cast<float>(d.x), static_cast<float>(d.y),
                      static_cast<float>(d.z)};
    }
    static Float4 turn(const view3d::Quat& q)
    {
        return Float4{static_cast<float>(q.w), static_cast<float>(q.v.x),
                      static_cast<float>(q.v.y), static_cast<float>(q.v.z)};
    }

private:
    Vec3 origin_;
    Real unit_;
};

Rgb line_color(Role role)
{
    switch (role)
    {
    case Role::AxisX:
        return axis[0];
    case Role::AxisY:
        return axis[1];
    case Role::AxisZ:
        return axis[2];
    case Role::Wall:
        return wall;
    case Role::Electric:
        return electric;
    case Role::Magnetic:
        return magnetic;
    default:
        return at_rest;
    }
}

Ribbon straight(const Scale& scale, const view3d::Segment& s, const Rgb& color, float pixels,
                float strength = 1.0F)
{
    return Ribbon{color, pixels, {{scale.place(s.a), strength}, {scale.place(s.b), strength}}};
}

// A spring as a coil between its ends, with a straight piece at each: the turns
// stay the same, so that it opens and closes as it stretches.
Ribbon coil(const Scale& scale, const view3d::Segment& s, Real radius, const Rgb& color,
            float pixels)
{
    Ribbon ribbon{color, pixels, {}};
    const Vec3 along = s.b - s.a;
    Vec3 u;
    Vec3 v;
    view3d::tangents(math::normalize(along), u, v);
    const int steps = coil_turns * coil_steps;
    ribbon.parts.push_back({scale.place(s.a), 1.0F});
    for (int i = 0; i <= steps; ++i)
    {
        const Real t = static_cast<Real>(i) / steps;
        const Real angle = Real{2} * pi * coil_turns * t;
        const Vec3 centre = s.a + along * (Real{0.15} + Real{0.7} * t);
        ribbon.parts.push_back(
            {scale.place(centre + (u * std::cos(angle) + v * std::sin(angle)) * radius), 1.0F});
    }
    ribbon.parts.push_back({scale.place(s.b), 1.0F});
    return ribbon;
}

Floor floor_of(const Scale& scale, const view3d::Patch& patch, const Vec3& target, Real unit,
               Real grid)
{
    Floor floor;
    floor.normal = Scale::direction(patch.normal);
    floor.offset = scale.length(patch.offset - math::dot(patch.normal, target));
    floor.u = Scale::direction(patch.u);
    floor.v = Scale::direction(patch.v);
    // The lines go through the point of the plane nearest the world's origin, as
    // patch_grid has them. Only the part of a cell is kept, in double precision.
    const Vec3 from_origin = target - patch.normal * patch.offset;
    const auto part = [&](const Vec3& direction) {
        const Real cells = math::dot(from_origin, direction) / grid;
        return static_cast<float>((cells - std::floor(cells)) * grid / unit);
    };
    floor.u_offset = part(patch.u);
    floor.v_offset = part(patch.v);
    // Level ground goes on to the horizon. A slope or a wall without an end would
    // look like a tilted world.
    floor.reach = patch.normal.z > Real{0.999} ? 0.0F : 2.5F;
    return floor;
}

void add_trails(const view3d::Frame& frame, const TrailList& trails,
                const std::vector<Surface>& surfaces, const Scale& scale, float pixels,
                std::vector<Ribbon>& out)
{
    // Of very many bodies each leaves a fainter trail, so that they do not add up to a
    // white sheet.
    const float strength =
        std::clamp(24.0F / static_cast<float>(std::max<std::size_t>(frame.points.size(), 1)),
                   0.06F, 1.0F);
    for (const view3d::Point& p : frame.points)
    {
        if (p.source >= trails.size() || trails[p.source] == nullptr)
        {
            continue;
        }
        const std::vector<Vec3>& past = trails[p.source]->positions;
        Ribbon ribbon;
        ribbon.color = p.role == Role::Mass ? surface_color(surfaces[p.source])
                       : p.weight > 0       ? positive
                       : p.weight < 0       ? negative
                                            : neutral;
        ribbon.pixels = pixels;
        const std::size_t stride = (past.size() + most_trail_parts - 1) / most_trail_parts;
        const auto add = [&](const Vec3& at, std::size_t index) {
            const float age = static_cast<float>(index) / static_cast<float>(past.size());
            ribbon.parts.push_back(
                {scale.place(at), strength * (0.04F + 0.86F * std::pow(age, 1.6F))});
        };
        // Counted from the newest, so that the kept places do not jump about while
        // the trail grows.
        for (std::size_t i = (past.size() - 1) % stride; i < past.size(); i += stride)
        {
            add(past[i], i);
        }
        add(p.position, past.size());
        out.push_back(std::move(ribbon));
    }
}

// --- Tanks and pipes ---

constexpr Rgb pipe_blue{34, 128, 214};
constexpr Rgb main_blue{30, 84, 150};
constexpr Rgb water_blue{44, 140, 222};
constexpr Rgb jet_blue{164, 216, 246};
constexpr Rgb flow_white{214, 238, 255};
constexpr Rgb pump_teal{24, 190, 158};
constexpr Rgb motor_gray{206, 210, 218};
constexpr Rgb valve_red{214, 62, 44};
constexpr Rgb leg_gray{118, 126, 140};
constexpr Rgb glass_gray{190, 212, 232};

Rgb tube_color(Role role)
{
    switch (role)
    {
    case Role::Water:
    case Role::Lake:
        return water_blue;
    case Role::Tank:
        return glass_gray;
    case Role::Mains:
        return main_blue;
    case Role::Jet:
        return jet_blue;
    case Role::Flow:
        return flow_white;
    case Role::Pump:
        return pump_teal;
    case Role::Motor:
        return motor_gray;
    case Role::Valve:
        return valve_red;
    case Role::Stand:
        return leg_gray;
    default:
        return pipe_blue;
    }
}

// The turn that takes z to a direction.
view3d::Quat turn_to(const Vec3& direction)
{
    const Vec3 across = math::cross(Vec3{0.0, 0.0, 1.0}, direction);
    const Real sine = math::length(across);
    if (!(sine > Real{1e-12}))
    {
        return math::from_axis_angle(Vec3{1.0, 0.0, 0.0}, direction.z < Real{0} ? pi : Real{0});
    }
    return math::from_axis_angle(across / sine, std::atan2(sine, direction.z));
}

Ribbon circle(const Scale& scale, const Vec3& middle, Real radius, const Rgb& color, float pixels)
{
    constexpr int parts = 64;
    Ribbon ribbon{color, pixels, {}};
    for (int i = 0; i <= parts; ++i)
    {
        const Real angle = Real{2} * pi * static_cast<Real>(i) / parts;
        ribbon.parts.push_back(
            {scale.place(middle + Vec3{std::cos(angle), std::sin(angle), 0.0} * radius), 0.8F});
    }
    return ribbon;
}

void add_bars(const view3d::Frame& frame, const Scale& scale, const Vec3& eye, float pixels,
              WorldPicture& picture)
{
    std::vector<const view3d::Tube*> clear;
    const auto add = [&](const Vec3& a, const Vec3& b, Real radius, const Rgb& color,
                         Bar::Stuff stuff) {
        const Vec3 whole = b - a;
        const Real length = math::length(whole);
        if (!(length > Real{0}))
        {
            return;
        }
        picture.bars.push_back({scale.place((a + b) * Real{0.5}), scale.length(radius),
                                scale.length(length * Real{0.5}),
                                Scale::turn(turn_to(whole / length)), color, stuff});
    };
    for (const view3d::Tube& t : frame.tubes)
    {
        const Rgb color = tube_color(t.role);
        switch (t.role)
        {
        case Role::Tank:
        case Role::Lake:
        case Role::Water:
            clear.push_back(&t);
            break;
        case Role::Flow:
            add(t.radius > t.end_radius ? t.a : t.b, t.radius > t.end_radius ? t.b : t.a,
                std::max(t.radius, t.end_radius), color, Bar::Stuff::Cone);
            break;
        case Role::Pipe:
        {
            add(t.a, t.b, t.radius, color, Bar::Stuff::Solid);
            // A collar at each end, where it is long enough to have two.
            const Vec3 along = math::normalize(t.b - t.a);
            if (math::distance(t.a, t.b) > Real{4} * t.radius)
            {
                add(t.a, t.a + along * t.radius, Real{1.35} * t.radius, color, Bar::Stuff::Solid);
                add(t.b - along * t.radius, t.b, Real{1.35} * t.radius, color, Bar::Stuff::Solid);
            }
            break;
        }
        default:
            add(t.a, t.b, t.radius, color, Bar::Stuff::Solid);
            break;
        }
    }
    // The farthest first, and the water in a tank before its wall.
    std::stable_sort(clear.begin(), clear.end(),
                     [&](const view3d::Tube* one, const view3d::Tube* other) {
                         const auto away = [&](const view3d::Tube& t) {
                             return std::hypot(t.a.x - eye.x, t.a.y - eye.y);
                         };
                         const Real a = away(*one);
                         const Real b = away(*other);
                         return a != b ? a > b : one->role != Role::Tank && other->role == Role::Tank;
                     });
    for (const view3d::Tube* t : clear)
    {
        const bool tank = t->role == Role::Tank;
        add(t->a, t->b, t->radius, tube_color(t->role),
            tank ? Bar::Stuff::Glass : Bar::Stuff::Water);
        if (tank)
        {
            picture.ribbons.push_back(circle(scale, t->a, t->radius, glass_gray, pixels));
            picture.ribbons.push_back(circle(scale, t->b, t->radius, glass_gray, pixels * 1.5F));
        }
    }
}

// Which of the looks that take turns a body has.
std::size_t look_of(std::size_t source, const std::vector<malloy::scene::Id>& ids)
{
    return source < ids.size() ? static_cast<std::size_t>(ids[source] - 1) : source;
}
} // namespace

namespace
{
// Of our own planets, by their masses as parts of the Sun's: Jupiter and Saturn, Uranus and
// Neptune, the Earth, Venus, Mars, and then Mercury and the moons.
constexpr Real sun = 1.988e30; // kg
constexpr Real least_star = 0.075 * sun; // below it no hydrogen burns
constexpr Real ringless = 1e27; // Jupiter, whose ring nobody sees from here, and heavier ones
Surface like_ours(Real share)
{
    return share >= 1e-4     ? Surface::Giant
           : share >= 1e-5   ? Surface::Ice
           : share >= 2.7e-6 ? Surface::Ocean
           : share >= 2e-6   ? Surface::Cloud
           : share >= 7e-7   ? Surface::Ocean
           : share >= 2.5e-7 ? Surface::Desert
                             : Surface::Rock;
}
} // namespace

std::vector<Surface> world_surfaces(const view3d::Frame& frame,
                                    const std::vector<malloy::scene::Id>& ids,
                                    malloy::scenario::Units units)
{
    constexpr Real star_factor = 20;
    constexpr Real small_part = 0.02; // of the middle mass of the worlds
    constexpr std::size_t many = 60;  // from here on they are a crowd of small bodies
    constexpr std::array<Surface, 6> turns{Surface::Ocean, Surface::Desert, Surface::Cloud,
                                           Surface::Giant, Surface::Ice,    Surface::Rock};

    std::size_t bodies = 0;
    std::vector<Real> masses;
    const view3d::Point* heaviest = nullptr;
    for (const view3d::Point& p : frame.points)
    {
        bodies = std::max(bodies, p.source + 1);
        if (p.role == Role::Mass)
        {
            masses.push_back(p.weight);
            heaviest = heaviest == nullptr || p.weight > heaviest->weight ? &p : heaviest;
        }
    }
    std::vector<Surface> surfaces(bodies, Surface::Rock);
    if (heaviest == nullptr)
    {
        return surfaces;
    }
    if (units == malloy::scenario::Units::SI)
    {
        for (const view3d::Point& p : frame.points)
        {
            if (p.role == Role::Mass)
            {
                surfaces[p.source] =
                    p.weight >= least_star ? Surface::Star : like_ours(p.weight / sun);
            }
        }
        return surfaces;
    }
    std::sort(masses.begin(), masses.end());
    // A few that are about as heavy can be stars together.
    constexpr std::size_t most_stars = 4;
    const auto lights = static_cast<std::size_t>(
        std::count_if(masses.begin(), masses.end(),
                      [&](Real mass) { return mass > heaviest->weight / 2; }));
    const bool star =
        lights <= most_stars && masses.size() > lights &&
        heaviest->weight >= star_factor * masses[masses.size() - 1 - lights];
    const std::size_t worlds = masses.size() - (star ? lights : 0U);
    const Real middle = masses[worlds / 2];
    const bool as_here = star && masses.front() < Real{1e-5} * heaviest->weight;
    for (const view3d::Point& p : frame.points)
    {
        if (p.role != Role::Mass)
        {
            continue;
        }
        if (star && p.weight > heaviest->weight / 2)
        {
            surfaces[p.source] = Surface::Star;
        }
        else if (as_here && worlds < many)
        {
            surfaces[p.source] = like_ours(p.weight / heaviest->weight);
        }
        else if (worlds < many && p.weight >= small_part * middle)
        {
            // The second is the first world of a scene that begins with its star.
            surfaces[p.source] = turns[(look_of(p.source, ids) + turns.size() - 1) % turns.size()];
        }
    }
    return surfaces;
}

void WorldLooks::begin(const view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids,
                       malloy::scenario::Units units)
{
    units_ = units;
    known_.clear();
    update(frame, ids);
}

void WorldLooks::update(const view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids)
{
    surfaces_ = world_surfaces(frame, ids, units_);
    Real heaviest = 0.0;
    for (const view3d::Point& p : frame.points)
    {
        heaviest = p.role == Role::Mass ? std::max(heaviest, p.weight) : heaviest;
    }
    std::map<malloy::scene::Id, Known> now;
    for (const view3d::Point& p : frame.points)
    {
        if (p.role != Role::Mass || p.source >= ids.size())
        {
            continue;
        }
        Surface& mine = surfaces_[p.source];
        bool star = mine == Surface::Star;
        const auto before = known_.find(ids[p.source]);
        if (const auto given = given_.find(ids[p.source]);
            before == known_.end() && given != given_.end())
        {
            mine = given->second;
            star = mine == Surface::Star;
        }
        else if (before != known_.end())
        {
            const Known& was = before->second;
            const bool same = was.weight == p.weight;
            if (was.star && p.weight == heaviest)
            {
                mine = Surface::Star;
            }
            else if (same && !was.star)
            {
                mine = was.surface;
            }
            // One that something heavier has outshone is a star again when that is gone.
            star = mine == Surface::Star || (same && was.star);
        }
        now[ids[p.source]] = Known{p.weight, mine, star};
    }
    known_ = std::move(now);
}

Rgb surface_color(Surface surface)
{
    switch (surface)
    {
    case Surface::Ocean:
        return Rgb{0x6F, 0xB4, 0xFF};
    case Surface::Giant:
        return Rgb{0xD9, 0xB4, 0x8A};
    case Surface::Star:
        return Rgb{0xFF, 0xE2, 0xB0};
    case Surface::Desert:
        return Rgb{0xF0, 0x8A, 0x5C};
    case Surface::Ice:
        return Rgb{0x8F, 0xE0, 0xE8};
    case Surface::Cloud:
        return Rgb{0xF2, 0xC8, 0x79};
    case Surface::Rock:
    case Surface::Plain:
    case Surface::Striped:
        break;
    }
    return Rgb{0xC9, 0xCC, 0xD6};
}

namespace
{
constexpr std::array<Rgb, 8> car_colors{{{196, 30, 26}, {226, 228, 230}, {34, 88, 172}, {222, 158, 24},
                                         {36, 40, 46}, {44, 120, 84}, {150, 156, 164}, {206, 92, 28}}};
constexpr Real road_unit = 4.0; // m: about a car, whatever the scene has grown to

// Colors as light and not as they are on the screen.
Rgb painted(const Rgb& c)
{
    const auto part = [](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::lround(std::pow(v / 255.0, 2.2) * 255.0));
    };
    return Rgb{part(c.r), part(c.g), part(c.b)};
}

WorldPicture road_picture(const view3d::Frame& frame, const Look& look,
                          const WorldChoices& choices)
{
    WorldPicture picture;
    picture.place = Place::Road;
    const Vec3& target = look.camera.target;
    const Scale scale{target, road_unit};
    picture.camera = camera_setup(look.camera);
    for (float& x : picture.camera.position)
    {
        x = static_cast<float>(static_cast<Real>(x) / road_unit);
    }
    // To the hills at the horizon, and as near as a hand could reach from close by.
    const Real away = math::distance(look.camera.position, target);
    picture.camera.near_plane = std::clamp(away * 0.02, 0.05, 20.0) / road_unit;
    picture.camera.far_plane = 2.5 * choices.land->reach / road_unit;
    picture.middle = scale.place(target);
    picture.to_light = Scale::direction(math::normalize(Vec3{-0.45, -0.62, 0.72}));
    picture.land = choices.land;
    picture.land_at = scale.place(choices.land->base);
    picture.meter = scale.length(Real{1});
    for (const view3d::Box& box : frame.boxes)
    {
        const view3d::Quat& q = box.orientation;
        const Vec3 up = math::rotate(q, Vec3{0.0, 0.0, 1.0});
        const Real around = Real{2} * pi * static_cast<Real>(wheel_radius);
        const Real rolled = std::fmod(choices.cars->cars()[box.source].position, around);
        picture.cars.push_back(
            Car{scale.place(box.center - up * box.half_extents.z), Scale::turn(q),
                static_cast<float>(rolled / static_cast<Real>(wheel_radius)),
                painted(car_colors[(box.source < choices.turns.size() ? choices.turns[box.source]
                                                                    : box.source) %
                                   car_colors.size()])});
    }
    return picture;
}
} // namespace

WorldPicture world_picture(const view3d::Frame& frame, const Look& look,
                           const WorldChoices& choices)
{
    if (choices.place == Place::Road)
    {
        return road_picture(frame, look, choices);
    }
    WorldPicture picture;
    picture.place = choices.place;
    const view3d::Camera& camera = look.camera;
    const Vec3& target = camera.target;
    const Real unit = math::is_finite(choices.bounds.radius) && choices.bounds.radius > 0
                          ? choices.bounds.radius
                          : Real{1};
    const Scale scale{target, unit};
    const auto pixels = [&](double logical) {
        return static_cast<float>(logical * choices.scale);
    };

    picture.camera = camera_setup(camera);
    for (float& x : picture.camera.position)
    {
        x = static_cast<float>(static_cast<Real>(x) / unit);
    }
    picture.camera.near_plane = camera.near_plane / unit;
    picture.camera.far_plane = camera.far_plane / unit;
    picture.middle = scale.place(choices.bounds.center);
    picture.to_light = Scale::direction(math::normalize(
        choices.place == Place::Space ? Vec3{-0.55, -0.62, 0.56} : Vec3{-0.55, -0.35, 0.95}));

    const Real grid = view3d::grid_spacing(Real{4} * unit, 20);
    picture.grid = scale.length(grid);
    for (const view3d::Patch& patch : frame.patches)
    {
        if (picture.floors.size() < most_floors)
        {
            picture.floors.push_back(floor_of(scale, patch, target, unit, grid));
        }
    }
    if (picture.floors.empty() && choices.place == Place::Workshop)
    {
        // Nothing holds anything up here, so there are only lines to judge
        // distance by, below the scene.
        view3d::Patch below;
        below.offset = choices.bounds.center.z - unit * Real{1.05};
        picture.floors.push_back(floor_of(scale, below, target, unit, grid));
        picture.floors.back().solid = false;
    }

    for (const view3d::Sphere& s : frame.spheres)
    {
        const bool turns = frame.segments.empty() || frame.segments.front().role != Role::Wall;
        Ball ball;
        ball.at = scale.place(s.center);
        ball.radius = scale.length(s.radius);
        ball.turn = Scale::turn(s.orientation);
        if (s.role == Role::Junction)
        {
            ball.color = pipe_blue;
            picture.balls.push_back(ball);
            continue;
        }
        ball.surface = turns ? Surface::Striped : Surface::Plain; // a particle has no turn
        ball.color = turns ? ball_colors[look_of(s.source, choices.ids) % ball_colors.size()]
                           : gas_colors[look_of(s.source, choices.ids) % gas_colors.size()];
        picture.balls.push_back(ball);
    }
    for (const view3d::Box& b : frame.boxes)
    {
        const bool real = b.role != Role::Proxy;
        picture.blocks.push_back(
            Block{scale.place(b.center), Scale::direction(b.half_extents / unit),
                  Scale::turn(b.orientation),
                  real ? block_colors[look_of(b.source, choices.ids) % block_colors.size()]
                       : no_shape,
                  real});
    }

    add_bars(frame, scale, camera.position, pixels(1.6), picture);

    const std::vector<Surface> surfaces =
        choices.surfaces.empty() ? world_surfaces(frame, choices.ids, choices.units)
                                 : choices.surfaces;
    Real smallest_node = unit;
    for (const view3d::Point& p : frame.points)
    {
        Ball ball;
        ball.at = scale.place(p.position);
        if (p.role == Role::Mass && surfaces[p.source] == Surface::Star)
        {
            picture.star = ball.at;
        }
        ball.radius = scale.length(point_radius(look, p));
        if (!(ball.radius > 0.0F))
        {
            continue; // behind the eye
        }
        switch (p.role)
        {
        case Role::Charge:
            ball.color = p.weight > 0 ? positive : p.weight < 0 ? negative : neutral;
            break;
        case Role::Node:
            ball.color = node;
            smallest_node = std::min(smallest_node, point_radius(look, p));
            break;
        default:
            ball.surface = surfaces[p.source];
            ball.color = surface_color(ball.surface);
            ball.ring = ball.surface == Surface::Giant &&
                        !(choices.units == malloy::scenario::Units::SI && p.weight > ringless);
            break;
        }
        picture.balls.push_back(ball);
    }

    const auto springs = static_cast<std::size_t>(
        std::count_if(frame.segments.begin(), frame.segments.end(),
                      [](const view3d::Segment& s) { return s.role == Role::Spring; }));
    for (const view3d::Segment& s : frame.segments)
    {
        switch (s.role)
        {
        case Role::Spring:
        {
            const Real part =
                frame.most_extended > 0 ? std::abs(s.weight) / frame.most_extended : Real{0};
            const Rgb color = mix(at_rest, s.weight > 0 ? positive : negative, part);
            const Real radius = std::min(Real{0.45} * smallest_node,
                                         Real{0.08} * math::distance(s.a, s.b));
            picture.ribbons.push_back(springs <= most_coils && radius > 0
                                          ? coil(scale, s, radius, color, pixels(2.4))
                                          : straight(scale, s, color, pixels(2.0)));
            break;
        }
        case Role::AxisX:
        case Role::AxisY:
        case Role::AxisZ:
            picture.ribbons.push_back(straight(scale, s, line_color(s.role), pixels(2.6)));
            break;
        case Role::Wall:
            picture.ribbons.push_back(straight(scale, s, wall, pixels(1.6), 0.6F));
            break;
        default:
            break;
        }
    }
    for (const view3d::Arrow& a : frame.arrows)
    {
        for (const view3d::Segment& s : view3d::arrow_lines(a))
        {
            picture.ribbons.push_back(straight(scale, s, line_color(a.role), pixels(3.0)));
        }
    }
    add_trails(frame, choices.trails, surfaces, scale, pixels(2.4), picture.ribbons);
    return picture;
}

view3d::Frame without_unseen_planes(view3d::Frame frame, const Vec3& eye)
{
    if (frame.patches.size() > most_floors)
    {
        frame.patches.resize(most_floors);
    }
    std::erase_if(frame.patches, [&](const view3d::Patch& patch) {
        return math::dot(patch.normal, eye) <= patch.offset;
    });
    return frame;
}

void DetailChooser::note(double seconds)
{
    if (detail_ == Detail::Simple || ++seen_ <= 0)
    {
        return;
    }
    seconds_ += std::min(seconds, most_counted);
    if (seen_ < pictures)
    {
        return;
    }
    if (seconds_ > too_long * pictures)
    {
        reset(detail_ == Detail::Full ? Detail::Low : Detail::Simple);
        return;
    }
    seen_ = 0;
    seconds_ = 0.0;
}

void DetailChooser::reset(Detail detail)
{
    detail_ = detail;
    seen_ = -5;
    seconds_ = 0.0;
}
} // namespace viewer
