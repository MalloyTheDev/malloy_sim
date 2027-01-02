#include <malloy/scene/starts.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <malloy/nbody/orbit.hpp>
#include <malloy/nbody/real_bodies.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/scenario/draft.hpp>
#include <malloy/scene/ready.hpp>
#include <malloy/scene/timeline.hpp>

namespace malloy::scene
{
namespace
{
using math::Vec3;
using scenario::Object;
using scenario::ObjectKind;
using scenario::ScenarioType;

constexpr Real day = 86400.0; // s
constexpr Real pi = std::numbers::pi_v<Real>;

constexpr std::array all{
    Beginning{"inner_planets", World::Space, "The Sun and four planets", "The Sun and four planets",
              "The Sun, Mercury, Venus, the Earth and Mars with their real masses, as far out as "
              "they are. Their paths are round and lie in one plane, which the real ones do not "
              "quite. Moons are left out."},
    Beginning{"eight_planets", World::Space, "All eight planets", "The Sun and eight planets",
              "The Sun and its planets with their real masses, as far out as they are. Their paths "
              "are round and lie in one plane, which the real ones do not quite. Moons are left "
              "out."},
    Beginning{"earth_and_moon", World::Space, "The Earth and the Moon", "The Earth and the Moon",
              "With their real masses, as far apart as they are on average, on a round path. The "
              "Sun's pull is left out."},
    Beginning{"sun", World::Space, "Only the Sun", "", "The Sun with its real mass, and nothing else."},
    Beginning{"tower", World::Workshop, "Solids", "Ball and tower",
              "A tower of five boxes as heavy as wood, and a steel ball that is thrown at it."},
    Beginning{"frame", World::Workshop, "Springs", "Springy cube",
              "Eight balls held together by springs as a cube, pulled out of shape. There is no "
              "gravity here."},
    Beginning{"charged_balls", World::Workshop, "Charges", "Charged balls",
              "Three light balls go round a heavy one with the opposite charge. There is no gravity "
              "here, and no light is given off."},
    Beginning{"gas", World::Workshop, "Gas", "Gas in a box",
              "A box with 125 balls that bounce without loss. There is no gravity here."},
    Beginning{"floor", World::Empty, "A floor", "", "A level floor and the Earth's gravity."},
    Beginning{"car", World::Road, "A car on a road", "A car on a road",
              "A middle-sized car on a road over a low hill, with a third of its throttle. Its "
              "numbers are guesses."},
    Beginning{"road", World::Road, "Only a road", "", "A road over a low hill."},
    Beginning{"tank", World::Water, "A tank with a tap", "A tank with a tap",
              "A tank with 1.2 m of water, and an open tap near its foot. It runs slower as the "
              "water goes down. What the bends of the tap lose is a guess."},
    Beginning{"two_tanks", World::Water, "Two tanks and a pipe", "Two tanks and a pipe",
              "A pipe between a full tank and one that is nearly empty. The water comes to one "
              "height in both, and swings a little past it first. How far depends on what the way in "
              "and out loses, which is a guess."},
    Beginning{"water_tower", World::Water, "A pump and a water tower", "A pump and a water tower",
              "A pump fills a tank 12 m up from a lake, and a tap down below runs from it. The "
              "pump's curve, the power it takes and what the bends lose are guesses."},
    Beginning{"town_mains", World::Water, "The pipes of a house", "The pipes of a house",
              "A town's main gives them 4 bar. A tap runs in the kitchen, and a shower "
              "two floors up. What the bends and taps lose is a guess, chosen so that they give "
              "about as much as real ones."},
    Beginning{"ground", World::Water, "Only the ground", "", "Ground to put tanks and pipes on."},
};

Object blank(ObjectKind kind)
{
    Object made{kind, {}};
    for (const scenario::Field& field : scenario::fields(kind))
    {
        made.values.insert(made.values.end(), field.count, field.start);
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

void pace(Scene& scene, Real dt, Real seconds)
{
    scene.science.settings.simulation.dt = dt;
    scene.science.settings.steps = static_cast<int>(std::ceil(seconds / dt));
}

// --- Space ---

// Real bodies on round paths about the first of them, and at rest as a whole.
void put_round(Scene& scene, std::initializer_list<std::string_view> ids)
{
    std::vector<nbody::Body3D> bodies;
    std::vector<std::string_view> names;
    Vec3 push{};
    Real mass{0};
    for (const std::string_view id : ids)
    {
        const nbody::RealBody& one = *nbody::real_body(id);
        nbody::Body3D body;
        body.mass = one.mass;
        if (!bodies.empty())
        {
            body.position = Vec3{std::cos(one.longitude), std::sin(one.longitude), 0.0} *
                            one.distance;
            body.velocity = nbody::circular_velocity(bodies.front(), body.mass, body.position,
                                                     Vec3{0.0, 0.0, 1.0},
                                                     scene.science.settings.nbody_settings);
        }
        push += body.velocity * body.mass;
        mass += body.mass;
        names.push_back(one.name);
        bodies.push_back(body);
    }
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        Object body = blank(ObjectKind::Body3);
        set(body, "mass", {bodies[i].mass});
        set(body, "px", bodies[i].position);
        set(body, "vx", bodies[i].velocity - push / mass);
        add(scene, std::move(body), std::string{names[i]});
    }
}

// --- A workshop ---

// The scene after a few ready-made things have been put into it. `settle` can change the
// first object of each.
Scene with_things(Scene scene, const std::vector<std::pair<std::string_view, Spot>>& things,
                  void (*settle)(std::string_view, Object&))
{
    Timeline::Begun begun = Timeline::begin(std::move(scene));
    for (const auto& [id, spot] : things)
    {
        Making made = make_ready(*begun.run, id, spot);
        for (Change& change : made.changes)
        {
            if (auto* const thing = std::get_if<Add>(&change))
            {
                settle(id, thing->thing.object);
            }
        }
        begun.run->change(std::move(made.changes));
    }
    return begun.run->now();
}

Scene tower()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D);
    pace(scene, 0.002, 20.0);
    return with_things(std::move(scene), {{"tower", {}}, {"heavy_ball", Spot{{-7.0, 0.0, 4.5}, true}}},
                       [](std::string_view id, Object& object) {
                           if (id == "heavy_ball")
                           {
                               set(object, "vx", Vec3{10.0, 0.0, 0.0}); // m/s
                           }
                       });
}

Scene frame()
{
    Scene scene = blank_scene(ScenarioType::Springs3D);
    pace(scene, 0.002, 20.0);
    std::vector<Id> balls;
    std::vector<Vec3> at; // as the springs are at rest
    for (int corner = 0; corner < 8; ++corner)
    {
        const Vec3 place{static_cast<Real>(corner & 1) - 0.5,
                         static_cast<Real>((corner >> 1) & 1) - 0.5,
                         static_cast<Real>((corner >> 2) & 1) - 0.5};
        // The upper four are turned by 40 degrees, and higher than they want to be.
        const Real turn = place.z > Real{0} ? 2 * pi / 9 : Real{0};
        Object ball = blank(ObjectKind::SpringNode3);
        set(ball, "mass", {1.0});
        set(ball, "px", Vec3{place.x * std::cos(turn) - place.y * std::sin(turn),
                             place.x * std::sin(turn) + place.y * std::cos(turn),
                             place.z > Real{0} ? 0.8 : place.z});
        balls.push_back(add(scene, std::move(ball)));
        at.push_back(place);
    }
    for (std::size_t a = 0; a < at.size(); ++a)
    {
        for (std::size_t b = a + 1; b < at.size(); ++b)
        {
            const Real rest = math::distance(at[a], at[b]);
            if (rest > Real{1.5})
            {
                continue; // through the middle. The sides and their diagonals hold it.
            }
            Object spring = blank(ObjectKind::Spring);
            set(spring, "a", {static_cast<Real>(balls[a])});
            set(spring, "b", {static_cast<Real>(balls[b])});
            set(spring, "stiffness", {60.0});
            set(spring, "damping", {0.05});
            set(spring, "rest_length", {rest});
            add(scene, std::move(spring));
        }
    }
    return scene;
}

Scene charged_balls()
{
    Scene scene = blank_scene(ScenarioType::Charges3D);
    pace(scene, 0.001, 20.0);
    constexpr Real heavy_charge = 1e-3; // C
    constexpr Real light_charge = -2e-5;
    constexpr Real light = 2.0; // kg
    const auto put = [&](Real mass, Real q, const Vec3& at, const Vec3& speed, const char* name) {
        Object ball = blank(ObjectKind::Charge3);
        set(ball, "mass", {mass});
        set(ball, "q", {q});
        set(ball, "px", at);
        set(ball, "vx", speed);
        add(scene, std::move(ball), name);
    };
    put(1e5, heavy_charge, {}, {}, "Heavy ball");
    const Real coulomb = scene.science.settings.charge3d_settings.k;
    for (int i = 0; i < 3; ++i)
    {
        // The speed of a round path about the heavy one alone: m v^2 / r = k q Q / r^2.
        const Real r = Real{1.5} + Real{0.8} * static_cast<Real>(i);
        const Real turn = 2 * pi * static_cast<Real>(i) / 3;
        const Real speed = std::sqrt(-coulomb * heavy_charge * light_charge / (light * r));
        const Real lean = Real{0.3} * static_cast<Real>(i);
        put(light, light_charge, Vec3{std::cos(turn), std::sin(turn), 0.0} * r,
            Vec3{-std::sin(turn) * std::cos(lean), std::cos(turn) * std::cos(lean),
                 std::sin(lean)} *
                speed,
            "Light ball");
    }
    return scene;
}

Scene gas()
{
    Scene scene = blank_scene(ScenarioType::Particles3D);
    pace(scene, 0.002, 20.0);
    constexpr int side = 5;
    constexpr int count = side * side * side;
    constexpr Real golden = 2.399963229728653; // rad
    for (int i = 0; i < count; ++i)
    {
        // One speed, and directions spread evenly over a ball.
        const Real z = Real{1} - (Real{2} * static_cast<Real>(i) + Real{1}) / Real{count};
        const Real flat = std::sqrt(Real{1} - z * z);
        const Real turn = golden * static_cast<Real>(i);
        const auto place = [](int n) { return Real{0.36} * static_cast<Real>(n - side / 2); };
        Object ball = blank(ObjectKind::Particle3);
        set(ball, "mass", {0.1});
        set(ball, "radius", {0.06});
        set(ball, "px", Vec3{place(i % side), place(i / side % side), place(i / side / side)});
        // Neighbors in the list go different ways.
        set(ball, "vx", Vec3{flat * std::cos(turn), flat * std::sin(turn), z} * Real{2});
        add(scene, std::move(ball));
    }
    return scene;
}

// --- A road ---

Scene road(bool car)
{
    Scene scene = blank_scene(ScenarioType::Cars);
    pace(scene, 0.01, 120.0);
    std::vector<std::pair<std::string_view, Spot>> things;
    for (const char* const piece : {"level_road", "level_road", "uphill", "uphill", "level_road",
                                    "downhill", "downhill", "level_road"})
    {
        things.emplace_back(piece, Spot{});
    }
    if (car)
    {
        things.emplace_back("car", Spot{});
    }
    return with_things(std::move(scene), things, [](std::string_view id, Object& object) {
        if (id == "car")
        {
            set(object, "throttle", {1.0 / 3.0});
        }
    });
}

// --- Water ---

struct Plumber
{
    Scene scene{blank_scene(ScenarioType::Pipes)};

    Id vessel(ObjectKind kind, const char* name, const Vec3& at,
              std::initializer_list<std::pair<const char*, Real>> values = {})
    {
        Object made = blank(kind);
        for (const auto& [field, value] : values)
        {
            set(made, field, {value});
        }
        set(made, "elevation", {at.z});
        set(made, "px", {at.x, at.y});
        return add(scene, std::move(made), name);
    }

    // An end is a vessel and a height, as a pipe counts it: from the floor of a tank, and
    // otherwise from 0. `loss` is a guess at what the bends, the tap and the way in lose.
    struct End
    {
        Id vessel{no_id}; // none is the open air
        Real height{0.0};
    };
    Object pipe(const End& from, const End& to, Real length, Real width, Real loss) const
    {
        Object made = blank(ObjectKind::Pipe);
        set(made, "from", {static_cast<Real>(from.vessel)});
        set(made, "from_height", {from.height});
        set(made, "to", {static_cast<Real>(to.vessel)});
        set(made, "to_height", {to.height});
        set(made, "length", {length});
        set(made, "diameter", {width});
        set(made, "loss", {loss});
        return made;
    }
    void tap(const char* name, const End& from, Real outlet, Real length, Real width, Real jet,
             Real loss = 3.0)
    {
        Object made = pipe(from, {no_id, outlet}, length, width, loss);
        set(made, "jet_diameter", {jet});
        add(scene, std::move(made), name);
    }
};

Scene water(std::string_view id)
{
    Plumber by;
    pace(by.scene, 1.0 / 60.0, 600.0);
    if (id == "tank")
    {
        const Id tank = by.vessel(ObjectKind::Tank, "Tank", {0.0, 0.0, 0.5},
                                  {{"area", 0.4}, {"height", 1.5}, {"level", 1.2}});
        by.tap("Tap", {tank, 0.05}, 0.55, 0.3, 0.02, 0.015);
    }
    else if (id == "two_tanks")
    {
        const Id full = by.vessel(ObjectKind::Tank, "Full tank", {-2.5, 0.0, 0.0},
                                  {{"area", 1.0}, {"height", 2.0}, {"level", 1.8}});
        const Id other = by.vessel(ObjectKind::Tank, "Other tank", {2.5, 0.0, 0.0},
                                   {{"area", 1.0}, {"height", 2.0}, {"level", 0.3}});
        add(by.scene, by.pipe({full, 0.1}, {other, 0.1}, 4.0, 0.2, 1.0), "Pipe");
    }
    else if (id == "water_tower")
    {
        const Id lake = by.vessel(ObjectKind::Lake, "Lake", {-12.0, 0.0, 0.0});
        const Id high = by.vessel(ObjectKind::Tank, "Water tower", {0.0, 0.0, 12.0},
                                   {{"area", 6.0}, {"height", 3.0}, {"level", 1.0}});
        Object lift = by.pipe({lake, -1.0}, {high, 0.0}, 18.0, 0.06, 3.0);
        pipes::Pipe rated;
        pipes::fit_pump(rated, 20.0, 0.003, 0.6); // m, m3/s
        set(lift, "pump_head", {rated.pump_head});
        set(lift, "pump_flow", {rated.pump_flow});
        set(lift, "pump_best_flow", {rated.pump_best_flow});
        set(lift, "pump_exponent", {rated.pump_exponent});
        set(lift, "pump_efficiency", {rated.pump_efficiency});
        add(by.scene, std::move(lift), "Pump");
        by.tap("Tap", {high, 0.0}, 1.0, 14.0, 0.025, 0.012);
    }
    else if (id == "town_mains")
    {
        const Id mains = by.vessel(ObjectKind::Lake, "Main", {-12.0, 0.0, 41.0});
        const Id kitchen = by.vessel(ObjectKind::Junction, "Kitchen", {0.0, 0.0, 1.0});
        const Id bath = by.vessel(ObjectKind::Junction, "Bath", {3.0, 4.0, 5.0});
        add(by.scene, by.pipe({mains, 0.0}, {kitchen, 0.0}, 20.0, 0.025, 6.0), "Supply");
        add(by.scene, by.pipe({kitchen, 0.0}, {bath, 0.0}, 9.0, 0.015, 5.0), "To the bath");
        by.tap("Kitchen tap", {kitchen, 0.0}, 1.2, 0.5, 0.015, 0.015, 700.0);
        by.tap("Shower", {bath, 0.0}, 7.0, 2.2, 0.015, 0.008, 700.0);
    }
    return std::move(by.scene);
}
} // namespace

std::span<const Beginning> beginnings()
{
    return all;
}

std::optional<Scene> begin_with(std::string_view id)
{
    const auto found =
        std::find_if(all.begin(), all.end(), [id](const Beginning& one) { return one.id == id; });
    if (found == all.end())
    {
        return std::nullopt;
    }
    Scene scene = blank_scene(ScenarioType::NBody3D);
    if (id == "inner_planets")
    {
        pace(scene, day / 4, 3653 * day);
        put_round(scene, {"sun", "mercury", "venus", "earth", "mars"});
    }
    else if (id == "eight_planets")
    {
        pace(scene, day / 4, 36525 * day); // as often as a moon of Mercury needs
        put_round(scene, {"sun", "mercury", "venus", "earth", "mars", "jupiter", "saturn",
                          "uranus", "neptune"});
    }
    else if (id == "earth_and_moon")
    {
        pace(scene, day / 24, 365 * day);
        put_round(scene, {"earth", "moon"});
    }
    else if (id == "sun")
    {
        pace(scene, day / 4, 3653 * day);
        put_round(scene, {"sun"});
    }
    else if (id == "tower")
    {
        scene = tower();
    }
    else if (id == "frame")
    {
        scene = frame();
    }
    else if (id == "charged_balls")
    {
        scene = charged_balls();
    }
    else if (id == "gas")
    {
        scene = gas();
    }
    else if (id == "floor")
    {
        scene = blank_scene(ScenarioType::Rigid3D);
        pace(scene, 0.002, 20.0);
    }
    else if (found->world == World::Water)
    {
        scene = water(id);
    }
    else
    {
        scene = road(id == "car");
    }
    scene.name = found->scene;
    if (!found->scene.empty())
    {
        scene.notes = found->note; // and none for one to be filled, where it would not stay true
    }
    return scene;
}
} // namespace malloy::scene
