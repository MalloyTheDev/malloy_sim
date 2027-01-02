#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <random>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/scenario/scenario.hpp>

// What several of the scenario test files need: text to scenario, a folder for
// files, a foreign locale and random scenarios.
namespace scenario_test_tools
{
using malloy::math::Real;

inline malloy::scenario::Scenario parsed(const std::string& text)
{
    std::istringstream in(text);
    malloy::scenario::ScenarioParseResult r = malloy::scenario::parse_scenario(in);
    if (!r.ok)
    {
        std::cerr << "a test scenario did not parse: " << r.error << '\n';
    }
    return std::move(r.scenario);
}

// A directory of scenario files that is removed again.
class TestFolder
{
public:
    // Its own name each time, since CTest may run two builds at once.
    TestFolder()
        : path_{std::filesystem::temp_directory_path() /
                ("malloy_scenario_tests_" + std::to_string(std::random_device{}()) + "_" +
                 std::to_string(std::random_device{}()))}
    {
        std::filesystem::create_directories(path_);
    }
    ~TestFolder()
    {
        std::error_code ignored;
        std::filesystem::remove_all(path_, ignored);
    }
    TestFolder(const TestFolder&) = delete;
    TestFolder& operator=(const TestFolder&) = delete;

    std::string write(const std::string& name, const std::string& text) const
    {
        std::ofstream(path_ / name, std::ios::binary) << text;
        return (path_ / name).string();
    }
    std::string path() const { return path_.string(); }

private:
    std::filesystem::path path_;
};

// The global locale with a decimal comma and digit grouping, until it goes out of
// scope.
class CommaLocale
{
public:
    CommaLocale()
        : before_{std::locale::global(std::locale{std::locale::classic(), new Comma})}
    {
    }
    ~CommaLocale() { std::locale::global(before_); }
    CommaLocale(const CommaLocale&) = delete;
    CommaLocale& operator=(const CommaLocale&) = delete;

private:
    struct Comma : std::numpunct<char>
    {
        char do_decimal_point() const override { return ','; }
        char do_thousands_sep() const override { return '.'; }
        std::string do_grouping() const override { return "\3"; }
    };
    std::locale before_;
};

// Random numbers that are the same on every platform, which the distributions of
// the standard library are not.
class Random
{
public:
    explicit Random(std::uint64_t seed) : engine_{seed} {}

    std::size_t below(std::size_t count) { return static_cast<std::size_t>(engine_() % count); }
    bool chance(std::size_t one_in) { return below(one_in) == 0; }
    Real between(Real low, Real high)
    {
        return low + (high - low) * (static_cast<Real>(engine_() >> 11) * 0x1.0p-53);
    }
    malloy::math::Vec2 vec2(Real size)
    {
        const Real x = between(-size, size);
        return {x, between(-size, size)};
    }
    malloy::math::Vec3 vec3(Real size)
    {
        const malloy::math::Vec2 xy = vec2(size);
        return {xy.x, xy.y, between(-size, size)};
    }
    std::uint64_t bits() { return engine_(); }

private:
    std::mt19937_64 engine_;
};

inline constexpr malloy::scenario::ScenarioType all_types[] = {
    malloy::scenario::ScenarioType::NBody,     malloy::scenario::ScenarioType::NBody3D,
    malloy::scenario::ScenarioType::Particles, malloy::scenario::ScenarioType::Particles3D,
    malloy::scenario::ScenarioType::Rigid,     malloy::scenario::ScenarioType::Rigid3D,
    malloy::scenario::ScenarioType::Springs,   malloy::scenario::ScenarioType::Springs3D,
    malloy::scenario::ScenarioType::Charges,   malloy::scenario::ScenarioType::Charges3D};

// Gives every box the moments of inertia the parser computes for its size and mass.
inline void compute_box_inertias(malloy::scenario::Scenario& s)
{
    for (malloy::rigid::RigidBody2D& b : s.rigid_bodies)
    {
        const malloy::math::Vec2& h = b.half_extents;
        if (h.x != 0.0 || h.y != 0.0)
        {
            b.inertia = b.mass * (4.0 * h.x * h.x + 4.0 * h.y * h.y) / 12.0;
        }
    }
    for (malloy::rigid::RigidBody3D& b : s.rigid_bodies3d)
    {
        const malloy::math::Vec3& h = b.half_extents;
        if (h.x != 0.0 || h.y != 0.0 || h.z != 0.0)
        {
            b.inertia = malloy::rigid::box_inertia(h, b.mass);
        }
    }
}

// A scenario that a file could hold and its world accepts, with two to nine bodies
// anywhere, which may overlap.
inline malloy::scenario::Scenario random_scenario(malloy::scenario::ScenarioType type,
                                                  Random& random)
{
    using malloy::scenario::ScenarioType;
    namespace math = malloy::math;

    malloy::scenario::Scenario s;
    s.type = type;
    s.simulation.dt = random.between(1e-4, 2e-3);
    s.steps = static_cast<int>(random.below(5000));
    s.output_every = static_cast<int>(random.below(500) + 1);
    const std::size_t count = 2 + random.below(8);
    const auto mass = [&] { return random.between(0.1, 10.0); };
    const auto point2 = [&](auto& list) {
        for (auto& b : list)
        {
            b.mass = mass();
            b.position = random.vec2(5.0);
            b.velocity = random.vec2(2.0);
        }
    };
    const auto point3 = [&](auto& list) {
        for (auto& b : list)
        {
            b.mass = mass();
            b.position = random.vec3(5.0);
            b.velocity = random.vec3(2.0);
        }
    };
    const auto contact = [&](auto& settings) {
        settings.restitution = random.between(0.0, 1.0);
        settings.friction = random.between(0.0, 2.0);
    };
    const auto temperature = [&] { return random.chance(2) ? 0.0 : random.between(0.1, 3.0); };
    const auto springs = [&](malloy::springs::SpringNetwork& network) {
        for (std::size_t i = 0; i < 2 * count; ++i)
        {
            const std::size_t a = random.below(count);
            const std::size_t b = (a + 1 + random.below(count - 1)) % count;
            network.add({a, b, random.between(0.0, 3.0), random.between(0.0, 50.0),
                         random.between(0.0, 1.0)});
        }
    };

    switch (type)
    {
    case ScenarioType::NBody:
    case ScenarioType::NBody3D:
        s.nbody_settings = {random.between(0.0, 3.0), random.between(0.0, 0.5)};
        (type == ScenarioType::NBody ? s.bodies.resize(count) : s.bodies3d.resize(count));
        point2(s.bodies);
        point3(s.bodies3d);
        break;
    case ScenarioType::Particles:
    {
        auto& p = s.particle_settings;
        contact(p);
        p.gravity = random.vec2(10.0);
        p.bounds = {math::Vec2{-4.0, -3.0} + random.vec2(1.0),
                    math::Vec2{4.0, 3.0} + random.vec2(1.0)};
        p.wall_temperature = {temperature(), temperature(), temperature(), temperature()};
        p.seed = random.bits();
        s.particle_list.resize(count);
        point2(s.particle_list);
        for (auto& particle : s.particle_list)
        {
            particle.radius = random.between(0.0, 0.5);
        }
        break;
    }
    case ScenarioType::Particles3D:
    {
        auto& p = s.particle3d_settings;
        contact(p);
        p.gravity = random.vec3(10.0);
        p.bounds = {math::Vec3{-4.0, -3.0, -2.0} + random.vec3(1.0),
                    math::Vec3{4.0, 3.0, 2.0} + random.vec3(1.0)};
        p.wall_temperature = {temperature(), temperature(), temperature(),
                              temperature(), temperature(), temperature()};
        p.seed = random.bits();
        s.particle_list3d.resize(count);
        point3(s.particle_list3d);
        for (auto& particle : s.particle_list3d)
        {
            particle.radius = random.between(0.0, 0.5);
        }
        break;
    }
    case ScenarioType::Rigid:
    {
        contact(s.rigid_settings);
        s.rigid_settings.gravity = random.vec2(10.0);
        for (std::size_t i = random.below(4); i > 0; --i)
        {
            const math::Vec2 direction = random.vec2(1.0);
            s.rigid_settings.ground.push_back(
                {direction / math::length(direction), random.between(-3.0, 3.0)});
        }
        s.rigid_bodies.resize(count);
        point2(s.rigid_bodies);
        // A file that has a box may not have a disc (issue #48).
        const bool boxes = random.chance(2);
        for (auto& b : s.rigid_bodies)
        {
            b.angle = random.between(-7.0, 7.0);
            b.angular_velocity = random.between(-3.0, 3.0);
            if (boxes)
            {
                b.half_extents = {random.between(0.1, 2.0), random.between(0.1, 2.0)};
            }
            else if (random.chance(3))
            {
                b.mass = b.inertia = std::numeric_limits<Real>::infinity();
                b.velocity = {};
                b.angular_velocity = 0.0;
                b.radius = random.between(0.0, 1.0);
            }
            else
            {
                b.inertia = random.between(0.1, 4.0);
                b.radius = random.between(0.0, 1.0);
                b.local_center_of_mass = random.vec2(0.5);
            }
        }
        break;
    }
    case ScenarioType::Rigid3D:
    {
        auto& settings = s.rigid3d_settings;
        contact(settings);
        settings.gravity = random.vec3(10.0);
        settings.force = random.vec3(3.0);
        settings.torque = random.vec3(3.0);
        for (std::size_t i = random.below(4); i > 0; --i)
        {
            const math::Vec3 direction = random.vec3(1.0);
            settings.ground.push_back(
                {direction / math::length(direction), random.between(-3.0, 3.0)});
        }
        s.rigid_bodies3d.resize(count);
        point3(s.rigid_bodies3d);
        for (auto& b : s.rigid_bodies3d)
        {
            b.angular_velocity = random.vec3(3.0);
            if (!random.chance(4)) // otherwise not turned
            {
                b.orientation =
                    math::from_axis_angle(random.vec3(1.0), random.between(-7.0, 7.0));
            }
            const std::size_t shape = random.below(3);
            if (shape == 0)
            {
                b.half_extents = {random.between(0.1, 2.0), random.between(0.1, 2.0),
                                  random.between(0.1, 2.0)};
            }
            else if (shape == 1)
            {
                b.radius = random.between(0.1, 2.0);
                const Real ball = 2.0 / 5.0 * b.mass * b.radius * b.radius;
                b.inertia = {ball, ball, ball};
            }
            else
            {
                b.radius = random.chance(2) ? 0.0 : random.between(0.1, 2.0);
                b.inertia = {random.between(1.0, 1.9), random.between(1.0, 1.9),
                             random.between(1.0, 1.9)};
            }
        }
        break;
    }
    case ScenarioType::Springs:
        s.spring_bodies.resize(count);
        point2(s.spring_bodies);
        springs(s.spring_network);
        break;
    case ScenarioType::Springs3D:
        s.spring_bodies3d.resize(count);
        point3(s.spring_bodies3d);
        springs(s.spring_network3d);
        break;
    case ScenarioType::Charges:
        s.charge_settings = {random.between(0.0, 3.0), random.vec2(2.0),
                             random.between(-2.0, 2.0), random.between(0.0, 0.5)};
        s.charge_list.resize(count);
        point2(s.charge_list);
        for (auto& particle : s.charge_list)
        {
            particle.charge = random.between(-2.0, 2.0);
        }
        break;
    case ScenarioType::Charges3D:
        s.charge3d_settings = {random.between(0.0, 3.0), random.vec3(2.0), random.vec3(2.0),
                               random.between(0.0, 0.5)};
        s.charge_list3d.resize(count);
        point3(s.charge_list3d);
        for (auto& particle : s.charge_list3d)
        {
            particle.charge = random.between(-2.0, 2.0);
        }
        break;
    case ScenarioType::Cars:
    case ScenarioType::Pipes:
        break; // no scenario file has them: tests/scene/ asks about those
    }
    compute_box_inertias(s);
    return s;
}
} // namespace scenario_test_tools
